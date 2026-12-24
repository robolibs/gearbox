"""Geometry and stop/lift/pass/lower policy for the nest demonstration."""
from dataclasses import dataclass
import math
import numpy as np

NEST_RADIUS = 0.19
CAMERA_RANGE_M = 15.
WHEEL_MARGIN = 0.15
IMPLEMENT_MARGIN = 0.35
WHEELS = ("wheel_front_left", "wheel_front_right", "wheel_back_left", "wheel_back_right")


def rotation(q):
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def transform(p, q):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rotation(q), p
    return out


def tf_world(props, edges):
    basis = np.array([[0., -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    root = transform([float(x) for x in props["root_translation"].split()],
                     [float(x) for x in props["root_rotation_wxyz"].split()])
    frames = {props["root"]: basis @ root}
    pending = list(edges)
    while pending:
        before = len(pending)
        for edge in list(pending):
            if edge["parent"] in frames:
                frames[edge["child"]] = frames[edge["parent"]] @ transform(
                    [edge[k] for k in ("x", "y", "z")], [edge[k] for k in ("qw", "qx", "qy", "qz")])
                pending.remove(edge)
        if len(pending) == before:
            raise ValueError("disconnected TF tree")
    return frames


def apply(pose, points):
    return np.asarray(points) @ pose[:3, :3].T + pose[:3, 3]


def sphere_bounds(pose, center, radius):
    center = apply(pose, [center])[0]
    signs = np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])
    return center + signs*radius


def heading_of(frames):
    forward = -frames["chassis"][:3, 1]
    return math.atan2(forward[1], forward[0])


def angle(x):
    return math.atan2(math.sin(x), math.cos(x))


def project(points, camera, width=1280, height=720, vfov=math.pi/3):
    local = (np.asarray(points) - camera[:3, 3]) @ camera[:3, :3]
    f = height / (2 * math.tan(vfov/2))
    pixels = np.column_stack((width/2 - f*local[:, 1]/np.maximum(local[:, 0], 1e-9),
                              height/2 - f*local[:, 2]/np.maximum(local[:, 0], 1e-9)))
    valid = (local[:, 0] > 0.1) & np.isfinite(pixels).all(axis=1)
    return pixels, valid


def sample_bracket(history, stamp, max_gap=3., edge_slop=.25):
    for i in range(len(history)-1,-1,-1):
        before,first = history[i]
        if before > stamp:
            continue
        if stamp == before or i+1 == len(history):
            return (first,first,0.) if stamp-before <= edge_slop else None
        after,last = history[i+1]
        if after-before <= max_gap:
            return first,last,(stamp-before)/(after-before)
        break
    if history and 0 <= history[0][0]-stamp <= edge_slop:
        return history[0][1],history[0][1],0.
    return None


def interpolate_frames(history, stamp):
    bracket = sample_bracket(history,stamp)
    if bracket is None:
        return None
    first,last,u = bracket
    if not u:
        return first
    result = {}
    for key in first.keys() & last.keys():
        a,b = first[key],last[key]
        pose = (1-u)*a+u*b
        left,_,right = np.linalg.svd(pose[:3,:3])
        if np.linalg.det(left@right)<0:
            left[:,-1] *= -1
        pose[:3,:3] = left@right
        result[key] = pose
    return result


def interpolate_positions(history, stamp):
    bracket = sample_bracket(history,stamp)
    if bracket is None:
        return None
    first,last,u = bracket
    return {key:(1-u)*first[key]+u*last[key] for key in first.keys() & last.keys()}


BOX_CORNERS = np.array([(x,y,z) for x in (-1,1) for y in (-1,1) for z in (-1,1)])


def project_box(center, half_extent, camera, width, height, vfov):
    if (np.asarray(center)-camera[:3,3]) @ camera[:3,0] <= .1:
        return None
    pixels,valid = project(center+BOX_CORNERS*half_extent,camera,width,height,vfov)
    if not valid.any():
        return None
    low = np.maximum(pixels[valid].min(axis=0),0.)
    high = np.minimum(pixels[valid].max(axis=0),[width-1,height-1])
    if np.any(low >= high):
        return None
    return (*np.floor(low).astype(int),*np.ceil(high).astype(int))


def project_near_box(center, half_extent, camera, width, height, vfov):
    if np.linalg.norm(np.asarray(center)-camera[:3,3]) > CAMERA_RANGE_M:
        return None
    return project_box(center,half_extent,camera,width,height,vfov)


def clip_image_lines(points, valid, width, height):
    strips, current = [], []
    for a,b,va,vb in zip(points[:-1],points[1:],valid[:-1],valid[1:]):
        segment = None
        if va and vb:
            delta = b-a
            low,high = 0.,1.
            for p,q in ((-delta[0],a[0]),(delta[0],width-1-a[0]),
                        (-delta[1],a[1]),(delta[1],height-1-a[1])):
                if abs(p) < 1e-12:
                    if q < 0:
                        low,high = 1.,0.
                        break
                elif p < 0:
                    low = max(low,q/p)
                else:
                    high = min(high,q/p)
            if low <= high:
                segment = (a+low*delta,a+high*delta)
        if segment is None:
            if current:
                strips.append(np.asarray(current))
                current = []
        else:
            first,last = segment
            if current and not np.allclose(current[-1],first):
                strips.append(np.asarray(current))
                current = []
            if not current:
                current.append(first)
            current.append(last)
    if current:
        strips.append(np.asarray(current))
    return strips


def wheel_geometry(frames, state_props):
    wheels = []
    for name in WHEELS:
        pose = frames[name]
        axle = pose[:2, 0] / np.linalg.norm(pose[:2, 0])
        forward = np.array([axle[1], -axle[0]])
        front = "front" in name
        radius, width = (0.692, 0.48) if front else (0.889, 0.58)
        loaded = float(state_props.get(f"link.{name}.tyre_loaded_radius_m", radius))
        center = pose[:3, 3].copy()
        ground = center[2] - loaded
        wheels.append(dict(name=name, center=center, axle=axle, forward=forward,
                           radius=radius, half_width=width/2, ground=ground))
    return wheels


def wheel_clearance(wheels, nest):
    distances = []
    for wheel in wheels:
        delta = np.asarray(nest)[:2] - wheel["center"][:2]
        x = max(0., abs(delta @ wheel["forward"]) - wheel["radius"])
        y = max(0., abs(delta @ wheel["axle"]) - wheel["half_width"])
        distances.append(math.hypot(x, y) - NEST_RADIUS)
    return min(distances)


def ground_plane(wheels):
    return np.linalg.lstsq(np.array([[*w["center"][:2], 1.] for w in wheels]),
                           np.array([w["ground"] for w in wheels]), rcond=None)[0]


def ground_relative_height(points, wheels):
    points = np.asarray(points)
    height = np.column_stack((points[:,:2],np.ones(len(points)))) @ ground_plane(wheels)
    return float((points[:,2]-height).min())


def predicted_tracks(frames, wheels, speed, yaw_rate, distance=12.):
    origin = frames["chassis"][:3, 3]
    heading = heading_of(frames)
    curvature = yaw_rate/max(abs(speed), 0.3) if abs(speed) > 0.1 else 0.
    curvature = float(np.clip(curvature, -0.18, 0.18))
    plane = ground_plane(wheels)
    tracks = []
    for wheel in wheels:
        boundaries = [[], []]
        for s in np.linspace(0, distance, 65):
            yaw = curvature*s
            c, sn = math.cos(yaw), math.sin(yaw)
            rot = np.array([[c, -sn], [sn, c]])
            if abs(curvature) < 1e-6:
                shift = s*np.array([math.cos(heading), math.sin(heading)])
            else:
                shift = np.array([math.sin(heading+yaw)-math.sin(heading),
                                  -math.cos(heading+yaw)+math.cos(heading)])/curvature
            middle = origin[:2] + shift + rot @ (wheel["center"][:2]-origin[:2])
            for side, sign in enumerate((-1, 1)):
                xy = middle + sign*wheel["half_width"]*(rot @ wheel["axle"])
                boundaries[side].append([*xy, plane @ np.array([*xy, 1.]) + 0.015])
        tracks.append((wheel["name"], np.asarray(boundaries)))
    return tracks


def polygon_box_overlap(polygon, box):
    left, top, right, bottom = box
    rect = np.array([[left, top], [right, top], [right, bottom], [left, bottom]])
    for shape in (polygon, rect):
        for a, b in zip(shape, np.roll(shape, -1, axis=0)):
            edge = b-a
            axis = np.array([-edge[1], edge[0]])
            p, q = polygon @ axis, rect @ axis
            if p.max() < q.min() or q.max() < p.min():
                return False
    return True


def image_risk(tracks, camera, box, width=1280, height=720, vfov=math.pi/3):
    for _, bounds in tracks:
        left, vl = project(bounds[0], camera, width, height, vfov)
        right, vr = project(bounds[1], camera, width, height, vfov)
        for i in range(len(left)-1):
            if vl[i:i+2].all() and vr[i:i+2].all():
                polygon = np.array([left[i], left[i+1], right[i+1], right[i]])
                if polygon_box_overlap(polygon, box):
                    return True
    return False


@dataclass
class Observation:
    time: float
    x: float
    y: float
    heading: float
    speed: float
    nest_x: float
    nest_y: float
    front_gap: float
    rear_clearance: float
    disc_clearance: float
    disc_height: float
    wheel_clearance: float
    detected: bool = False
    image_collision: bool = False
    working: bool = False
    worked_area: float = 0.


@dataclass
class Action:
    speed: float = 0.
    turn: float = 0.
    brake: bool = False
    hitch: float | None = None


class Avoidance:
    def __init__(self, x, y, heading, disc_height, *, straddle=True):
        self.origin = np.array([x, y])
        self.forward = np.array([math.cos(heading), math.sin(heading)])
        self.left = np.array([-math.sin(heading), math.cos(heading)])
        self.heading = heading
        self.baseline = disc_height
        self.straddle = straddle
        self.phase = "CRUISING"
        self.entered = None
        self.detected = False
        self.start_lateral = 0.
        self.target_lateral = 0.
        self.plan_start = 0.
        self.plan_length = 1.
        self.resume_at = 0.
        self.area_at_resume = 0.
        self.events = []

    def transition(self, phase, o):
        self.phase, self.entered = phase, o.time
        self.events.append(dict(phase=phase, time=o.time, x=o.x, y=o.y))

    def fail(self, message):
        raise RuntimeError(message)

    def update(self, o):
        if self.entered is None:
            self.entered = o.time
        along = (np.array([o.x, o.y])-self.origin) @ self.forward
        lateral = (np.array([o.x, o.y])-self.origin) @ self.left
        nest_delta = np.array([o.nest_x-o.x, o.nest_y-o.y])
        ahead = nest_delta @ self.forward
        if o.wheel_clearance <= WHEEL_MARGIN:
            self.fail(f"wheel clearance {o.wheel_clearance:.3f} m <= {WHEEL_MARGIN}")
        if self.phase == "CRUISING" and self.straddle and o.detected and o.image_collision and ahead <= 12.:
            if ahead < 7.:
                self.fail("detection too late for a safe lateral correction")
            self.detected = True
            self.start_lateral = lateral
            self.target_lateral = (np.array([o.nest_x, o.nest_y])-self.origin) @ self.left
            self.plan_start, self.plan_length = along, ahead-4.0
            self.transition("CENTERING", o)
        if self.phase == "CRUISING" and self.straddle and ahead < 6.:
            self.fail("no camera-confirmed wheel-path intersection before approach limit")
        if self.phase == "CRUISING" and not self.straddle and o.front_gap <= 2.25:
            self.transition("STOPPING", o)
        if self.phase == "CENTERING" and ahead < 2.6:
            error = abs(nest_delta @ self.left)
            if error > 0.16 or abs(angle(o.heading-self.heading)) > 0.055:
                self.fail(f"not straight and centered before front wheels: {error:.3f} m")
        if self.phase == "CENTERING" and o.front_gap <= 2.0:
            self.transition("STOPPING", o)
        if self.phase == "STOPPING":
            if o.speed < 0.045 and o.time-self.entered > 0.6:
                self.transition("LIFTING", o)
            else:
                if o.front_gap < 0.6:
                    self.fail("implement approached nest before braking completed")
                return Action(brake=True)
        if self.phase == "LIFTING":
            if o.time-self.entered > 14:
                self.fail("hitch did not reach verified clearance")
            if o.disc_clearance > IMPLEMENT_MARGIN+0.025 and o.disc_height-self.baseline > 0.55 and o.time-self.entered > 1.5:
                self.transition("PASSING_RAISED", o)
            else:
                return Action(brake=True, hitch=1.)
        if self.phase == "PASSING_RAISED":
            if o.disc_clearance <= IMPLEMENT_MARGIN:
                self.fail("raised implement lost safe clearance")
            if o.rear_clearance >= 0.8:
                self.transition("LOWERING", o)
        if self.phase == "LOWERING":
            if o.time-self.entered > 16:
                self.fail("hitch failed to return to working height")
            if o.disc_height <= self.baseline+0.12 and o.time-self.entered > 1.5:
                if self.straddle:
                    self.start_lateral, self.target_lateral = lateral, 0.
                    self.plan_start, self.plan_length = along, 8.
                    self.transition("RETURNING_TO_LINE", o)
                else:
                    self.resume_at, self.area_at_resume = along, o.worked_area
                    self.transition("RESUMING", o)
            else:
                return Action(brake=True, hitch=0.)
        if self.phase == "RETURNING_TO_LINE":
            if o.time-self.entered > 30:
                self.fail("failed to return to the original swath")
            if along-self.plan_start >= self.plan_length+2. and abs(lateral) < 0.10 and abs(angle(o.heading-self.heading)) < 0.04:
                self.resume_at, self.area_at_resume = along, o.worked_area
                self.transition("RESUMING", o)
        if self.phase == "RESUMING" and along-self.resume_at >= 5.:
            if not o.working or o.worked_area-self.area_at_resume < 1.:
                self.fail("implement has not resumed tilling")
            if abs(lateral) >= 0.10 or abs(angle(o.heading-self.heading)) >= 0.04:
                self.fail("tractor left the original swath after returning")
            self.transition("COMPLETE", o)
        if self.phase == "COMPLETE":
            return Action(brake=True)
        speed = 1.65 if self.phase in ("CRUISING", "RESUMING") else 0.8
        target, tangent, curvature = 0., 0., 0.
        if self.detected:
            t = float(np.clip((along-self.plan_start)/self.plan_length, 0, 1))
            blend = 10*t**3-15*t**4+6*t**5
            delta = self.target_lateral-self.start_lateral
            target = self.start_lateral+delta*blend
            tangent = delta*(30*t*t-60*t**3+30*t**4)/self.plan_length
            curvature = delta*(60*t-180*t*t+120*t**3)/self.plan_length**2
        desired = self.heading + math.atan(tangent)
        turn = speed*(curvature + 1.6*angle(desired-o.heading) + 0.8*(target-lateral))
        return Action(speed=speed, turn=float(np.clip(turn, -0.16, 0.16)),
                      hitch=1. if self.phase == "PASSING_RAISED" else None)
