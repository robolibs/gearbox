"""Drive the measured rear axle through the headland and down the next row."""
import json
import math
import os
from pathlib import Path
import time

import numpy as np

from bird_nest_avoidance import ROOT, require
from bird_nest_core import (Avoidance, IMPLEMENT_MARGIN, NEST_RADIUS, Observation, WHEEL_MARGIN, angle,
                            ground_relative_height, heading_of, interpolate_positions, predicted_tracks,
                            project_near_box, wheel_clearance, wheel_geometry)
from bird_obstacles import footprint_clearance
from bird_routes import SECOND_NEST_ID

TURN_RADIUS = 8.
NEST_DEPTH_M = 16.
NEST_ASSET = ROOT/"bin/gearbox/assets/markers/bird_nest.usdz"
DEFAULT_LAYOUT = ROOT/"crates/gearbox-fields/src/layouts/mixed.json"
NEXT_ROW_PHASES = {
    "CRUISING": "NEXT_ROW",
    "STOPPING": "SIDE_NEST_STOPPING",
    "LIFTING": "SIDE_NEST_LIFTING",
    "PASSING_RAISED": "SIDE_NEST_PASSING_RAISED",
    "LOWERING": "SIDE_NEST_LOWERING",
    "RESUMING": "NEXT_ROW_RESUMING",
    "COMPLETE": "NEXT_ROW_COMPLETE",
}


def field_end_east(origin):
    layout = json.loads(Path(os.environ.get("GEARBOX_FIELD_LAYOUT",DEFAULT_LAYOUT)).read_text())
    east,north = origin
    for field in layout["fields"]:
        lo_n,lo_e = field["min"]
        hi_n,hi_e = field["max"]
        if field["profile"] == "harvested_wheat" and lo_e <= east < hi_e and lo_n < north-2*TURN_RADIUS < north < hi_n:
            return float(hi_e)
    raise RuntimeError("no harvested wheat field covering both demo rows")


class HeadlandRoute:
    def __init__(self, origin, forward, field_end, rear_tool_reach):
        self.forward = np.asarray(forward)
        self.right = np.array([forward[1],-forward[0]])
        self.field_end = field_end
        self.rear_tool_reach = rear_tool_reach
        edge_at = (field_end-origin[0])/forward[0]
        entry_at = edge_at+rear_tool_reach+1.15
        self.entry = origin+entry_at*self.forward
        self.exit = self.entry+2*TURN_RADIUS*self.right
        self.to_nest = (self.exit[0]-field_end+NEST_DEPTH_M)/forward[0]
        self.return_length = self.to_nest+18.
        self.turn_end = math.pi*TURN_RADIUS
        self.distances = np.arange(-entry_at,self.turn_end+self.return_length+7.,.10)
        self.points = np.array([self.point(s) for s in self.distances])

    def point(self, s):
        if s <= 0.:
            return self.entry+s*self.forward
        if s >= self.turn_end:
            return self.exit-(s-self.turn_end)*self.forward
        a = s/TURN_RADIUS
        return self.entry+TURN_RADIUS*(math.sin(a)*self.forward+(1.-math.cos(a))*self.right)

    def nest_position(self, disc_offset):
        return self.exit-self.to_nest*self.forward+disc_offset*self.right

    def progress(self, rear):
        i = np.argmin(np.sum((self.points-rear)**2,axis=1))
        return float(self.distances[i])

    def arc_turn(self, progress, rear, heading, speed):
        to = self.point(progress+4.5)-rear
        forward = np.array([math.cos(heading),math.sin(heading)])
        if to @ forward <= 0.:
            raise RuntimeError("headland turn target fell behind the tractor")
        left = np.array([-math.sin(heading),math.cos(heading)])
        curvature = 2.*(to @ left)/max(.1,to @ to)
        return float(np.clip(speed*curvature,-.22,.22))

    def row_error(self, rear):
        return float((rear-self.exit) @ self.right)

    def row_turn(self, rear, heading, speed):
        inbound = math.atan2(-self.forward[1],-self.forward[0])
        offset = math.atan2(self.row_error(rear),max(4.,4.*speed))
        target = inbound-float(np.clip(offset,-.38,.38))
        return float(np.clip(.75*angle(target-heading),-.20,.20))


class HeadlandTurn:
    def __init__(self, route, now):
        self.route = route
        self.started = now
        self.aligning_since = None
        self.in_tolerance_since = None

    def update(self, now, rear, heading, front_gap):
        route = self.route
        if self.aligning_since is None:
            if now-self.started > 55.:
                raise RuntimeError("headland arc did not finish")
            progress = route.progress(rear)
            if progress < route.turn_end:
                return "U_TURN",1.0,route.arc_turn(progress,rear,heading,1.0)
            self.aligning_since = now

        inbound = math.atan2(-route.forward[1],-route.forward[0])
        row_error = abs(route.row_error(rear))
        heading_error = abs(angle(heading-inbound))
        if (front_gap < 7. or row_error > 2.8 or heading_error > .9
                or now-self.aligning_since > 24.):
            raise RuntimeError(f"could not align on the next row: {row_error:.2f} m, {heading_error:.2f} rad")
        if row_error <= .15 and heading_error <= .085:
            if self.in_tolerance_since is None:
                self.in_tolerance_since = now
            if now-self.in_tolerance_since >= .6:
                return "NEXT_ROW",.95,route.row_turn(rear,heading,.95)
        else:
            self.in_tolerance_since = None
        return "ALIGN_NEXT_ROW",.95,route.row_turn(rear,heading,.95)


def load_side_nest(demo, xy):
    require(demo.gb.load_enu(SECOND_NEST_ID,str(NEST_ASSET),
        east=float(xy[0]),north=float(xy[1]),up=.002,heading_deg=37.,
        variants=[("/bird_nest","eggCount","eggs_4"),("/bird_nest","arrangement","scattered")]))
    deadline = time.monotonic()+30.
    while time.monotonic() < deadline:
        demo.stand()
        nest = read_side_nest(demo)
        if nest is not None:
            return nest
        time.sleep(.1)
    raise RuntimeError("next-row nest did not appear in the scene")


def read_side_nest(demo):
    return next((np.array([row["z"],row["x"],row["y"]]) for row in demo.gb.list()
                 if row.get("id") == SECOND_NEST_ID),None)


def rear_axle(wheels):
    return np.mean([w["center"][:2] for w in wheels if "back" in w["name"]],axis=0)


def outside_disc_offset(wheels, discs, rear, outward):
    edge = max((w["center"][:2]-rear) @ outward
        + w["half_width"]*abs(w["axle"] @ outward) + w["radius"]*abs(w["forward"] @ outward)
        for w in wheels)
    centres = (discs.reshape(-1,8,3).mean(axis=1)[:,:2]-rear) @ outward
    candidates = centres[centres > edge+NEST_RADIUS+WHEEL_MARGIN+.3]
    if not len(candidates):
        raise RuntimeError("no disc track outside the tyre swept width")
    return float(candidates[np.argmin(abs(candidates-(edge+centres.max())/2.))])


def prepare_headland(demo):
    wheels = wheel_geometry(demo.tr.frames,demo.tr.props)
    rear = rear_axle(wheels)
    discs = demo.discs()
    tools = np.concatenate((discs,demo.rollers()))
    forward = demo.policy.forward
    reach = max(0.,float(np.max((rear-tools[:,:2])@forward)))
    route = HeadlandRoute(demo.policy.origin,forward,field_end_east(demo.policy.origin),reach)
    offset = outside_disc_offset(wheels,discs,rear,-route.right)
    return route,load_side_nest(demo,route.nest_position(offset))


def drive_headland(demo, route, nest, bounds, flock, executor, worker,
                   positions, pump_camera, images, render_birds):
    phase = demo.policy.phase = "FIELD_END_APPROACH"
    demo.reference_points = route.points[::4]
    enter = None
    lowered = False
    first_pass_box = False
    boxed, last_tick = 0,-1
    min_wheel,min_tool,min_bird = math.inf,math.inf,math.inf
    overlap_samples = 0
    edge_at_turn = None
    turn_guidance = None
    max_row_error = 0.
    events = []
    result = None
    at = time.monotonic()
    outbound = math.atan2(route.forward[1],route.forward[0])
    inbound = angle(outbound+math.pi)
    side_pass = Avoidance(*route.exit,inbound,demo.baseline,straddle=False)

    def transition(label, now):
        nonlocal phase,enter
        phase = demo.policy.phase = label
        enter = now
        events.append(dict(phase=label,time=now))
        print(f"{now:.2f}s {label}",flush=True)

    def pump():
        pump_camera()
        if time.monotonic()-demo.tr.wall > 1.:
            demo.stand()
            if time.monotonic()-demo.tr.wall > 3.:
                raise RuntimeError("headland TF stream stalled")

    with (demo.out/"headland-trace.jsonl").open("w",buffering=1) as trace:
        while time.monotonic()-at < demo.args.timeout:
            pump()
            demo.hr.poll()
            if demo.tr.tf.tick == last_tick:
                time.sleep(.012)
                continue
            now = demo.tr.tf.sim_time_s
            if enter is None:
                transition(phase,now)
            update = worker.submit(flock.update,now,pool=executor)
            while not update.done():
                pump()
                time.sleep(.015)
            birds = update.result()
            pump()
            demo.hr.poll()
            if time.monotonic()-demo.tr.wall > 1. or time.monotonic()-demo.hr.wall > 1.:
                demo.stand()
                if time.monotonic()-demo.hr.wall > 3.:
                    raise RuntimeError("headland harrow TF stream stalled")
                continue
            last_tick = demo.tr.tf.tick
            now = demo.tr.tf.sim_time_s
            positions.append((now,birds))
            frames = demo.tr.frames
            yaw = heading_of(frames)
            xyz = frames["chassis"][:3,3]
            wheels = wheel_geometry(frames,demo.tr.props)
            rear = rear_axle(wheels)
            discs = demo.discs()
            tools = np.concatenate((discs,demo.rollers()))
            height = ground_relative_height(discs,wheels)
            speed = demo.tr.state.linear_speed
            bird_clearance = min(footprint_clearance(xyz,yaw,bounds,point) for point in birds.values())
            min_bird = min(min_bird,bird_clearance)
            if bird_clearance <= .25:
                raise RuntimeError(f"bird too close to rig during the headland pass: {bird_clearance:.3f} m")
            wheel_gap = wheel_clearance(wheels,nest)
            min_wheel = min(min_wheel,wheel_gap)
            if wheel_gap <= WHEEL_MARGIN:
                raise RuntimeError(f"next-row nest too close to tyres: {wheel_gap:.3f} m")
            tool_gap = float(tools[:,2].min()-nest[2]-.11)
            along_tool = (tools[:,:2]-nest[:2]) @ -route.forward
            front_gap = -float(along_tool.max())-NEST_RADIUS
            rear_clear = float(along_tool.min())-NEST_RADIUS
            working = float(demo.hr.props.get("link.__work.active",0)) > .5
            area = float(demo.hr.props.get("link.__work.worked_area_m2",0))
            row_error = route.row_error(rear)
            to_nest = float((nest[:2]-rear) @ -route.forward)
            heading_error = angle(yaw-inbound)
            s = route.progress(rear)
            if phase == "FIELD_END_APPROACH":
                remaining = float((route.entry-rear)@route.forward)
                if remaining <= .35 and float(tools[:,0].min()) >= route.field_end:
                    demo.stand()
                    transition("HEADLAND_LIFT",now)
                else:
                    approach_speed = float(np.clip(.85*remaining,.35,1.65))
                    lateral = float((rear-route.entry) @ route.right)
                    approach_turn = approach_speed*(1.6*angle(outbound-yaw)+.8*lateral)
                    require(demo.tractor.cmd_vel(approach_speed,float(np.clip(approach_turn,-.15,.15))))
            elif phase == "HEADLAND_LIFT":
                demo.stand()
                if abs(speed)<.05:
                    demo.hitch(1.)
                if abs(speed)<.05 and height-demo.baseline > .55:
                    edge_at_turn = float(tools[:,0].min())
                    if edge_at_turn < route.field_end:
                        raise RuntimeError("implement has not cleared the field edge")
                    turn_guidance = HeadlandTurn(route,now)
                    transition("U_TURN",now)
                elif now-enter > 15.:
                    raise RuntimeError("implement did not lift for the headland")
            elif phase in ("U_TURN","ALIGN_NEXT_ROW"):
                if height-demo.baseline < IMPLEMENT_MARGIN:
                    raise RuntimeError("implement lowered during the headland turn")
                new_phase,target_speed,turn = turn_guidance.update(now,rear,yaw,front_gap)
                require(demo.tractor.cmd_vel(target_speed,turn))
                if new_phase == "NEXT_ROW":
                    demo.hitch(0.)
                if phase != new_phase:
                    transition(new_phase,now)
            elif phase in NEXT_ROW_PHASES.values():
                if abs(row_error) > .30 or abs(heading_error) > .20:
                    raise RuntimeError(f"lost the next row: {row_error:.2f} m, {heading_error:.2f} rad")
                lowered |= height <= demo.baseline+.12
                if not lowered:
                    if front_gap < 5.:
                        raise RuntimeError("implement did not lower before reaching the second nest")
                    require(demo.tractor.cmd_vel(1.,route.row_turn(rear,yaw,1.)))
                    continue
                max_row_error = max(max_row_error,abs(row_error))
                disc_lanes = ((discs.reshape(-1,8,3)[:,:,:2]-nest[:2]) @ route.right)
                under_discs = np.any((disc_lanes.min(axis=1)<NEST_RADIUS)&(disc_lanes.max(axis=1)>-NEST_RADIUS))
                if front_gap <= 0. and rear_clear <= 0.:
                    if not under_discs or tool_gap <= IMPLEMENT_MARGIN or working:
                        raise RuntimeError("next-row nest not protected beneath the raised disc lane")
                    overlap_samples += 1
                    min_tool = min(min_tool,tool_gap)
                    demo.capture("11c-discs-over-side-nest")
                obs = Observation(now,*xyz[:2],yaw,speed,*nest[:2],front_gap,rear_clear,
                    tool_gap,height,wheel_gap,working=working,worked_area=area)
                action = side_pass.update(obs)
                if action.brake:
                    demo.stand()
                else:
                    require(demo.tractor.cmd_vel(action.speed,route.row_turn(rear,yaw,action.speed)))
                if action.hitch is not None:
                    demo.hitch(action.hitch)
                new_phase = NEXT_ROW_PHASES[side_pass.phase]
                if phase != new_phase:
                    transition(new_phase,now)
                    if phase == "SIDE_NEST_LIFTING":
                        demo.capture("11b-stopped-to-lift")
                if phase == "NEXT_ROW_COMPLETE":
                    result = dict(completed=True,events=events,nest=nest.tolist(),projection_samples=boxed,
                        minimum_wheel_clearance_m=min_wheel,minimum_implement_clearance_m=min_tool,
                        minimum_bird_clearance_m=min_bird,max_row_error_m=max_row_error,
                        overhead_samples=overlap_samples,final_heading_error_rad=heading_error,
                        field_end_east_m=route.field_end,tool_east_at_turn_m=edge_at_turn)
            trace.write(json.dumps(dict(time=now,phase=phase,east=float(xyz[0]),north=float(xyz[1]),
                heading=yaw,progress=s,speed=speed,wheel_clearance=wheel_gap,implement_clearance=tool_gap,
                bird_clearance=bird_clearance,line_error=row_error,front_gap=front_gap,rear_clear=rear_clear,
                working=working))+"\n")
            for frame in reversed(images):
                if frame.sim_time_s>now:
                    continue
                world = demo.tr.at(frame.sim_time_s)
                poses = interpolate_positions(positions,frame.sim_time_s)
                if world is None or poses is None:
                    continue
                box = project_near_box(nest+[0,0,.08],[NEST_RADIUS,NEST_RADIUS,.08],world["camera_front_link"],
                    frame.width,frame.height,frame.fov_y_rad)
                tracks = predicted_tracks(world,wheel_geometry(world,demo.tr.props),speed,demo.tr.state.yaw_rate)
                demo.camera(frame,tracks,world,box,False,render_birds(demo.rr,frame,world["camera_front_link"],poses))
                images.clear()
                if phase=="U_TURN" and s>route.turn_end*.45:
                    demo.capture("10-headland-u-turn")
                if phase == "NEXT_ROW" and box is not None:
                    boxed += 1
                    if 6. < to_nest < 12.:
                        demo.capture("11-next-row-nest")
                        first_pass_box = True
                break
            if result is not None:
                if not first_pass_box:
                    raise RuntimeError("no camera capture of the next-row nest")
                if not overlap_samples or max_row_error > .20:
                    raise RuntimeError("no verified raised pass on the next row")
                actual = read_side_nest(demo)
                if actual is None or np.linalg.norm(actual-nest)>.02:
                    raise RuntimeError("next-row nest moved during the pass")
                demo.capture("12-next-row-complete")
                return result
    raise RuntimeError("headland and next row did not finish before timeout")
