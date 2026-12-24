"""Tracked, animated kinematic birds and an ondrive MPC tractor follower."""
import math
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT / "target/bird-nest/python"))
import ondrive

from bird_nest_core import ground_plane, wheel_geometry
from bird_routes import ASSET_DIR, BIRD_ASSETS, BIRD_IDS, BIRD_VARIANTS, FlockRoutes
from gearbox_client import Gearbox

BIRD_RADIUS = .4
CRUISE_SPEED = 2.1
MAX_SPEED = 2.35
MAX_CONTROL_GAP_S = 3.
BIRD_REQUEST_WORKERS = 12


def footprint_clearance(position, heading, bounds, obstacle, radius=BIRD_RADIUS):
    delta = np.asarray(obstacle)[:2]-np.asarray(position)[:2]
    c,s = math.cos(heading),math.sin(heading)
    x,y = delta @ [c,s],delta @ [-s,c]
    back,front,half_width = bounds
    dx = max(back-x,0.,x-front)
    dy = max(abs(y)-half_width,0.)
    return math.hypot(dx,dy)-radius


class YieldGate:
    def __init__(self, bounds, cruise_speed=1.1, braking=.7, clear_s=1.):
        self.bounds = bounds
        self.cruise_speed,self.braking,self.clear_s = cruise_speed,braking,clear_s
        self.clear_since = None
        self.waiting = False

    def update(self, now, tractor_along, birds, speed=1.1, reaction_s=1.):
        back,front,half = self.bounds
        approach_speed = max(self.cruise_speed,abs(speed))
        reaction,braking = reaction_s,self.braking
        stop_time = reaction+approach_speed/braking
        conflict = False
        for along,lateral,forward_speed,side_speed in birds:
            for t in np.linspace(0,stop_time+1.,25):
                braking_time = min(max(t-reaction,0.),approach_speed/braking)
                travel = approach_speed*min(t,reaction)+approach_speed*braking_time-.5*braking*braking_time**2
                x = along+forward_speed*t-tractor_along-travel
                y = lateral+side_speed*t
                if back-BIRD_RADIUS-.6 <= x <= front+BIRD_RADIUS+.6 and abs(y)<=half+BIRD_RADIUS+.6+.08*t:
                    conflict = True
                    break
        if conflict:
            self.waiting,self.clear_since = True,None
        elif self.waiting:
            if self.clear_since is None:
                self.clear_since = now
            if now-self.clear_since >= self.clear_s:
                self.waiting = False
        return self.waiting


class BirdMpc:
    def __init__(self, origin, heading, bounds, length=53.):
        self.origin = np.asarray(origin)[:2].copy()
        self.forward = np.array([math.cos(heading),math.sin(heading)])
        self.left = np.array([-self.forward[1],self.forward[0]])
        self.heading,self.bounds,self.length = heading,bounds,length
        self.tracker = ondrive.Tracker("mpc")
        constraints = ondrive.RobotConstraints(steering_type="ackermann",wheelbase=2.712,rear_wheelbase=1.365,
            max_linear_velocity=MAX_SPEED,min_linear_velocity=0.,max_angular_velocity=.3,
            max_linear_acceleration=1.,max_angular_acceleration=.4,max_steering_angle=.5,
            max_steering_rate=.6,min_turning_radius=5.)
        back,front,half = bounds
        constraints.set_footprint(points=[(back,-half),(front,-half),(front,half),(back,half)])
        self.tracker.init(constraints)
        self.tracker.set_params({"ref_velocity":CRUISE_SPEED,"horizon_steps":32,"dt":.25})
        self.gate = YieldGate(bounds,CRUISE_SPEED,1.,.35)
        path = ondrive.Path()
        for along in np.arange(-3,length+.1,.5):
            xy = self.origin+along*self.forward
            path.add_waypoint_xy(*xy,yaw=heading)
        self.tracker.set_path(path)
        self.obstacle_config = {"position_noise":.035,"acceleration_noise":.15,
            "horizon_steps":49,"step":.25,"max_age":1.,"motion_spread":.06}
        self.obstacles = ondrive.ObstacleTracker(self.obstacle_config)
        self.previous = None
        self.recovering = False
        self.fresh_samples = 0
        self.interval_resets = 0
        self.max_interval = 0.

    def recover(self):
        self.tracker.reset()
        self.obstacles = ondrive.ObstacleTracker(self.obstacle_config)
        self.gate.waiting,self.gate.clear_since = True,None
        self.recovering,self.fresh_samples = True,0

    def tick(self, now, xy, heading, speed, yaw_rate, birds):
        dt = .1 if self.previous is None else now-self.previous
        if not math.isfinite(now) or not math.isfinite(dt) or dt <= 0:
            raise RuntimeError(f"invalid MPC timestamp/control interval: {now}, {dt}")
        self.previous = now
        self.max_interval = max(self.max_interval,dt)
        if dt > MAX_CONTROL_GAP_S:
            self.recover()
            self.interval_resets += 1
        elif self.recovering:
            self.fresh_samples += 1
            if self.fresh_samples >= 3 and abs(speed) < .05:
                self.recovering = False
        self.obstacles.update(now,[(int(i),float(p[0]),float(p[1]),BIRD_RADIUS) for i,p in birds.items()])
        if self.recovering:
            return SimpleNamespace(valid=True,linear_velocity=0.,angular_velocity=0.)
        along = float((np.asarray(xy)-self.origin) @ self.forward)
        predictions = []
        for index,point in birds.items():
            delta = point[:2]-self.origin
            velocity = np.asarray(self.obstacles.velocity(index) or (0.,0.))
            predictions.append((delta @ self.forward,delta @ self.left,velocity @ self.forward,velocity @ self.left))
        waiting = self.gate.update(now,along,predictions,speed,reaction_s=max(1.,dt))
        state = ondrive.RobotState(pose=((float(xy[0]),float(xy[1]),0.),heading),
            velocity=(speed,yaw_rate,0.),timestamp=now,allow_move=not waiting)
        command = self.tracker.tick(state,min(dt,.5))
        if not command.valid or not all(math.isfinite(v) for v in (command.linear_velocity,command.angular_velocity)):
            raise RuntimeError("ondrive MPC rejected the current state")
        return SimpleNamespace(valid=True,linear_velocity=0.,angular_velocity=0.) if waiting else command

    def returned(self, xy, heading):
        delta = np.asarray(xy)-self.origin
        error = math.atan2(math.sin(heading-self.heading),math.cos(heading-self.heading))
        return delta @ self.forward >= self.length-.6 and abs(delta @ self.left)<.20 and abs(error)<.08


class BirdFlock:
    def __init__(self, demo):
        self.demo = demo
        self.gb = demo.gb
        self.clients = [Gearbox(addr=self.gb.addr,node=self.gb.node) for _ in range(BIRD_REQUEST_WORKERS)]
        self.origin = demo.tr.frames["chassis"][:3,3].copy()
        self.forward,self.left = demo.policy.forward,demo.policy.left
        self.plane = ground_plane(wheel_geometry(demo.tr.frames,demo.tr.props))
        self.offsets = {}
        self.poses = {}
        self.assets = [str(ROOT / ASSET_DIR / filename) for filename in BIRD_ASSETS]
        self.start = None
        self.events = self.gb.events()
        self.loaded = set()
        self.routes = FlockRoutes()
        self.next_path_update = -math.inf
        self.sent_escapes = frozenset()
        self.sent_variants = ()

    def motion_variant(self, index, seconds):
        return BIRD_VARIANTS[index]

    def react(self, now, xyz, speed, bounds, stationary_yield=False):
        delta = xyz[:2]-self.origin[:2]
        self.routes.react(now-self.start,np.array([delta@self.forward,delta@self.left]),
            max(speed,CRUISE_SPEED),bounds,stationary_yield=stationary_yield)

    def desired(self, index, seconds):
        local,yaw = self.routes.at(index,seconds)
        xy = self.origin[:2]+local[0]*self.forward+local[1]*self.left
        z = self.plane @ [*xy,1.] + self.offsets.get(index,0.) + local[2]
        return np.array([*xy,z]), self.demo.policy.heading+yaw

    def update(self, now, spawn=False, pool=None):
        if self.start is None:
            self.start = now
        escapes = frozenset(self.routes.escapes)
        variants = tuple(self.motion_variant(i,now-self.start) for i in range(len(BIRD_IDS)))
        self.path_uploaded = False
        if not spawn and now < self.next_path_update and escapes == self.sent_escapes and variants == self.sent_variants:
            return self.read_poses()
        first_key = math.floor(now*8)
        def place(client,index):
            motion = variants[index]
            point,yaw = self.desired(index,now-self.start)
            phase_zero = self.start-index*.31
            extra = {"animation_time":((now-phase_zero)%2)*24}
            if not spawn:
                keys = []
                for k in range(first_key,first_key+41):
                    stamp = k/8.
                    p,bearing = self.desired(index,stamp-self.start)
                    keys.append([stamp,float(p[1]),float(p[2]),float(p[0]),math.degrees(bearing)-90.])
                extra.update(motion_path=json.dumps(keys,separators=(",",":")),motion_phase_zero=phase_zero)
            return client.load_enu(BIRD_IDS[index],self.assets[index],east=point[0],north=point[1],
                up=.002 if spawn else point[2],heading_deg=math.degrees(yaw)-90,
                variants=[("/bird","motion",motion)],
                extra=extra)
        def upload_lane(lane):
            for index in range(lane,len(BIRD_IDS),len(self.clients)):
                status = place(self.clients[lane],index)
                if not status.ok:
                    raise RuntimeError(status.message)
        def batch(executor):
            list(executor.map(upload_lane,range(len(self.clients))))
        if pool is None:
            with ThreadPoolExecutor(max_workers=BIRD_REQUEST_WORKERS) as executor:
                batch(executor)
        else:
            batch(pool)
        if not spawn:
            self.next_path_update,self.sent_escapes = now+1.25,escapes
            self.sent_variants = variants
            self.path_uploaded = True
        return self.read_poses(calibrate=spawn)

    def read_poses(self, calibrate=False):
        for event in self.events.poll():
            if event["kind"] == "loaded" and event.get("id") in BIRD_IDS:
                self.loaded.add(event["id"])
        rows = {row.get("id"):row for row in self.gb.list()}
        self.poses = {}
        for index,bird_id in enumerate(BIRD_IDS):
            row = rows.get(bird_id)
            if row and bird_id in self.loaded:
                self.poses[index] = np.array([row["z"],row["x"],row["y"]])
                if calibrate:
                    self.offsets[index] = row["y"]-self.plane @ [row["z"],row["x"],1.]
        return self.poses
