"""Headless split-screen take of the real nest pass and a flock fly-off."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import json
import math
import os
from pathlib import Path
import subprocess
import time

import numpy as np
import rerun as rr

from bird_field_demo import render_birds, run_birds
from bird_nest_avoidance import Demo, ROOT
from bird_nest_core import (NEST_RADIUS, interpolate_positions, predicted_tracks, project_near_box,
                            wheel_geometry)
from bird_obstacles import BIRD_REQUEST_WORKERS, BirdFlock
from bird_routes import ASSET_DIR, BIRD_IDS, BIRD_VARIANTS, FLYING_BIRDS, SECOND_NEST_ID, bird_motion
from gearbox_client import Instance


PERCHES = (
    (-11.,-5.5), (-8.,5.7), (17.,5.8), (-6.,-8.), (18.,6.6), (19.,7.4), (20.,8.5),
    (-4.,5.8), (-1.,-6.5), (1.,6.2), (5.,-7.8), (7.,5.5), (9.,-5.7), (12.,6.9),
    (4.,8.2), (7.,-8.1), (16.1,3.9), (21.,6.1), (17.5,8.9),
    (14.,-6.5), (18.,-7.4), (23.,-8.2), (13.,10.4), (22.,8.6),
)
TAKEOFF_DELAYS = dict(zip(FLYING_BIRDS,(.0,.30,.63,1.1,1.48,1.92,2.45),strict=True))


class FilmFlock(BirdFlock):
    def __init__(self, demo):
        super().__init__(demo)
        self.origin = demo.nest.copy()
        self.assets = [str(ROOT/ASSET_DIR/("lapwing.usdz" if i==2 else "lapwing_flock.usdz"))
                       for i in range(len(BIRD_IDS))]
        self.takeoff = math.inf

    def flying(self, index, seconds):
        return seconds-self.takeoff-TAKEOFF_DELAYS.get(index,math.inf)

    def motion_variant(self, index, seconds):
        if index in FLYING_BIRDS:
            return "flap" if self.flying(index,seconds)>=0. else "peck"
        return BIRD_VARIANTS[index]

    def desired(self, index, seconds):
        x,y = PERCHES[index]
        up = 0.
        yaw = .22+index*.13
        if index in FLYING_BIRDS:
            t = max(0.,self.flying(index,seconds))
            x += 1.85*t
            y += .12*t+.042*t*t
            up = 3.3*(1.-math.exp(-.75*t)*(1.+.75*t))
            yaw = math.atan2(.12+.084*t,1.85)
        elif BIRD_VARIANTS[index]=="walk":
            t = .16*max(0.,seconds)+index
            x += 1.6*math.cos(t)
            y += .54*math.sin(t)
            yaw = math.atan2(.54*math.cos(t),-1.6*math.sin(t))
        xy = self.origin[:2]+x*self.forward+y*self.left
        z = self.plane @ [*xy,1.] + self.offsets.get(index,0.) + up
        return np.array([*xy,z]),self.demo.policy.heading+yaw


class FullFilmFlock(FilmFlock):
    opening = (
        (11.5,5.7), (13.8,-5.8), (12.8,6.0), (40.,-7.0), (16.4,-7.8), (62.,13.), (84.,9.),
        (10.9,-6.5), (13.1,5.4), (47.,7.8), (51.,-7.2), (14.2,7.0), (38.,9.), (65.,7.4),
        (10.,5.3), (9.4,-5.8), (13.6,7.2), (12.1,-5.7), (15.3,5.8),
        (21.4,7.3), (17.7,6.1), (10.4,-7.2), (14.3,6.5), (28.,9.),
    )

    def __init__(self,demo):
        super().__init__(demo)
        self.opening_origin = np.array(demo.policy.origin)
        self.origin = self.origin.copy()
        self.origin[:2] = self.opening_origin+37.5*self.forward
        self.in_bird_pass = False

    def begin_bird_pass(self):
        self.in_bird_pass = True
        self.next_path_update = -math.inf

    def motion_variant(self,index,seconds):
        if index in FLYING_BIRDS:
            return "flap" if self.in_bird_pass and seconds>=TAKEOFF_DELAYS[index] else "peck"
        return BIRD_VARIANTS[index]

    def desired(self,index,seconds):
        if self.in_bird_pass:
            local,yaw = self.routes.at(index,seconds)
            if index in FLYING_BIRDS:
                t = float(np.clip((seconds-TAKEOFF_DELAYS[index])/2.3,0.,1.))
                local[2] *= t*t*(3.-2.*t)
            xy = self.origin[:2]+local[0]*self.forward+local[1]*self.left
            up = local[2]
        else:
            local,_ = bird_motion(index,0.)
            anchor = self.origin[:2]+local[0]*self.forward+local[1]*self.left
            x,y = self.opening[index]
            p0 = self.opening_origin+x*self.forward+y*self.left
            wait = 1.5+(index%4)*1.6
            t = float(np.clip((seconds-wait)/(41.-wait),0.,1.))
            blend = t*t*(3.-2.*t)
            xy = (1.-blend)*p0+blend*anchor
            if BIRD_VARIANTS[index]=="walk":
                xy += self.left*(1.-blend)*.25*math.sin(.6*seconds+index)
            up,yaw = 0.,.02*(index-7)
        z = self.plane @ [*xy,1.] + self.offsets.get(index,0.) + up
        return np.array([*xy,z]),self.demo.policy.heading+yaw


class FilmDemo(Demo):
    def __init__(self,args):
        super().__init__(args)
        self.pool = ThreadPoolExecutor(max_workers=BIRD_REQUEST_WORKERS)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.positions = deque(maxlen=32)
        self.camera_times = []
        self.cues = {}
        self.active = False
        self.native = self.out/"gearbox-native.mp4"

    def setup(self):
        super().setup()
        self.home = self.gb.home()
        if self.home is None:
            raise RuntimeError("no field datum for the camera shots")
        self.flock = (FullFilmFlock if self.args.full else FilmFlock)(self)
        self.flock.update(self.tr.tf.sim_time_s,spawn=True,pool=self.pool)
        self.reference_points = self.policy.origin+np.linspace(-3,26,95)[:,None]*self.policy.forward
        deadline = time.monotonic()+90.
        while time.monotonic()<deadline:
            self.stand()
            self.tr.poll()
            self.hr.poll()
            if len(self.flock.read_poses(calibrate=True))==len(BIRD_IDS):
                self.flock.start = self.tr.tf.sim_time_s
                self.positions.append((self.flock.start,self.flock.poses))
                print(f"Flock ready before the first shot ({len(self.flock.poses)} birds)",flush=True)
                return
            time.sleep(.10)
        raise RuntimeError("the opening flock did not load")

    def init_rerun(self):
        self.rr = rr
        rr.init("Gearbox nest protection film")
        rr.save(self.out/"rerun.rrd")
        rr.log("world",rr.ViewCoordinates.RIGHT_HAND_Z_UP,static=True)
        rr.log("world/nest",rr.Points3D([self.nest+[0,0,.06]],radii=NEST_RADIUS,show_labels=False),static=True)

    def pump_flock(self):
        now = self.tr.tf.sim_time_s
        if self.future is not None and self.future.done():
            poses = self.future.result()
            if len(poses)!=len(BIRD_IDS):
                raise RuntimeError("a bird disappeared from the stage")
            if now > self.positions[-1][0]:
                self.positions.append((now,poses))
            self.future = None
        if self.future is None:
            self.future = self.worker.submit(self.flock.update,now,pool=self.pool)

    def camera(self, image, tracks, frames, box, collision, bird_boxes=()):
        if self.camera_times and image.sim_time_s <= self.camera_times[-1]:
            return
        if not getattr(self,"controller_has_flock",False):
            self.pump_flock()
            poses = interpolate_positions(self.positions,image.sim_time_s) or {}
            bird_boxes = render_birds(rr,image,frames["camera_front_link"],poses)
        super().camera(image,tracks,frames,box,collision,bird_boxes)
        self.camera_times.append(image.sim_time_s)
        if self.args.full and "05-flock-takeoff" in self.cues and "flock-follow-up" not in self.cues:
            if image.sim_time_s >= self.cues["05-flock-takeoff"]+6.05:
                self.cues["flock-follow-up"] = image.sim_time_s
                self.camera_request("look","kubota","--bearing","150","--pitch","25","--distance","17","--over","2")

    def path(self, name, lines):
        path = self.out/f"{name}.camera-path"
        path.write_text("\n".join(lines)+"\n")
        self.camera_request("path",path)

    def place(self, xyz, bearing, pitch, distance, above):
        lat,lon = self.home
        lat += math.degrees(xyz[1]/6378137.)
        lon += math.degrees(xyz[0]/(6378137.*math.cos(math.radians(self.home[0]))))
        return f"look lat={lat:.10f} lon={lon:.10f} bearing={bearing:.2f} pitch={pitch} distance={distance} above={above:.2f}"

    def capture(self, name):
        if name in self.captured:
            return
        self.captured.add(name)
        self.cues[name] = self.tr.tf.sim_time_s
        if name=="01-before-detection":
            subprocess.run(self.cli("instance","record","start",self.native),check=True)
            self.active = True
            self.path("01-flyby",[
                "0 look kubota bearing=230 pitch=39 distance=29",
                "1.8 look kubota bearing=188 pitch=30 distance=21",
                "4.4 look kubota bearing=130 pitch=22 distance=14",
            ])
            self.tr.poll()
            self.cues["flyby"] = self.tr.tf.sim_time_s
        elif name=="02-straddling":
            self.camera_request("look","harrow","--bearing","220","--compass","--pitch","21","--distance","10.5","--over","1.25")
        elif name=="03b-harrow-over-nest":
            self.camera_request("look","harrow","--bearing","165","--compass","--pitch","27","--distance","9.5","--over","1.8")
        elif name=="05-flock-takeoff":
            keys = []
            for t,bearing,distance,tilt in ((0,220,10.,27),(1.5,277,8.5,24),(3.25,343,9.,25),(5.7,421,12.,30)):
                hero,_ = self.flock.desired(2,t)
                above = max(.35,hero[2]-self.flock.plane@[hero[0],hero[1],1.])
                keys.append(f"{t} "+self.place(hero,bearing%360,tilt,distance,above))
            self.path("03-front-flock-orbit",keys)
        elif name=="09-birds-returned-to-line":
            self.camera_request("look","kubota","--bearing","141","--pitch","32","--distance","20","--over","1.4")
        elif name=="10-headland-u-turn":
            self.camera_request("look","kubota","--bearing","220","--pitch","41","--distance","22","--over","1.6")
        elif name=="11b-stopped-to-lift":
            self.camera_request("look","harrow","--bearing","148","--pitch","20","--distance","10.5","--over","1.3")
        elif name=="11c-discs-over-side-nest":
            self.camera_request("look","harrow","--bearing","116","--pitch","29","--distance","10","--over","1.1")

    def film_full_sequence(self):
        self.hold_nest(self.nest,2.6,"02-first-nest-close")
        if self.future is not None:
            self.future.result()
            self.future = None
        self.controller_has_flock = True
        self.preloaded_flock = self.flock
        self.reference_points = None
        run_birds(self)
        self.controller_has_flock = False
        row = next(r for r in self.gb.list() if r.get("id")==SECOND_NEST_ID)
        nest = np.array([row["z"],row["x"],row["y"]])
        self.hold_nest(nest,3.1,"06-second-nest-close")
        self.cues["end"] = self.camera_times[-1]

    def hold_nest(self, nest, seconds, shot):
        self.tr.poll()
        now = self.tr.tf.sim_time_s
        self.path(shot,["0 "+self.place(nest,208,52,4.6,.19),
                       "2 "+self.place(nest,138,52,1.8,.16)])
        end = time.monotonic()+100.
        with closing(self.tractor.subscribe_sensor("camera_front_link",camera_channels=frozenset({0}))) as stream:
            while time.monotonic()<end:
                self.tr.poll()
                for kind,frame in stream.drain(8192):
                    if kind!="camera" or frame.channel!=0:
                        continue
                    frames = self.tr.at(frame.sim_time_s)
                    if frames is not None:
                        tracks = predicted_tracks(frames,wheel_geometry(frames,self.tr.props),0.,0.)
                        self.camera(frame,tracks,frames,None,False)
                if self.camera_times[-1]>=now+seconds:
                    return
                time.sleep(.012)
        raise RuntimeError(f"camera cue timed out: {shot}")

    def outro(self):
        self.tr.poll()
        self.cues["nest"] = self.tr.tf.sim_time_s
        self.path("02-intact-nest",[
            "0 "+self.place(self.nest,207,52,4.6,.18),
            "2.1 "+self.place(self.nest,145,51,1.85,.16),
        ])
        start = self.tr.tf.sim_time_s
        flight_started = False
        with closing(self.tractor.subscribe_sensor("camera_front_link",camera_channels=frozenset({0}))) as stream:
            deadline = time.monotonic()+130.
            while time.monotonic()<deadline:
                self.tr.poll()
                now = self.tr.tf.sim_time_s
                if now-start >= 2.9 and not flight_started:
                    flight_started = True
                    self.cues["orbit"] = now
                    self.flock.takeoff = now-self.flock.start+.65
                    keys = []
                    for t,bearing,distance,tilt in ((0,243,8.5,27),(1.65,295,8.5,22),(3.7,375,10.,25),(6.1,461,11.5,30)):
                        targets = [self.flock.desired(i,now-self.flock.start+t)[0] for i in FLYING_BIRDS]
                        focus = np.mean(targets,axis=0)
                        above = max(0.,focus[2]-self.flock.plane@[focus[0],focus[1],1.])
                        keys.append(f"{t} "+self.place(focus,bearing%360,tilt,distance,above))
                    self.path("03-flock-orbit",keys)
                    print("Flock takeoff and camera orbit",flush=True)
                for kind,frame in stream.drain(8192):
                    if kind!="camera" or frame.channel!=0:
                        continue
                    frames = self.tr.at(frame.sim_time_s)
                    if frames is None:
                        continue
                    wheels = wheel_geometry(frames,self.tr.props)
                    self.camera(frame,predicted_tracks(frames,wheels,0.,0.),frames,None,False)
                if flight_started and self.camera_times[-1] >= self.cues["orbit"]+6.2:
                    heights = [self.positions[-1][1][i][2] for i in FLYING_BIRDS]
                    separation = min(heights)-float(self.nest[2])
                    if separation<1.:
                        raise RuntimeError("the flock did not take off")
                    self.cues["end"] = self.camera_times[-1]
                    return
                time.sleep(.012)
        raise RuntimeError("camera outro did not finish")

    def finish(self):
        try:
            if self.active:
                subprocess.run(self.cli("instance","record","stop"),check=True)
        finally:
            rr.disconnect()
            self.worker.shutdown()
            self.pool.shutdown()
        if not self.active:
            return
        for _ in range(150):
            probe = subprocess.run(["ffprobe","-v","error",str(self.native)],capture_output=True)
            if probe.returncode==0 and self.native.with_suffix(".sim-time.csv").is_file():
                return
            time.sleep(.2)
        raise RuntimeError("native movie did not finalize")

    def edit_plan(self):
        report = json.loads((self.out/"report.json").read_text())
        phases = {e["phase"]:e["time"] for e in report["events"]}
        shots = [[self.cues["flyby"]+.18,self.cues["end"]-.1]] if self.args.full else [
            [self.cues["flyby"]+.30,self.cues["flyby"]+4.40],
            [phases["STOPPING"]+.50,phases["LOWERING"]+4.20],
            [self.cues["nest"]+.25,self.cues["end"]-.15],
        ]
        (self.out/"capture.json").write_text(json.dumps(dict(camera_start=self.camera_times[0],
            camera_end=self.camera_times[-1],camera_samples=len(self.camera_times),shots=shots,cues=self.cues,
            full_sequence=self.args.full),indent=2)+"\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output",type=Path)
    ap.add_argument("--full",action="store_true",help="record the entire original run without time cuts")
    ap.add_argument("--viewer-env",type=Path,default=ROOT/"target/bird-nest/rerun-export-0.43.1")
    options = ap.parse_args()
    output = (options.output or ROOT/"target/bird-nest"/("full-film" if options.full else "cinema")/
              time.strftime("%Y%m%d-%H%M%S")).resolve()
    if output.exists() and any(output.iterdir()):
        ap.error(f"output is not empty: {output}")
    viewer = options.viewer_env.resolve()/"bin/python"
    if not viewer.is_file():
        ap.error("Rerun export environment is missing")
    name = "bird-cinema"
    if any(instance.name==name for instance in Instance.list()):
        raise RuntimeError(f"{name} is already running")
    output.mkdir(parents=True,exist_ok=True)
    print(f"Headless cinematic take: {output}",flush=True)
    command = str(ROOT/"target/release/gearbox")
    env = dict(os.environ,GEARBOX_PHYSICS_BACKEND="cpu",GEARBOX_RENDERER="pbr",GEARBOX_CAPTURE_FPS="12" if options.full else "15",
        GEARBOX_NO_SENSOR_SHADOWS="1",GEARBOX_RGB_ONLY_CAMERAS="1")
    for key in ("DISPLAY","WAYLAND_DISPLAY"):
        env.pop(key,None)
    subprocess.run([command,"run","--name",name,"--headless","960x1080","--detach"],env=env,check=True)
    try:
        demo = FilmDemo(argparse.Namespace(instance=name,output=output,distance=16.,offset=.9,eggs=4,
                                         timeout=1150.,countdown=0.,setup_only=False,birds_only=False,end_hold=0.,
                                         full=options.full))
        try:
            demo.run()
            if options.full:
                demo.film_full_sequence()
            else:
                demo.outro()
        finally:
            demo.finish()
        demo.edit_plan()
    finally:
        subprocess.run([command,"--instance",name,"instance","stop",name,"--force"],timeout=30,check=False)
    env.pop("PYTHONPATH",None)
    subprocess.run([str(viewer),str(ROOT/"scripts/control/export_split_smoke.py"),str(output)],env=env,check=True)


if __name__=="__main__":
    main()
