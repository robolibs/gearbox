#!/usr/bin/env python3
"""Camera wheel-path projection and autonomous nest straddle / stop / lift / pass."""
from __future__ import annotations

import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "packages/rungear/src"))
from gearbox_client import Gearbox, ControllerCommand, Status, pack_map, unpack_map
from bird_nest_core import (Avoidance, Observation, NEST_RADIUS, apply, heading_of,
                            image_risk, predicted_tracks, project, tf_world, wheel_clearance, wheel_geometry)
from bird_nest_core import sphere_bounds, ground_relative_height, ground_plane, clip_image_lines, angle, interpolate_frames, project_near_box
from bird_routes import DEMO_OBJECT_IDS

BOX_PINK = (255,44,156)


def demo_blueprint(width=1280, height=720):
    from rungear.bridge import camera_world_blueprint
    return camera_world_blueprint("world/camera/color","Front camera + wheel paths",width,height,
                                  show_camera_in_3d=False)


def camera_boxes(rr, path, boxes, name, **style):
    if not boxes:
        rr.log(path,rr.Clear(recursive=True))
        return
    mins = [[x1,y1] for x1,y1,_,_ in boxes]
    sizes = [[x2-x1+1,y2-y1+1] for x1,y1,x2,y2 in boxes]
    rr.log(path,rr.Boxes2D(mins=mins,sizes=sizes,colors=[BOX_PINK],
        labels=[name]*len(boxes),show_labels=True,**style))


def require(status):
    if not status.ok:
        raise RuntimeError(status.message)
    return status


def attach_harrow(tractor):
    status = tractor.attach("harrow", hitch="rear_three_point", teleport=True)
    if not status.ok and status.message == "`harrow` is already attached to `kubota`":
        if any(tool.get("slave") == "harrow" and tool.get("hitch") == "rear_three_point" for tool in tractor.tools()):
            return
    require(status)


class Feed:
    def __init__(self, machine):
        self.machine = machine
        self.links = {link["name"]: link for link in machine.links()}
        self.frames = None
        self.tf = None
        self.state = None
        self.props = {}
        self.wall = time.monotonic()
        self.history = deque(maxlen=240)

    def poll(self):
        snapshot = self.machine.tf_latest()
        if snapshot is not None:
            frames = tf_world(snapshot.props, snapshot.edges())
            self.tf, self.frames, self.wall = snapshot, frames, time.monotonic()
            self.history.append((snapshot.sim_time_s, frames))
        state = self.machine.state()
        if state is not None:
            self.state, self.props = state, unpack_map(state.props)
        return snapshot is not None

    def at(self, stamp):
        return interpolate_frames(self.history,stamp)

    def corners(self, geometry, predicate):
        parts = []
        for name, link in self.links.items():
            if not predicate(name) or name not in self.frames:
                continue
            spheres = geometry.get("spheres", {}).get(link.get("prim"))
            if name.startswith("disc_") and spheres:
                parts.extend(sphere_bounds(self.frames[name], shape["center"], shape["radius"]) for shape in spheres)
                continue
            points = geometry["bodies"].get(link.get("prim"))
            if not points:
                raise RuntimeError(f"missing collider geometry for {name}")
            parts.append(apply(self.frames[name], points))
        if not parts:
            raise RuntimeError("no matching live collider geometry")
        return np.concatenate(parts)


class Demo:
    def __init__(self, args):
        self.args = args
        self.out = args.output.resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.gb = Gearbox(args.instance)
        self.gb.wait_ready()
        self.tractor = None
        self.last_hitch = None
        self.last_hitch_wall = 0.
        self.shots = []
        self.captured = set()
        self.latest_image = None
        self.latest_lines = []
        self.latest_box = None
        self.latest_bird_boxes = ()
        self.camera_size = None
        self.geometry = json.loads((ROOT / "target/bird-nest/machine-geometry.json").read_text())
        for model in self.geometry.values():
            path = ROOT / model["asset"]
            if hashlib.sha256(path.read_bytes()).hexdigest() != model["sha256"]:
                raise RuntimeError("machine assets changed; run oslo make bird-nest-machine-geometry")

    def cli(self, *args):
        return [str(ROOT / "target/release/gearbox"), "--instance", self.args.instance,
                "--timeout", "30", *map(str, args)]

    def camera_request(self, *args):
        subprocess.run(self.cli("instance","camera",*args),check=True,capture_output=True)

    def hitch(self, position):
        if position == self.last_hitch and time.monotonic()-self.last_hitch_wall < 1.:
            return
        props = {"controller":"hitch_rear", "position":str(position),
                 "float":"true" if position == 0 else "false"}
        request = ControllerCommand(session=self.tractor.session, props=pack_map(props))
        require(self.gb.call(self.tractor.addr, self.tractor._topic("cmd"), request, Status))
        self.last_hitch, self.last_hitch_wall = position, time.monotonic()

    def stand(self):
        require(self.tractor.cmd_vel(0., 0.))
        require(self.tractor.brake(True))

    def setup(self):
        present = {row.get("id", row.get("machine_id")):row for row in self.gb.list()}
        if set(present)-DEMO_OBJECT_IDS:
            raise RuntimeError("use a dedicated demo instance; unrelated objects are present")
        self.gb.pause()
        require(self.gb.clear(pause_clock=True))
        deadline = time.monotonic()+15.
        while self.gb.list():
            if time.monotonic() > deadline:
                raise RuntimeError("old demo scene did not clear")
            time.sleep(0.1)
        require(self.gb.load_machine_enu("kubota", str(ROOT / self.geometry["kubota"]["asset"]),
                east=60., north=60., heading_deg=0., variants=[("/robot","hitchRear","linked")]))
        self.tractor = self.gb.machine("kubota", timeout=90)
        self.tractor.claim(hold_ms=5000, client="bird_nest_avoidance")
        require(self.gb.load_machine_enu("harrow", str(ROOT / self.geometry["harrow"]["asset"]),
                east=56., north=60., heading_deg=0.))
        self.harrow = self.gb.machine("harrow", timeout=90)
        attach_harrow(self.tractor)
        self.stand()
        self.hitch(0.)
        self.tr = Feed(self.tractor)
        self.hr = Feed(self.harrow)
        self.gb.play()
        end = time.monotonic()+8.
        while time.monotonic() < end or self.tr.frames is None or self.hr.frames is None:
            self.stand()
            self.tr.poll()
            self.hr.poll()
            if time.monotonic() > end+30:
                raise RuntimeError("machines did not publish live TF")
            time.sleep(0.1)
        self.camera_request("look","kubota","--bearing",125,"--pitch",32,"--distance",21)
        origin = self.tr.frames["chassis"][:3, 3]
        heading = heading_of(self.tr.frames)
        forward = np.array([math.cos(heading), math.sin(heading)])
        left = np.array([-forward[1], forward[0]])
        xy = origin[:2] + self.args.distance*forward + self.args.offset*left
        require(self.gb.load_enu("bird_nest", str(ROOT / "bin/gearbox/assets/markers/bird_nest.usdz"),
                east=float(xy[0]), north=float(xy[1]), up=0.002,
                variants=[("/bird_nest","eggCount",f"eggs_{self.args.eggs}"),
                          ("/bird_nest","arrangement","scattered")]))
        for _ in range(20):
            self.stand()
            self.tr.poll()
            self.hr.poll()
            time.sleep(0.1)
        self.nest = None
        end = time.monotonic()+30
        while time.monotonic() < end:
            self.stand()
            self.tr.poll()
            self.hr.poll()
            for row in self.gb.list():
                if row.get("id") == "bird_nest":
                    self.nest = np.array([row["z"], row["x"], row["y"]])
            if self.nest is not None:
                break
            time.sleep(0.1)
        if self.nest is None:
            raise RuntimeError("nest did not appear in the scene")
        ring = [self.nest+np.array([0.34*math.cos(a),0.34*math.sin(a),0.03])
                for a in np.linspace(0,2*math.pi,48)]
        require(self.gb.draw.lines("bird-nest/avoidance","nest",[p.tolist() for p in ring],
                                   loop=True,color="#ffc33c",width=0.018))
        self.stream = self.tractor.subscribe_sensor("camera_front_link",camera_channels=frozenset({0}))
        self.baseline = ground_relative_height(self.discs(),wheel_geometry(self.tr.frames,self.tr.props))
        origin = self.tr.frames["chassis"][:3, 3]
        self.policy = Avoidance(*origin[:2], heading_of(self.tr.frames), self.baseline)
        reference = [origin[:2]+s*self.policy.forward for s in (-3,110)]
        require(self.gb.draw.lines("bird-nest/avoidance","original-swath",[[*xy,0.04] for xy in reference],
                                   color="#ffd090",width=0.035,drape=True))
        self.camera_request("follow","kubota")
        metadata = dict(nest=self.nest.tolist(), start=origin.tolist(), offset=self.args.offset,
                        egg_count=self.args.eggs, source="simulator pose projected into RGB",
                        machine_geometry=self.geometry, wheel_margin_m=0.15, disc_margin_m=0.35)
        (self.out / "setup.json").write_text(json.dumps(metadata, indent=2)+"\n")
        print(f"Scene ready away from road: nest ENU {self.nest.tolist()}", flush=True)

    def discs(self):
        return self.hr.corners(self.geometry["harrow"], lambda n: re.fullmatch(r"disc_(center|left|right)_\d+", n))

    def rollers(self):
        return self.hr.corners(self.geometry["harrow"], lambda n: n in ("roller_left", "roller_right"))

    def init_rerun(self):
        import rerun as rr
        from rungear.cli import _find_rerun_binary, _ensure_display_env
        self.rr = rr
        _ensure_display_env()
        rr.init("Bird nest avoidance")
        if self.args.connect:
            rr.connect_grpc(self.args.connect)
        else:
            rr.spawn(port=getattr(self.args,"rerun_port",9876), memory_limit="2GiB", executable_path=_find_rerun_binary())
        rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.send_blueprint(demo_blueprint())
        rr.log("world/nest", rr.Points3D([self.nest+[0,0,0.06]], radii=[NEST_RADIUS],
                                        colors=[[235,190,70]],show_labels=False), static=True)

    def camera(self, image, tracks, frames, box, collision, bird_boxes=()):
        rr = self.rr
        if self.camera_size != (image.width,image.height):
            self.camera_size = (image.width,image.height)
            rr.send_blueprint(demo_blueprint(*self.camera_size))
        camera = frames["camera_front_link"]
        rr.set_time("sim_time", duration=image.sim_time_s)
        rr.log("world/camera", rr.Transform3D(translation=camera[:3,3], mat3x3=camera[:3,:3]))
        f = image.height/(2*math.tan(image.fov_y_rad/2))
        rr.log("world/camera", rr.Pinhole(resolution=[image.width,image.height], focal_length=f,
                                         camera_xyz=rr.ViewCoordinates.FLU, image_plane_distance=1.2))
        rgba = np.frombuffer(image.data, np.uint8).reshape(image.height,image.width,4)
        rr.log("world/camera/color", rr.Image(np.ascontiguousarray(rgba[:,:,:3]), color_model="RGB").compress(jpeg_quality=85))
        lines = []
        for name, boundaries in tracks:
            projected = []
            for boundary in boundaries:
                pixels, valid = project(boundary,camera,image.width,image.height,image.fov_y_rad)
                projected.extend(clip_image_lines(pixels,valid,image.width,image.height))
            color = [245,80,65] if collision else ([70,220,130] if "front" in name else [70,180,245])
            if projected:
                rr.log(f"world/camera/color/tracks/{name}", rr.LineStrips2D(projected, colors=[color], radii=1.5))
                lines.extend((line.tolist(),color) for line in projected)
            else:
                rr.log(f"world/camera/color/tracks/{name}", rr.Clear(recursive=True))
            rr.log(f"world/tracks/{name}", rr.LineStrips3D(boundaries, colors=[color], radii=0.025))
        plane = ground_plane(wheel_geometry(frames,self.tr.props))
        reference = getattr(self,"reference_points",None)
        if reference is None:
            reference = self.policy.origin+np.linspace(-3,110,280)[:,None]*self.policy.forward
        reference = np.column_stack((reference,np.column_stack((reference,np.ones(len(reference)))) @ plane + 0.025))
        rr.log("world/original-swath",rr.LineStrips3D([reference],colors=[[255,208,144]],radii=0.02))
        pixels,valid = project(reference,camera,image.width,image.height,image.fov_y_rad)
        reference_lines = clip_image_lines(pixels,valid,image.width,image.height)
        if reference_lines:
            rr.log("world/camera/color/original-swath",rr.LineStrips2D(reference_lines,colors=[[255,208,144]],radii=1.))
            lines.extend((line.tolist(),[255,208,144]) for line in reference_lines)
        else:
            rr.log("world/camera/color/original-swath",rr.Clear(recursive=True))
        camera_boxes(rr,"world/camera/color/nest",[box] if box is not None else (),"BIRD NEST")
        camera_boxes(rr,"world/camera/color/birds",bird_boxes,"BIRD",radii=2.)
        phase = getattr(self,"recording_status",None) or self.policy.phase.replace("_", " ")
        rr.log("world/camera/color/status", rr.Points2D([[22,26]], labels=[phase], radii=0., colors=[[255,255,255]], show_labels=True))
        self.latest_image, self.latest_lines, self.latest_box = image, lines, box
        self.latest_bird_boxes = bird_boxes

    def capture(self, name):
        if name in self.captured:
            return
        self.captured.add(name)
        path = self.out / f"{name}.png"
        log = (self.out / f"{name}.log").open("w")
        process = subprocess.Popen(self.cli("instance", "screenshot", "--viewport", path), stdout=log, stderr=log)
        self.shots.append((process,log,path))
        if self.latest_image:
            from PIL import Image, ImageDraw
            frame = self.latest_image
            image = Image.frombytes("RGBA", (frame.width,frame.height), frame.data).convert("RGB")
            draw = ImageDraw.Draw(image)
            for line,color in self.latest_lines:
                draw.line([tuple(p) for p in line], fill=tuple(color), width=3)
            if self.latest_box:
                draw.rectangle(self.latest_box, outline=BOX_PINK, width=3)
                draw.text((self.latest_box[0],max(0,self.latest_box[1]-13)),"BIRD NEST",fill=BOX_PINK,
                    stroke_width=1,stroke_fill="black")
            for box in self.latest_bird_boxes:
                draw.rectangle(box,outline=BOX_PINK,width=2)
            draw.text((20,20), self.policy.phase, fill="white", stroke_width=1, stroke_fill="black")
            image.save(self.out / f"{name}-camera.png")

    def run(self):
        self.setup()
        self.init_rerun()
        self.captured = set()
        detection = None
        images = deque(maxlen=8)
        start = time.monotonic()
        last_tick = -1
        min_wheel, min_disc = math.inf, math.inf
        overlap_samples, detection_count = 0, 0
        prior_phase = self.policy.phase
        ready_at, countdown_last = None,None
        trace = (self.out / "trace.jsonl").open("w", buffering=1)
        error = None
        try:
            while time.monotonic()-start < self.args.timeout:
                self.tr.poll()
                self.hr.poll()
                if max(time.monotonic()-self.tr.wall,time.monotonic()-self.hr.wall) > 3.:
                    raise RuntimeError("live TF stream stalled")
                for kind, item in self.stream.drain(8192):
                    if kind == "camera" and item.channel == 0:
                        images.append(item)
                wheels = wheel_geometry(self.tr.frames, self.tr.props)
                for frame in reversed(images):
                    frames = self.tr.at(frame.sim_time_s)
                    if frames is None:
                        continue
                    box = project_near_box(self.nest+[0,0,.08],[NEST_RADIUS,NEST_RADIUS,.08],
                        frames["camera_front_link"],frame.width,frame.height,frame.fov_y_rad)
                    projected = predicted_tracks(frames, wheel_geometry(frames,self.tr.props),
                                                 self.tr.state.linear_speed,self.tr.state.yaw_rate)
                    collision = box is not None and image_risk(projected,frames["camera_front_link"],box,
                                                              frame.width,frame.height,frame.fov_y_rad)
                    detection = (frame.sim_time_s,collision) if box is not None else None
                    detection_count += box is not None
                    self.camera(frame,projected,frames,box,collision)
                    images.clear()
                    break
                if self.tr.tf.tick == last_tick:
                    time.sleep(0.015)
                    continue
                last_tick = self.tr.tf.tick
                if abs(self.hr.tf.sim_time_s-self.tr.tf.sim_time_s) > 0.3:
                    self.stand()
                    continue
                if self.latest_image is None:
                    self.stand()
                    continue
                if ready_at is None:
                    ready_at=time.monotonic()+getattr(self.args,"countdown",0.)
                    (self.out / "ready.json").write_text(json.dumps(dict(instance=self.args.instance,
                        countdown_s=getattr(self.args,"countdown",0.)))+"\n")
                remaining=max(0,math.ceil(ready_at-time.monotonic()))
                if remaining:
                    self.stand()
                    self.recording_status=f"RECORDING STARTS IN {remaining}"
                    if remaining!=countdown_last:
                        print(f"Ready to record: starting in {remaining}...",flush=True)
                        countdown_last=remaining
                    start=time.monotonic()
                    continue
                self.recording_status=None
                self.capture("01-before-detection")
                if self.args.setup_only:
                    self.stand()
                    continue
                now = self.tr.tf.sim_time_s
                if self.policy.phase == "CRUISING" and now-self.latest_image.sim_time_s > 1.:
                    self.stand()
                    continue
                disc, rollers = self.discs(), self.rollers()
                forward = self.policy.forward
                front_gap = float(self.nest[:2]@forward - (disc[:,:2]@forward).max() - NEST_RADIUS)
                rear_clear = float((np.concatenate((disc,rollers))[:,:2]@forward).min() - self.nest[:2]@forward - NEST_RADIUS)
                clearance = wheel_clearance(wheels,self.nest)
                disc_clear = float(disc[:,2].min()-self.nest[2]-0.11)
                min_wheel = min(min_wheel,clearance)
                working = float(self.hr.props.get("link.__work.active",0)) > 0.5
                if front_gap <= 0 and rear_clear <= 0:
                    overlap_samples += 1
                    min_disc = min(min_disc,disc_clear)
                    if disc_clear <= 0.35 or working:
                        raise RuntimeError("implement touching soil or below safe height over nest")
                    self.capture("03b-harrow-over-nest")
                fresh = detection and now-detection[0] < 0.6
                collision = bool(fresh and detection[1])
                xyz = self.tr.frames["chassis"][:3,3]
                observation = Observation(now,*xyz[:2],heading_of(self.tr.frames),self.tr.state.linear_speed,
                    *self.nest[:2],front_gap,rear_clear,disc_clear,ground_relative_height(disc,wheels),clearance,
                    bool(fresh),collision,working,float(self.hr.props.get("link.__work.worked_area_m2",0)))
                action = self.policy.update(observation)
                if action.brake:
                    self.stand()
                else:
                    require(self.tractor.cmd_vel(action.speed,action.turn))
                if action.hitch is not None:
                    self.hitch(action.hitch)
                if self.policy.phase != prior_phase:
                    print(f"{now:.2f}s {self.policy.phase}: wheel={clearance:.3f} m, disc={disc_clear:.3f} m, gap={front_gap:.2f} m",flush=True)
                    prior_phase = self.policy.phase
                if self.policy.phase == "STOPPING":
                    self.capture("02-straddling")
                if self.policy.phase == "PASSING_RAISED":
                    self.capture("03-implement-raised")
                if self.policy.phase == "RETURNING_TO_LINE" and now-self.policy.entered > 5.:
                    self.capture("03c-returning-to-line")
                if self.policy.phase == "COMPLETE":
                    self.capture("04-resumed-intact-nest")
                    current = next(row for row in self.gb.list() if row.get("id") == "bird_nest")
                    if np.linalg.norm(np.array([current["z"],current["x"],current["y"]])-self.nest) > 0.02:
                        raise RuntimeError("nest moved during the pass")
                    break
                self.rr.set_time("sim_time",duration=now)
                self.rr.log("world/implement", self.rr.Points3D(disc, radii=0.025, colors=[[200,120,255]]))
                self.rr.log("world/wheels", self.rr.Points3D([w["center"] for w in wheels], radii=0.08, colors=[[70,180,245]], show_labels=False))
                trace.write(json.dumps(dict(phase=self.policy.phase,**observation.__dict__, command=action.__dict__))+"\n")
                time.sleep(0.02)
            if self.policy.phase != "COMPLETE" and not self.args.setup_only:
                raise RuntimeError("demo did not finish before timeout")
            if not self.args.setup_only and (not detection_count or not overlap_samples):
                raise RuntimeError("missing projected nest box or overhead clearance samples")
        except BaseException as exc:
            error = str(exc) or type(exc).__name__
            raise
        finally:
            self.stand()
            self.tractor.release()
            trace.close()
            self.stream.close()
            for process,log,path in self.shots:
                try:
                    process.wait(timeout=35)
                finally:
                    log.close()
            report = dict(completed=self.policy.phase == "COMPLETE" and error is None, error=error,
                phase=self.policy.phase, events=self.policy.events, projection_samples=detection_count,
                overhead_samples=overlap_samples, minimum_wheel_clearance_m=min_wheel if math.isfinite(min_wheel) else None,
                minimum_disc_clearance_m=min_disc if math.isfinite(min_disc) else None,
                final_line_error_m=float((self.tr.frames["chassis"][:2,3]-self.policy.origin) @ self.policy.left),
                final_heading_error_rad=angle(heading_of(self.tr.frames)-self.policy.heading),
                screenshots=[str(path) for _,_,path in self.shots if path.exists()])
            (self.out / "report.json").write_text(json.dumps(report,indent=2)+"\n")
            print(json.dumps(report),flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--instance",default="bird-nest-demo")
    parser.add_argument("--output",type=Path,default=ROOT / "target/bird-nest/live")
    parser.add_argument("--distance",type=float,default=16.)
    parser.add_argument("--offset",type=float,default=0.9)
    parser.add_argument("--eggs",type=int,choices=range(2,6),default=3)
    parser.add_argument("--timeout",type=float,default=300.)
    parser.add_argument("--setup-only",action="store_true")
    parser.add_argument("--connect")
    args = parser.parse_args()
    if args.distance < 12 or abs(args.offset) > 1.1:
        parser.error("use distance >= 12 m and |offset| <= 1.1 m")
    def interrupted(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupted)
    demo = Demo(args)
    try:
        demo.run()
    finally:
        if demo.tractor and demo.tractor.session:
            demo.stand()
            demo.tractor.release()


if __name__ == "__main__":
    main()
