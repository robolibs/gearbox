"""Capture a short tractor roll and its Rerun stream on one simulation clock."""
import argparse
from collections import deque
import json
import os
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

import numpy as np
import rerun as rr

from bird_nest_avoidance import Demo, ROOT, require
from bird_nest_core import NEST_RADIUS, predicted_tracks, project_box, wheel_geometry
from gearbox_client import Instance


def record(demo, seconds):
    images = deque(maxlen=40)
    logged = []
    step_at = None
    last_command = None
    origin = None
    travel = None
    deadline = time.monotonic()+90.
    demo.rr = rr
    rr.init("Gearbox split recording test")
    rr.save(demo.out/"rerun.rrd")
    rr.log("world",rr.ViewCoordinates.RIGHT_HAND_Z_UP,static=True)
    rr.log("world/nest",rr.Points3D([demo.nest+[0,0,.06]],radii=NEST_RADIUS,show_labels=False),static=True)
    native = demo.out/"gearbox-native.mp4"
    active = False
    try:
        while time.monotonic()<deadline:
            demo.tr.poll()
            for kind,frame in demo.stream.drain(8192):
                if kind=="camera" and frame.channel==0:
                    images.append(frame)
            while images:
                frame = images[0]
                if frame.sim_time_s > demo.tr.tf.sim_time_s:
                    break
                images.popleft()
                frames = demo.tr.at(frame.sim_time_s)
                if frames is None or (logged and frame.sim_time_s <= logged[-1]):
                    continue
                wheels = wheel_geometry(frames,demo.tr.props)
                speed = demo.tr.state.linear_speed
                tracks = predicted_tracks(frames,wheels,speed,demo.tr.state.yaw_rate,distance=10.)
                box = project_box(demo.nest+[0,0,.08],[NEST_RADIUS,NEST_RADIUS,.08],
                    frames["camera_front_link"],frame.width,frame.height,frame.fov_y_rad)
                demo.camera(frame,tracks,frames,box,False)
                rr.log("world/wheels",rr.Points3D([w["center"] for w in wheels],radii=.1,show_labels=False))
                logged.append(frame.sim_time_s)
            if logged and not active:
                subprocess.run(demo.cli("instance","record","start",native),check=True)
                active = True
                demo.tr.poll()
                step_at = demo.tr.tf.sim_time_s
                last_command = step_at
                origin = demo.tr.frames["chassis"][:3,3].copy()
                demo.policy.phase = "TEST DRIVE"
                require(demo.tractor.cmd_vel(.95,0.))
                print(f"Recording the same tractor run to MP4 and RRD at sim t={step_at:.3f}s",flush=True)
            if step_at is not None and logged[-1] >= step_at+seconds:
                travel = float(np.linalg.norm(demo.tr.frames["chassis"][:2,3]-origin[:2]))
                break
            if last_command is not None and demo.tr.tf.sim_time_s-last_command >= .20:
                require(demo.tractor.cmd_vel(.95,0.))
                last_command = demo.tr.tf.sim_time_s
            time.sleep(.008)
        else:
            raise RuntimeError("native camera capture did not finish within 90 seconds")
    finally:
        try:
            demo.stand()
        finally:
            if active:
                subprocess.run(demo.cli("instance","record","stop","--timeout","25"),check=True)
            rr.disconnect()
    if not logged or travel is None or travel<.6:
        raise RuntimeError("the smoke take did not capture tractor motion")
    (demo.out/"capture.json").write_text(json.dumps(dict(move_at=step_at,
        camera_start=logged[0],camera_end=logged[-1],camera_samples=len(logged),travel_m=travel),indent=2)+"\n")
    for _ in range(100):
        probe = subprocess.run(["ffprobe","-v","error","-select_streams","v:0","-show_entries","stream=nb_frames",
            "-of","csv=p=0",str(native)],capture_output=True,text=True)
        if probe.returncode==0 and probe.stdout.strip().isdigit() and native.with_suffix(".sim-time.csv").is_file():
            return
        time.sleep(.2)
    raise RuntimeError("native record stop did not finalize the MP4 and its timestamp sidecar")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--viewer-env",type=Path,default=ROOT/"target/bird-nest/rerun-export-0.43.1")
    args = parser.parse_args()
    viewer = args.viewer_env.resolve()/"bin/python"
    if not viewer.is_file():
        parser.error("provide --viewer-env with rerun-sdk 0.43.1 and Pillow installed")
    output = (args.output or ROOT/"target/bird-nest/split-smoke"/time.strftime("%Y%m%d-%H%M%S")).resolve()
    if output.exists() and any(output.iterdir()):
        parser.error(f"output is not empty: {output}")
    name = "bird-split-smoke"
    if any(instance.name==name for instance in Instance.list()):
        raise RuntimeError(f"test instance {name} already exists")
    output.mkdir(parents=True,exist_ok=True)
    print(f"Headless split test: {output}",flush=True)
    binary = str(ROOT/"target/release/gearbox")
    env = dict(os.environ,GEARBOX_PHYSICS_BACKEND="cpu",GEARBOX_RENDERER="pbr",GEARBOX_CAPTURE_FPS="60",
        GEARBOX_NO_SENSOR_SHADOWS="1",GEARBOX_RGB_ONLY_CAMERAS="1")
    for key in ("DISPLAY","WAYLAND_DISPLAY"):
        env.pop(key,None)
    subprocess.run([binary,"run","--name",name,"--headless","960x1080","--detach"],env=env,check=True)
    demo = None
    try:
        demo = Demo(SimpleNamespace(instance=name,output=output,distance=12.,offset=.9,eggs=3))
        demo.setup()
        record(demo,4.)
    finally:
        try:
            if demo is not None and demo.tractor is not None and demo.tractor.session:
                try:
                    demo.stand()
                finally:
                    demo.tractor.release()
            if demo is not None and hasattr(demo,"stream"):
                demo.stream.close()
        finally:
            subprocess.run([binary,"--instance",name,"instance","stop",name,"--force"],timeout=30,check=False)
    env.pop("PYTHONPATH",None)
    subprocess.run([str(viewer),str(ROOT/"scripts/control/export_split_smoke.py"),str(output)],env=env,check=True)


if __name__=="__main__":
    main()
