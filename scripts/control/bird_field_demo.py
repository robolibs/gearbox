#!/usr/bin/env python3
"""Run nest protection, followed by tracked moving-bird MPC avoidance."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import signal
import time

import numpy as np

from bird_nest_avoidance import Demo, Feed, ROOT, require
from bird_headland import drive_headland, prepare_headland
from bird_nest_core import (Avoidance, angle, heading_of, predicted_tracks, wheel_geometry,
                            ground_relative_height, interpolate_positions, project_near_box)
from bird_obstacles import BIRD_REQUEST_WORKERS, BirdFlock, BirdMpc, footprint_clearance
from bird_routes import BIRD_IDS, BIRD_VARIANTS, FLYING_BIRDS, STOP_HOLD_S, WALKING_BIRDS, YIELD_BIRD


def boxes_for_birds(frame, camera, positions):
    for index,point in positions.items():
        half_extent = [.4,.4,.27] if index in FLYING_BIRDS else [.24,.22,.18]
        box = project_near_box(point+[0,0,.18],half_extent,camera,frame.width,frame.height,frame.fov_y_rad)
        if box is not None:
            yield index,box


def bird_tf_fresh(feed):
    age = time.monotonic()-feed.wall
    if age > 3.:
        raise RuntimeError("bird controller TF stream stalled")
    return age <= 1.


def bird_control_sample(demo, flock, now, pool=None, worker=None, pump=None):
    if worker is None:
        birds = flock.update(now,pool=pool)
    else:
        poses = worker.submit(flock.update,now,pool=pool)
        while not poses.done():
            pump()
            time.sleep(.015)
        birds = poses.result()
    demo.tr.poll()
    demo.hr.poll()
    if len(birds) != len(BIRD_IDS):
        raise RuntimeError("missing bird pose")
    if not bird_tf_fresh(demo.tr):
        return None
    return demo.tr.tf.sim_time_s,demo.tr.frames["chassis"][:3,3],heading_of(demo.tr.frames),birds


def render_birds(rr, frame, camera, positions):
    boxes = dict(boxes_for_birds(frame,camera,positions))
    rr.set_time("sim_time",duration=frame.sim_time_s)
    if boxes:
        rr.log("world/birds",rr.Points3D([positions[i] for i in boxes],radii=.20,
            colors=[[255,170,60]],show_labels=False))
    else:
        rr.log("world/birds",rr.Clear(recursive=False))
    return list(boxes.values())


def run_birds(demo):
    with ThreadPoolExecutor(max_workers=BIRD_REQUEST_WORKERS) as executor, ThreadPoolExecutor(max_workers=1) as worker:
        run_birds_with_pool(demo,executor,worker)


def run_birds_with_pool(demo, executor, worker):
    demo.tractor.claim(hold_ms=2000,client="bird_mpc")
    demo.stand()
    demo.tr.poll()
    demo.hr.poll()
    stream = demo.tractor.subscribe_sensor("camera_front_link",camera_channels=frozenset({0}))
    flock = getattr(demo,"preloaded_flock",None)
    preloaded = flock is not None
    if not preloaded:
        for row in demo.gb.list():
            if row.get("id") in BIRD_IDS:
                require(demo.gb.remove(row["id"]))
        flock = BirdFlock(demo)
        now = demo.tr.tf.sim_time_s
        flock.update(now,spawn=True,pool=executor)
        ready_deadline = time.monotonic()+45.
        while len(flock.poses) != len(BIRD_IDS) and time.monotonic()<ready_deadline:
            demo.stand()
            demo.tr.poll()
            flock.read_poses(calibrate=True)
            time.sleep(.1)
        time.sleep(.5)
        demo.tr.poll()
        flock.read_poses(calibrate=True)
    if len(flock.poses) != len(BIRD_IDS) or len(flock.offsets) != len(BIRD_IDS):
        missing = [name for i,name in enumerate(BIRD_IDS) if i not in flock.poses or i not in flock.offsets]
        raise RuntimeError(f"bird USD instances have not loaded: {missing}")
    origin = demo.tr.frames["chassis"][:3,3]
    points = np.concatenate((demo.discs(),demo.rollers(),np.array([w["center"] for w in wheel_geometry(demo.tr.frames,demo.tr.props)])))
    relative = points[:,:2]-origin[:2]
    along,lateral = relative @ demo.policy.forward,relative @ demo.policy.left
    bounds = (min(-2.4,float(along.min())-.25),2.8,max(1.3,float(abs(lateral).max())+.25))
    headland = not demo.args.birds_only
    mpc = BirdMpc(origin,demo.policy.heading,bounds,length=39.5 if headland else 53.)
    if headland:
        route,side_nest = prepare_headland(demo)
    demo.tr.poll()
    flock.start = demo.tr.tf.sim_time_s
    if preloaded:
        flock.begin_bird_pass()
    demo.policy.phase = "BIRD_MPC"
    start = time.monotonic()
    last_tick,last_control = -1,-math.inf
    command = None
    min_clearance,max_deviation,max_solve = math.inf,0.,0.
    ticks,yields,moving_samples,camera_frames = 0,0,0,0
    stopped_yields,resumes,was_waiting = 0,0,False
    previous_birds = flock.poses
    late_flight = dict.fromkeys(FLYING_BIRDS,0.)
    walking_travel = dict.fromkeys(WALKING_BIRDS,0.)
    first_flight_capture = None
    hold_until = None
    tf_holds,holding_for_tf = 0,False
    error,completed = None,False
    images = deque(maxlen=16)
    position_history = deque([(flock.start,flock.poses)],maxlen=20)
    rendered_at, boxed_frames = -math.inf,0
    trace = (demo.out / "birds-trace.jsonl").open("w",buffering=1)

    def pump_camera():
        demo.tr.poll()
        for kind,item in stream.drain(8192):
            if kind == "camera" and item.channel == 0:
                images.append(item)

    def hold_for_tf():
        nonlocal tf_holds,holding_for_tf
        if not holding_for_tf:
            demo.stand()
            mpc.recover()
            tf_holds += 1
            holding_for_tf = True
            demo.policy.phase = "BIRD_RESYNC"
        time.sleep(.01)

    def pump_while_updating():
        pump_camera()
        if not bird_tf_fresh(demo.tr) and not completed:
            hold_for_tf()

    try:
        if preloaded:
            demo.capture("05-flock-takeoff")
        while time.monotonic() < (hold_until if hold_until is not None else start+demo.args.timeout):
            pump_camera()
            demo.hr.poll()
            if not bird_tf_fresh(demo.tr):
                if not completed:
                    hold_for_tf()
                else:
                    time.sleep(.01)
                continue
            if demo.tr.tf.tick == last_tick:
                time.sleep(.01)
                continue
            last_tick = demo.tr.tf.tick
            now = demo.tr.tf.sim_time_s
            xyz = demo.tr.frames["chassis"][:3,3]
            yaw = heading_of(demo.tr.frames)
            if completed:
                if now-last_control >= .10:
                    sample = bird_control_sample(demo,flock,now,executor,worker,pump_camera)
                    if sample is not None:
                        now,xyz,yaw,birds = sample
                        position_history.append((now,birds))
                        last_control = now
            elif now-last_control >= .10:
                speed = demo.tr.state.linear_speed
                flock.react(now,xyz,speed,bounds,
                    stationary_yield=mpc.gate.waiting and not mpc.recovering and abs(speed)<.05)
                sample = bird_control_sample(demo,flock,now,executor,worker,pump_while_updating)
                if sample is None:
                    hold_for_tf()
                    continue
                now,xyz,yaw,birds = sample
                position_history.append((now,birds))
                holding_for_tf = False
                last_tick = demo.tr.tf.tick
                minimum = min(footprint_clearance(xyz,yaw,bounds,p) for p in birds.values())
                min_clearance = min(min_clearance,minimum)
                if minimum <= .25:
                    raise RuntimeError(f"bird entered full tractor/harrow safety margin: {minimum:.3f}m")
                solve_started = time.monotonic()
                command = mpc.tick(now,xyz[:2],yaw,demo.tr.state.linear_speed,demo.tr.state.yaw_rate,birds)
                max_solve = max(max_solve,time.monotonic()-solve_started)
                if mpc.gate.waiting or command.linear_velocity < .03:
                    demo.stand()
                    yields += 1
                    demo.policy.phase = "BIRD_RESYNC" if mpc.recovering else "BIRD_YIELDING"
                    stopped_yields += mpc.gate.waiting and not mpc.recovering and abs(demo.tr.state.linear_speed)<.05
                else:
                    require(demo.tractor.cmd_vel(command.linear_velocity,command.angular_velocity))
                    demo.policy.phase = "BIRD_MPC"
                    resumes += was_waiting
                was_waiting=demo.policy.phase in {"BIRD_YIELDING","BIRD_RESYNC"}
                last_control = now
                ticks += 1
                travel = {i:float(np.linalg.norm(p[:2]-previous_birds[i][:2])) for i,p in birds.items()}
                previous_birds = birds
                if any(step>.01 for step in travel.values()):
                    moving_samples += 1
                for i in WALKING_BIRDS:
                    walking_travel[i] += travel[i]
                if (xyz[:2]-mpc.origin) @ mpc.forward >= mpc.length/2:
                    for i in FLYING_BIRDS:
                        late_flight[i] += travel[i]
                deviation = float((xyz[:2]-mpc.origin) @ mpc.left)
                max_deviation = max(max_deviation,abs(deviation))
                plan = mpc.tracker.predicted_trajectory()
                if plan:
                    plan = np.asarray(plan)
                    plan[:,2] = xyz[2]-.7
                    demo.rr.log("world/mpc-plan",demo.rr.LineStrips3D([plan],colors=[[180,100,255]],radii=.035))
                trace.write(json.dumps(dict(time=now,phase=demo.policy.phase,x=float(xyz[0]),y=float(xyz[1]),
                    heading=yaw,speed=demo.tr.state.linear_speed,line_error=deviation,minimum_clearance=minimum,
                    command=[command.linear_velocity,command.angular_velocity],
                    interval_resets=mpc.interval_resets,
                    path_upload=flock.path_uploaded,
                    birds={str(i):p.tolist() for i,p in birds.items()},
                    velocities={str(i):mpc.obstacles.velocity(i) for i in birds}))+"\n")
                if ticks % 30 == 0:
                    print(f"MPC {now:.1f}s: line={deviation:.2f}m bird-clearance={minimum:.2f}m speed={demo.tr.state.linear_speed:.2f}m/s",flush=True)
                if mpc.returned(xyz[:2],yaw):
                    completed = True
                    demo.stand()
                    demo.policy.phase = "BIRDS_COMPLETE"
                    demo.capture("09-birds-returned-to-line")
                    hold_until = time.monotonic()+(0. if headland else demo.args.end_hold)
                    if demo.args.end_hold and not headland:
                        print(f"Finished. Holding the final view for {demo.args.end_hold:g}s.",flush=True)
            while images and images[0].sim_time_s <= position_history[-1][0]:
                frame = images.popleft()
                if frame.sim_time_s <= rendered_at:
                    continue
                frames = demo.tr.at(frame.sim_time_s)
                positions = interpolate_positions(position_history,frame.sim_time_s)
                if frames is None or positions is None:
                    continue
                boxes = render_birds(demo.rr,frame,frames["camera_front_link"],positions)
                tracks = predicted_tracks(frames,wheel_geometry(frames,demo.tr.props),demo.tr.state.linear_speed,demo.tr.state.yaw_rate)
                demo.camera(frame,tracks,frames,None,False,boxes or ())
                rendered_at = frame.sim_time_s
                camera_frames += 1
                boxed_frames += bool(boxes)
                if boxes and demo.policy.phase == "BIRD_YIELDING" and abs(demo.tr.state.linear_speed)<.05:
                    demo.capture("06-stopped-for-bird")
                if boxes and YIELD_BIRD in flock.routes.escapes and demo.policy.phase == "BIRD_MPC" and demo.tr.state.linear_speed>.25:
                    demo.capture("07-bird-cleared")
                if boxes and len(boxes)>=2 and (xyz[:2]-mpc.origin) @ mpc.forward >= mpc.length/2:
                    if first_flight_capture is None:
                        demo.capture("08-flying-flock")
                        first_flight_capture = now
                    elif now-first_flight_capture >= 3.:
                        demo.capture("08b-flying-flock")
            time.sleep(.01)
        if not completed:
            raise RuntimeError("bird MPC did not return to the line before timeout")
        if not moving_samples or not boxed_frames:
            raise RuntimeError("missing live bird motion or projected camera boxes")
        if min(late_flight.values()) < 3.:
            raise RuntimeError(f"missing flight travel in the second half of the pass: {late_flight}")
        if min(walking_travel.values()) < 3.:
            raise RuntimeError(f"missing walking bird motion: {walking_travel}")
        if YIELD_BIRD not in flock.routes.escapes or flock.routes.stop_hold_s < STOP_HOLD_S or not resumes:
            raise RuntimeError("missing deliberate bird stop and resume")
        if headland:
            report_path = demo.out/"headland-report.json"
            try:
                result = drive_headland(demo,route,side_nest,bounds,flock,executor,worker,
                    position_history,pump_camera,images,render_birds)
            except BaseException as exc:
                report_path.write_text(json.dumps(dict(completed=False,error=str(exc) or type(exc).__name__))+"\n")
                raise
            report_path.write_text(json.dumps(result,indent=2)+"\n")
            print(json.dumps(result),flush=True)
            if demo.args.end_hold:
                print(f"Finished. Holding the final view for {demo.args.end_hold:g}s.",flush=True)
                time.sleep(demo.args.end_hold)
    except BaseException as exc:
        error = str(exc) or type(exc).__name__
        raise
    finally:
        demo.stand()
        demo.tractor.release()
        stream.close()
        trace.close()
        for process,log,_ in demo.shots:
            process.wait(timeout=35)
            log.close()
        report = dict(completed=completed and error is None,error=error,controller="ondrive MPC line tracking + predictive wait gate",
            ondrive_version=__import__("ondrive").__version__,ticks=ticks,yield_ticks=yields,
            moving_obstacle_samples=moving_samples,camera_frames=camera_frames,overlay_source="interpolated simulator poses",
            stationary_yield_ticks=stopped_yields,resume_count=resumes,
            boxed_frames=boxed_frames,scattered_birds=list(flock.routes.escapes),
            deliberate_stationary_hold_s=flock.routes.stop_hold_s,
            wall_time_s=(hold_until if headland and hold_until is not None else time.monotonic())-start,
            sim_time_s=last_control-flock.start,
            birds=len(BIRD_IDS),flying_birds=len(FLYING_BIRDS),flight_travel_second_half_m=late_flight,
            walking_birds=len(WALKING_BIRDS),pecking_birds=BIRD_VARIANTS.count("peck"),walking_travel_m=walking_travel,
            minimum_rig_bird_clearance_m=min_clearance,max_line_deviation_m=max_deviation,
            final_line_error_m=float((demo.tr.frames["chassis"][:2,3]-mpc.origin) @ mpc.left),
            final_heading_error_rad=angle(heading_of(demo.tr.frames)-mpc.heading),
            max_mpc_solve_wall_s=max_solve,rig_bounds_m=bounds)
        report.update(control_interval_resets=mpc.interval_resets,max_control_interval_s=mpc.max_interval,tf_holds=tf_holds)
        (demo.out / "birds-report.json").write_text(json.dumps(report,indent=2)+"\n")
        print(json.dumps(report),flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--instance",default="bird-nest-demo")
    parser.add_argument("--output",type=Path,default=ROOT / "target/bird-nest/field")
    parser.add_argument("--connect")
    parser.add_argument("--timeout",type=float,default=300.)
    parser.add_argument("--countdown",type=float,default=0.)
    parser.add_argument("--end-hold",type=float,default=0.)
    parser.add_argument("--rerun-port",type=int,default=9876)
    parser.add_argument("--birds-only",action="store_true",help="continue an existing completed nest scene")
    args = parser.parse_args(argv)
    args.distance,args.offset,args.eggs,args.setup_only = 16.,.9,3,False
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    demo = Demo(args)
    try:
        if args.birds_only:
            report = json.loads((demo.out / "report.json").read_text())
            if not report["completed"]:
                raise RuntimeError("complete the nest pass before continuing with birds")
            setup = json.loads((demo.out / "setup.json").read_text())
            demo.tractor,demo.harrow = demo.gb.machine("kubota"),demo.gb.machine("harrow")
            demo.tr,demo.hr = Feed(demo.tractor),Feed(demo.harrow)
            for _ in range(80):
                demo.tr.poll()
                demo.hr.poll()
                if demo.tr.frames is not None and demo.hr.frames is not None:
                    break
                time.sleep(.1)
            demo.nest = np.asarray(setup["nest"])
            first = json.loads((demo.out / "trace.jsonl").read_text().splitlines()[0])
            baseline = ground_relative_height(demo.discs(),wheel_geometry(demo.tr.frames,demo.tr.props))
            demo.policy = Avoidance(*setup["start"][:2],first["heading"],baseline)
            demo.baseline = baseline
            demo.camera_request("follow","kubota")
            demo.init_rerun()
        else:
            demo.run()
        run_birds(demo)
    finally:
        if demo.tractor and demo.tractor.session:
            try:
                demo.stand()
            finally:
                demo.tractor.release()


if __name__ == "__main__":
    main()
