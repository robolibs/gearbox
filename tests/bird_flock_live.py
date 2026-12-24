"""Run the flock on a dedicated offscreen Gearbox instance."""
import argparse
from contextlib import ExitStack
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import rerun as rr

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT / "scripts/control"))
from bird_field_demo import Demo, main as run_demo
from bird_headland import drive_headland, prepare_headland
from bird_routes import BIRD_IDS, FLYING_BIRDS, STOP_HOLD_S, YIELD_BIRD
from gearbox_client import Instance

DESKTOP_INTERVALS = (.47,.98,.30,.87,.26,.31,.53,.64,.38,.46,.78,.57,.82,.44,.92,.32)


def assert_headland(report, output):
    assert report["completed"]
    assert [e["phase"] for e in report["events"]] == [
        "FIELD_END_APPROACH","HEADLAND_LIFT","U_TURN","ALIGN_NEXT_ROW","NEXT_ROW","SIDE_NEST_STOPPING",
        "SIDE_NEST_LIFTING","SIDE_NEST_PASSING_RAISED","SIDE_NEST_LOWERING","NEXT_ROW_RESUMING","NEXT_ROW_COMPLETE",
    ]
    assert report["minimum_wheel_clearance_m"] > .15 and report["minimum_implement_clearance_m"] > .35
    assert report["max_row_error_m"] <= .20 and report["projection_samples"] > 0
    assert report["overhead_samples"] > 0 and report["tool_east_at_turn_m"] >= report["field_end_east_m"]
    assert (output/"11-next-row-nest-camera.png").is_file()
    assert (output/"11c-discs-over-side-nest.png").is_file()


def run_headland(name, output):
    demo = Demo(SimpleNamespace(instance=name,output=output,timeout=180.,distance=80.,offset=.9,eggs=3,
                                connect=None))
    load = demo.gb.load_machine_enu
    def move_start(*args, east, **kwargs):
        return load(*args,east=east+85.,**kwargs)
    try:
        with patch.object(demo.gb,"load_machine_enu",side_effect=move_start):
            demo.setup()
        demo.init_rerun()
        demo.policy.origin[0] -= 85.
        route,nest = prepare_headland(demo)
        demo.tractor.release()
        demo.tractor.claim(hold_ms=2000,client="headland_cadence_test")
        images,positions = deque(maxlen=16),deque(maxlen=20)
        def pump():
            demo.tr.poll()
            for kind,item in demo.stream.drain(8192):
                if kind == "camera" and item.channel == 0:
                    images.append(item)
        cadence = iter(DESKTOP_INTERVALS*60)
        def slower_scene_read(now, *, pool):
            end = now+next(cadence)
            expires = time.monotonic()+5.
            while demo.tr.tf.sim_time_s < end:
                if time.monotonic() > expires:
                    raise RuntimeError("simulation stopped during cadence replay")
                time.sleep(.008)
            return {0:demo.nest}
        with ThreadPoolExecutor(max_workers=1) as worker:
            report = drive_headland(demo,route,nest,(-5.5,2.8,3.6),
                SimpleNamespace(update=slower_scene_read),None,worker,positions,pump,images,lambda *a: ())
        (output/"headland-report.json").write_text(json.dumps(report,indent=2)+"\n")
        assert_headland(report,output)
        print(f"Headland cadence replay evidence: {output}",flush=True)
    finally:
        if demo.tractor and demo.tractor.session:
            try:
                demo.stand()
            finally:
                demo.tractor.release()
        if hasattr(demo,"stream"):
            demo.stream.close()
        for process,log,_ in demo.shots:
            process.wait(timeout=20)
            log.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--birds-only",action="store_true")
    modes.add_argument("--headland-only",action="store_true")
    args = parser.parse_args()
    name = "bird-headland-check" if args.headland_only else "bird-flock-check"
    output = ROOT / "target/bird-nest/flock-checks" / time.strftime("%Y%m%d-%H%M%S")
    if any(instance.name == name for instance in Instance.list()):
        raise RuntimeError(f"{name} is already running")
    binary = str(ROOT / "target/release/gearbox")
    env = dict(os.environ,GEARBOX_PHYSICS_BACKEND="cpu",GEARBOX_RENDERER="pbr",GEARBOX_NO_SENSOR_SHADOWS="1",GEARBOX_RGB_ONLY_CAMERAS="1")
    subprocess.run([binary,"run","--name",name,"--headless","1280x900","--detach"],env=env,check=True)
    try:
        with ExitStack() as patches:
            patches.enter_context(patch.object(rr,"spawn",side_effect=lambda **_: rr.save(output/"flock.rrd")))
            if args.headland_only:
                run_headland(name,output)
                return
            if args.birds_only:
                def set_up(demo):
                    demo.args.birds_only = True
                    demo.args.distance = 80.
                    demo.setup()
                    demo.stream.close()
                    demo.tractor.release()
                    demo.init_rerun()
                patches.enter_context(patch.object(Demo,"run",set_up))
            run_demo(["--instance",name,"--output",str(output),"--end-hold","3","--timeout","480"])
        birds = json.loads((output/"birds-report.json").read_text())
        if not args.birds_only:
            assert json.loads((output/"report.json").read_text())["completed"]
            assert_headland(json.loads((output/"headland-report.json").read_text()),output)
        assert birds["completed"]
        assert birds["birds"] == len(BIRD_IDS) and birds["flying_birds"] == len(FLYING_BIRDS)
        assert birds["minimum_rig_bird_clearance_m"] > .25 and birds["max_line_deviation_m"] < .2
        assert birds["boxed_frames"] > 0 and birds["scattered_birds"]
        assert YIELD_BIRD in birds["scattered_birds"] and birds["deliberate_stationary_hold_s"] >= STOP_HOLD_S
        assert birds["stationary_yield_ticks"] > 0 and birds["resume_count"] > 0
        assert (output/"06-stopped-for-bird-camera.png").is_file()
        assert (output/"07-bird-cleared-camera.png").is_file()
        trace = [json.loads(line) for line in (output/"birds-trace.jsonl").read_text().splitlines()]
        moving_between_uploads = sum(
            not b["path_upload"] and math.dist(a["birds"]["7"],b["birds"]["7"]) > .01
            for a,b in zip(trace,trace[1:]))
        assert moving_between_uploads > 3
        print(f"Flock evidence: {output}",flush=True)
    finally:
        subprocess.run([binary,"--instance",name,"instance","stop",name],timeout=25,check=False)


if __name__ == "__main__":
    main()
