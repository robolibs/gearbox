"""Exercise scene clear against native harrowing and field rendering."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT / "scripts/control"))
from bird_nest_avoidance import Demo, require
from gearbox_client import Instance


def main():
    name = "field-clear-check"
    output = ROOT / "target/field-clear" / time.strftime("%Y%m%d-%H%M%S")
    if any(instance.name == name for instance in Instance.list()):
        raise RuntimeError(f"{name} is already running; refusing to reset it")
    env = dict(os.environ,GEARBOX_PHYSICS_BACKEND="cpu",GEARBOX_RENDERER="pbr",GEARBOX_NO_SENSOR_SHADOWS="1")
    binary = str(ROOT / "target/release/gearbox")
    subprocess.run([binary,"run","--name",name,"--headless","1280x900","--detach"],env=env,check=True)
    demo = None
    try:
        demo = Demo(SimpleNamespace(instance=name,output=output,distance=80.,offset=.9,eggs=3))
        demo.setup()
        start = demo.tr.frames["chassis"][:3,3].copy()
        deadline = time.monotonic()+60.
        while demo.tr.frames["chassis"][0,3]-start[0] < 12.:
            if time.monotonic() > deadline:
                raise RuntimeError("tractor did not finish the test strip")
            demo.tr.poll()
            demo.hr.poll()
            require(demo.tractor.cmd_vel(1.1,0.))
            time.sleep(.04)
        demo.stand()
        demo.hr.poll()
        worked = float(demo.hr.props.get("link.__work.worked_area_m2",0))
        if worked < 20.:
            raise RuntimeError(f"missing native harrow work: {worked} m²")
        demo.tractor.release()
        demo.stream.close()
        demo.gb.pause()
        home = demo.gb.home()
        lat = home[0]+math.degrees(60./6378137.)
        lon = home[1]+math.degrees(66./(6378137.*math.cos(math.radians(home[0]))))
        subprocess.run(demo.cli("instance","camera","look","--lat",lat,"--lon",lon,
            "--bearing",180,"--pitch",65,"--distance",19),check=True)
        for scope in ("machines","props","markers"):
            require(demo.gb.clear(scope=scope,pause_clock=True))
        time.sleep(2.)
        subprocess.run(demo.cli("instance","screenshot","--viewport",output/"01-worked-after-scoped-clears.png"),check=True)
        require(demo.gb.clear(pause_clock=True))
        time.sleep(2.)
        subprocess.run(demo.cli("instance","screenshot","--viewport",output/"02-restored-after-full-clear.png"),check=True)
        require(demo.gb.clear(pause_clock=True))
        time.sleep(2.)
        subprocess.run(demo.cli("instance","screenshot","--viewport",output/"03-repeated-full-clear.png"),check=True)
        if demo.gb.list():
            raise RuntimeError("scene was not empty after full clear")
        report = dict(worked_area_before_clear_m2=worked,scene_empty=True,
            scoped_clear="machines, props and markers",output=str(output))
        (output/"report.json").write_text(json.dumps(report,indent=2)+"\n")
        print(json.dumps(report),flush=True)
    finally:
        if demo and demo.tractor and demo.tractor.session:
            demo.stand()
            demo.tractor.release()
        subprocess.run([binary,"--instance",name,"instance","stop",name],timeout=25,check=False)


if __name__ == "__main__":
    main()
