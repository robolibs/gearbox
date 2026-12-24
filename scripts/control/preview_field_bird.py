"""Capture two authored animation poses of an already loaded field bird."""
import argparse
from pathlib import Path
import math
import subprocess
import time

from gearbox_client import Gearbox

ROOT = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--instance",default="bird-nest-demo")
parser.add_argument("--output",type=Path,default=ROOT / "target/bird-nest/birds")
args = parser.parse_args()
args.output.mkdir(parents=True,exist_ok=True)
gb = Gearbox(args.instance)
bird = next(row for row in gb.list() if row.get("id") == "field_bird_2")
home = gb.home()
lat = home[0]+math.degrees(bird["x"]/6378137.)
lon = home[1]+math.degrees(bird["z"]/(6378137.*math.cos(math.radians(home[0]))))
cli = [str(ROOT / "target/release/gearbox"),"--instance",args.instance,"--timeout","30"]
subprocess.run([*cli,"instance","camera","look","--lat",str(lat),"--lon",str(lon),
    "--bearing","300","--pitch","15","--distance","1.8","--above",".9"],check=True)
for name,frame in (("bird-wings-raised",2.),("bird-wings-lowered",6.)):
    status = gb.load_enu("field_bird_2",str(ROOT / "bin/gearbox/assets/animals/lapwing/lapwing.usdz"),
        east=bird["z"],north=bird["x"],heading_deg=bird["yaw_deg"],variants=[("/bird","motion","flap")],
        extra={"animation_time":frame})
    if not status.ok:
        raise RuntimeError(status.message)
    time.sleep(.7)
    subprocess.run([*cli,"instance","screenshot","--viewport",str(args.output / f"{name}.png")],check=True)
