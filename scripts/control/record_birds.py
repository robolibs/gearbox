"""Launch the complete nest and moving-bird demonstration for screen recording."""
import argparse
from datetime import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time
from urllib.parse import urlparse

from bird_routes import ASSET_DIR, BIRD_ASSETS, DEMO_OBJECT_IDS

ROOT = Path(__file__).resolve().parents[2]
ALLOWED = DEMO_OBJECT_IDS
RGB_ONLY = "GEARBOX_RGB_ONLY_CAMERAS"


def check_scene(rows):
    unexpected = {row.get("id",row.get("machine_id")) for row in rows}-ALLOWED
    if unexpected:
        raise RuntimeError(f"refusing to reset an instance containing unrelated objects: {unexpected}")


def nonnegative(value):
    number = float(value)
    if not math.isfinite(number) or number<0:
        raise argparse.ArgumentTypeError("use a finite, nonnegative number")
    return number


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--instance",default="bird-nest-demo")
    result.add_argument("--countdown",type=nonnegative,default=10.)
    result.add_argument("--end-hold",type=nonnegative,default=5.)
    result.add_argument("--timeout",type=nonnegative,default=300.)
    result.add_argument("--rerun-port",type=int,default=9876)
    result.add_argument("--connect",help="use this existing Rerun gRPC viewer")
    result.add_argument("--output",type=Path)
    return result


def rerun_running(port):
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            words = path.read_bytes().decode().split("\0")
        except (OSError,UnicodeError):
            continue
        if Path(words[0]).name!="rerun":
            continue
        if f"--port={port}" in words or any(a=="--port" and b==str(port) for a,b in zip(words,words[1:])):
            return True
    return False


def main(argv=None):
    args = parser().parse_args(argv)
    if not re.fullmatch(r"[A-Za-z0-9_-]+",args.instance) or not 1024<=args.rerun_port<=65535 or args.timeout<=0:
        raise RuntimeError("use a simple instance name, port 1024..65535 and a positive timeout")
    output = (args.output or ROOT / "target/bird-nest/recordings" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")).resolve()
    if output.exists() and any(output.iterdir()):
        raise RuntimeError(f"output is not empty: {output}")
    lock_dir = ROOT / "target/bird-nest/locks"
    lock_dir.mkdir(parents=True,exist_ok=True)
    with (lock_dir / f"{args.instance}.lock").open("a") as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError(f"a recording controller already owns {args.instance}") from error
        launch(args,output)


def port_open(host,port):
    try:
        with socket.create_connection((host,port),timeout=.3):
            return True
    except OSError:
        return False


def monitor(process,reader,pid,args,output):
    uri=urlparse(args.connect or f"rerun+http://127.0.0.1:{args.rerun_port}/proxy")
    deadline=time.monotonic()+3*args.timeout+args.countdown+120
    while process.poll() is None:
        print(reader.read(),end="",flush=True)
        if not Path(f"/proc/{pid}/exe").exists():
            raise RuntimeError("Gearbox closed during the take")
        if (output/"ready.json").exists() and not port_open(uri.hostname,uri.port or 80):
            raise RuntimeError("Rerun disconnected during the take")
        if time.monotonic()>deadline:
            raise RuntimeError("recording controller exceeded its wall-time limit")
        time.sleep(.5)
    print(reader.read(),end="",flush=True)
    if process.returncode:
        raise RuntimeError(f"controller exited {process.returncode}; see {output/'controller.log'}")


def stop_controller(process):
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid,signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid,signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=5)


def start_simulator(binary, instance, output):
    env = dict(os.environ,GEARBOX_PHYSICS_BACKEND="cpu",GEARBOX_RENDERER="pbr",GEARBOX_NO_SENSOR_SHADOWS="1")
    env[RGB_ONLY] = "1"
    state_home = Path(env.get("XDG_STATE_HOME") or Path.home()/".local/state")
    native_log = state_home/"gearbox/logs"/f"{instance}.log"
    try:
        previous = native_log.stat().st_mtime_ns
    except OSError:
        previous = None
    result = subprocess.run([str(binary),"run","--name",instance,"--detach"],env=env,capture_output=True,text=True)
    if result.returncode == 0:
        (output/"launch.json").write_text(result.stdout)
        return
    details = [result.stderr.strip(),result.stdout.strip()]
    try:
        if native_log.stat().st_mtime_ns != previous:
            with native_log.open("rb") as log:
                log.seek(max(0,log.seek(0,os.SEEK_END)-8192))
                tail = log.read().decode(errors="replace").strip().splitlines()[-12:]
            if tail:
                details.append(f"{native_log}:\n"+"\n".join(tail))
    except OSError:
        pass
    message = "\n".join(part for part in details if part)
    diagnostic = output/"startup-error.log"
    diagnostic.write_text(f"Gearbox exited {result.returncode} before startup.\n{message}\n")
    raise RuntimeError(f"Gearbox could not start (exit {result.returncode}); see {diagnostic}\n{message}")


def instance_rgb_only(pid):
    try:
        return (RGB_ONLY+"=1").encode() in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
    except OSError:
        return False


def launch(args,output):
    from gearbox_client import Gearbox, Instance
    sys.path.insert(0,str(ROOT/"packages/rungear/src"))
    from rungear.cli import _find_rerun_binary
    if not _find_rerun_binary():
        raise RuntimeError("no native Rerun viewer found in the project environment")
    required = [*(ROOT / ASSET_DIR / name for name in sorted(set(BIRD_ASSETS))),
        ROOT / "bin/gearbox/assets/markers/bird_nest.usdz", ROOT / "target/bird-nest/machine-geometry.json"]
    for path in required:
        if not path.is_file():
            raise RuntimeError(f"missing {path}; see scripts/assets/FIELD_BIRDS.md and scripts/control/BIRD_NEST.md")
    binary = ROOT / "target/release/gearbox"
    existing = next((item for item in Instance.list() if item.name==args.instance),None)
    if existing:
        gb = Gearbox(args.instance)
        gb.wait_ready(timeout=15)
        check_scene(gb.list())
        if not os.path.samefile(binary,f"/proc/{existing.pid}/exe") or not instance_rgb_only(existing.pid):
            stopped = subprocess.run([str(binary),"--instance",args.instance,"--timeout","30","instance","stop",args.instance],
                capture_output=True,text=True)
            deadline=time.monotonic()+15
            while Path(f"/proc/{existing.pid}/exe").exists() and time.monotonic()<deadline:
                time.sleep(.1)
            if Path(f"/proc/{existing.pid}/exe").exists():
                raise RuntimeError(stopped.stderr or "old demo instance did not stop")
            existing = None
    if not args.connect:
        with socket.socket() as connection:
            occupied = connection.connect_ex(("127.0.0.1",args.rerun_port))==0
        if occupied:
            if not rerun_running(args.rerun_port):
                raise RuntimeError(f"port {args.rerun_port} is occupied by something other than Rerun")
            args.connect = f"rerun+http://127.0.0.1:{args.rerun_port}/proxy"
    output.mkdir(parents=True,exist_ok=True)
    if not existing:
        start_simulator(binary,args.instance,output)
    print(f"Recording output: {output}\nPreparing the live scene; the {args.countdown:g}s countdown starts when the camera is ready.",flush=True)
    arguments = ["--instance",args.instance,"--output",str(output),"--countdown",str(args.countdown),
        "--end-hold",str(args.end_hold),"--timeout",str(args.timeout),"--rerun-port",str(args.rerun_port)]
    if args.connect:
        arguments += ["--connect",args.connect]
    instance=Instance.find(args.instance)
    path=output/"controller.log"
    with path.open("w") as writer,path.open() as reader:
        process=subprocess.Popen([sys.executable,"-u",str(ROOT/"scripts/control/bird_field_demo.py"),*arguments],
            cwd=ROOT,stdout=writer,stderr=writer,start_new_session=True)
        try:
            monitor(process,reader,instance.pid,args,output)
        except BaseException as error:
            stop_controller(process)
            if Path(f"/proc/{instance.pid}/exe").exists():
                try:
                    subprocess.run([str(binary),"--instance",args.instance,"--timeout","3",
                        "machine","stop","kubota","--take"],timeout=5,check=False)
                except subprocess.TimeoutExpired:
                    print("Emergency stop request timed out; the command lease must expire.",file=sys.stderr)
            (output/"launcher-error.json").write_text(json.dumps(dict(completed=False,error=str(error) or type(error).__name__))+"\n")
            raise
    reports = {name:json.loads((output / f"{name}.json").read_text())
               for name in ("report","birds-report","headland-report")}
    if not all(report["completed"] for report in reports.values()):
        raise RuntimeError(f"sequence incomplete; inspect {output}")
    print(f"Sequence complete. Tractor stopped; windows remain open. Evidence: {output}",flush=True)


if __name__=="__main__":
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        main()
    except KeyboardInterrupt:
        print("Recording interrupted; controller stopped and emergency stop requested if Gearbox is still open.",flush=True)
        sys.exit(130)
    except RuntimeError as error:
        print(f"Recording failed: {error}",file=sys.stderr)
        sys.exit(1)
