#!/usr/bin/env python3
"""Multi-tractor Kubota Fuel Cell + Knoche Crossmax 600 disc harrow fleet showcase.

Spawns 3-4 Kubota Fuel Cell tractors hitched to Knoche Crossmax 600 disc harrows
in staggered echelon along the grassland edge of Gearbox's default Earth stubble
field, drives them along exact parallel due-North RTK lanes into the golden wheat
stubble, smoothly lowers each rear three-point hitch at the field boundary so all
rigs fuse into one seamless wide dark-soil swath, lifts at the headland, and flies
one continuous C1 cinematic camera path down the working echelon and out for a
wide fleet reveal.

Examples:
    # Live interactive window (4 tractors):
    python3 scripts/control/kubota_fuel_cell_fleet.py

    # Record a 1080p showcase video headless with 2x shutter motion blur:
    python3 scripts/control/kubota_fuel_cell_fleet.py \\
        --headless 1920x1080 --record .work/kubota_fuel_cell_fleet.mp4

    # 3-tractor echelon:
    python3 scripts/control/kubota_fuel_cell_fleet.py --count 3
"""
from __future__ import annotations

import argparse
import concurrent.futures
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gearbox_client import Gearbox  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
GB = str(ROOT / "target" / "release" / "gearbox")
TRACTOR_USD = "assets/machines/usd/kubota_fuel_cell.usdz"
HARROW_USD = "assets/machines/usd/knoche_disc_harrow.usdz"

# Default Earth `mixed.json` layout:
#   harvested-east stubble spans X in [1.5, 173.5], Z in [-147.5, 152.5]
#   farm-track runs around Z in [-10, +14]
# Placing the fleet at Z >= 84 keeps it in pure golden wheat stubble well clear
# of the farm track, crossing X = 1.5 cleanly from green grass heading north (+X).
LEAD_Z = 84.0
LEAD_START_X = -3.0
NORTH_HEADING_RAD = math.pi / 2.0


def gb_run(env: dict[str, str], *args: str, timeout: float = 30.0, check: bool = True) -> str:
    cmd = [GB, "--timeout", str(int(timeout)), *args]
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True)
    if check and proc.returncode != 0:
        raise RuntimeError(
            f"command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"stdout: {proc.stdout}\nstderr: {proc.stderr}"
        )
    return proc.stdout.strip()


def read_world_s(clock: Gearbox) -> float:
    for _ in range(30):
        try:
            return clock.clock().world_s
        except RuntimeError:
            time.sleep(0.5)
    raise RuntimeError("simulator clock stopped answering")


def video_duration(path: Path) -> float | None:
    probe = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-show_entries",
            "format=duration",
            "-of",
            "csv=p=0",
            str(path),
        ],
        capture_output=True,
        text=True,
    )
    try:
        val = float(probe.stdout.strip())
        return val if val > 0.1 else None
    except ValueError:
        return None


def build_camera_path(count: int, duration_s: float) -> list[tuple[float, str]]:
    """Single smooth C1 monotone-cubic camera path sweeping along the echelon.

    All keys orbit smoothly counter-clockwise (< 13 deg/s) with `compass=1`
    so bearings stay locked to world compass headings with zero whips.
    """
    m = lambda idx: f"fc{min(max(idx, 1), count)}"
    scale = duration_s / 52.0

    def t(sec: float) -> float:
        return round(sec * scale, 2)

    mid = 2 if count >= 2 else 1
    third = 3 if count >= 3 else count
    tail = count

    return [
        # 0: Front-left 3/4 establishing shot of the full echelon crossing into golden stubble
        (t(0.0), f"look {m(mid)} above=1.2 bearing=312 pitch=15 distance=23.0 compass=1"),
        # 1: Smooth push-in toward lead tractor fc1 as the fleet drops harrows in sequence
        (t(5.5), f"look {m(1)} above=1.0 bearing=296 pitch=12 distance=12.5 compass=1"),
        # 2: Low hero pass beside fc1's spinning discs and sharp stubble-to-soil edge
        (t(11.5), f"look {m(1)} above=0.8 bearing=242 pitch=10 distance=9.8 compass=1"),
        # 3: Rear-left glide sweeping behind fc1's dark furrow onto fc2
        (t(17.5), f"look {m(mid)} above=1.1 bearing=215 pitch=14 distance=11.5 compass=1"),
        # 4: Continuing the fly-by along the staggered echelon past fc3
        (t(23.5), f"look {m(third)} above=1.1 bearing=195 pitch=14 distance=11.5 compass=1"),
        # 5: Sweeping round tail tractor fc4 looking diagonally across all four rigs
        (t(29.5), f"look {m(tail)} above=1.4 bearing=152 pitch=16 distance=15.5 compass=1"),
        # 6: Rising drone crane from rear-right revealing the unbroken 23 m dark swath
        (t(35.5), f"look {m(mid)} above=2.0 bearing=136 pitch=27 distance=35.0 compass=1"),
        # 7: High sweeping orbit around the right flank over untouched golden wheat
        (t(41.5), f"look {m(third)} above=2.0 bearing=64 pitch=25 distance=32.0 compass=1"),
        # 8: Descending front-right hero angle ahead of the advancing echelon
        (t(47.0), f"look {m(mid)} above=1.4 bearing=24 pitch=15 distance=24.0 compass=1"),
        # 9: Closing wide pull-back as the fleet reaches the headland and raises harrows
        (t(52.0), f"look {m(mid)} above=2.2 bearing=348 pitch=23 distance=36.0 compass=1"),
    ]


def camera_args_from_view(view: str) -> list[str]:
    words = view.split()
    args = [words[0]] + [w for w in words[1:] if "=" not in w]
    for word in words[1:]:
        if "=" in word:
            k, v = word.split("=", 1)
            args += ["--compass"] if k == "compass" else [f"--{k}", v]
    return args


def polish_video(raw: Path, out: Path) -> None:
    """Apply subtle fade-in/out and faststart H.264 showcase polish."""
    dur = video_duration(raw) or 52.0
    fade_out = max(0.0, dur - 1.5)
    vf = f"fade=t=in:st=0:d=0.8,fade=t=out:st={fade_out:.3f}:d=1.5,format=yuv420p"
    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-v",
            "error",
            "-i",
            str(raw),
            "-vf",
            vf,
            "-c:v",
            "libx264",
            "-preset",
            "slow",
            "-tune",
            "film",
            "-crf",
            "17",
            "-movflags",
            "+faststart",
            str(out),
        ],
        check=True,
    )


def drive_tractor(
    env: dict[str, str],
    idx: int,
    approach_m: float,
    work_m: float,
    headland_m: float,
    speed: float,
) -> None:
    """Run one tractor's continuous multi-leg route locked onto exact due North."""
    machine = f"fc{idx}"
    legs: list[str] = []
    if approach_m >= 0.5:
        legs.append(f"forward={speed:.2f} distance={approach_m:.2f}")
    legs.append(
        f"forward={speed:.2f} distance={work_m:.2f} do=hitch_rear:position=0.0,float=true"
    )
    legs.append(
        f"forward={speed:.2f} distance={headland_m:.2f} do=hitch_rear:position=1.0,float=false"
    )
    # Lock every rig onto its own exact spawn-origin due-North line (heading = pi/2)
    # so zero initial hitch-settle yaw offset can ever cause lanes to converge or drift.
    cmd = [
        GB,
        "--timeout",
        "3600",
        "machine",
        "route",
        "--line",
        f"0,0,{NORTH_HEADING_RAD:.12f}",
        machine,
        *legs,
    ]
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"route failed for {machine} (rc={proc.returncode}):\n"
            f"{proc.stdout}\n{proc.stderr}"
        )


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Kubota Fuel Cell + Knoche disc harrow multi-tractor fleet showcase."
    )
    ap.add_argument("--count", type=int, default=4, help="Number of Kubota Fuel Cell rigs (1-6, default: 4)")
    ap.add_argument("--speed", type=float, default=2.8, help="Working speed in m/s (default: 2.8)")
    ap.add_argument("--spacing", type=float, default=5.7, help="Lateral lane spacing in m (default: 5.7)")
    ap.add_argument("--stagger", type=float, default=8.5, help="Fore-aft echelon stagger in m (default: 8.5)")
    ap.add_argument("--pass-length", type=float, default=140.0, help="Stubble tillage pass length in m (default: 140)")
    ap.add_argument("--instance", default="kubota-fc-fleet", help="Gearbox instance name")
    ap.add_argument("--headless", metavar="WxH", help="Run offscreen headless at WIDTHxHEIGHT (e.g. 1920x1080)")
    ap.add_argument("--record", type=Path, help="Record showcase video to this .mp4 path")
    ap.add_argument("--shutter", type=int, default=2, help="Blending shutter frames per video frame (default: 2)")
    ap.add_argument("--snapshots", type=Path, help="Optional directory to capture verification PNGs along the path")
    ap.add_argument("--no-launch", action="store_true", help="Attach to an already running Gearbox instance")
    ap.add_argument("--keep", action="store_true", help="Keep the launched Gearbox instance running after exit")
    args = ap.parse_args()

    if not 1 <= args.count <= 6:
        ap.error("--count must be between 1 and 6")

    env = {**os.environ, "GEARBOX_INSTANCE": args.instance}
    launched = False

    try:
        if not args.no_launch:
            run_cmd = [GB, "run", "--name", args.instance, "--ephemeral", "--detach"]
            if args.headless:
                run_cmd += ["--headless", args.headless]
            print(
                f"[fleet] launching instance `{args.instance}`"
                + (f" headless {args.headless}" if args.headless else " (windowed)"),
                flush=True,
            )
            subprocess.run(run_cmd, env=env, check=True)
            launched = True
            gb_run(env, "instance", "wait", "--timeout", "45", timeout=50.0)

        os.environ["GEARBOX_INSTANCE"] = args.instance
        clock = Gearbox(instance=args.instance)
        clock.wait_ready()

        # Spawn all tractors and harrows in staggered echelon on the grassland edge
        print(f"[fleet] spawning {args.count} Kubota Fuel Cell + Knoche Crossmax 600 rigs...", flush=True)
        for i in range(1, args.count + 1):
            x = LEAD_START_X - (i - 1) * args.stagger
            z = LEAD_Z + (i - 1) * args.spacing
            gb_run(env, "spawn", "machine", TRACTOR_USD, "--machine", f"fc{i}", "--at", f"{x:.2f}", f"{z:.2f}", "--yaw", "90", timeout=45.0)
            gb_run(env, "spawn", "machine", HARROW_USD, "--machine", f"h{i}", "--at", f"{x - 7.0:.2f}", f"{z:.2f}", "--yaw", "90", timeout=45.0)

        gb_run(env, "scene", "play")
        time.sleep(1.5)

        # Hitch all harrows and raise them cleanly before moving off
        print("[fleet] attaching Knoche harrows and raising hitches...", flush=True)
        for i in range(1, args.count + 1):
            gb_run(env, "machine", "tools", "attach", f"h{i}", "--machine", f"fc{i}", "--hitch", "rear_three_point", "--teleport")
        time.sleep(1.0)
        for i in range(1, args.count + 1):
            gb_run(env, "machine", "cmd", "--machine", f"fc{i}", "hitch_rear", "position=1.0", "float=false")

        # Wait ~4.5 sim-seconds for hitches to lift cleanly
        t_lift = read_world_s(clock)
        while read_world_s(clock) - t_lift < 4.5:
            time.sleep(0.1)

        headland_m = 14.0
        film_s = 52.0
        keys = build_camera_path(args.count, film_s)

        # Set opening camera view before starting motion
        gb_run(env, "instance", "camera", *camera_args_from_view(keys[0][1]))

        # Launch all tractors concurrently along exact parallel due-North lanes
        print(f"[fleet] driving {args.count} rigs on locked parallel lanes...", flush=True)
        pool = concurrent.futures.ThreadPoolExecutor(max_workers=args.count)
        futures = [
            pool.submit(
                drive_tractor,
                env,
                i,
                (i - 1) * args.stagger,
                args.pass_length,
                headland_m,
                args.speed,
            )
            for i in range(1, args.count + 1)
        ]

        # Short 3.5 sim-second rolling pre-roll so fc1 is already biting into golden stubble
        # and all 4 tractors are cruising smoothly at working speed on Frame 1!
        t_roll = read_world_s(clock)
        while read_world_s(clock) - t_roll < 3.5:
            time.sleep(0.05)

        plan_file = Path(tempfile.gettempdir()) / f"{args.instance}_camera.path"
        plan_file.write_text("".join(f"{at:.2f} {view}\n" for at, view in keys))

        raw_video: Path | None = None
        if args.record:
            args.record.parent.mkdir(parents=True, exist_ok=True)
            raw_video = args.record.with_name(args.record.stem + "_raw.mp4")
            raw_video.unlink(missing_ok=True)
            print(f"[fleet] starting deterministic 60fps recording (shutter={args.shutter}) -> {raw_video}", flush=True)
            gb_run(env, "instance", "record", "start", "--shutter", str(args.shutter), str(raw_video), timeout=30.0)

        t0 = read_world_s(clock)
        gb_run(env, "instance", "camera", "path", str(plan_file))

        snap_times = [2.0, 12.0, 22.0, 31.0, 41.0, 50.0] if args.snapshots else []
        if args.snapshots:
            args.snapshots.mkdir(parents=True, exist_ok=True)
        snapped: set[int] = set()

        end_s = keys[-1][0] + 1.0
        last_print = 0.0
        while True:
            elapsed = read_world_s(clock) - t0
            now_wall = time.monotonic()
            if now_wall - last_print >= 1.5:
                print(f"\r[fleet] sim {elapsed:5.1f} / {end_s:.1f} s", end="", flush=True)
                last_print = now_wall
            for idx_s, st in enumerate(snap_times):
                if idx_s not in snapped and elapsed >= st:
                    snap_path = args.snapshots / f"shot_{idx_s + 1:02d}_{int(st):02d}s.png"
                    gb_run(env, "instance", "screenshot", str(snap_path), "--viewport", timeout=30.0)
                    snapped.add(idx_s)
            if elapsed >= end_s:
                break
            time.sleep(0.1)
        print(flush=True)

        if args.record and raw_video is not None:
            print("[fleet] stopping recording and waiting for MP4 finalization...", flush=True)
            gb_run(env, "instance", "record", "stop", timeout=30.0)
            for _ in range(600):
                dur = video_duration(raw_video)
                if dur is not None:
                    print(f"[fleet] raw capture finished ({dur:.1f} s); polishing -> {args.record}", flush=True)
                    polish_video(raw_video, args.record)
                    raw_video.unlink(missing_ok=True)
                    final_dur = video_duration(args.record)
                    size_mb = args.record.stat().st_size / (1024 * 1024)
                    print(f"[fleet] showcase video ready: {args.record} ({final_dur:.1f} s, {size_mb:.1f} MiB)", flush=True)
                    break
                time.sleep(0.25)
            else:
                raise RuntimeError(f"recording {raw_video} never finalized")

        if args.keep:
            for fut in futures:
                fut.result()
        pool.shutdown(wait=False)
        print("[fleet] done!", flush=True)
    finally:
        if launched and not args.keep:
            subprocess.run([GB, "instance", "stop"], env=env, capture_output=True)


if __name__ == "__main__":
    main()
