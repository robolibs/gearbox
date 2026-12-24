#!/usr/bin/env python3
"""2.5-minute large hilly-field multi-Fendt bale collection showcase.

Architecture (unified World ENU: East = Bevy Z, North = Bevy X, heading CCW from East):
  - Vast 360 x 360 m rolling hilly harvested-wheat terrain (13 broad hills/ridges/valleys)
    with a 200 x 200 m MultiBaleCollection work zone and 28 detailed round hay bales
  - 3 Fendt Vario Cargo 4X/75 tractors (`frontLoader=cargo4x75` + twin-tine steel bale spears)
  - Hungarian multi-robot queue assignment + mid-mission NW wet-ground avoidance replanning
    (matching `./xtra/MultiBaleCollection`, zero CBBA)
  - Full `../ondrive` topology-guided MPC (`Tracker("mpc")`) with Ackermann bicycle +
    steering-rate dynamics, footprint-aware obstacle avoidance (`World` + `ObstacleTracker`
    for other tractors, non-target bales, and stacked bales), and active Gearbox braking
  - Strict single-tractor FIFO SE Corner Unload Square:
      1. Incoming tractors park rock-solid outside the bay (`wait_depot`) and wait their turn
      2. Active tractor enters dead-straight South (`enter_depot`) and drops bale on back row
      3. Reverses laser-straight North COMPLETELY OUTSIDE the unload square (`reverse_out`)
      4. Executes a true 180-deg 3-point K-turn STRICTLY OUTSIDE the unload square
         (`kturn_rev` 90 deg -> `kturn_fwd` 90 deg, ending facing straight North)
      5. Releases the bay lock for the next waiting tractor and drives forward into the hills
  - Full 10 Hz telemetry logging + automated self-audit grader (`audit_telemetry`)
  - Continuous C1 moving drone-camera path (`camera path`) over ~160 s (2m40s)
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str((ROOT / ".python-packages").resolve()))

import ondrive  # noqa: E402
from gearbox_client import Gearbox, Machine  # noqa: E402

GB = str(ROOT / "target" / "release" / "gearbox")
FENDT_USD = "assets/machines/usd/fendt_tractor.usdz"
FORK_USD = "assets/machines/usd/bale_fork.usdz"
BALE_USD = "markers/good_bale.usdz"

# Fendt Vario Cargo 4X/75 + twin-tine bale spear physical specs (for ondrive MPC)
WHEELBASE_M = 2.55
REAR_OFFSET_M = 1.05
BODY_OFFSET_M = 0.65
ROBOT_WIDTH_M = 2.45
ROBOT_LENGTH_M = 5.60
MAX_STEER_RAD = 0.60
STEER_RATE_RPS = 0.55
CRUISE_VMAX = 5.00
APPROACH_VMAX = 2.70
DEPOT_VMAX = 3.30
REV_VMAX = 2.60
WMAX_RPS = 1.15
ACCEL_MPS2 = 1.90
TICK_DT = 0.05  # 20 Hz closed-loop MPC

# Gearbox active braking thresholds (from ondrive_lab.py: prevents downhill coasting!)
COAST_MPS = 0.05
COAST_RPS = 0.02
PARKED_MPS = 0.16
BRAKE_MPS = 0.06

REACH_BALE_M = 4.3
ROBOT_COLORS = ["#4aa8ff", "#ff5c54", "#54df72"]

# World ENU (East, North) zones
# NW wet-ground operator avoidance zone (from xtra/MultiBaleCollection/simulator.py)
AVOID_NW_E_MIN = -100.0
AVOID_NW_E_MAX = -18.0
AVOID_NW_N_MIN = 20.0
AVOID_NW_N_MAX = 100.0
INSTRUCTION_SIM_S = 64.0

# SE Corner Unload Square in World ENU (East, North)
# Visual gold/green square encloses East [62, 96], North [-96, -83].
# Tractors drop along North = -93.5, reverse straight North to North >= -71.5
# (strictly outside -83.0 even with the 3.6 m front bale spear!), then do a true
# 180-deg 3-point K-turn strictly north of -72.0!
SQUARE_E_MIN = 62.0
SQUARE_E_MAX = 96.0
SQUARE_N_MIN = -96.0
SQUARE_N_MAX = -83.0
STACK_ROW_N = -93.5
DROP_STOP_N = -86.2
REVERSE_CLEAR_N = -71.5   # Rear axle >= -71.5 -> spear tip >= -75.3 -> 7.7 m OUTSIDE square (-83.0)!
KTURN_RADIUS_M = 6.6
WAIT_LINE_N = -38.0       # Flat gentle apron well north of the K-turn zone (-72..-55)!
WAIT_SPOTS_EN = [(64.0, WAIT_LINE_N), (78.0, WAIT_LINE_N), (92.0, WAIT_LINE_N)]


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def ensure_vulkan_env(env: dict[str, str]) -> dict[str, str]:
    out = dict(env)
    extra: list[str] = []
    vk_libs = glob.glob("/nix/store/*-vulkan-loader-*/lib/libvulkan.so.1")
    if vk_libs:
        def _ver(p: str) -> tuple[int, ...]:
            m = re.search(r"vulkan-loader-([0-9.]+)", p)
            return tuple(int(x) for x in m.group(1).split(".")) if m else (0,)
        vk_libs.sort(key=_ver)
        extra.append(str(Path(vk_libs[-1]).parent))
    if Path("/run/opengl-driver/lib").is_dir():
        extra.append("/run/opengl-driver/lib")
    cur = out.get("LD_LIBRARY_PATH", "")
    parts = [p for p in extra if p not in cur.split(":")]
    if parts:
        out["LD_LIBRARY_PATH"] = ":".join(parts + ([cur] if cur else []))
    return out


def gb_run(env: dict[str, str], *args: str, timeout: float = 30.0, check: bool = True) -> str:
    cmd = [GB, "--timeout", str(int(timeout)), *args]
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True)
    if check and proc.returncode != 0:
        raise RuntimeError(
            f"command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"stdout: {proc.stdout}\nstderr: {proc.stderr}"
        )
    return proc.stdout.strip()


def video_duration(path: Path) -> float | None:
    probe = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(path)],
        capture_output=True, text=True,
    )
    try:
        v = float(probe.stdout.strip())
        return v if v > 0.1 else None
    except ValueError:
        return None


def large_hilly_field_layout() -> dict:
    """Vast 360 x 360 m rolling hilly harvested-wheat field (FieldLayout uses Bevy [North, East]).
    Note: The SE Corner Unload Square (North -96..-83, East +62..+96) and its northern
    K-turn + waiting apron (North -75..-38, East +54..+98) stay gently graded so stacked bales
    rest level and waiting tractors never sit on a steep bank!"""
    return {
        "default": "grassland",
        "fields": [
            {
                "name": "vast-hilly-wheat",
                "profile": "harvested_wheat",
                "min": [-180.0, -180.0],
                "max": [180.0, 180.0],
            }
        ],
        "ways": [
            {
                "name": "farm-track",
                "width": 5.8,
                "wear": 0.60,
                "points": [
                    [-205.0, 86.0],
                    [-118.0, 96.0],
                    [-98.0, 102.0],
                    [-60.0, 114.0],
                    [28.0, 138.0],
                    [195.0, 165.0],
                ],
            }
        ],
        # Broad rolling hills across the 360 x 360 m field (each element within +-3.0 m)
        "relief": [
            {"name": "ridge_far_north", "width": 110.0, "height": 2.9, "points": [[95.0, -105.0], [108.0, 5.0], [88.0, 110.0]]},
            {"name": "hill_nw_crest", "width": 78.0, "height": 2.6, "points": [[74.0, -76.0], [92.0, -48.0]]},
            {"name": "hill_ne_crest", "width": 84.0, "height": 2.8, "points": [[68.0, 66.0], [82.0, 102.0]]},
            {"name": "ridge_east_north", "width": 78.0, "height": 2.6, "points": [[12.0, 88.0], [46.0, 94.0]]},
            {"name": "knoll_center_n", "width": 62.0, "height": 2.4, "points": [[28.0, 12.0]]},
            {"name": "ridge_west", "width": 98.0, "height": 2.9, "points": [[-45.0, -86.0], [32.0, -78.0]]},
            {"name": "knoll_west_cap", "width": 54.0, "height": 1.6, "points": [[-8.0, -82.0]]},
            {"name": "ridge_south_west", "width": 105.0, "height": 2.9, "points": [[-94.0, -96.0], [-86.0, -24.0]]},
            {"name": "hill_sw_cap", "width": 64.0, "height": 1.8, "points": [[-78.0, -68.0]]},
            {"name": "swale_north_mid", "width": 64.0, "height": -1.9, "points": [[46.0, -34.0], [44.0, 38.0]]},
            {"name": "swale_south_west", "width": 56.0, "height": -1.6, "points": [[-42.0, -34.0], [-36.0, 10.0]]},
            {"name": "knoll_mid_ne", "width": 48.0, "height": 2.1, "points": [[22.0, 48.0]]},
            {"name": "knoll_mid_sw", "width": 50.0, "height": 2.0, "points": [[-24.0, -46.0]]},
        ],
    }


# ---------------------------------------------------------------------------
# Pure-Python Hungarian (Kuhn-Munkres) linear sum assignment
# Exact match to xtra/MultiBaleCollection/baselines.py `assign_all_bales_scipy`
# ---------------------------------------------------------------------------
def linear_sum_assignment_py(cost: list[list[float]]) -> tuple[list[int], list[int]]:
    n_rows = len(cost)
    if n_rows == 0:
        return [], []
    n_cols = len(cost[0])
    if n_cols == 0:
        return [], []
    transposed = False
    if n_rows > n_cols:
        cost = [[cost[r][c] for r in range(n_rows)] for c in range(n_cols)]
        n_rows, n_cols = n_cols, n_rows
        transposed = True

    u = [0.0] * (n_rows + 1)
    v = [0.0] * (n_cols + 1)
    p = [0] * (n_cols + 1)
    way = [0] * (n_cols + 1)

    for i in range(1, n_rows + 1):
        p[0] = i
        j0 = 0
        minv = [math.inf] * (n_cols + 1)
        used = [False] * (n_cols + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = math.inf
            j1 = 0
            row_i0 = cost[i0 - 1]
            for j in range(1, n_cols + 1):
                if not used[j]:
                    cur = row_i0[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n_cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    row_to_col = [-1] * n_rows
    for j in range(1, n_cols + 1):
        if p[j] > 0:
            row_to_col[p[j] - 1] = j - 1
    rows = [r for r in range(n_rows) if row_to_col[r] >= 0]
    cols = [row_to_col[r] for r in rows]
    return (cols, rows) if transposed else (rows, cols)


def assign_bales_hungarian(
    robot_en: dict[int, tuple[float, float]],
    bale_en: dict[int, tuple[float, float]],
    excluded: set[int] | None = None,
) -> dict[int, list[int]]:
    excl = excluded or set()
    rids = sorted(robot_en.keys())
    queues: dict[int, list[int]] = {rid: [] for rid in rids}
    cur = dict(robot_en)
    remaining = [bid for bid in sorted(bale_en.keys()) if bid not in excl]

    while remaining and rids:
        cost = [
            [math.hypot(bale_en[bid][0] - cur[rid][0], bale_en[bid][1] - cur[rid][1]) for bid in remaining]
            for rid in rids
        ]
        r_idx_list, b_idx_list = linear_sum_assignment_py(cost)
        assigned: set[int] = set()
        for r_i, b_i in zip(r_idx_list, b_idx_list):
            rid = rids[r_i]
            bid = remaining[b_i]
            queues[rid].append(bid)
            cur[rid] = bale_en[bid]
            assigned.add(b_i)
        remaining = [bid for idx, bid in enumerate(remaining) if idx not in assigned]
    return queues


def in_nw_avoid_zone_en(e: float, n: float) -> bool:
    return AVOID_NW_E_MIN <= e <= AVOID_NW_E_MAX and AVOID_NW_N_MIN <= n <= AVOID_NW_N_MAX


def bale_id_from(text: object) -> int | None:
    text = str(text or "")
    for prefix in ("hay_", "bale_"):
        if text.startswith(prefix):
            digits = []
            for ch in text.removeprefix(prefix):
                if not ch.isdigit():
                    break
                digits.append(ch)
            return int("".join(digits)) if digits else None
    return None


# ---------------------------------------------------------------------------
# ondrive MPC Controller Factory + Kinematically Feasible Path Builders (ENU)
# ---------------------------------------------------------------------------
def build_mpc_tracker(vmax: float, allow_reverse: bool = False, lookahead: float = 3.8):
    t = ondrive.Tracker("mpc")
    cfg = ondrive.ControllerConfig.default_()
    cfg.output_units = "physical"
    cfg.allow_reverse = allow_reverse
    cfg.lookahead_distance = lookahead
    cfg.goal_tolerance = 1.4
    cfg.angular_tolerance = math.pi
    t.set_config(cfg)

    c = ondrive.RobotConstraints.default_()
    c.steering_type = "ackermann"
    c.wheelbase = WHEELBASE_M
    c.max_linear_velocity = vmax
    c.min_linear_velocity = -REV_VMAX if allow_reverse else 0.0
    c.max_angular_velocity = WMAX_RPS
    c.max_linear_acceleration = ACCEL_MPS2
    c.max_angular_acceleration = 2.2
    c.max_steering_angle = MAX_STEER_RAD
    c.max_steering_rate = STEER_RATE_RPS
    c.rear_wheelbase = REAR_OFFSET_M
    c.robot_width = ROBOT_WIDTH_M
    c.robot_length = ROBOT_LENGTH_M
    front = BODY_OFFSET_M + ROBOT_LENGTH_M * 0.5
    back = BODY_OFFSET_M - ROBOT_LENGTH_M * 0.5
    c.set_footprint(points=[
        (front, ROBOT_WIDTH_M * 0.5),
        (back, ROBOT_WIDTH_M * 0.5),
        (back, -ROBOT_WIDTH_M * 0.5),
        (front, -ROBOT_WIDTH_M * 0.5),
    ])
    t.init(c)
    t.set_seed(7)
    t.set_params({
        "ref_velocity": float(vmax),
        "approach_taper_distance": 2.5 if allow_reverse else 5.0,
        "obstacle_scale": 0.35,
        "weight_obstacle": 3500.0,
    })
    return t


def _add_densified_line(path: ondrive.Path, p0: tuple[float, float], p1: tuple[float, float], speed: float, step: float = 1.5, skip_first: bool = False) -> None:
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-3:
        return
    yaw = math.atan2(dy, dx)
    n_seg = max(1, int(math.ceil(dist / step)))
    start_k = 1 if skip_first else 0
    for k in range(start_k, n_seg + 1):
        u = k / n_seg
        path.add_waypoint_xy(p0[0] + dx * u, p0[1] + dy * u, yaw=yaw, speed=speed)


def build_tangent_path_en(
    e0: float, n0: float, yaw0: float,
    eg: float, ng: float,
    speed: float = CRUISE_VMAX,
    turn_r: float = 6.5,
) -> ondrive.Path:
    """Build a kinematically feasible smooth tangent-matched Ackermann path from
    (e0, n0, yaw0) to (eg, ng) so MPC never sees a sharp initial heading kink."""
    path = ondrive.Path()
    dist_total = math.hypot(eg - e0, ng - n0)
    if dist_total < 2.0:
        _add_densified_line(path, (e0, n0), (eg, ng), speed=min(speed, APPROACH_VMAX), step=0.8)
        return path

    bearing = math.atan2(ng - n0, eg - e0)
    err = wrap_pi(bearing - yaw0)
    if abs(err) < math.radians(14.0) or dist_total < 1.8 * turn_r:
        _add_densified_line(path, (e0, n0), (eg, ng), speed=speed, step=1.5)
        path.smoothen(1.2)
        return path

    # Smooth constant-curvature lead-in arc until tangent points directly at (eg, ng)!
    sign = 1.0 if err > 0.0 else -1.0
    cx = e0 - sign * turn_r * math.sin(yaw0)
    cy = n0 + sign * turn_r * math.cos(yaw0)
    # If goal sits inside that turning circle, swing the opposite way!
    if math.hypot(eg - cx, ng - cy) < turn_r + 1.8:
        sign = -sign
        cx = e0 - sign * turn_r * math.sin(yaw0)
        cy = n0 + sign * turn_r * math.cos(yaw0)

    dc = math.hypot(eg - cx, ng - cy)
    if dc <= turn_r + 0.5:
        _add_densified_line(path, (e0, n0), (eg, ng), speed=speed, step=1.5)
        path.smoothen(1.2)
        return path

    # Exact tangent point from circle (cx, cy, turn_r) to external point (eg, ng)
    alpha = math.atan2(ng - cy, eg - cx)
    beta = math.acos(max(-1.0, min(1.0, turn_r / dc)))
    # Tangent radius angle from center
    a_start = math.atan2(n0 - cy, e0 - cx)
    a_end = alpha - sign * beta
    da = (a_end - a_start) % (2.0 * math.pi) if sign > 0 else -((a_start - a_end) % (2.0 * math.pi))
    arc_len = abs(da) * turn_r
    n_arc = max(4, int(math.ceil(arc_len / 1.2)))
    arc_speed = min(speed, 3.0)
    last_pt = (e0, n0)
    for k in range(n_arc + 1):
        a = a_start + da * k / n_arc
        px = cx + turn_r * math.cos(a)
        py = cy + turn_r * math.sin(a)
        hy = wrap_pi(a + sign * math.pi * 0.5)
        path.add_waypoint_xy(px, py, yaw=hy, speed=arc_speed)
        last_pt = (px, py)

    # Straight run into target, tapering speed on the final 10 m
    dx, dy = eg - last_pt[0], ng - last_pt[1]
    d_rem = math.hypot(dx, dy)
    if d_rem > 0.5:
        yaw_s = math.atan2(dy, dx)
        n_seg = max(2, int(math.ceil(d_rem / 1.5)))
        for k in range(1, n_seg + 1):
            u = k / n_seg
            rem = d_rem * (1.0 - u)
            sp = speed if rem > 10.0 else max(APPROACH_VMAX, APPROACH_VMAX + (speed - APPROACH_VMAX) * (rem / 10.0))
            path.add_waypoint_xy(last_pt[0] + dx * u, last_pt[1] + dy * u, yaw=yaw_s, speed=sp)
    path.smoothen(1.0)
    return path


def build_depot_entry_path_en(
    e0: float, n0: float, yaw0: float, slot_e: float, drop_n: float = DROP_STOP_N
) -> ondrive.Path:
    """Smooth curve from waiting apron into a DEAD-STRAIGHT South alignment leg
    `(slot_e, -66.0) -> (slot_e, drop_n)` so the tractor enters the unload square
    perfectly straight facing South (-90 deg)."""
    align_n = -66.0
    path = build_tangent_path_en(e0, n0, yaw0, slot_e, align_n, speed=DEPOT_VMAX, turn_r=6.5)
    # Add dead-straight South entry leg right down to drop point
    d_straight = align_n - drop_n
    n_seg = max(8, int(math.ceil(d_straight / 1.2)))
    for k in range(1, n_seg + 1):
        u = k / n_seg
        yn = align_n - d_straight * u
        sp = DEPOT_VMAX if (yn - drop_n) > 7.5 else 1.7
        path.add_waypoint_xy(slot_e, yn, yaw=-math.pi * 0.5, speed=sp)
    path.smoothen(0.9)
    return path


def build_reverse_out_path_en(e0: float, n0: float, slot_e: float, target_n: float = -65.0) -> ondrive.Path:
    """Laser-straight reverse path pulling completely north out of the unload square."""
    path = ondrive.Path()
    dist = max(4.0, target_n - n0)
    n_seg = max(12, int(math.ceil(dist / 1.0)))
    for k in range(n_seg + 1):
        u = k / n_seg
        # Blend gently onto slot_e while reversing dead straight North (yaw = -pi/2 South)
        pe = e0 + (slot_e - e0) * min(1.0, u * 1.5)
        pn = n0 + dist * u
        path.add_waypoint_xy(pe, pn, yaw=-math.pi * 0.5, speed=-2.3)
    return path


def build_kturn_leg_a_en(e0: float, n0: float, radius: float = KTURN_RADIUS_M, swing_west: bool = False) -> ondrive.Path:
    """Leg A of true 180-deg 3-point K-turn STRICTLY OUTSIDE the unload square:
    Reverse curving 90 deg NORTHWARD (moving AWAY from the square!) from South (-90 deg)
    to West (180 deg) or East (0 deg). Never dips even 1 cm south of n0!"""
    path = ondrive.Path()
    if not swing_west:
        # Center to East (e0 + R, n0): backing up moves North-East to (e0+R, n0+R), yaw: -90 -> 180 (West)
        cx, cy = e0 + radius, n0
        for k in range(19):
            a = math.pi - (math.pi * 0.5) * k / 18
            px = cx + radius * math.cos(a)
            py = cy + radius * math.sin(a)
            hy = wrap_pi(a + math.pi * 0.5)
            path.add_waypoint_xy(px, py, yaw=hy, speed=-2.0)
    else:
        # Center to West (e0 - R, n0): backing up moves North-West to (e0-R, n0+R), yaw: -90 -> 0 (East)
        cx, cy = e0 - radius, n0
        for k in range(19):
            a = 0.0 + (math.pi * 0.5) * k / 18
            px = cx + radius * math.cos(a)
            py = cy + radius * math.sin(a)
            hy = wrap_pi(a - math.pi * 0.5)
            path.add_waypoint_xy(px, py, yaw=hy, speed=-2.0)
    return path


def build_kturn_leg_b_en(e1: float, n1: float, radius: float = KTURN_RADIUS_M, from_east: bool = False) -> ondrive.Path:
    """Leg B of true 180-deg 3-point K-turn STRICTLY OUTSIDE the unload square:
    Forward curving 90 deg NORTHWARD from West (180 deg) or East (0 deg) to EXACT NORTH (+90 deg)!
    Ends pointing straight back out into the rolling hills, completing a crisp 180-deg turn!"""
    path = ondrive.Path()
    if not from_east:
        # Starting facing West (180 deg), center at (e1, n1 + R), clockwise -pi/2 -> -pi -> ends North (+90 deg)
        cx, cy = e1, n1 + radius
        for k in range(19):
            a = -math.pi * 0.5 - (math.pi * 0.5) * k / 18
            px = cx + radius * math.cos(a)
            py = cy + radius * math.sin(a)
            hy = wrap_pi(a - math.pi * 0.5)
            path.add_waypoint_xy(px, py, yaw=hy, speed=2.6)
        # Add 6 m straight North exit tail so MPC drives straight out without slowing early
        end_e, end_n = cx - radius, cy
        for k in range(1, 5):
            path.add_waypoint_xy(end_e, end_n + 1.5 * k, yaw=math.pi * 0.5, speed=3.0)
    else:
        # Starting facing East (0 deg), center at (e1, n1 + R), CCW -pi/2 -> 0 -> ends North (+90 deg)
        cx, cy = e1, n1 + radius
        for k in range(19):
            a = -math.pi * 0.5 + (math.pi * 0.5) * k / 18
            px = cx + radius * math.cos(a)
            py = cy + radius * math.sin(a)
            hy = wrap_pi(a + math.pi * 0.5)
            path.add_waypoint_xy(px, py, yaw=hy, speed=2.6)
        end_e, end_n = cx + radius, cy
        for k in range(1, 5):
            path.add_waypoint_xy(end_e, end_n + 1.5 * k, yaw=math.pi * 0.5, speed=3.0)
    return path


def drive_cmd_braked(machine: Machine | None, v: float, w: float, vx: float) -> None:
    """Drive with Gearbox's native active hill-hold brake when commanding zero."""
    if machine is None:
        return
    try:
        if abs(v) < COAST_MPS and abs(w) < COAST_RPS:
            machine.brake(True)
        else:
            machine.cmd_vel(v, w)
    except RuntimeError:
        pass


class FendtCollector:
    """One Fendt Vario Cargo 4X/75 + twin-tine bale spear controlled by ondrive MPC."""

    def __init__(self, idx: int, namespace: str, fork_ns: str, spawn_en: tuple[float, float]):
        self.idx = idx
        self.namespace = namespace
        self.fork_ns = fork_ns
        self.spawn_en = spawn_en
        self.machine: Machine | None = None
        self.fork_machine: Machine | None = None

        # Live World ENU state
        self.east = spawn_en[0]
        self.north = spawn_en[1]
        self.z = 0.0
        self.heading = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        # State machine:
        #   seek_bale -> goto_wait -> wait_depot -> enter_depot -> drop_pause
        #   -> reverse_out -> kturn_rev -> kturn_fwd -> seek_bale
        self.mode = "seek_bale"
        self.queue: list[int] = []
        self.target_bale: int | None = None
        self.drop_slot: int | None = None
        self.drop_slot_en: tuple[float, float] | None = None
        self.wait_target_en: tuple[float, float] | None = None
        self.carrying_payload: str | None = None
        self.delivered = 0

        self.tracker = None
        self._obs_tracker = ondrive.ObstacleTracker({"horizon_steps": 25, "step": 0.2})
        self._last_tick_t: float | None = None
        self._loader_state = ""
        self._lift_hold_until = 0.0
        self._drop_pause_until = 0.0
        self._drop_heading = -math.pi * 0.5
        self._kturn_swing_west = False
        self._kturn_deadline = 0.0
        self._wait_anchor_en: tuple[float, float] | None = None
        self._progress_en = spawn_en
        self._progress_t = 0.0
        self._replan_path_needed = True
        self._recover_until = 0.0
        self._recover_return_mode = "seek_bale"
        self._exit_clear_until = 0.0

        # Audit metrics per unload
        self.unload_audits: list[dict] = []
        self._cur_audit: dict | None = None

    @property
    def en(self) -> tuple[float, float]:
        return (self.east, self.north)

    def attach_agents(self, gb: Gearbox, timeout: float = 35.0) -> None:
        self.machine = gb.machine(self.namespace, timeout=timeout)
        self.fork_machine = gb.machine(self.fork_ns, timeout=timeout)
        self.machine.claim(hold_ms=2000, client=f"fendt_mpc/{self.namespace}")
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.refresh():
                return
            time.sleep(0.05)
        raise RuntimeError(f"no state for {self.namespace}")

    def refresh(self) -> bool:
        if self.machine is None:
            return False
        s = self.machine.state()
        if s is None:
            return False
        enu = s.world_enu
        if enu is not None:
            self.east, self.north, self.z, self.heading = enu
        else:
            self.east = self.spawn_en[0] + s.x
            self.north = self.spawn_en[1] + s.y
            self.z = s.z
            self.heading = s.heading_rad
        self.vx = s.vx
        self.vy = s.vy
        self.wz = s.wz
        return True

    def attach_carried_bale(self, prop_id: str | None) -> bool:
        """Grasp a real static USD prop (`good_bale.usdz`) directly onto the fork spear."""
        if not prop_id or self.fork_machine is None:
            return False
        try:
            st = self.fork_machine.attach(prop_id, hitch="spear_hold", teleport=True)
            if st.ok:
                self.carrying_payload = prop_id
                return True
            print(f"  [WARN] {self.fork_ns}.attach({prop_id}) refused: {st.message}", flush=True)
        except Exception as err:
            print(f"  [WARN] {self.fork_ns}.attach({prop_id}) failed: {err}", flush=True)
        return False

    def release_carried_bale(self) -> str | None:
        """Detach the carried USD prop so it drops cleanly under gravity onto the ground."""
        prop_id = self.carrying_payload
        if prop_id and self.fork_machine is not None:
            self.fork_machine.detach(prop_id)
            self.carrying_payload = None
        return prop_id

    def set_loader(self, mode: str) -> None:
        if mode == self._loader_state or self.machine is None:
            return
        self._loader_state = mode
        if mode == "approach":
            lift, tilt = 0.05, 0.04
        elif mode == "pickup_lift":
            lift, tilt = 0.50, -0.18
        elif mode == "carry":
            lift, tilt = 0.30, -0.14
        elif mode == "dropoff":
            lift, tilt = 0.07, 0.03
        else:  # cruise
            lift, tilt = 0.22, -0.05
        self.machine.set_value("loader_boom", "position", lift)
        self.machine.set_value("loader_carrier", "position", tilt)

    def stop_braked(self) -> None:
        drive_cmd_braked(self.machine, 0.0, 0.0, self.vx)

    def install_path(self, path: ondrive.Path, vmax: float, allow_reverse: bool = False, lookahead: float = 3.8) -> None:
        self.tracker = build_mpc_tracker(vmax=vmax, allow_reverse=allow_reverse, lookahead=lookahead)
        self.tracker.set_path(path)
        self._last_tick_t = None
        self._replan_path_needed = False

    def tick_mpc(
        self,
        sim_t: float,
        obstacles_enr: list[tuple[int, float, float, float]],
        allow_reverse: bool = False,
    ) -> tuple[float, float, bool]:
        """Run one closed-loop ondrive MPC tick with obstacle avoidance."""
        if self.tracker is None:
            self.stop_braked()
            return 0.0, 0.0, False

        world = ondrive.World()
        if obstacles_enr:
            self._obs_tracker.update(sim_t, obstacles_enr)
            self._obs_tracker.fill(world)

        st = ondrive.RobotState(
            pose=((self.east, self.north, 0.0), self.heading),
            velocity=(self.vx, self.wz, self.vy),
            allow_move=True,
            allow_reverse=allow_reverse,
        )
        dt = max(0.01, min(0.15, sim_t - self._last_tick_t)) if self._last_tick_t is not None else TICK_DT
        self._last_tick_t = sim_t
        cmd = self.tracker.tick(st, dt, world)
        v = float(cmd.linear_velocity) if cmd.valid else 0.0
        w = float(cmd.angular_velocity) if cmd.valid else 0.0
        drive_cmd_braked(self.machine, v, w, self.vx)
        return v, w, bool(self.tracker.is_path_completed())


class SceneWatch:
    def __init__(self, gb: Gearbox):
        self._events = gb.events()
        self.poses_en: dict[int, tuple[float, float, float]] = {}  # bid -> (east, north, top_y)
        self._harvested: set[int] = set()

    def poll(self) -> None:
        for ev in self._events.poll():
            raw = str(ev.get("bale_id") or "")
            bale_id = int(raw) if raw.isdigit() else bale_id_from(ev.get("id"))
            if bale_id is None:
                continue
            if ev["kind"] == "pose":
                # Gearbox pose event: x=North, z=East
                self.poses_en[bale_id] = (ev["z"], ev["x"], ev["top_y"])
            elif ev["kind"] == "harvested":
                self._harvested.add(bale_id)

    def drain_harvested(self) -> set[int]:
        self.poll()
        out = set(self._harvested)
        self._harvested.clear()
        return out


# ---------------------------------------------------------------------------
# Terrain Visual Overlays (World ENU)
# ---------------------------------------------------------------------------
def draw_depot_square(gb: Gearbox) -> None:
    """Draw the SE Corner Unload Square (East 62..96, North -96..-83) clearly."""
    e0, e1, n0, n1 = SQUARE_E_MIN, SQUARE_E_MAX, SQUARE_N_MIN, SQUARE_N_MAX
    outer = [(e0, n0, 0.08), (e1, n0, 0.08), (e1, n1, 0.08), (e0, n1, 0.08)]
    gb.draw.lines(
        "bale/zone", "depot_bay", outer,
        loop=True, style="plain", dashed=True, dash=1.2,
        color="#f5c542", width=0.26, alpha=0.88, glow=0.55, drape=True,
    )
    inner = [(e0 + 1.0, n0 + 1.0, 0.07), (e1 - 1.0, n0 + 1.0, 0.07), (e1 - 1.0, n1 - 1.0, 0.07), (e0 + 1.0, n1 - 1.0, 0.07)]
    gb.draw.lines(
        "bale/zone", "depot_inner", inner,
        loop=True, style="plain", color="#74d64c",
        width=0.14, alpha=0.55, glow=0.30, drape=True,
    )


def draw_field_perimeter(gb: Gearbox, half: float) -> None:
    pts = [(-half, -half, 0.08), (half, -half, 0.08), (half, half, 0.08), (-half, half, 0.08)]
    gb.draw.lines(
        "bale/zone", "field_bounds", pts,
        loop=True, style="plain", dashed=True, dash=3.0,
        color="#d8e8f2", width=0.16, alpha=0.35, glow=0.15, drape=True,
    )


def draw_nw_avoid_zone(gb: Gearbox, active: bool) -> None:
    if not active:
        gb.draw.clear("bale/avoid")
        return
    e0, e1, n0, n1 = AVOID_NW_E_MIN, AVOID_NW_E_MAX, AVOID_NW_N_MIN, AVOID_NW_N_MAX
    border = [(e0, n0, 0.12), (e1, n0, 0.12), (e1, n1, 0.12), (e0, n1, 0.12)]
    gb.draw.lines(
        "bale/avoid", "nw_border", border,
        loop=True, style="plain", dashed=True, dash=2.0,
        color="#ff5247", width=0.34, alpha=0.90, glow=0.72, drape=True,
    )
    hatch: list[list[tuple[float, float, float]]] = []
    for k in range(1, 5):
        u = k / 5.0
        hatch.append([(e0, n0 + u * (n1 - n0), 0.10), (e0 + u * (e1 - e0), n0, 0.10)])
        hatch.append([(e0 + u * (e1 - e0), n1, 0.10), (e1, n0 + u * (n1 - n0), 0.10)])
    gb.draw.lines(
        "bale/avoid", "nw_hatch", strips=hatch,
        style="plain", dashed=True, dash=2.4,
        color="#ff5247", width=0.14, alpha=0.38, glow=0.25, drape=True,
    )


def draw_fleet_plans(
    gb: Gearbox,
    robots: list[FendtCollector],
    bale_en: dict[int, tuple[float, float]],
    visited: set[int],
    excluded: set[int],
) -> None:
    for r in robots:
        col = ROBOT_COLORS[r.idx % len(ROBOT_COLORS)]
        # Draw live MPC predicted horizon ribbon (crisp short glowing forecast!)
        if r.tracker is not None and r.mode not in ("wait_depot", "drop_pause", "done"):
            pred = r.tracker.predicted_trajectory()
            if len(pred) >= 2:
                gb.draw.lines(
                    "bale/mpc", f"h{r.idx}", [(p[0], p[1], 0.22) for p in pred],
                    loop=False, style="plain", color=col, width=0.20, alpha=0.85, glow=0.65, drape=True,
                )
            else:
                gb.draw.delete("bale/mpc", f"h{r.idx}")
        else:
            gb.draw.delete("bale/mpc", f"h{r.idx}")

        # Draw Hungarian queue chain
        pts: list[tuple[float, float, float]] = [(r.east, r.north, 0.14)]
        if r.mode == "goto_wait" and r.wait_target_en is not None:
            pts.append((r.wait_target_en[0], r.wait_target_en[1], 0.14))
        elif r.mode == "enter_depot" and r.drop_slot_en is not None:
            pts.append((r.drop_slot_en[0], DROP_STOP_N, 0.14))
        chain_ids: list[int] = []
        if r.mode == "seek_bale" and r.target_bale is not None and r.target_bale not in visited:
            chain_ids.append(r.target_bale)
        for bid in r.queue:
            if bid not in visited and bid not in excluded and bid not in chain_ids:
                chain_ids.append(bid)
        for bid in chain_ids[:5]:
            if bid in bale_en:
                be, bn = bale_en[bid]
                pts.append((be, bn, 0.14))

        if len(pts) >= 2:
            gb.draw.lines(
                "bale/routes", f"r{r.idx}", pts,
                loop=False, style="plain", dashed=True, dash=1.8,
                color=col, width=0.14, alpha=0.58, glow=0.28, drape=True,
            )
        else:
            gb.draw.delete("bale/routes", f"r{r.idx}")

        if r.mode == "seek_bale" and r.target_bale is not None and r.target_bale in bale_en:
            be, bn = bale_en[r.target_bale]
            ring = [
                (be + 1.35 * math.cos(2.0 * math.pi * k / 28), bn + 1.35 * math.sin(2.0 * math.pi * k / 28), 0.10)
                for k in range(28)
            ]
            gb.draw.lines(
                "bale/targets", f"r{r.idx}", ring,
                loop=True, style="plain", color=col,
                width=0.18, alpha=0.88, glow=0.55, drape=True,
            )
        else:
            gb.draw.delete("bale/targets", f"r{r.idx}")


# ---------------------------------------------------------------------------
# Continuous 2m40s (160 s) C1 Drone Camera Choreography
# ---------------------------------------------------------------------------
def build_camera_script(total_s: float = 175.0) -> list[tuple[float, str]]:
    """Continuous C1 moving drone-camera path across 175 s (2m55s), synced to the
    verified ondrive MPC choreography: never static, always tracking moving tractors,
    highlighting spearing, straight corner entry, reversing completely outside the
    square, true 180-deg K-turns outside the square, waiting queues, and NW replan."""
    raw_views: list[tuple[float, str]] = [
        # Act 1 (0-12 s): Sweeping high aerial reveal of the huge 200x200 m rolling hilly field & 3 Fendts
        (0.0,   "look fendt2 above=3.0 bearing=140 pitch=34 distance=124.0 compass=1"),
        (6.0,   "look fendt1 above=2.4 bearing=184 pitch=25 distance=56.0 compass=1"),

        # Act 2 (12-30 s): Close low dynamic orbit on fendt1 carrying its speared round bale over the rolling hills
        (12.5,  "look fendt1 above=1.5 bearing=228 pitch=15 distance=14.0 compass=1"),
        (19.5,  "look fendt1 above=1.4 bearing=145 pitch=12 distance=10.5 compass=1"),
        (27.0,  "look fendt3 above=1.9 bearing=76 pitch=18 distance=22.0 compass=1"),

        # Act 3 (30-63 s): SE CORNER UNLOAD CHOREOGRAPHY on fendt3 (drop 43.7s -> reverse out -> 180 K-turn 50-61s!)
        # Shows fendt1 & fendt2 parked rock-solid waiting outside while fendt3 clears the square & K-turns!
        (35.0,  "look fendt3 above=2.0 bearing=18 pitch=20 distance=24.0 compass=1"),
        (43.5,  "look fendt3 above=2.1 bearing=318 pitch=22 distance=24.0 compass=1"),
        (51.5,  "look fendt3 above=2.3 bearing=255 pitch=24 distance=32.0 compass=1"),
        (59.5,  "look fendt3 above=2.4 bearing=195 pitch=24 distance=36.0 compass=1"),

        # Act 4 (63-84 s): Pull up high over the huge field as t=64s NW Wet-Ground Avoidance fires & MPC routes replan!
        (66.5,  "look fendt1 above=3.2 bearing=152 pitch=32 distance=88.0 compass=1"),
        (74.5,  "look fendt1 above=3.6 bearing=108 pitch=37 distance=124.0 compass=1"),
        (82.5,  "look fendt1 above=2.2 bearing=62 pitch=21 distance=28.0 compass=1"),

        # Act 5 (84-114 s): Close-up on fendt1 dropping bale #1, reversing out & 180 K-turn -> spearing bale #26!
        (90.5,  "look fendt1 above=2.0 bearing=5 pitch=20 distance=24.0 compass=1"),
        (98.5,  "look fendt1 above=2.2 bearing=305 pitch=22 distance=28.0 compass=1"),
        (106.5, "look fendt1 above=1.5 bearing=235 pitch=14 distance=13.0 compass=1"),
        (113.5, "look fendt1 above=1.4 bearing=160 pitch=13 distance=11.5 compass=1"),

        # Act 6 (114-150 s): Sweep back to SE Corner bay tracking fendt2 dropping bale #2 (125s), reversing & K-turning!
        (121.5, "look fendt2 above=1.9 bearing=95 pitch=19 distance=22.0 compass=1"),
        (129.5, "look fendt2 above=2.1 bearing=32 pitch=21 distance=26.0 compass=1"),
        (137.5, "look fendt2 above=2.3 bearing=328 pitch=23 distance=32.0 compass=1"),
        (146.0, "look fendt3 above=2.4 bearing=265 pitch=23 distance=34.0 compass=1"),

        # Act 7 (150-175 s): Bale #3 stacked at SE Corner + grand soaring panoramic drone finale across 360x360 m hills!
        (154.5, "look fendt3 above=2.4 bearing=205 pitch=24 distance=40.0 compass=1"),
        (162.5, "look fendt3 above=3.2 bearing=145 pitch=31 distance=84.0 compass=1"),
        (169.0, "look fendt2 above=3.6 bearing=85 pitch=35 distance=122.0 compass=1"),
        (175.0, "look fendt2 above=4.0 bearing=25 pitch=38 distance=148.0 compass=1"),
    ]
    if total_s != 175.0 and total_s > 25.0:
        scale = total_s / 175.0
        return [(round(t * scale, 2), v) for t, v in raw_views]
    return raw_views


def camera_args_from_view(view: str) -> list[str]:
    words = view.split()
    args = [words[0]] + [w for w in words[1:] if "=" not in w]
    for word in words[1:]:
        if "=" in word:
            k, v = word.split("=", 1)
            args += ["--compass"] if k == "compass" else [f"--{k}", v]
    return args


def escape_drawtext(text: str) -> str:
    return (
        text.replace("\\", "\\\\")
        .replace("'", "\u2019")
        .replace(":", "\\:")
        .replace(",", "\\,")
        .replace(";", "\\;")
        .replace("%", "\\%")
    )


def find_fonts() -> tuple[str, str]:
    def _pick(candidates: tuple[str, ...]) -> str:
        for pat in candidates:
            matches = sorted(glob.glob(pat))
            if matches:
                return matches[-1]
        for fam in ("IBM Plex Sans:Bold", "DejaVu Sans:Bold", "DejaVu Sans"):
            r = subprocess.run(["fc-match", "-f", "%{file}", fam], capture_output=True, text=True)
            if r.stdout.strip() and Path(r.stdout.strip()).is_file():
                return r.stdout.strip()
        return "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    bold = _pick(("/nix/store/*-eva-*/share/fonts/ibm-plex/opentype/IBMPlexSans-Bold.otf",))
    reg = _pick(("/nix/store/*-eva-*/share/fonts/ibm-plex/opentype/IBMPlexSans-Regular.otf",))
    return bold, reg


def render_card_png(out_png: Path, width: int, accent: str, title: str, subtitle: str, fb: str, fr: str) -> None:
    h, r = 94, 10
    vf = ",".join([
        "format=rgba",
        f"drawbox=x=0:y=0:w={width}:h={h}:color=#0b1118@0.76:t=fill",
        f"drawbox=x=0:y=0:w=6:h={h}:color={accent}@0.96:t=fill",
        f"drawbox=x=0:y=0:w={width}:h={h}:color=white@0.16:t=1",
        f"drawtext=fontfile={fb}:text='{escape_drawtext(title)}':x=26:y=16:fontsize=28:fontcolor=white:shadowcolor=black@0.45:shadowx=0:shadowy=1",
        f"drawtext=fontfile={fr}:text='{escape_drawtext(subtitle)}':x=26:y=55:fontsize=19:fontcolor=#e2ebf5:shadowcolor=black@0.45:shadowx=0:shadowy=1",
        f"geq=r='r(X,Y)':g='g(X,Y)':b='b(X,Y)':a='if(gt(hypot(max(0,max({r}-X,X-(W-{r + 1}))),max(0,max({r}-Y,Y-(H-{r + 1})))),{r}),0,alpha(X,Y))'",
    ])
    subprocess.run(
        ["ffmpeg", "-y", "-v", "error", "-f", "lavfi", "-i", f"color=c=black@0.0:s={width}x{h}:d=1", "-vf", vf, "-frames:v", "1", str(out_png)],
        check=True,
    )


def polish_video(raw: Path, out: Path, n_tractors: int, n_bales: int, field_m: float) -> None:
    dur = video_duration(raw) or 160.0
    fb, fr = find_fonts()
    cards = [
        (1.0, min(14.0, dur - 2.0), 650, "#74d64c", "MULTI-ROBOT BALE COLLECTION",
         f"{n_tractors} Fendt Cargo 4X/75 tractors across a {field_m:.0f} x {field_m:.0f} m hilly field"),
        (16.0, min(30.0, dur - 2.0), 625, "#f5c542", "FRONT-LOADER SPEAR AND LIFT",
         "Lower, impale on twin steel tines, lift and haul over rolling hills"),
        (33.0, min(58.0, dur - 2.0), 675, "#4aa8ff", "SE CORNER DEPOT: QUEUE AND 180 TURN",
         "One tractor at a time: drop, reverse clear, 180 K-turn outside bay"),
        (63.5, min(82.0, dur - 2.0), 650, "#ff5247", "AVOID NW WET GROUND",
         "Operator instruction triggers live Hungarian queue replanning"),
        (86.0, min(110.0, dur - 2.0), 640, "#54df72", "ONDRIVE MPC OBSTACLE AVOIDANCE",
         "Closed-loop Ackermann MPC steering with live horizon forecasts"),
        (max(138.0, dur - 18.0), max(140.0, dur - 1.5), 625, "#74d64c", "LARGE-SCALE HILLY HARVEST OPS",
         f"{n_bales} round hay bales, rolling terrain and ondrive MPC"),
    ]
    cards = [c for c in cards if c[1] > c[0] + 1.5]
    with tempfile.TemporaryDirectory(prefix="bale_cards_") as td:
        tmp = Path(td)
        inputs: list[str] = ["-i", str(raw)]
        fc: list[str] = []
        cur = "[0:v]"
        for idx, (a, b, cw, acc, title, sub) in enumerate(cards, start=1):
            png = tmp / f"card_{idx}.png"
            render_card_png(png, cw, acc, title, sub, fb, fr)
            span = max(1.0, b - a)
            inputs += ["-loop", "1", "-t", f"{span:.2f}", "-i", str(png)]
            fc.append(
                f"[{idx}:v]format=rgba,fade=t=in:st=0:d=0.45:alpha=1,"
                f"fade=t=out:st={max(0.0, span - 0.45):.2f}:d=0.45:alpha=1,"
                f"setpts=PTS+{a:.2f}/TB[c{idx}]"
            )
            nxt = f"[v{idx}]"
            fc.append(f"{cur}[c{idx}]overlay=x=54:y=44:eof_action=pass:enable='between(t,{a:.2f},{b:.2f})'{nxt}")
            cur = nxt
        fade_out = max(0.0, dur - 1.6)
        fc.append(f"{cur}fade=t=in:st=0:d=0.8,fade=t=out:st={fade_out:.3f}:d=1.6,format=yuv420p[vout]")
        subprocess.run(
            [
                "ffmpeg", "-y", "-v", "error", *inputs,
                "-filter_complex", ";".join(fc), "-map", "[vout]",
                "-c:v", "libx264", "-preset", "slow", "-tune", "film", "-crf", "17",
                "-movflags", "+faststart", str(out),
            ],
            check=True,
        )


def generate_structured_bales_en(n_bales: int, field_m: float, seed: int) -> list[tuple[float, float]]:
    """Scatter bales in World ENU (East, North) across the 200 x 200 m field,
    guaranteeing bales in NW wet-ground zone + near midfield, while keeping the
    central spawn ring and the entire SE Corner Unload + K-turn + waiting apron clear."""
    rng = random.Random(seed)
    half = field_m * 0.5 - 6.0
    placed: list[tuple[float, float]] = []
    min_dist = 16.5

    def _in_reserved(e: float, n: float) -> bool:
        if math.hypot(e, n) < 22.0:
            return True
        # Reserve SE Corner Unload Square + Reverse/K-turn apron + Waiting apron!
        if 48.0 <= e <= 105.0 and -105.0 <= n <= -32.0:
            return True
        return False

    def _try_place(e_lo: float, e_hi: float, n_lo: float, n_hi: float, count: int) -> None:
        got = 0
        for _ in range(count * 80):
            if got >= count:
                break
            be = rng.uniform(e_lo, e_hi)
            bn = rng.uniform(n_lo, n_hi)
            if _in_reserved(be, bn):
                continue
            if any(math.hypot(be - oe, bn - on) < min_dist for oe, on in placed):
                continue
            placed.append((be, bn))
            got += 1

    # 1. Guaranteed NW wet-ground bales for the mid-mission avoidance replan
    n_nw = min(4, max(2, n_bales // 6))
    _try_place(max(-half, AVOID_NW_E_MIN + 8.0), AVOID_NW_E_MAX - 8.0, AVOID_NW_N_MIN + 8.0, min(half, AVOID_NW_N_MAX - 8.0), n_nw)

    # 2. Guaranteed near-midfield bales so all 3 Fendts spear quickly at the start
    near_quads = [(14.0, 42.0, 20.0, 42.0), (14.0, 40.0, -34.0, -16.0), (-42.0, -14.0, 18.0, 42.0)]
    for e0, e1, n0, n1 in near_quads:
        if len(placed) < n_bales:
            _try_place(e0, e1, n0, n1, 1)

    # 3. Fill remaining bales across the entire 200 x 200 m rolling hilly field
    _try_place(-half, half, -half, half, n_bales - len(placed))
    return placed


# ---------------------------------------------------------------------------
# Strict Quantitative Telemetry Self-Audit Grader
# ---------------------------------------------------------------------------
def audit_telemetry(
    samples: list[dict],
    robots: list[FendtCollector],
    out_json: Path | None = None,
) -> dict:
    """Strictly audit every single physical & behavioral invariant from 10 Hz telemetry."""
    by_t: dict[float, list[dict]] = {}
    for s in samples:
        by_t.setdefault(round(s["t"], 1), []).append(s)

    min_inter_tractor = math.inf
    max_in_square = 0
    max_lat_slip = 0.0
    max_wait_drift = 0.0
    kturn_square_violations = 0
    min_kturn_north = math.inf
    min_kturn_spear_north = math.inf

    wait_start_pos: dict[int, tuple[float, float]] = {}
    for t_key, group in sorted(by_t.items()):
        in_sq_ids: set[int] = set()
        for i, a in enumerate(group):
            rid = a["id"]
            if a["mode"] == "wait_depot":
                if abs(a["vx"]) < 0.25:
                    if rid not in wait_start_pos:
                        wait_start_pos[rid] = (a["e"], a["n"])
                    else:
                        w0 = wait_start_pos[rid]
                        max_wait_drift = max(max_wait_drift, math.hypot(a["e"] - w0[0], a["n"] - w0[1]))
            else:
                wait_start_pos.pop(rid, None)

            if SQUARE_E_MIN - 2.0 <= a["e"] <= SQUARE_E_MAX + 2.0 and a["n"] <= SQUARE_N_MAX + 1.0:
                in_sq_ids.add(rid)

            if abs(a["vx"]) > 0.6:
                max_lat_slip = max(max_lat_slip, abs(a["vy"]))

            if a["mode"] in ("kturn_rev", "kturn_fwd"):
                # Front bale spear sits ~3.6 m ahead along heading
                spear_n = a["n"] + 3.6 * math.sin(a["h"])
                min_kturn_north = min(min_kturn_north, a["n"])
                min_kturn_spear_north = min(min_kturn_spear_north, spear_n)
                if a["n"] <= SQUARE_N_MAX or spear_n <= SQUARE_N_MAX:
                    kturn_square_violations += 1

            for b in group[i + 1:]:
                if a["id"] == b["id"]:
                    continue
                d = math.hypot(a["e"] - b["e"], a["n"] - b["n"])
                min_inter_tractor = min(min_inter_tractor, d)
        max_in_square = max(max_in_square, len(in_sq_ids))

    # Compute max continuous stuck duration while in any active driving mode
    max_stuck_s = 0.0
    for r in robots:
        rs = [s for s in samples if s["id"] == r.idx]
        anchor = None
        anchor_t = 0.0
        for s in rs:
            if s["mode"] in ("seek_bale", "goto_wait", "enter_depot", "reverse_out", "kturn_rev", "kturn_fwd"):
                if anchor is None or math.hypot(s["e"] - anchor[0], s["n"] - anchor[1]) >= 0.5:
                    anchor = (s["e"], s["n"])
                    anchor_t = s["t"]
                else:
                    max_stuck_s = max(max_stuck_s, s["t"] - anchor_t)
            else:
                anchor = None

    all_unloads = [u for r in robots for u in r.unload_audits]
    max_180_err_deg = max((u["turn_err_deg"] for u in all_unloads if "turn_err_deg" in u), default=0.0)
    total_delivered = sum(r.delivered for r in robots)

    checks = {
        "mutex_max_in_square_le_1": max_in_square <= 1,
        "kturn_strictly_outside_square": kturn_square_violations == 0,
        "true_180_turn_err_le_22deg": max_180_err_deg <= 22.0,
        "wait_drift_le_1_5m": max_wait_drift <= 1.5,
        "max_stuck_le_5s": max_stuck_s <= 5.0,
        "no_tractor_collisions_ge_4m": min_inter_tractor >= 4.0,
        "delivered_ge_4": total_delivered >= 4,
    }
    report = {
        "passed": all(checks.values()),
        "checks": checks,
        "metrics": {
            "total_delivered": total_delivered,
            "per_tractor": {r.namespace: r.delivered for r in robots},
            "max_in_square": max_in_square,
            "min_inter_tractor_m": round(min_inter_tractor, 2) if math.isfinite(min_inter_tractor) else None,
            "max_wait_drift_m": round(max_wait_drift, 2),
            "max_stuck_s": round(max_stuck_s, 2),
            "max_lat_slip_mps": round(max_lat_slip, 2),
            "kturn_square_violations": kturn_square_violations,
            "min_kturn_axle_north": round(min_kturn_north, 2) if math.isfinite(min_kturn_north) else None,
            "min_kturn_spear_north": round(min_kturn_spear_north, 2) if math.isfinite(min_kturn_spear_north) else None,
            "max_180_turn_err_deg": round(max_180_err_deg, 1),
            "unloads": all_unloads,
        },
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps({"report": report, "samples": samples}, indent=2))
    print("\n================ SELF-AUDIT REPORT ================", flush=True)
    print(json.dumps(report, indent=2), flush=True)
    print("===================================================\n", flush=True)
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description="Large Hilly-Field Multi-Fendt Bale Collection with ondrive MPC")
    ap.add_argument("--instance", default="fendt-bales", help="Gearbox instance name")
    ap.add_argument("--tractors", type=int, default=3, help="Number of Fendt Cargo 4X/75 tractors (default: 3)")
    ap.add_argument("--bales", type=int, default=28, help="Number of round hay bales (default: 28)")
    ap.add_argument("--field", type=float, default=200.0, help="Bale scatter field size in metres (default: 200)")
    ap.add_argument("--seed", type=int, default=42, help="Random seed")
    ap.add_argument("--duration", type=float, default=175.0, help="Simulation duration in seconds (default: 175)")
    ap.add_argument("--headless", metavar="WxH", help="Launch offscreen headless (e.g. 1920x1080)")
    ap.add_argument("--record", type=Path, help="Record polished MP4 video to this path")
    ap.add_argument("--audit-out", type=Path, default=Path(".work/fendt_bale_audit.json"), help="Telemetry & audit JSON path")
    ap.add_argument("--shutter", type=int, default=2, help="Recording shutter frames (default: 2)")
    ap.add_argument("--repolish", type=Path, help="Re-burn overlays onto existing raw MP4")
    ap.add_argument("--attach-existing", action="store_true", help="Attach to an already-running instance")
    ap.add_argument("--keep", action="store_true", help="Keep instance running after exit")
    args = ap.parse_args()

    if args.repolish:
        if not args.record:
            raise SystemExit("--repolish requires --record <out.mp4>")
        polish_video(args.repolish, args.record, args.tractors, args.bales, args.field)
        dur = video_duration(args.record)
        size_mb = args.record.stat().st_size / (1024 * 1024)
        print(f"[bales] repolished: {args.record} ({dur:.1f} s, {size_mb:.1f} MiB)", flush=True)
        return

    env = ensure_vulkan_env(os.environ)
    env["GEARBOX_INSTANCE"] = args.instance
    os.environ.update(env)
    launched = False

    try:
        if not args.attach_existing:
            run_cmd = [GB, "run", "--name", args.instance, "--ephemeral", "--detach"]
            if args.headless:
                run_cmd += ["--headless", args.headless]
            print(f"[bales] launching `{args.instance}`" + (f" headless {args.headless}" if args.headless else " (windowed)"), flush=True)
            subprocess.run(run_cmd, env=env, check=True)
            launched = True
            gb_run(env, "instance", "wait", "--timeout", "45", timeout=50.0)

        gb = Gearbox(instance=args.instance)
        gb.wait_ready()

        print("[bales] applying vast 360 x 360 m rolling hilly harvested-wheat terrain...", flush=True)
        st_f = gb.set_fields(large_hilly_field_layout())
        if not st_f.ok:
            raise RuntimeError(f"set_fields failed: {st_f.message}")
        time.sleep(0.5)

        # Spawn 3 Fendt Cargo 4X/75 tractors in a central ring facing outward in World ENU
        ring_r = 14.0
        robots: list[FendtCollector] = []
        for i in range(args.tractors):
            heading = (2.0 * math.pi * i) / max(1, args.tractors) + math.pi * 0.25
            se = ring_r * math.cos(heading)
            sn = ring_r * math.sin(heading)
            fe = se + 4.8 * math.cos(heading)
            fn = sn + 4.8 * math.sin(heading)
            t_ns = f"fendt{i + 1}"
            f_ns = f"fork{i + 1}"
            st1 = gb.load_machine_enu(
                t_ns, FENDT_USD, east=se, north=sn, heading_deg=math.degrees(heading),
                variants=[("/robot", "frontLoader", "cargo4x75")],
            )
            st2 = gb.load_machine_enu(f_ns, FORK_USD, east=fe, north=fn, heading_deg=math.degrees(heading))
            if not st1.ok or not st2.ok:
                raise RuntimeError(f"spawn failed: {st1.message} / {st2.message}")
            robots.append(FendtCollector(i, t_ns, f_ns, (se, sn)))
            time.sleep(0.15)

        gb.play()
        for r in robots:
            r.attach_agents(gb, timeout=35.0)
        time.sleep(0.8)

        print("[bales] attaching twin-tine steel bale spears to Fendt Cargo 4X/75 front loaders...", flush=True)
        for r in robots:
            st_att = r.machine.attach(r.fork_ns, hitch="front_loader_tool", teleport=True)
            if not st_att.ok:
                raise RuntimeError(f"attach {r.fork_ns} -> {r.namespace}: {st_att.message}")
            r.set_loader("cruise")

        # SE Corner Unload Square stack slots (East 66..93.5 along far South back edge North=-93.5)
        n_bales = args.bales
        depot_slots_en: list[tuple[float, float]] = []
        for slot_idx in range(n_bales):
            col_i = slot_idx % 11
            row_i = slot_idx // 11
            se = 66.0 + col_i * 2.6
            sn = STACK_ROW_N + row_i * 2.5
            depot_slots_en.append((se, sn))
        draw_depot_square(gb)
        draw_field_perimeter(gb, args.field * 0.5)

        # Scatter high-detail round hay bales as native graspable USD props (no dummy payload agents!)
        scatter_en = generate_structured_bales_en(n_bales, args.field, args.seed)
        rng_yaw = random.Random(args.seed + 7)
        run_nonce = f"mbc_mpc_{int(time.time())}"
        bale_runtime_ids = {i: f"hay_{i}_{run_nonce}" for i in range(len(scatter_en))}
        watch = SceneWatch(gb)
        print(f"[bales] scattering {len(scatter_en)} native graspable round hay bales across {args.field:.0f} x {args.field:.0f} m hilly field...", flush=True)
        for i, (be, bn) in enumerate(scatter_en):
            gb.load_enu(bale_runtime_ids[i], BALE_USD, east=be, north=bn, heading_deg=rng_yaw.uniform(0.0, 360.0), nonce=run_nonce)
            time.sleep(0.05)

        t_wait = time.time()
        while len(watch.poses_en) < len(scatter_en) and time.time() - t_wait < 25.0:
            watch.poll()
            time.sleep(0.1)
        bale_en: dict[int, tuple[float, float]] = {bid: (p[0], p[1]) for bid, p in watch.poses_en.items()}
        if len(bale_en) < len(scatter_en):
            by_id = {o.get("id"): o for o in gb.list("prop")}
            for i in range(len(scatter_en)):
                o = by_id.get(bale_runtime_ids[i])
                if i not in bale_en and o is not None:
                    bale_en[i] = (o["z"], o["x"])
        n_targets = len(bale_en)
        print(f"[bales] settled {n_targets}/{len(scatter_en)} bales across the rolling hills", flush=True)

        gb.play()
        time.sleep(0.4)
        for r in robots:
            r.refresh()

        visited: set[int] = set()
        excluded: set[int] = set()
        stacked_bales_en: list[tuple[float, float]] = []
        avoid_fired = False

        def replan_hungarian(reason: str) -> None:
            avail = {bid: pos for bid, pos in bale_en.items() if bid not in visited and bid not in excluded}
            r_en = {r.idx: r.en for r in robots}
            queues = assign_bales_hungarian(r_en, avail, excluded)
            print(f"\n[bales] === HUNGARIAN REPLAN ({reason}) | remaining={len(avail)} ===", flush=True)
            for r in robots:
                q = queues.get(r.idx, [])
                r.queue = list(q)
                if r.mode == "seek_bale":
                    if r.target_bale is None or r.target_bale in visited or r.target_bale in excluded or (q and r.target_bale != q[0]):
                        r.target_bale = r.queue.pop(0) if r.queue else None
                        r._replan_path_needed = True
                    elif r.queue and r.queue[0] == r.target_bale:
                        r.queue.pop(0)
                elif r.mode == "done" and r.queue:
                    r.mode = "seek_bale"
                    r.target_bale = r.queue.pop(0)
                    r._replan_path_needed = True
                print(f"  {r.namespace}: target={r.target_bale} queue={r.queue[:6]}", flush=True)

        replan_hungarian("INITIAL")
        draw_fleet_plans(gb, robots, bale_en, visited, excluded)

        # Stage continuous C1 drone camera path
        cam_views = build_camera_script(total_s=args.duration)
        gb_run(env, "instance", "camera", *camera_args_from_view(cam_views[0][1]))
        plan_file = Path(tempfile.gettempdir()) / f"{args.instance}_camera.path"
        plan_file.write_text("".join(f"{at:.2f} {v}\n" for at, v in cam_views))

        raw_video: Path | None = None
        if args.record:
            args.record.parent.mkdir(parents=True, exist_ok=True)
            raw_video = args.record.with_name(args.record.stem + "_raw.mp4")
            raw_video.unlink(missing_ok=True)
            print(f"[bales] recording -> {raw_video} (shutter={args.shutter})", flush=True)
            gb_run(env, "instance", "record", "start", "--shutter", str(args.shutter), str(raw_video), timeout=30.0)
            time.sleep(0.25)

        gb_run(env, "instance", "camera", "path", str(plan_file))

        next_stack_slot = 0
        total_stacked = 0
        depot_owner: int | None = None
        depot_queue: list[int] = []
        t0 = gb.clock().world_s
        last_draw_t = -99.0
        last_status_t = -99.0
        last_sample_t = -99.0
        telemetry_samples: list[dict] = []

        def on_bale_picked(bale_id: int, picker: FendtCollector | None, sim_t: float) -> None:
            if bale_id not in bale_en or bale_id in visited:
                return
            visited.add(bale_id)
            for r in robots:
                if bale_id in r.queue:
                    r.queue.remove(bale_id)
            if picker is None:
                be, bn = bale_en[bale_id]
                cands = [r for r in robots if r.mode == "seek_bale"]
                if cands:
                    picker = min(cands, key=lambda r: math.hypot(r.east - be, r.north - bn))
            if picker is not None and picker.mode == "seek_bale":
                picker.target_bale = None
                prop_id = bale_runtime_ids[bale_id]
                attached = picker.attach_carried_bale(prop_id)
                picker.wait_target_en = WAIT_SPOTS_EN[picker.idx % len(WAIT_SPOTS_EN)]
                picker.mode = "goto_wait"
                picker._lift_hold_until = sim_t + 3.0
                picker._replan_path_needed = True
                picker.set_loader("pickup_lift")
                print(
                    f"  [t={sim_t - t0:5.1f}s] {picker.namespace} SPEARED native prop `{prop_id}` "
                    f"(on_spear={attached}) -> MPC route to SE Corner waiting line",
                    flush=True,
                )

        def build_obstacles_for(r: FendtCollector) -> list[tuple[int, float, float, float]]:
            """Build live World obstacle list for tractor r:
            - Other tractors (radius 2.6 m) so MPC smoothly detours around peers!
            - Stacked bales in SE corner (radius 1.1 m) when not actively dropping
            - Non-target field bales (radius 1.0 m) within 35 m so MPC never clips them!"""
            obs: list[tuple[int, float, float, float]] = []
            for o in robots:
                if o.idx == r.idx:
                    continue
                if math.hypot(o.east - r.east, o.north - r.north) < 45.0:
                    obs.append((1000 + o.idx, o.east, o.north, 2.7))
            if r.mode not in ("enter_depot", "reverse_out"):
                for si, (se, sn) in enumerate(stacked_bales_en):
                    if math.hypot(se - r.east, sn - r.north) < 30.0:
                        obs.append((2000 + si, se, sn, 1.15))
            if r.mode in ("seek_bale", "goto_wait"):
                # Keep non-owner tractors outside the SE Corner Unload Square!
                for sq_i, sq_e in enumerate((66.0, 74.0, 82.0, 90.0)):
                    if math.hypot(sq_e - r.east, -89.0 - r.north) < 35.0:
                        obs.append((4000 + sq_i, sq_e, -89.0, 6.5))
                for bid, (be, bn) in bale_en.items():
                    if bid in visited or bid == r.target_bale:
                        continue
                    if math.hypot(be - r.east, bn - r.north) < 28.0:
                        obs.append((3000 + bid, be, bn, 1.05))
            return obs

        print(f"\n=== ONDRIVE MPC HILLY MULTI-BALE COLLECTION: {len(robots)} Fendts, {n_targets} bales, {args.duration:.0f}s ===\n", flush=True)
        while True:
            wall0 = time.time()
            clk = gb.clock()
            if clk.paused:
                gb.play()
            sim_t = clk.world_s
            elapsed = sim_t - t0
            if elapsed >= args.duration:
                break

            if not avoid_fired and elapsed >= INSTRUCTION_SIM_S:
                avoid_fired = True
                excluded = {bid for bid, (be, bn) in bale_en.items() if bid not in visited and in_nw_avoid_zone_en(be, bn)}
                draw_nw_avoid_zone(gb, True)
                print(
                    f"\n  [t={elapsed:5.1f}s] OPERATOR INSTRUCTION: "
                    f"'Avoid NW wet ground - replan!' (excluding {len(excluded)} NW bales: {sorted(excluded)})",
                    flush=True,
                )
                replan_hungarian("OPERATOR AVOID NW WET GROUND")
                draw_fleet_plans(gb, robots, bale_en, visited, excluded)

            for bid in watch.drain_harvested():
                owner = next((r for r in robots if r.mode == "seek_bale" and r.target_bale == bid), None)
                on_bale_picked(bid, owner, sim_t)

            for r in robots:
                r.refresh()

            # FIFO exclusive mutex for SE Corner Unload Square (only ONE tractor at a time!)
            if depot_owner is None and depot_queue:
                next_rid = depot_queue.pop(0)
                owner_r = robots[next_rid]
                slot = min(next_stack_slot, len(depot_slots_en) - 1)
                next_stack_slot += 1
                depot_owner = next_rid
                owner_r.drop_slot = slot
                owner_r.drop_slot_en = depot_slots_en[slot]
                owner_r.mode = "enter_depot"
                owner_r._replan_path_needed = True
                print(
                    f"  [t={elapsed:5.1f}s] {owner_r.namespace} GRANTED SE Corner Unload Square (slot #{slot}, E={owner_r.drop_slot_en[0]:.1f})",
                    flush=True,
                )

            for r in robots:
                obs = build_obstacles_for(r)

                # Live stall/block detector for forward MPC modes: replan smoothly or briefly back clear!
                if r.mode in ("seek_bale", "goto_wait", "enter_depot"):
                    moved = math.hypot(r.east - r._progress_en[0], r.north - r._progress_en[1])
                    if moved >= 0.7 or r._progress_t == 0.0:
                        r._progress_en = r.en
                        r._progress_t = sim_t
                    elif sim_t - r._progress_t >= 2.6:
                        print(f"  [t={elapsed:5.1f}s] {r.namespace} MPC stall recovery in {r.mode} at ({r.east:+.1f},{r.north:+.1f})", flush=True)
                        r._recover_return_mode = r.mode
                        r._recover_until = sim_t + 2.0
                        r._progress_en = r.en
                        r._progress_t = sim_t
                        r.mode = "recover"
                        continue
                else:
                    r._progress_en = r.en
                    r._progress_t = sim_t

                if r.mode == "recover":
                    if sim_t < r._recover_until:
                        drive_cmd_braked(r.machine, -2.0, 0.35 if r.idx % 2 == 0 else -0.35, r.vx)
                    else:
                        r.mode = r._recover_return_mode
                        r._replan_path_needed = True
                        r._progress_en = r.en
                        r._progress_t = sim_t
                    continue

                if r.mode == "seek_bale":
                    if r.target_bale in visited or r.target_bale in excluded:
                        r.target_bale = None
                        r._replan_path_needed = True
                    if r.target_bale is None:
                        while r.queue and (r.queue[0] in visited or r.queue[0] in excluded):
                            r.queue.pop(0)
                        if r.queue:
                            r.target_bale = r.queue.pop(0)
                            r._replan_path_needed = True
                        else:
                            claimed = {o.target_bale for o in robots if o.mode == "seek_bale" and o.target_bale is not None}
                            cands = [bid for bid in bale_en if bid not in visited and bid not in excluded and bid not in claimed]
                            if cands:
                                r.target_bale = min(cands, key=lambda b: math.hypot(bale_en[b][0] - r.east, bale_en[b][1] - r.north))
                                r._replan_path_needed = True
                            else:
                                r.mode = "done"
                                r.set_loader("cruise")
                                r.stop_braked()
                                continue
                    be, bn = bale_en[r.target_bale]
                    d_bale = math.hypot(be - r.east, bn - r.north)
                    if d_bale < REACH_BALE_M:
                        on_bale_picked(r.target_bale, r, sim_t)
                        continue
                    r.set_loader("approach" if d_bale < 16.0 else "cruise")
                    if r._replan_path_needed or r.tracker is None:
                        p = build_tangent_path_en(r.east, r.north, r.heading, be, bn, speed=CRUISE_VMAX)
                        r.install_path(p, vmax=CRUISE_VMAX, allow_reverse=False, lookahead=3.8)
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=False)
                    if done and d_bale >= REACH_BALE_M:
                        r._replan_path_needed = True

                elif r.mode == "goto_wait":
                    assert r.wait_target_en is not None
                    we, wn = r.wait_target_en
                    d_wait = math.hypot(we - r.east, wn - r.north)
                    r.set_loader("pickup_lift" if sim_t < r._lift_hold_until else "carry")
                    if d_wait < 4.5:
                        r.stop_braked()
                        r._wait_anchor_en = r.en
                        if r.idx not in depot_queue:
                            depot_queue.append(r.idx)
                        r.mode = "wait_depot"
                        print(f"  [t={elapsed:5.1f}s] {r.namespace} WAITING rock-solid at apron (queue={depot_queue})", flush=True)
                        continue
                    if r._replan_path_needed or r.tracker is None:
                        p = build_tangent_path_en(r.east, r.north, r.heading, we, wn, speed=CRUISE_VMAX)
                        r.install_path(p, vmax=CRUISE_VMAX, allow_reverse=False, lookahead=3.8)
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=False)
                    if done and d_wait >= 4.5:
                        r._replan_path_needed = True

                elif r.mode == "wait_depot":
                    r.set_loader("carry")
                    r.stop_braked()

                elif r.mode == "enter_depot":
                    assert r.drop_slot_en is not None and r.drop_slot is not None
                    se, sn = r.drop_slot_en
                    d_drop = math.hypot(se - r.east, DROP_STOP_N - r.north)
                    r.set_loader("dropoff" if r.north < -76.0 else "carry")
                    if r._replan_path_needed or r.tracker is None:
                        p = build_depot_entry_path_en(r.east, r.north, r.heading, se, DROP_STOP_N)
                        r.install_path(p, vmax=DEPOT_VMAX, allow_reverse=False, lookahead=2.8)
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=False)
                    if d_drop < 2.2 or r.north <= DROP_STOP_N + 0.5 or done:
                        r.stop_braked()
                        r.set_loader("dropoff")
                        r._drop_heading = r.heading
                        r._drop_pause_until = sim_t + 0.6
                        r.mode = "drop_pause"

                elif r.mode == "drop_pause":
                    r.stop_braked()
                    r.set_loader("dropoff")
                    if sim_t >= r._drop_pause_until:
                        assert r.drop_slot_en is not None and r.drop_slot is not None
                        se, sn = r.drop_slot_en
                        released_prop = r.release_carried_bale()
                        drop_e = r.east + 3.6 * math.cos(r.heading)
                        drop_n = r.north + 3.6 * math.sin(r.heading)
                        stacked_bales_en.append((drop_e, drop_n))
                        r.delivered += 1
                        total_stacked += 1
                        r._cur_audit = {
                            "tractor": r.namespace,
                            "slot": r.drop_slot,
                            "prop": released_prop,
                            "drop_t": round(elapsed, 1),
                            "drop_en": [round(r.east, 2), round(r.north, 2)],
                            "drop_heading_deg": round(math.degrees(r._drop_heading), 1),
                        }
                        print(
                            f"  [t={elapsed:5.1f}s] {r.namespace} DETACHED native prop `{released_prop}` at SE Corner "
                            f"({total_stacked} stacked) -> MPC reversing straight North OUTSIDE square",
                            flush=True,
                        )
                        p_rev = build_reverse_out_path_en(r.east, r.north, se, target_n=-64.0)
                        r.install_path(p_rev, vmax=REV_VMAX, allow_reverse=True, lookahead=2.6)
                        r.mode = "reverse_out"

                elif r.mode == "reverse_out":
                    # Stay in straight reverse until STRICTLY OUTSIDE unload square (North >= -71.5)!
                    r.set_loader("dropoff" if r.north < -80.0 else "cruise")
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=True)
                    if r.north >= REVERSE_CLEAR_N or done:
                        # Swing East unless we are near the east edge of the bay
                        r._kturn_swing_west = r.east > 86.0
                        p_ka = build_kturn_leg_a_en(r.east, r.north, radius=KTURN_RADIUS_M, swing_west=r._kturn_swing_west)
                        r.install_path(p_ka, vmax=2.2, allow_reverse=True, lookahead=2.5)
                        r._kturn_deadline = sim_t + 12.0
                        r.mode = "kturn_rev"
                        print(
                            f"  [t={elapsed:5.1f}s] {r.namespace} CLEAR OF SQUARE (N={r.north:.1f} > {SQUARE_N_MAX}) "
                            f"-> starting 180-deg K-turn Leg A (reverse 90 deg)",
                            flush=True,
                        )

                elif r.mode == "kturn_rev":
                    r.set_loader("cruise")
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=True)
                    target_mid = 0.0 if r._kturn_swing_west else math.pi
                    if abs(wrap_pi(r.heading - target_mid)) < math.radians(14.0) or done or sim_t >= r._kturn_deadline:
                        p_kb = build_kturn_leg_b_en(r.east, r.north, radius=KTURN_RADIUS_M, from_east=r._kturn_swing_west)
                        r.install_path(p_kb, vmax=2.8, allow_reverse=False, lookahead=2.8)
                        r._kturn_deadline = sim_t + 12.0
                        r.mode = "kturn_fwd"
                        print(
                            f"  [t={elapsed:5.1f}s] {r.namespace} K-turn Leg A done (hdg={math.degrees(r.heading):.0f} deg) "
                            f"-> Leg B (forward 90 deg to North)",
                            flush=True,
                        )

                elif r.mode == "kturn_fwd":
                    r.set_loader("cruise")
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=False)
                    err_north = abs(wrap_pi(r.heading - math.pi * 0.5))
                    if err_north < math.radians(12.0) or done or sim_t >= r._kturn_deadline:
                        turn_err_deg = math.degrees(abs(wrap_pi(r.heading - wrap_pi(r._drop_heading + math.pi))))
                        if r._cur_audit is not None:
                            r._cur_audit["exit_t"] = round(elapsed, 1)
                            r._cur_audit["exit_en"] = [round(r.east, 2), round(r.north, 2)]
                            r._cur_audit["exit_heading_deg"] = round(math.degrees(r.heading), 1)
                            r._cur_audit["turn_err_deg"] = round(turn_err_deg, 1)
                            r.unload_audits.append(r._cur_audit)
                            r._cur_audit = None
                        r.drop_slot = None
                        r.drop_slot_en = None
                        # Drive cleanly NW out of the apron corridor (East <= 52, North >= -42)
                        # before releasing the bay lock so the next waiting tractor has a 100% open path!
                        p_exit = build_tangent_path_en(r.east, r.north, r.heading, 48.0, -34.0, speed=CRUISE_VMAX, turn_r=6.5)
                        r.install_path(p_exit, vmax=CRUISE_VMAX, allow_reverse=False, lookahead=3.8)
                        r._exit_clear_until = sim_t + 8.0
                        r.mode = "exit_apron"
                        print(
                            f"  [t={elapsed:5.1f}s] {r.namespace} COMPLETED 180-deg K-turn OUTSIDE square "
                            f"(hdg={math.degrees(r.heading):.1f} deg, err={turn_err_deg:.1f} deg) -> clearing apron NW",
                            flush=True,
                        )

                elif r.mode == "exit_apron":
                    r.set_loader("cruise")
                    _v, _w, done = r.tick_mpc(sim_t, obs, allow_reverse=False)
                    if r.east <= 54.0 or r.north >= -36.0 or done or sim_t >= r._exit_clear_until:
                        if depot_owner == r.idx:
                            depot_owner = None
                        r.mode = "seek_bale"
                        r._replan_path_needed = True
                        print(
                            f"  [t={elapsed:5.1f}s] {r.namespace} CLEARED apron ({r.east:+.1f},{r.north:+.1f}) -> depot FREE!",
                            flush=True,
                        )
                else:
                    r.stop_braked()

            # 10 Hz telemetry logging for self-audit
            if elapsed - last_sample_t >= 0.10:
                for r in robots:
                    telemetry_samples.append({
                        "t": round(elapsed, 2),
                        "id": r.idx,
                        "mode": r.mode,
                        "e": round(r.east, 2),
                        "n": round(r.north, 2),
                        "h": round(r.heading, 3),
                        "vx": round(r.vx, 2),
                        "vy": round(r.vy, 2),
                        "wz": round(r.wz, 2),
                    })
                last_sample_t = elapsed

            # 2.5 Hz live MPC horizon & Hungarian route visuals
            if elapsed - last_draw_t >= 0.40:
                draw_fleet_plans(gb, robots, bale_en, visited, excluded)
                last_draw_t = elapsed

            if elapsed - last_status_t >= 8.0:
                summary = "  ".join(
                    f"{r.namespace}:{r.mode[:5]}({r.east:+.0f},{r.north:+.0f},h={math.degrees(r.heading):+.0f})"
                    for r in robots
                )
                print(f"  [sim {elapsed:5.1f}s | stacked {total_stacked}/{n_targets - len(excluded)}] {summary}", flush=True)
                last_status_t = elapsed

            sleep_s = max(0.0, TICK_DT - (time.time() - wall0))
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        for r in robots:
            r.stop_braked()

        audit_telemetry(telemetry_samples, robots, out_json=args.audit_out)

        if args.record and raw_video is not None:
            print("[bales] stopping recording and polishing...", flush=True)
            gb_run(env, "instance", "record", "stop", timeout=30.0)
            for _ in range(600):
                dur = video_duration(raw_video)
                if dur is not None:
                    print(f"[bales] raw finished ({dur:.1f} s); burning clean top-left cards -> {args.record}", flush=True)
                    polish_video(raw_video, args.record, len(robots), n_targets, args.field)
                    final_dur = video_duration(args.record)
                    size_mb = args.record.stat().st_size / (1024 * 1024)
                    print(f"[bales] final 1080p video ready: {args.record} ({final_dur:.1f} s, {size_mb:.1f} MiB)", flush=True)
                    break
                time.sleep(0.25)
    finally:
        if launched and not args.keep:
            subprocess.run([GB, "instance", "stop"], env=env, capture_output=True)


if __name__ == "__main__":
    main()
