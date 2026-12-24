#!/usr/bin/env python3
"""2-minute Maptrax + Gearbox multi-robot Kubota Fuel Cell flagship showcase.

Plans a ~2.0 ha irregular coverage field hugging Gearbox's green grassland /
golden wheat stubble border via `../maptrax`, renders delicate ultra-transparent
Maptrax coverage wirelines (keeping >94% of the natural ground visible), and
choreographs 4 autonomous Kubota Fuel Cell + Knoche Crossmax 600 disc harrow
rigs across 6 unhurried acts (~120 s total):

  - Act 1 (0-13 s):   Aerial overview of the transparent Maptrax coverage plan
                      (boundary, 2 headlands, swaths, Dubins turns) & 4 rigs
                      working 4 independent places across the field.
  - Act 2 (13-36 s):  Extended low, stubble-height tillage macro showcase
                      tracking the Knoche Crossmax 600 (`h1`) itself — wheat
                      stalks, green sprouts, spinning notched discs, crumbler
                      rollers, spring tines & deep dark-chocolate furrowed soil.
  - Act 3 (36-58 s):  Real-time wheel pressure dynamics with pulsing glowing 3D
                      compression/expansion arrows on the tyres (amber ▼/↔ while
                      deflating 3.60 -> 0.55 bar, emerald ▲/→← while inflating
                      0.55 -> 1.80 bar) + live animated pressure/deflection HUD.
  - Act 4 (58-77 s):  Live 3D kinematic TF tree show & hide (`tf on fc1 h1`,
                      expanding to fleet `fc1 h1 fc3 h3`, then cleanly `tf off`).
  - Act 5 (77-98 s):  Autonomous end-of-swath headland lift, 180° Ackermann
                      U-turn strictly inside the headland corridor, and return
                      swath engagement (all 4 rigs work full swath lengths!).
  - Act 6 (98-120 s): Multi-robot flyover & grand closing panorama showing all
                      full-length dark tilled swaths inside the Maptrax plan.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str((ROOT.parent / "maptrax" / "target" / "python").resolve()))
sys.path.insert(0, str((ROOT / ".python-packages").resolve()))

import maptrax  # noqa: E402
from gearbox_client import Gearbox, unpack_map  # noqa: E402

GB = str(ROOT / "target" / "release" / "gearbox")
TRACTOR_USD = "assets/machines/usd/kubota_fuel_cell.usdz"
HARROW_USD = "assets/machines/usd/knoche_disc_harrow.usdz"

# Irregular 6-sided ~2.0 ha field hugging the green grassland border (North = 1.5)
# and the dirt farm-track along the west edge (East ~ 18).
FIELD_POLY_EN: list[tuple[float, float]] = [
    (22.0, 2.0),
    (148.0, 4.0),
    (151.0, 126.0),
    (118.0, 168.0),
    (28.0, 162.0),
    (18.0, 78.0),
]
DATUM_LLA = (52.370162, 4.895638, 0.0)
SWATH_WIDTH_M = 5.8
TOTAL_FILM_S = 120.0


def ensure_vulkan_env(env: dict[str, str]) -> dict[str, str]:
    """Ensure the newest libvulkan.so.1 and /run/opengl-driver/lib are on LD_LIBRARY_PATH."""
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


def read_world_s(clock: Gearbox) -> float:
    for _ in range(30):
        try:
            return clock.clock().world_s
        except RuntimeError:
            time.sleep(0.5)
    raise RuntimeError("simulator clock stopped answering")


def video_duration(path: Path) -> float | None:
    probe = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(path)],
        capture_output=True,
        text=True,
    )
    try:
        val = float(probe.stdout.strip())
        return val if val > 0.1 else None
    except ValueError:
        return None


def plan_maptrax_field():
    """Generate field boundary, 2 headlands, swaths, and 4-machine tours via ../maptrax."""
    planner = maptrax.Maptrax()
    planner.set_field(FIELD_POLY_EN, DATUM_LLA)
    planner.generate_field(SWATH_WIDTH_M, 90.0, 2)
    part = planner.get_part(0)
    plan = planner.plan_machines(
        part_index=0,
        machines=4,
        pattern="block",
        balance="length",
        headland_mode="one_per_machine",
        routing_strategy="turn_radius_aware",
        local_improvement_passes=1,
        turn_model="dubins",
        min_turning_radius=8.0,
        step_size=1.0,
        machine_length=7.0,
        machine_width=6.0,
        swath_width=SWATH_WIDTH_M,
    )
    turner = maptrax.Dubins(5.5)
    turns: list[list[tuple[float, float, float]]] = []
    for m in plan["machines"]:
        swaths = [s["points"] for s in m["tour"] if s["type"] == "swath" and len(s["points"]) >= 2]
        for a, b in zip(swaths, swaths[1:]):
            a0, a1 = (float(a[-2][0]), float(a[-2][1])), (float(a[-1][0]), float(a[-1][1]))
            b0, b1 = (float(b[0][0]), float(b[0][1])), (float(b[1][0]), float(b[1][1]))
            h_end = math.atan2(a1[1] - a0[1], a1[0] - a0[0])
            h_start = math.atan2(b1[1] - b0[1], b1[0] - b0[0])
            curve = turner.plan((a1[0], a1[1], h_end), (b0[0], b0[1], h_start), 1.0)
            pts = [(float(x), float(y), 0.08) for x, y, _ in curve.waypoints]
            if len(pts) >= 2:
                turns.append(pts)
    return planner, part, plan, turns


def pick_four_assignments(part: dict, plan: dict) -> list[dict]:
    """Assign 4 well-separated Maptrax swaths/headlands so EVERY rig tills all
    the way to its exact Maptrax inner-headland line before executing its 180°
    turn inside the 2-ring headland corridor."""
    swaths_all = sorted(
        (s["points"] for s in part["swaths"] if len(s["points"]) >= 2),
        key=lambda pts: float(pts[0][0]),
    )
    hl_outer = part["headlands"][0]["points"]

    def nearest_swath(target_e: float):
        return min(swaths_all, key=lambda pts: abs(float(pts[0][0]) - target_e))

    def ordered_ns(pts, north_up: bool):
        p0, p1 = pts[0], pts[-1]
        if (float(p1[1]) >= float(p0[1])) == north_up:
            return p0, p1
        return p1, p0

    def make_leg(name: str, p0, p1, role: str) -> dict:
        e0, n0 = float(p0[0]), float(p0[1])
        e1, n1 = float(p1[0]), float(p1[1])
        de, dn = e1 - e0, n1 - n0
        dist = math.hypot(de, dn)
        heading_rad = math.atan2(dn, de)
        yaw_deg = math.degrees(heading_rad) % 360.0
        he = e0 - 7.0 * math.cos(heading_rad)
        hn = n0 - 7.0 * math.sin(heading_rad)
        return {
            "name": name,
            "role": role,
            "e0": e0,
            "n0": n0,
            "he": he,
            "hn": hn,
            "heading_rad": heading_rad,
            "yaw_deg": yaw_deg,
            "dist": dist,
        }

    # fc1: aligned on swath near East=100, starting right on lush green grass (North=-3.0)
    #      and going ALL THE WAY to the exact north swath end (~North 155.1)!
    sw1 = nearest_swath(100.0)
    _, sw1_top = ordered_ns(sw1, True)
    a1 = make_leg("fc1", (float(sw1[0][0]), -3.0), sw1_top, "hero")

    # fc2: far-east swath near East=128 heading Southbound ALL THE WAY to south headland (~North 15.3)
    sw2 = nearest_swath(128.0)
    sw2_top, sw2_bot = ordered_ns(sw2, False)
    a2 = make_leg("fc2", sw2_top, sw2_bot, "southbound")

    # fc3: center-west swath near East=76 heading Northbound ALL THE WAY to north headland (~North 153.6)
    sw3 = nearest_swath(76.0)
    sw3_bot, sw3_top = ordered_ns(sw3, True)
    a3 = make_leg("fc3", sw3_bot, sw3_top, "center_north")

    # fc4: angled eastbound along the southern outer headland ALL THE WAY to the SE corner!
    a4 = make_leg("fc4", hl_outer[0], hl_outer[1], "headland_east")
    a4["e0"] += 4.0 * math.cos(a4["heading_rad"])
    a4["n0"] += 4.0 * math.sin(a4["heading_rad"])
    a4["he"] = a4["e0"] - 7.0 * math.cos(a4["heading_rad"])
    a4["hn"] = a4["n0"] - 7.0 * math.sin(a4["heading_rad"])
    a4["dist"] -= 4.0
    return [a1, a2, a3, a4]


def draw_maptrax_plan(gb: Gearbox, part: dict, turns: list, full: bool = True) -> None:
    """Render delicate, transparent Maptrax wirelines (zero interior fill!)."""
    gb.draw.lines(
        "maptrax/border",
        "perimeter",
        [(x, y, 0.07) for x, y in FIELD_POLY_EN],
        loop=True,
        style="light_wall",
        color="#66e0a8",
        width=0.14,
        beam_height=0.45,
        alpha=0.58,
        glow=0.42,
        drape=True,
    )
    if not full:
        return
    for idx, ring in enumerate(part["headlands"]):
        pts = [(float(x), float(y), 0.06) for x, y in ring["points"]]
        if len(pts) >= 3:
            gb.draw.lines(
                "maptrax/plan",
                f"headland_{idx}",
                pts,
                loop=True,
                style="plain",
                color="#c0a4ff",
                width=0.22,
                alpha=0.42,
                glow=0.20,
                drape=True,
            )
    for idx, sw in enumerate(part["swaths"]):
        pts = [(float(x), float(y), 0.07) for x, y in sw["points"]]
        if len(pts) >= 2:
            gb.draw.lines(
                "maptrax/plan",
                f"swath_{idx}",
                pts,
                style="ribbon_flow",
                color="#68d6ff",
                width=0.38,
                alpha=0.34,
                flow_speed=0.75,
                spacing=5.0,
                glow=0.20,
                drape=True,
            )
    for idx, pts in enumerate(turns):
        gb.draw.lines(
            "maptrax/plan",
            f"turn_{idx}",
            pts,
            style="plain",
            dashed=True,
            dash=0.75,
            color="#ffb451",
            width=0.18,
            alpha=0.44,
            glow=0.18,
            drape=True,
        )


def clear_interior_overlays(gb: Gearbox) -> None:
    gb.draw.clear("maptrax/plan")


class SmoothPositionTracker:
    """Tracks live ENU tractor positions with velocity dead-reckoning between
    Gearbox's 30 Hz MachineState publications so 60 fps overlays move with
    sub-pixel smoothness and zero stepping."""

    def __init__(self, handles: dict, spawn_en: dict[str, tuple[float, float]]):
        self.handles = handles
        self.spawn_en = spawn_en
        self._last_raw: dict[str, tuple[float, float]] = dict(spawn_en)
        self._last_t: dict[str, float] = {}
        self._vel: dict[str, tuple[float, float]] = {k: (0.0, 0.0) for k in spawn_en}
        self._smooth: dict[str, tuple[float, float]] = dict(spawn_en)

    def sample(self, sim_t: float) -> dict[str, tuple[float, float]]:
        out: dict[str, tuple[float, float]] = {}
        for name, h in self.handles.items():
            se, sn = self.spawn_en[name]
            st = h.state()
            if st is not None:
                raw = (se + st.x, sn + st.y)
                prev = self._last_raw[name]
                prev_t = self._last_t.get(name)
                if prev_t is None:
                    self._last_raw[name] = raw
                    self._last_t[name] = sim_t
                    self._smooth[name] = raw
                elif abs(raw[0] - prev[0]) > 1e-5 or abs(raw[1] - prev[1]) > 1e-5:
                    dt = sim_t - prev_t
                    if 0.005 <= dt <= 0.5:
                        vx = (raw[0] - prev[0]) / dt
                        vy = (raw[1] - prev[1]) / dt
                        ovx, ovy = self._vel[name]
                        # Smooth velocity estimate to reject tiny physics jitter
                        self._vel[name] = (0.65 * vx + 0.35 * ovx, 0.65 * vy + 0.35 * ovy)
                    elif dt > 0.5:
                        # Re-entering after a quiet act: snap cleanly with zero stale lag
                        self._vel[name] = (0.0, 0.0)
                        self._smooth[name] = raw
                    self._last_raw[name] = raw
                    self._last_t[name] = sim_t
            # Extrapolate cleanly across the 1/30s gap between state publishes
            t_ref = self._last_t.get(name, sim_t)
            dt_pred = max(0.0, min(0.045, sim_t - t_ref))
            rx, ry = self._last_raw[name]
            vx, vy = self._vel[name]
            pred = (rx + vx * dt_pred, ry + vy * dt_pred)
            sx, sy = self._smooth[name]
            # Gentle critically-damped follow so endpoints never snap or wobble
            blend = 0.55
            pos = (sx + blend * (pred[0] - sx), sy + blend * (pred[1] - sy))
            self._smooth[name] = pos
            out[name] = pos
        return out


def _smooth_arch(
    e0: float, n0: float, e1: float, n1: float, base_z: float, apex: float, steps: int = 64
) -> list[tuple[float, float, float]]:
    """C-infinity quadratic Bezier arch between two roof antennas."""
    pts: list[tuple[float, float, float]] = []
    for k in range(steps + 1):
        u = k / steps
        e = e0 + (e1 - e0) * u
        n = n0 + (n1 - n0) * u
        z = base_z + apex * (4.0 * u * (1.0 - u))
        pts.append((e, n, z))
    return pts


def draw_cbba_links(
    gb: Gearbox,
    anchors_en: dict[str, tuple[float, float]],
    pairs: list[tuple[str, str]],
    fade: float = 1.0,
) -> None:
    """Upsert silky 3D volumetric dual-channel Spatial CBBA peer-to-peer
    consensus arcs IN PLACE (zero clear/flicker!) at 60 Hz."""
    fade = max(0.0, min(1.0, fade))
    fwd_strips: list[list[tuple[float, float, float]]] = []
    rev_strips: list[list[tuple[float, float, float]]] = []
    for a, b in pairs:
        if a not in anchors_en or b not in anchors_en:
            continue
        e0, n0 = anchors_en[a]
        e1, n1 = anchors_en[b]
        dist = math.hypot(e1 - e0, n1 - n0)
        apex = min(12.0, max(3.6, 0.10 * dist))
        fwd_strips.append(_smooth_arch(e0, n0, e1, n1, 2.65, apex, steps=64))
        rev_strips.append(_smooth_arch(e1, n1, e0, n0, 2.65, apex + 0.40, steps=64))
    if not fwd_strips or fade <= 0.01:
        clear_cbba_links(gb)
        return
    # Atomic in-place GPU mesh swap (no clear!) using 3D camera-facing tube_pulse
    gb.draw.lines(
        "cbba/links",
        "fwd",
        strips=fwd_strips,
        style="tube_pulse",
        color="#4cf0ff",
        width=0.095,
        alpha=0.64 * fade,
        pulse_hz=0.55,
        fade=-1.0,
        glow=1.05,
        drape=True,
    )
    gb.draw.lines(
        "cbba/links",
        "rev",
        strips=rev_strips,
        style="tube_pulse",
        color="#46f5c8",
        width=0.065,
        alpha=0.40 * fade,
        pulse_hz=0.45,
        fade=-1.0,
        glow=0.90,
        drape=True,
    )


def set_cbba_nodes(gb: Gearbox, names: list[str], on: bool) -> None:
    """Attach/remove glowing roof telemetry orbs directly to each tractor's
    native link frame so they track at full physics rate with zero latency."""
    if not on:
        gb.draw.clear("cbba/nodes")
        return
    for name in names:
        gb.draw.points(
            "cbba/nodes",
            f"node_{name}",
            [(0.0, 0.0, 1.90)],
            frame=name,
            radius=0.20,
            style="orb",
            color="#5ef4ff",
            alpha=0.88,
            pulse_hz=0.85,
            glow=1.15,
            drape=False,
        )


def clear_cbba_links(gb: Gearbox) -> None:
    gb.draw.clear("cbba/links")
    gb.draw.clear("cbba/nodes")


def draw_wheel_pressure_arrows(gb: Gearbox, mode: str) -> None:
    """Draw attention-grabbing pulsing 3D glowing arrows directly on fc1's left
    rear and front tyres showing live compression/deflation or inflation.

    `fc1` base_link coordinates (verified from TF):
      - wheel_rear_left hub:  (+0.880, +1.169, +0.040), radius 0.79 m
      - wheel_front_left hub: (+0.880, -0.992, -0.210), radius 0.54 m
    """
    gb.draw.clear("tyre/arrows")
    x_side = 1.18
    ry, rz = 1.169, 0.040
    fy, fz = -0.992, -0.210

    if mode == "deflate":
        # Bright amber-orange: DOWNWARD compression above tyre crown + OUTWARD footprint expansion!
        origins = [
            # Rear tyre: 3 downward compression arrows directly over the rubber crown
            (x_side, ry - 0.30, rz + 1.18),
            (x_side, ry,        rz + 1.24),
            (x_side, ry + 0.30, rz + 1.18),
            # Rear tyre: 2 outward arrows at ground contact patch (footprint expanding!)
            (x_side, ry - 0.14, rz - 0.54),
            (x_side, ry + 0.14, rz - 0.54),
            # Front tyre: downward compression + outward footprint expansion
            (x_side - 0.04, fy,        fz + 0.90),
            (x_side - 0.04, fy - 0.10, fz - 0.34),
            (x_side - 0.04, fy + 0.10, fz - 0.34),
        ]
        tips = [
            (x_side, ry - 0.30, rz + 0.78),
            (x_side, ry,        rz + 0.82),
            (x_side, ry + 0.30, rz + 0.78),
            (x_side, ry - 0.74, rz - 0.54),
            (x_side, ry + 0.74, rz - 0.54),
            (x_side - 0.04, fy,        fz + 0.54),
            (x_side - 0.04, fy - 0.54, fz - 0.34),
            (x_side - 0.04, fy + 0.54, fz - 0.34),
        ]
        gb.draw.arrows(
            "tyre/arrows", "state",
            origins=origins, tips=tips,
            frame="fc1", color="#ff8c1a", width=0.055,
            style="arrow_glow", glow=1.4, pulse_hz=1.8, drape=False,
        )
    elif mode == "inflate":
        # Bright emerald-cyan: UPWARD inflation above tyre crown + INWARD footprint tightening!
        origins = [
            (x_side, ry - 0.30, rz + 0.78),
            (x_side, ry,        rz + 0.82),
            (x_side, ry + 0.30, rz + 0.78),
            (x_side, ry - 0.74, rz - 0.54),
            (x_side, ry + 0.74, rz - 0.54),
            (x_side - 0.04, fy,        fz + 0.54),
            (x_side - 0.04, fy - 0.54, fz - 0.34),
            (x_side - 0.04, fy + 0.54, fz - 0.34),
        ]
        tips = [
            (x_side, ry - 0.30, rz + 1.22),
            (x_side, ry,        rz + 1.28),
            (x_side, ry + 0.30, rz + 1.22),
            (x_side, ry - 0.16, rz - 0.54),
            (x_side, ry + 0.16, rz - 0.54),
            (x_side - 0.04, fy,        fz + 0.94),
            (x_side - 0.04, fy - 0.12, fz - 0.34),
            (x_side - 0.04, fy + 0.12, fz - 0.34),
        ]
        gb.draw.arrows(
            "tyre/arrows", "state",
            origins=origins, tips=tips,
            frame="fc1", color="#2ef2b2", width=0.055,
            style="arrow_glow", glow=1.4, pulse_hz=1.8, drape=False,
        )


def build_camera_script() -> tuple[list[tuple[float, str]], list[tuple[float, str]]]:
    """Single smooth 120-second C1 camera path with heavy focus on tillage macro
    (`look h1`), glowing wheel-pressure arrows (`look fc1`), live TF tree, and
    full-length end-of-field headland U-turns."""
    views = [
        # ── ACT 1 (0-13 s): Transparent Maptrax field overview & 4 rigs ──
        (0.0,   "look fc3 above=3.2 bearing=154 pitch=35 distance=112.0 compass=1"),
        (7.5,   "look fc3 above=2.2 bearing=136 pitch=23 distance=56.0 compass=1"),

        # ── ACT 2 (13-36 s): DEEP TILLAGE MACRO FOCUS directly tracking h1!! ──
        # Sweeps right down to stubble height beside & behind the spinning discs,
        # crumbler rollers, spring tines, wheat stalks & dark furrowed soil!
        (13.5,  "look h1 above=0.55 bearing=145 pitch=13 distance=7.2 compass=1"),
        (19.5,  "look h1 above=0.38 bearing=195 pitch=10 distance=5.0 compass=1"),
        (25.5,  "look h1 above=0.36 bearing=242 pitch=9 distance=4.6 compass=1"),
        (31.5,  "look h1 above=0.44 bearing=272 pitch=10 distance=5.4 compass=1"),

        # ── ACT 3 (36-58 s): Wheel pressure dynamics + glowing 3D arrows (22 s) ──
        (36.5,  "look fc1 above=0.72 bearing=256 pitch=6 distance=4.0 compass=1"),
        (43.5,  "look fc1 above=0.72 bearing=266 pitch=6 distance=4.1 compass=1"),
        (50.0,  "look fc1 above=0.72 bearing=278 pitch=7 distance=4.2 compass=1"),
        (57.0,  "look fc1 above=1.00 bearing=294 pitch=12 distance=9.8 compass=1"),

        # ── ACT 4 (58-77 s): Live 3D kinematic TF tree show & hide (19 s) ──
        (63.5,  "look fc1 above=1.05 bearing=224 pitch=14 distance=9.5 compass=1"),
        (70.5,  "look fc1 above=1.25 bearing=172 pitch=17 distance=15.0 compass=1"),
        (76.5,  "look fc1 above=1.50 bearing=152 pitch=19 distance=18.5 compass=1"),

        # ── ACT 5 (77-98 s): Full end-of-field headland lift, 180° U-turn & return ──
        (82.5,  "look fc1 above=1.80 bearing=136 pitch=22 distance=21.0 compass=1"),
        (89.5,  "look fc1 above=1.60 bearing=82 pitch=20 distance=18.5 compass=1"),
        (97.0,  "look fc1 above=1.00 bearing=28 pitch=13 distance=12.5 compass=1"),

        # ── ACT 6 (98-120 s): Multi-robot flyover & full-length Maptrax finale ──
        (104.5, "look fc3 above=2.20 bearing=108 pitch=22 distance=38.0 compass=1"),
        (112.0, "look fc3 above=3.00 bearing=132 pitch=30 distance=76.0 compass=1"),
        (120.0, "look fc3 above=3.80 bearing=146 pitch=38 distance=124.0 compass=1"),
    ]
    tf_events = [
        (59.0, "tf on fc1 h1"),
        (69.0, "tf on fc1 h1 fc3 h3"),
        (75.5, "tf off"),
    ]
    return views, tf_events


def camera_args_from_view(view: str) -> list[str]:
    words = view.split()
    args = [words[0]] + [w for w in words[1:] if "=" not in w]
    for word in words[1:]:
        if "=" in word:
            k, v = word.split("=", 1)
            args += ["--compass"] if k == "compass" else [f"--{k}", v]
    return args


def start_drive_worker(env: dict[str, str], assign: dict) -> subprocess.Popen:
    """Launch each rig so EVERY tractor tills 100% ALL THE WAY to its exact
    Maptrax inner-headland line before lifting and executing its 180° turn
    inside the 2-ring headland corridor."""
    name = assign["name"]
    line = f"0,0,{assign['heading_rad']:.12f}"
    # Add +2.5 m past swath end so the rear-mounted harrow (3.5 m behind base_link)
    # finishes cultivating flush right up to the exact Maptrax inner headland line!
    full_pass = assign["dist"] + 2.5

    if assign["role"] == "hero":
        # fc1 (~East 99.5, North=-3.0 -> 155.1 -> full_pass = 160.6 m):
        #   Pre-roll = 3.0 s (~6.8 m of Leg 1), so at video time:
        #   Leg 1 (0..35.2s):  till 86.0 m @ 2.25 m/s (extended Act 2 tillage macro!)
        #   Leg 2 (35.2..57.9s): lift harrow & roll 25.0 m @ 1.10 m/s (tyre pressure Act 3!)
        #   Leg 3 (57.9..80.5s): lower harrow & till remaining (full_pass - 111.0 = ~49.6 m) @ 2.20 m/s
        #                        reaching the EXACT northern headland line!
        #   Leg 4a (80.5..82.7s): headland lift 3.5 m @ 1.60 m/s
        #   Leg 4b (82.7..94.3s): 180° East U-turn inside headland corridor (R=5.55 m -> +11.1 m East)
        #   Leg 4c (94.3..128s): lower harrow & till 75 m Southbound right from the headland line!
        leg3 = max(25.0, full_pass - 86.0 - 25.0)
        legs = [
            "forward=2.25 distance=86.0 do=hitch_rear:position=0.0,float=true",
            "forward=1.10 distance=25.0 do=hitch_rear:position=1.0,float=false",
            f"forward=2.20 distance={leg3:.1f} do=hitch_rear:position=0.0,float=true",
            "forward=1.60 distance=3.5 do=hitch_rear:position=1.0,float=false",
            "forward=1.50 turn=-0.27 angle=180",
            "forward=2.10 offset=11.1 distance=75.0 do=hitch_rear:position=0.0,float=true",
        ]
    elif assign["role"] == "headland_east":
        # fc4: tills ALL THE WAY to the SE corner of the outer headland, then turns North!
        legs = [
            f"forward=1.25 distance={assign['dist']:.1f} do=hitch_rear:position=0.0,float=true",
            "forward=1.40 distance=3.5 do=hitch_rear:position=1.0,float=false",
            "forward=1.40 turn=0.24 angle=88",
            "forward=1.60 distance=60.0 do=hitch_rear:position=0.0,float=true",
        ]
    elif assign["role"] == "southbound":
        # fc2: tills ALL THE WAY South to the exact southern headland line, U-turns East, returns North!
        legs = [
            f"forward=1.80 distance={full_pass:.1f} do=hitch_rear:position=0.0,float=true",
            "forward=1.60 distance=3.5 do=hitch_rear:position=1.0,float=false",
            "forward=1.50 turn=0.27 angle=180",
            "forward=1.90 offset=-11.1 distance=115.0 do=hitch_rear:position=0.0,float=true",
        ]
    else:
        # fc3: tills ALL THE WAY North to the exact northern headland line, U-turns West, returns South!
        legs = [
            f"forward=1.95 distance={full_pass:.1f} do=hitch_rear:position=0.0,float=true",
            "forward=1.60 distance=3.5 do=hitch_rear:position=1.0,float=false",
            "forward=1.50 turn=0.27 angle=180",
            "forward=1.95 offset=-11.1 distance=105.0 do=hitch_rear:position=0.0,float=true",
        ]
    cmd = [GB, "--timeout", "7200", "machine", "route", "--line", line, name, *legs]
    return subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def escape_drawtext(text: str) -> str:
    return (
        text.replace("\\", "\\\\")
        .replace("'", "\u2019")
        .replace(":", "\\:")
        .replace(",", "\\,")
        .replace(";", "\\;")
        .replace("%", "\\%")
    )


def find_fonts() -> tuple[str, str, str]:
    """Return (bold_sans, regular_sans, mono_semibold) font paths."""
    def _pick(candidates: tuple[str, ...]) -> str:
        for pat in candidates:
            matches = sorted(glob.glob(pat))
            if matches:
                return matches[-1]
        for fam in ("IBM Plex Sans:Bold", "DejaVu Sans:Bold", "Liberation Sans:Bold", "DejaVu Sans"):
            r = subprocess.run(["fc-match", "-f", "%{file}", fam], capture_output=True, text=True)
            if r.stdout.strip() and Path(r.stdout.strip()).is_file():
                return r.stdout.strip()
        return "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"

    bold = _pick((
        "/nix/store/*-eva-*/share/fonts/ibm-plex/opentype/IBMPlexSans-Bold.otf",
        "/nix/store/*-ibm-plex-*/share/fonts/opentype/IBMPlexSans-Bold.otf",
    ))
    reg = _pick((
        "/nix/store/*-eva-*/share/fonts/ibm-plex/opentype/IBMPlexSans-Regular.otf",
        "/nix/store/*-ibm-plex-*/share/fonts/opentype/IBMPlexSans-Regular.otf",
    ))
    mono = _pick((
        "/nix/store/*-eva-*/share/fonts/ibm-plex/opentype/IBMPlexMono-SemiBold.otf",
        "/nix/store/*-eva-*/share/fonts/ibm-plex/opentype/IBMPlexMono-Bold.otf",
        "/nix/store/*-ibm-plex-*/share/fonts/opentype/IBMPlexMono-SemiBold.otf",
    ))
    return bold, reg, mono


def render_title_card_png(
    out_png: Path,
    width: int,
    accent: str,
    title: str,
    subtitle: str,
    font_bold: str,
    font_reg: str,
) -> None:
    """Render a crisp rounded-corner dark-glass broadcast title card RGBA PNG."""
    h = 94
    r = 10
    vf = ",".join([
        "format=rgba",
        f"drawbox=x=0:y=0:w={width}:h={h}:color=#0b1118@0.72:t=fill",
        f"drawbox=x=0:y=0:w=6:h={h}:color={accent}@0.96:t=fill",
        f"drawbox=x=0:y=0:w={width}:h={h}:color=white@0.16:t=1",
        (
            f"drawtext=fontfile={font_bold}:text='{escape_drawtext(title)}':"
            f"x=26:y=16:fontsize=29:fontcolor=white:shadowcolor=black@0.45:shadowx=0:shadowy=1"
        ),
        (
            f"drawtext=fontfile={font_reg}:text='{escape_drawtext(subtitle)}':"
            f"x=26:y=55:fontsize=20:fontcolor=#e2ebf5:shadowcolor=black@0.45:shadowx=0:shadowy=1"
        ),
        (
            f"geq=r='r(X,Y)':g='g(X,Y)':b='b(X,Y)':"
            f"a='if(gt(hypot(max(0,max({r}-X,X-(W-{r + 1}))),max(0,max({r}-Y,Y-(H-{r + 1})))),{r}),0,alpha(X,Y))'"
        ),
    ])
    subprocess.run(
        [
            "ffmpeg", "-y", "-v", "error",
            "-f", "lavfi", "-i", f"color=c=black@0.0:s={width}x{h}:d=1",
            "-vf", vf,
            "-frames:v", "1",
            str(out_png),
        ],
        check=True,
    )


def polish_video(raw: Path, out: Path, tyre_log: list[dict], time_offset: float) -> None:
    """Composite crisp top-left broadcast glass title cards (zero em dashes),
    compact bottom-left monospace tyre telemetry card, and smooth fades."""
    dur = video_duration(raw) or TOTAL_FILM_S
    font_bold, font_reg, font_mono = find_fonts()

    # Clean, scannable top-left chapter cards (ZERO em/en dashes!)
    cards = [
        (1.0,   12.0, 615, "#4cf0ff", "SPATIAL CBBA FLEET COORDINATION",
         "Event-triggered row allocation (Bresilla et al., COMPAG 2026)"),
        (14.0,  34.5, 595, "#f59e0b", "REAL-TIME SOIL TILLAGE",
         "6 m disc harrow cutting wheat stubble into furrowed earth"),
        (36.5,  57.5, 525, "#ff9e2c", "DYNAMIC TYRE PRESSURE",
         "Live sidewall deflection and ground contact control"),
        (59.5,  74.5, 550, "#a78bfa", "KINEMATIC TF TRACKING",
         "Live 3D transforms across axles, hitch and disc gangs"),
        (78.5,  96.5, 555, "#46f5c8", "COORDINATED HEADLAND TURNS",
         "Proximity admission and speed-aware fleet balancing"),
        (103.5, 119.0, 560, "#4cf0ff", "DECENTRALIZED FIELD AUTONOMY",
         "Spatial CBBA (COMPAG 2026), Maptrax and Gearbox"),
    ]

    with tempfile.TemporaryDirectory(prefix="gb_cards_") as tmpdir:
        tmp = Path(tmpdir)
        inputs: list[str] = ["-i", str(raw)]
        fc_parts: list[str] = []

        # Base video stream with compact bottom-left tyre telemetry HUD (Act 3)
        base_filters: list[str] = []
        if tyre_log:
            # Compact dark-glass telemetry widget in bottom-left (no collision with top-left card!)
            # Note: in ffmpeg drawbox, `ih` is input frame height (`h` is the box's own height!).
            tx, ty, tw, th = 54, "ih-146", 975, 94
            base_filters.append(
                f"drawbox=x={tx}:y={ty}:w={tw}:h={th}:color=#090f17@0.80:t=fill:enable='between(t,36.5,57.5)'"
            )
            base_filters.append(
                f"drawbox=x={tx}:y={ty}:w={tw}:h={th}:color=white@0.16:t=1:enable='between(t,36.5,57.5)'"
            )
            phases = [
                (36.5, 39.2, "TRANSPORT PRESSURE   3.60 bar", "#d6e2ee"),
                (39.2, 49.2, "DEFLATING TYRES   3.60 -> 0.55 bar   (EXPANDING FOOTPRINT)", "#ff9e2c"),
                (49.2, 57.5, "INFLATING TYRES   0.55 -> 1.80 bar   (FIELD WORKING PRESSURE)", "#2ef2b2"),
            ]
            for pa, pb, ptxt, pcol in phases:
                base_filters.append(
                    f"drawbox=x={tx}:y={ty}:w=6:h={th}:color={pcol}@0.96:t=fill:enable='between(t,{pa:.2f},{pb:.2f})'"
                )
                base_filters.append(
                    f"drawtext=fontfile={font_bold}:text='{escape_drawtext(ptxt)}':x={tx + 24}:y=h-130:"
                    f"fontsize=22:fontcolor={pcol}:enable='between(t,{pa:.2f},{pb:.2f})':"
                    f"shadowcolor=black@0.5:shadowx=0:shadowy=1"
                )
            for idx, sample in enumerate(tyre_log):
                t_start = max(36.5, sample["t"] + time_offset)
                t_end = (
                    min(57.5, tyre_log[idx + 1]["t"] + time_offset)
                    if idx + 1 < len(tyre_log)
                    else 57.5
                )
                if t_end <= t_start + 0.02 or t_start >= 57.5:
                    continue
                bar_val = max(0.4, min(4.0, sample["bar"]))
                bar_w = max(14, int(round(190.0 * (bar_val / 4.0))))
                bar_col = "#d6e2ee" if t_start < 39.2 else ("#ff9e2c" if t_start < 49.2 else "#2ef2b2")
                base_filters.append(
                    f"drawbox=x={tx + 24}:y=ih-82:w=190:h=14:color=white@0.18:t=fill:enable='between(t,{t_start:.2f},{t_end:.2f})'"
                )
                base_filters.append(
                    f"drawbox=x={tx + 24}:y=ih-82:w={bar_w}:h=14:color={bar_col}@0.96:t=fill:enable='between(t,{t_start:.2f},{t_end:.2f})'"
                )
                line = (
                    f"{sample['bar']:4.2f} bar  |  "
                    f"DEFL {sample['defl_mm']:3.0f} mm  |  "
                    f"PATCH {sample['patch_mm']:4.0f} mm  |  "
                    f"{sample['area_m2']:.3f} m²"
                )
                base_filters.append(
                    f"drawtext=fontfile={font_mono}:text='{escape_drawtext(line)}':x={tx + 232}:y=h-86:"
                    f"fontsize=21:fontcolor=white:enable='between(t,{t_start:.2f},{t_end:.2f})':"
                    f"shadowcolor=black@0.5:shadowx=0:shadowy=1"
                )

        cur_stream = "[0:v]"
        if base_filters:
            fc_parts.append(f"[0:v]{','.join(base_filters)}[vbase]")
            cur_stream = "[vbase]"

        # Render & overlay each smoothly fading top-left glass title card
        for idx, (a, b, cw, accent, title, subtitle) in enumerate(cards, start=1):
            card_png = tmp / f"card_{idx}.png"
            render_title_card_png(card_png, cw, accent, title, subtitle, font_bold, font_reg)
            span = max(1.0, b - a)
            fade_d = 0.45
            inputs += ["-loop", "1", "-t", f"{span:.2f}", "-i", str(card_png)]
            fc_parts.append(
                f"[{idx}:v]format=rgba,"
                f"fade=t=in:st=0:d={fade_d:.2f}:alpha=1,"
                f"fade=t=out:st={max(0.0, span - fade_d):.2f}:d={fade_d:.2f}:alpha=1,"
                f"setpts=PTS+{a:.2f}/TB[c{idx}]"
            )
            nxt = f"[v{idx}]"
            fc_parts.append(
                f"{cur_stream}[c{idx}]overlay=x=54:y=44:eof_action=pass:enable='between(t,{a:.2f},{b:.2f})'{nxt}"
            )
            cur_stream = nxt

        fade_out = max(0.0, dur - 1.8)
        fc_parts.append(
            f"{cur_stream}fade=t=in:st=0:d=0.9,fade=t=out:st={fade_out:.3f}:d=1.8,format=yuv420p[vout]"
        )

        subprocess.run(
            [
                "ffmpeg",
                "-y",
                "-v",
                "error",
                *inputs,
                "-filter_complex",
                ";".join(fc_parts),
                "-map",
                "[vout]",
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


def main() -> None:
    ap = argparse.ArgumentParser(description="2-Minute Maptrax + Kubota Fuel Cell Flagship Showcase")
    ap.add_argument("--instance", default="kubota-maptrax-show", help="Gearbox instance name")
    ap.add_argument("--headless", metavar="WxH", help="Run offscreen headless (e.g. 1920x1080)")
    ap.add_argument("--record", type=Path, help="Record final showcase MP4 to this path")
    ap.add_argument("--shutter", type=int, default=2, help="Blending shutter frames per video frame (default: 2)")
    ap.add_argument("--snapshots", type=Path, help="Optional directory for verification PNGs")
    ap.add_argument("--keep", action="store_true", help="Keep instance alive after exit")
    ap.add_argument("--repolish", type=Path, help="Skip simulation and re-burn overlays onto an existing raw MP4")
    args = ap.parse_args()

    if args.repolish:
        if not args.record:
            raise SystemExit("--repolish requires --record <output.mp4>")
        meta_path = args.repolish.with_name(args.repolish.stem.replace("_raw", "") + "_tyre_log.json")
        tyre_log, path_offset = [], 0.0
        if meta_path.is_file():
            meta = json.loads(meta_path.read_text())
            tyre_log = meta.get("samples", [])
            path_offset = float(meta.get("offset", 0.0))
        print(f"[show] repolishing {args.repolish} ({len(tyre_log)} tyre samples) -> {args.record}", flush=True)
        polish_video(args.repolish, args.record, tyre_log, path_offset)
        final_dur = video_duration(args.record)
        size_mb = args.record.stat().st_size / (1024 * 1024)
        print(f"[show] repolished video ready: {args.record} ({final_dur:.1f} s, {size_mb:.1f} MiB)", flush=True)
        return

    planner, part, plan, turns = plan_maptrax_field()
    assignments = pick_four_assignments(part, plan)
    print(
        f"[maptrax] planned {planner.total_area():.0f} m² field: "
        f"{len(part['headlands'])} headlands, {len(part['swaths'])} swaths, {len(turns)} Dubins turns",
        flush=True,
    )
    for a in assignments:
        print(
            f"  {a['name']} ({a['role']:13s}): E={a['e0']:6.1f} N={a['n0']:6.1f} "
            f"yaw={a['yaw_deg']:5.1f}° swath_len={a['dist']:.1f} m",
            flush=True,
        )

    env = ensure_vulkan_env(os.environ)
    env["GEARBOX_INSTANCE"] = args.instance
    os.environ.update(env)
    launched = False
    workers: list[subprocess.Popen] = []

    try:
        run_cmd = [GB, "run", "--name", args.instance, "--ephemeral", "--detach"]
        if args.headless:
            run_cmd += ["--headless", args.headless]
        print(
            f"[show] launching `{args.instance}`"
            + (f" headless {args.headless}" if args.headless else " (windowed)"),
            flush=True,
        )
        subprocess.run(run_cmd, env=env, check=True)
        launched = True
        gb_run(env, "instance", "wait", "--timeout", "45", timeout=50.0)

        gb = Gearbox(instance=args.instance)
        gb.wait_ready()

        draw_maptrax_plan(gb, part, turns, full=True)

        print("[show] spawning 4 Kubota Fuel Cell + Knoche Crossmax 600 rigs across field...", flush=True)
        for i, a in enumerate(assignments, start=1):
            gb_run(
                env, "spawn", "machine", TRACTOR_USD,
                "--machine", a["name"],
                "--at", f"{a['n0']:.2f}", f"{a['e0']:.2f}",
                "--yaw", f"{a['yaw_deg']:.2f}",
                timeout=45.0,
            )
            gb_run(
                env, "spawn", "machine", HARROW_USD,
                "--machine", f"h{i}",
                "--at", f"{a['hn']:.2f}", f"{a['he']:.2f}",
                "--yaw", f"{a['yaw_deg']:.2f}",
                timeout=45.0,
            )

        gb_run(env, "scene", "play")
        time.sleep(1.5)

        print("[show] attaching harrows and settling working hitches...", flush=True)
        for i, a in enumerate(assignments, start=1):
            gb_run(env, "machine", "tools", "attach", f"h{i}", "--machine", a["name"], "--hitch", "rear_three_point", "--teleport")
        time.sleep(1.0)
        for a in assignments:
            gb_run(env, "machine", "cmd", "--machine", a["name"], "hitch_rear", "position=0.0", "float=true")
        t_settle = read_world_s(gb)
        while read_world_s(gb) - t_settle < 2.5:
            time.sleep(0.05)

        handles = {a["name"]: gb.machine(a["name"], timeout=20.0) for a in assignments}
        spawn_en = {a["name"]: (a["e0"], a["n0"]) for a in assignments}
        fc1_handle = handles["fc1"]
        tracker = SmoothPositionTracker(handles, spawn_en)

        views, tf_events = build_camera_script()
        gb_run(env, "instance", "camera", *camera_args_from_view(views[0][1]))

        print("[show] starting 4 autonomous full-length multi-pass rigs...", flush=True)
        workers = [start_drive_worker(env, a) for a in assignments]

        t_roll = read_world_s(gb)
        while True:
            w_now = read_world_s(gb)
            tracker.sample(w_now)
            if w_now - t_roll >= 3.0:
                break
            time.sleep(0.03)

        # Full all-to-all Spatial CBBA peer-to-peer mesh (K4: all 6 bidirectional links!)
        cbba_pairs = [
            ("fc1", "fc2"),
            ("fc1", "fc3"),
            ("fc1", "fc4"),
            ("fc2", "fc3"),
            ("fc2", "fc4"),
            ("fc3", "fc4"),
        ]
        set_cbba_nodes(gb, ["fc1", "fc2", "fc3", "fc4"], on=True)
        draw_cbba_links(gb, tracker.sample(read_world_s(gb)), cbba_pairs, fade=1.0)
        last_cbba_update = -1.0
        cbba_nodes_mode = "all"

        plan_file = Path(tempfile.gettempdir()) / f"{args.instance}_camera.path"
        plan_lines = [f"{at:.2f} {v}\n" for at, v in views] + [f"{at:.2f} {ev}\n" for at, ev in tf_events]
        plan_file.write_text("".join(plan_lines))

        raw_video: Path | None = None
        if args.record:
            args.record.parent.mkdir(parents=True, exist_ok=True)
            raw_video = args.record.with_name(args.record.stem + "_raw.mp4")
            raw_video.unlink(missing_ok=True)
            print(f"[show] starting 60fps 2-min recording (shutter={args.shutter}) -> {raw_video}", flush=True)
            gb_run(env, "instance", "record", "start", "--shutter", str(args.shutter), str(raw_video), timeout=30.0)

        t0 = read_world_s(gb)
        gb_run(env, "instance", "camera", "path", str(plan_file))
        path_offset = read_world_s(gb) - t0

        triggered: set[str] = set()
        tyre_log: list[dict] = []
        last_tyre_sample = -1.0

        snap_schedule = [
            (25.5,  "01_tillage_macro"),
            (43.5,  "02_deflate_arrows"),
            (52.0,  "03_inflate_arrows"),
            (116.5, "04_full_field_ends"),
        ] if args.snapshots else []
        if args.snapshots:
            args.snapshots.mkdir(parents=True, exist_ok=True)
        snapped: set[int] = set()

        end_s = TOTAL_FILM_S + 1.0
        last_print = 0.0
        while True:
            sim_t = read_world_s(gb)
            elapsed = sim_t - t0
            now_wall = time.monotonic()
            if now_wall - last_print >= 2.0:
                print(f"\r[show] sim {elapsed:5.1f} / {end_s:.1f} s", end="", flush=True)
                last_print = now_wall

            # Update live Spatial CBBA consensus arcs smoothly EVERY rendered frame (60 Hz)
            # with smooth 0.8 s fade-in/fade-out and ZERO clear/blink jumps!
            cbba_active = False
            if elapsed < 12.8:
                cbba_active = True
                active_pairs = cbba_pairs
                desired_nodes = "all"
                fade = 1.0 if elapsed < 12.0 else max(0.0, (12.8 - elapsed) / 0.8)
            elif 79.0 <= elapsed <= 90.5:
                cbba_active = True
                active_pairs = cbba_pairs
                desired_nodes = "all"
                if elapsed < 79.8:
                    fade = (elapsed - 79.0) / 0.8
                elif elapsed > 89.7:
                    fade = max(0.0, (90.5 - elapsed) / 0.8)
                else:
                    fade = 1.0
            elif elapsed >= 108.0:
                cbba_active = True
                active_pairs = cbba_pairs
                desired_nodes = "all"
                fade = min(1.0, (elapsed - 108.0) / 0.8)
            else:
                desired_nodes = "none"
                fade = 0.0

            # Keep velocity tracker warm right before CBBA windows re-open
            if cbba_active or (78.0 <= elapsed < 79.0) or (107.0 <= elapsed < 108.0):
                positions_now = tracker.sample(sim_t)
                if cbba_active and elapsed - last_cbba_update >= 0.015:
                    if desired_nodes != cbba_nodes_mode:
                        set_cbba_nodes(gb, [], on=False)
                        if desired_nodes == "all":
                            set_cbba_nodes(gb, ["fc1", "fc2", "fc3", "fc4"], on=True)
                        elif desired_nodes == "pair":
                            set_cbba_nodes(gb, ["fc1", "fc3"], on=True)
                        cbba_nodes_mode = desired_nodes
                    draw_cbba_links(gb, positions_now, active_pairs, fade=fade)
                    last_cbba_update = elapsed

            # t = 12.8 s: Clear interior wirelines & CBBA arcs so tillage macro & tyre acts are 100% natural!
            if "clear_swaths" not in triggered and elapsed >= 12.8:
                clear_interior_overlays(gb)
                clear_cbba_links(gb)
                cbba_nodes_mode = "none"
                triggered.add("clear_swaths")

            # t = 90.5 s: Clear headland CBBA pulse cleanly once turns complete
            if "clear_cbba_mid" not in triggered and elapsed >= 90.5:
                clear_cbba_links(gb)
                cbba_nodes_mode = "none"
                triggered.add("clear_cbba_mid")

            # t = 31.0 s: Pump fc1 tyres up to firm 3.6 bar transport pressure before Act 3
            if "tyre_hi" not in triggered and elapsed >= 31.0:
                print("\n[show] tyre-pressure -> 3.6 bar (transport)", flush=True)
                workers.append(subprocess.Popen(
                    [GB, "--timeout", "30", "machine", "tyre-pressure", "3.6", "--machine", "fc1", "--reuse-session"],
                    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                ))
                triggered.add("tyre_hi")

            # t = 39.2 s: Live deflation 3.6 -> 0.55 bar + glowing amber DOWN/OUTWARD 3D wheel arrows!
            if "tyre_lo" not in triggered and elapsed >= 39.2:
                print("\n[show] tyre-pressure -> 0.55 bar (DEFLATE + glowing amber 3D arrows)", flush=True)
                draw_wheel_pressure_arrows(gb, "deflate")
                workers.append(subprocess.Popen(
                    [GB, "--timeout", "30", "machine", "tyre-pressure", "0.55", "--machine", "fc1", "--reuse-session"],
                    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                ))
                triggered.add("tyre_lo")

            # t = 49.2 s: Re-inflate 0.55 -> 1.8 bar + glowing emerald UP/INWARD 3D wheel arrows!
            if "tyre_work" not in triggered and elapsed >= 49.2:
                print("\n[show] tyre-pressure -> 1.8 bar (INFLATE + glowing emerald 3D arrows)", flush=True)
                draw_wheel_pressure_arrows(gb, "inflate")
                workers.append(subprocess.Popen(
                    [GB, "--timeout", "30", "machine", "tyre-pressure", "1.8", "--machine", "fc1", "--reuse-session"],
                    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                ))
                triggered.add("tyre_work")

            # t = 57.2 s: Clear wheel arrows cleanly before the live 3D TF tree act!
            if "clear_arrows" not in triggered and elapsed >= 57.2:
                gb.draw.clear("tyre/arrows")
                triggered.add("clear_arrows")

            # t = 110.0 s: Bring back delicate Maptrax wirelines for the closing panorama!
            if "finale_plan" not in triggered and elapsed >= 110.0:
                draw_maptrax_plan(gb, part, turns, full=True)
                triggered.add("finale_plan")

            # Log real Gearbox rear-tyre telemetry across Act 3 (36..58 s)
            if 36.0 <= elapsed <= 58.0 and elapsed - last_tyre_sample >= 0.40:
                st = fc1_handle.state()
                if st is not None and st.props:
                    p = unpack_map(st.props) if isinstance(st.props, (bytes, bytearray)) else st.props
                    try:
                        tyre_log.append({
                            "t": round(elapsed, 2),
                            "bar": float(p.get("link.wheel_rear_left.tyre_pressure_bar", 1.8)),
                            "defl_mm": float(p.get("link.wheel_rear_left.tyre_deflection_m", 0.0)) * 1000.0,
                            "patch_mm": float(p.get("link.wheel_rear_left.tyre_patch_length_m", 0.0)) * 1000.0,
                            "area_m2": float(p.get("link.wheel_rear_left.tyre_tread_area_m2", 0.0)),
                        })
                        last_tyre_sample = elapsed
                    except ValueError:
                        pass

            for idx_s, (st_t, label) in enumerate(snap_schedule):
                if idx_s not in snapped and elapsed >= st_t:
                    snap_path = args.snapshots / f"{label}.png"
                    gb_run(env, "instance", "screenshot", str(snap_path), "--viewport", timeout=30.0)
                    snapped.add(idx_s)

            if elapsed >= end_s:
                break
            time.sleep(0.008 if cbba_active else 0.05)
        print(flush=True)

        if tyre_log:
            lo_bar = min(x["bar"] for x in tyre_log)
            hi_bar = max(x["bar"] for x in tyre_log)
            max_defl = max(x["defl_mm"] for x in tyre_log)
            max_patch = max(x["patch_mm"] for x in tyre_log)
            print(
                f"[show] logged {len(tyre_log)} tyre samples: "
                f"pressure {hi_bar:.2f} -> {lo_bar:.2f} bar, max defl={max_defl:.1f} mm, max patch={max_patch:.0f} mm",
                flush=True,
            )

        if args.record and raw_video is not None:
            print("[show] stopping recording and waiting for MP4 finalization...", flush=True)
            gb_run(env, "instance", "record", "stop", timeout=30.0)
            for _ in range(900):
                dur = video_duration(raw_video)
                if dur is not None:
                    meta_path = args.record.with_name(args.record.stem + "_tyre_log.json")
                    meta_path.write_text(json.dumps({"offset": path_offset, "samples": tyre_log}, indent=2))
                    print(f"[show] raw capture finished ({dur:.1f} s); burning captions & live tyre HUD -> {args.record}", flush=True)
                    polish_video(raw_video, args.record, tyre_log, path_offset)
                    final_dur = video_duration(args.record)
                    size_mb = args.record.stat().st_size / (1024 * 1024)
                    print(f"[show] 2-min showcase video ready: {args.record} ({final_dur:.1f} s, {size_mb:.1f} MiB)", flush=True)
                    break
                time.sleep(0.25)
            else:
                raise RuntimeError(f"recording {raw_video} never finalized")

        print("[show] done!", flush=True)
    finally:
        for w in workers:
            if w.poll() is None:
                w.terminate()
        if launched and not args.keep:
            subprocess.run([GB, "instance", "stop"], env=env, capture_output=True)


if __name__ == "__main__":
    main()
