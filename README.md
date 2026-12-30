<div align="center">

<h1>gearbox</h1>

<p><strong>Multi-world USD robotics, tractor, and planetary simulator built in Rust with Bevy 0.20, <code>big_space</code>, and <code>agentio</code>.</strong></p>

<p>
  <img alt="workspace" src="https://img.shields.io/badge/workspace-v0.1.0-2563eb?style=flat-square&labelColor=1e293b" />
  <img alt="rust" src="https://img.shields.io/badge/rust-edition%202024-dea584?style=flat-square&labelColor=1e293b" />
  <img alt="engine" src="https://img.shields.io/badge/engine-Bevy%200.20.1-222222?style=flat-square&labelColor=1e293b" />
  <img alt="worlds" src="https://img.shields.io/badge/worlds-Earth%20%7C%20Mars%20%7C%20Moon-0ea5e9?style=flat-square&labelColor=1e293b" />
  <img alt="license" src="https://img.shields.io/badge/license-MIT-16a34a?style=flat-square&labelColor=1e293b" />
  <img alt="nix" src="https://img.shields.io/badge/nix-flake-5277c3?style=flat-square&labelColor=1e293b" />
  <img alt="crates" src="https://img.shields.io/badge/crates-10%20%2B%20app-7c3aed?style=flat-square&labelColor=1e293b" />
</p>

<p>
  <a href="#-what-is-gearbox">What is Gearbox?</a> •
  <a href="#-supported-worlds">Worlds</a> •
  <a href="#-architecture">Architecture</a> •
  <a href="#-workspace-packages">Packages</a> •
  <a href="#-getting-started">Getting Started</a> •
  <a href="#-cli--api-overview">CLI &amp; API</a> •
  <a href="#-license">License</a>
</p>

</div>

---

## 🎯 What is Gearbox?

**Gearbox** is a **3D robotics and agricultural/planetary simulator** written in Rust. If you are new to the project, think of it as a complete virtual world where you can:

1. **Load real 3D machines** (tractors, rovers, robotic arms, implements) described in **USD** files.
2. **Simulate them on Earth, Mars, or the Moon** — complete with gravity, weather, sunlight by calendar/hour, atmospheric dust, rain, soil moisture, and GPU-rendered planetary terrain from orbit down to field level.
3. **Interact with crops and ground cover** — instanced grassland, harvested wheat stubble, concrete yards with slab-joint weeds, deformable wheel trample maps, tillage tool contacts, and an off-Earth greenhouse model based on **NASA's Modified Energy Cascade (MEC)**.
4. **Drive, inspect, and automate everything remotely** — every simulator process exposes a `HostBus` and each simulated machine exposes its own cryptographically identified `MachineAgent` over [`agentio`](https://github.com/robolibs/agentio) / [`peerbus`](https://github.com/robolibs/peerbus).

The desktop UI shell is hosted by `mara` (window, ribbons, and panes), **Bevy 0.20.1** renders the 3D world into its viewport, and **`big_space`** provides floating-origin `i64` coordinates so planetary-scale worlds stay numerically precise.

## 🌍 Supported Worlds (`GEARBOX_PLANET`)

Set `GEARBOX_PLANET=earth|mars|moon` (defaults to `earth`):

| World | Radius | Gravity | Solar Day | Year Length | Environment Highlights |
| --- | ---: | ---: | ---: | ---: | --- |
| **Earth** (`earth`) | `6,371 km` | `9.81 m/s²` | `86,400 s` | `365 days` | WGS84/ENU geodesy (`concord`), rain, soil moisture, orchards, fields |
| **Mars** (`mars`) | `3,389.5 km` | `3.711 m/s²` | `88,775 s` | `669 sols` | Dust optical depth (`dust_tau`), Mars base, rovers, greenhouses |
| **Moon** (`moon`) | `1,737.4 km` | `1.62 m/s²` | `2,551,443 s` | `13 lunar days` | Regolith surface shading and low-gravity physics |

## 🧭 Architecture

```mermaid
graph TD
    subgraph App["Shipped Binary & CLI"]
        bin["bin/gearbox (UI + headless simulator)"]
        cli["gearbox-cli (command dispatch)"]
        bin --> cli
    end

    subgraph Comms["Networking & Tool API"]
        api["gearbox-api (HostBus, MachineAgent, Client)"]
        agentio["robolibs/agentio + peerbus + datapod"]
        cli --> api
        api --> agentio
    end

    subgraph World["Planet, Weather & Ground"]
        planet["gearbox-planet (CDLOD cube-sphere GPU terrain)"]
        globe["gearbox-globe (WGS84 / ECEF / Datum frames)"]
        weather["bevy_weather (sun, haze, clouds, dust, rain)"]
        biomes["bevy_biomes (19 Land + 17 Field biomes & motes)"]
        fields["gearbox-fields (grass, stubble, trample, tillage)"]
        planet --> globe
        globe --> concord["robolibs/concord"]
        fields --> biomes
        fields --> weather
    end

    subgraph Systems["Simulation Subsystems"]
        controls["gearbox-controls (safety-gated gamepad router)"]
        greenhouse["gearbox-greenhouse (NASA MEC crop chamber)"]
        molla["molla-arm-demos (Franka, Sharpa, suction, tendon)"]
    end

    bin --> api
    bin --> planet
    bin --> fields
    bin --> controls
    bin --> greenhouse
```

## 📦 Workspace Packages

### Main Application

| Package | Path | What It Does |
| --- | --- | --- |
| **`gearbox`** | [`bin/gearbox`](https://github.com/robolibs/gearbox/tree/develop/bin/gearbox) | Unified shipped binary combining the `mara` UI shell, Bevy renderer, multi-USD loader, physics engine, sensors (cameras, radio, generic), terrain, greenhouse, headless mode, and CLI dispatch (`gearbox_cli::run()`). |

### Library Crates (`crates/`)

| Crate | Plain-English Summary |
| --- | --- |
| **[`bevy_biomes`](crates/bevy_biomes/README.md)** | Defines **what covers the ground** (19 natural `Land` biomes + 17 worked/paved `Field` biomes), how adjacent biomes blend, and airborne particles (dust, pollen, chaff). |
| **[`bevy_weather`](crates/bevy_weather/README.md)** | Controls **sun position by calendar/hour, sky lighting, haze, volumetric clouds, wind, Earth rain/soil moisture, and Mars dust storms**. |
| **[`gearbox-api`](crates/gearbox-api/README.md)** | The **remote API and wire contract** built on `agentio`/`peerbus`/`datapod`: `HostBus`, `MachineAgent`, `Client`, debug drawing, sensors, and Bevy plugins (`--features bevy`). |
| **[`gearbox-cli`](crates/gearbox-cli/README.md)** | Lightweight **CLI dispatch library** (15 subcommand modules) with a Bevy-free `main.rs` so CLI tests compile fast without rendering deps. |
| **[`gearbox-controls`](crates/gearbox-controls/README.md)** | Engine-independent **layered gamepad router** (`Camera`, `Vehicle`, `Machine`, `Inactive`) with arm-on-release safety interlock. |
| **[`gearbox-fields`](crates/gearbox-fields/README.md)** | Interactive **field ground cover for Bevy**: grassland, wheat stubble, concrete yards with slab-joint weeds, wheel trample maps, tillage contacts, and gust-map wind. |
| **[`gearbox-globe`](crates/gearbox-globe/README.md)** | **Planetary coordinates & tangent frames (`Datum`)** translating WGS84/ECEF to local `+X north, +Y up, +Z east` metres, plus a unified global terrain height model for Earth, Mars, and Moon. |
| **[`gearbox-greenhouse`](crates/gearbox-greenhouse/README.md)** | Off-Earth **plant growth chamber simulation** using **NASA's Modified Energy Cascade (MEC)** crop equations, CO₂/O₂/water exchange, grow lamps, power bus, and faults/repairs. |
| **[`gearbox-planet`](crates/gearbox-planet/README.md)** | GPU-driven, crack-free **CDLOD cube-sphere planet renderer** (adapted from `terra`) refining terrain from orbit down to field level with embedded WESL/WGSL shaders. |
| **[`molla-arm-demos`](crates/molla-arm-demos/README.md)** | Robotic manipulation demos: Franka arm, Franka swarm, Sharpa dexterous hand, apple suction gripper, tendon-pulley mechanism, and convex-cone contacts. |

### Companion Directories

| Directory | Contents |
| --- | --- |
| `assets/` | USD assets and scenes (`machines`, `mars_base/`, `orchard/`) |
| `docs/` | Deep design specs & guides (`CLI.md`, `SCHEMA.md`, `PLANET_WORLDS.md`, `MOLLA_BACKEND.md`, `TYRE_PERFORMANCE.md`, `GRASS_PLAN.md`, `DRAW_DATA_GUIDE.md`, `DRAW_DATA_PROTOCOL.md`, `specs/`) |
| `packages/` | Companion tooling packages (`rerun/`, `rungear/`) |
| `scripts/` | Benchmark, capture, probe, asset-building, and live-test scripts (e.g., `build_demarke_barn.py`, `bench-draw-data.sh`, `record-birds.sh`) |
| `tests/` | Python integration & visual regression tests (`test_gearbox_client.py`, `test_draw_world.py`, `test_bird_mpc.py`, `draw_*_images.py`) |
| `vendor/` | Vendored workspace dependencies (including `vendor/bevy_render` and `vendor/mara`) |

## 📋 Prerequisites

- **Rust toolchain** (Edition `2024`)
- **Git** with submodule support (`.gitmodules`)
- **GPU drivers & system graphics libraries** required by Bevy `0.20.1` (X11/Wayland on Linux, DX12/Vulkan on Windows, Metal on macOS)
- **Python 3** *(optional, for running scripts in `scripts/` and integration tests in `tests/`)*
- **Nix with flakes** *(optional, for reproducible dev shells via `flake.nix`)*

## 🚀 Getting Started

```sh
# Clone with submodules
git clone --recurse-submodules https://github.com/robolibs/gearbox.git
cd gearbox

# Build the entire workspace
cargo build --workspace

# Inspect CLI commands quickly (without compiling Bevy)
cargo run -p gearbox-cli -- --help

# Enter the reproducible Nix shell (optional)
nix develop
```

### Useful Environment Variables

| Variable | Default | Purpose |
| --- | --- | --- |
| `GEARBOX_PLANET` | `earth` | Choose active world: `earth`, `mars`, or `moon` |
| `GEARBOX_GRASS_DENSITY` | `6000.0` | Grassland vegetation density (`gearbox-fields`) |
| `GEARBOX_STUBBLE_DENSITY` | `6000.0` | Harvested-wheat stubble density (`gearbox-fields`) |
| `GEARBOX_CONCRETE_WEEDS` | `36.0` | Weeds per m² in concrete slab joints (`gearbox-fields`) |
| `GEARBOX_LOG_FILE` | *(auto)* | Mirror trace logs, panics, and backtraces to a file |

## 🖥️ CLI & API Overview

### CLI Subcommand Areas (`crates/gearbox-cli/src/cli/`)

`access` • `api` • `clear` • `draw` • `draw_data` • `env` • `extension` • `greenhouse` • `instance` • `machine` • `peer` • `run` • `scene` • `select` • `spawn`

### Core Network Topics (`crates/gearbox-api/src/topics.rs`)

- **Host & Scene:** `/gearbox/info`, `/gearbox/scene/clock`, `/gearbox/scene/clock/state`, `/gearbox/scene/clear`, `/gearbox/scene/list`, `/gearbox/scene/events`, `/gearbox/select`, `/gearbox/machines/list`, `/gearbox/access/grant`
- **USD & Markers:** `/gearbox/usd/load`, `/gearbox/usd/delete`, `/gearbox/marker/set`, `/gearbox/marker/delete`
- **Environment & Greenhouse:** `/gearbox/fields/layout`, `/gearbox/weather`, `/gearbox/greenhouse/plants`, `/gearbox/greenhouse/rooms`, `/gearbox/greenhouse/act`
- **Debug Draw & Spatial Data:** `/gearbox/draw`, `/gearbox/draw/list`, `/gearbox/draw/data`, `/gearbox/draw/data/capabilities`, `/gearbox/draw/data/list`, `/gearbox/draw/data/status`
- **Per-Machine Topics:** `info`, `claim`, `release`, `session`, `cmd_vel`, `cmd`, `state`, `odom`

## 🛠️ Key Pinned Dependencies

From the root `Cargo.toml`:
- `bevy 0.20.1` (with `bevy_pbr`, `bevy_solari`, `bevy_picking`, `bevy_gizmos`, `ktx2`, `tiff`, `x11`, `wayland`, etc.)
- `big_space` (`i64`, `bevy_camera`) — floating-origin nested grids
- `robolibs/datapod` (`tag = "0.6.2"`) — shared zero-copy spatial wire types
- `robolibs/concord` (`tag = "v0.1.6"`) — WGS84/ENU geodesy
- `robolibs/peerbus` & `robolibs/agentio` — pinned revs for authenticated shared-memory/QUIC transport
- `clap 4.6`, `serde`, `serde_json`, `toml`, `libc`

## 📚 Further Reading

- In-repo docs: [`docs/CLI.md`](https://github.com/robolibs/gearbox/blob/develop/docs/CLI.md) • [`docs/PLANET_WORLDS.md`](https://github.com/robolibs/gearbox/blob/develop/docs/PLANET_WORLDS.md) • [`docs/SCHEMA.md`](https://github.com/robolibs/gearbox/blob/develop/docs/SCHEMA.md) • [`docs/DRAW_DATA_GUIDE.md`](https://github.com/robolibs/gearbox/blob/develop/docs/DRAW_DATA_GUIDE.md) • [`docs/TYRE_PERFORMANCE.md`](https://github.com/robolibs/gearbox/blob/develop/docs/TYRE_PERFORMANCE.md)
- Release history: [`CHANGELOG.md`](https://github.com/robolibs/gearbox/blob/develop/CHANGELOG.md)
- Automated workflows: `.github/workflows/book.yml` and `.github/workflows/release.yml`

## 🤝 Contributing

Contributions, bug reports, and pull requests are welcome against the **`develop`** branch.

## 📄 License

Declared as **`MIT`** in `Cargo.toml`.

> **Note:** Consider adding a root `LICENSE` file so GitHub automatically detects and displays the MIT license badge on the repository page.
