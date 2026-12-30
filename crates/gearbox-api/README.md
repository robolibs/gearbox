<div align="center">

<h1>gearbox-api</h1>

<p><strong>Networked simulator &amp; machine API built on <code>agentio</code>, <code>peerbus</code>, and <code>datapod</code>.</strong></p>

<p>
  <img alt="workspace" src="https://img.shields.io/badge/workspace-gearbox%20v0.1.0-2563eb?style=flat-square&labelColor=1e293b" />
  <img alt="rust" src="https://img.shields.io/badge/rust-edition%202024-dea584?style=flat-square&labelColor=1e293b" />
  <img alt="license" src="https://img.shields.io/badge/license-MIT-16a34a?style=flat-square&labelColor=1e293b" />
</p>

<p>
  <a href="../../README.md">← Back to <code>gearbox</code></a> •
  <a href="https://github.com/robolibs/gearbox">Repository</a>
</p>

</div>

---

## What is `gearbox-api`?

`gearbox-api` defines the **communication contract and Bevy integration** for controlling and inspecting a running `gearbox` simulation over `agentio`:

- One **`HostBus`** per simulator process hosts the scene-level topics (clock, data uploads, debug drawing, weather, reset).
- One **`MachineAgent`** per simulated machine exposes that machine's control and telemetry topics under its own cryptographic identity.
- **`Client`** (and `MachineClient`) talk to both from CLI tools, scripts, or external robot controllers.

Enabling the **`bevy`** feature adds the Bevy plugins that wire `HostBus`, debug draw services, and USD asset loading straight into the simulator app.

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `host.rs` / `host/` | Simulator host bus (`HostBus`, `HostConfig`, `ClockLane`, `DataLane`, `DrawLane`, `MAX_PAYLOAD_BYTES`) |
| `machine.rs` | Per-machine agent and descriptors (`MachineAgent`, `MachineConfig`, `MachineLane`, `ControllerDesc`, `LinkDesc`, `ToolDesc`, `link_records_for`) |
| `client.rs` / `client/` | Client handles for talking to hosts and machines (`Client`, `MachineClient`, `DrawDataClient`, `DrawDataPipeline`, `DrawDataWriter`, upload/cancellation helpers) |
| `sensor.rs` | Sensor advertisement and frame records (`SensorAdvert`, `SensorFrame`, `SensorRecord`, `sensor_records`) |
| `view.rs` | Camera/home viewpoint placement (`ViewPlace`, `set_home_place`, `set_view_place`, `view_place`) |
| `draw.rs` / `draw_data/` | Remote debug drawing and data pipeline |
| `wire/` | Typed wire protocol messages (re-exported via `pub use wire::*`) |
| `topics.rs` / `registry.rs` | Topic naming and registry definitions |
| `tyres.rs` | Tyre model/parameter definitions |
| `fake.rs` | Test/mock helpers |
| `plugin/` *(feature `bevy`)* | Bevy plugins & resources: `GearboxBusPlugin`, `DrawServicePlugin`, `UsdLoaderPlugin`, `UsdMarkerPlugin`, `GearboxBus`, `WorldClock`, `WeatherRequest`, `WeatherReport`, `SceneObjects`, `SelectionState`, `PhysicsActive`, `MachineLoadQueue`, `MachineDeleteQueue`, `SimResetRequest`, etc. |

## Topic Reference (`src/topics.rs`)

Exact-match `peerbus` topic names (IDs travel inside payloads):

- **Host & Scene:** `/gearbox/info`, `/gearbox/scene/clock`, `/gearbox/scene/clock/state`, `/gearbox/scene/clear`, `/gearbox/scene/list`, `/gearbox/scene/events`, `/gearbox/select`, `/gearbox/machines/list`, `/gearbox/access/grant`
- **USD & Markers:** `/gearbox/usd/load`, `/gearbox/usd/delete`, `/gearbox/marker/set`, `/gearbox/marker/delete`
- **Debug Draw & Spatial Data:** `/gearbox/draw`, `/gearbox/draw/list`, `/gearbox/draw/data/capabilities`, `/gearbox/draw/data`, `/gearbox/draw/data/list`, `/gearbox/draw/data/status`
- **Environment & Greenhouse:** `/gearbox/fields/layout`, `/gearbox/weather`, `/gearbox/greenhouse/plants`, `/gearbox/greenhouse/rooms`, `/gearbox/greenhouse/act`
- **Per-Machine:** `info`, `claim`, `release`, `session`, `cmd_vel`, `cmd`, `state`, `odom`

## Cargo Features

- `default` — core API (`agentio`, `peerbus`, `datapod`, wire types, host, machine, client)
- `bevy` — enables `pub mod plugin` and Bevy simulator integration plugins

## Re-Exports

For convenience, `gearbox-api` re-exports `agentio`, `agentio::IdentitySource`, `datapod`, and `peerbus`.

## Usage

```sh
cargo check -p gearbox-api
cargo check -p gearbox-api --features bevy
cargo test -p gearbox-api
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
