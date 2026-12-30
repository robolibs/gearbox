<div align="center">

<h1>gearbox-planet</h1>

<p><strong>GPU-driven, crack-free CDLOD cube-sphere planet renderer for Bevy, integrated with <code>gearbox-globe</code>.</strong></p>

<p>
  <img alt="workspace" src="https://img.shields.io/badge/workspace-gearbox%20v0.1.0-2563eb?style=flat-square&labelColor=1e293b" />
  <img alt="rust" src="https://img.shields.io/badge/rust-edition%202024-dea584?style=flat-square&labelColor=1e293b" />
  <img alt="engine" src="https://img.shields.io/badge/engine-Bevy-222222?style=flat-square&labelColor=1e293b" />
  <img alt="license" src="https://img.shields.io/badge/license-MIT-16a34a?style=flat-square&labelColor=1e293b" />
</p>

<p>
  <a href="../../README.md">← Back to <code>gearbox</code></a> •
  <a href="https://github.com/robolibs/gearbox">Repository</a>
</p>

</div>

---

## What is `gearbox-planet`?

`gearbox-planet` renders **a continuous planet from orbit all the way down to field level** using a GPU-driven, crack-free **CDLOD cube-sphere quadtree** whose tile heights are baked on the GPU.

It adapts [`terra`](https://github.com/ahmadaliadeel/terra) as a library inside Gearbox, with three key changes from upstream:
1. It does **not** spawn its own solar system — Gearbox decides where the planet lives in its `big_space` site grid.
2. All shaders (`terrain.wesl`, `tile_bake.wgsl`, `water.wesl`) are **embedded** directly into the crate rather than loaded from an external assets directory.
3. The debug overlay is trimmed down to the flags the tile selector actually reads.

## Main Plugin: `PlanetPlugin`

`PlanetPlugin` prepares everything needed to render planets (without spawning one itself — call `spawn_planet` for that):
- Ensures `gearbox_globe::surface::PlanetSurfaceShaderPlugin` is registered
- Loads embedded shaders (`terrain.wesl`, `tile_bake.wgsl`, `water.wesl`)
- Registers `MaterialPlugin<TerrainMaterial>`, `MaterialPlugin<WaterMaterial>`, and `TileBakePlugin`
- Initializes `TileBakeQueue` and `DebugSettings` resources
- Schedules `planet::quadtree::select_and_sync` in `PostUpdate` (after `TransformSystems::Propagate` for `big_space` recentering, before `VisibilitySystems::VisibilityPropagate`)

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `config.rs` | `PlanetConfig` and atmospheric `Air` settings |
| `debug.rs` | `DebugSettings` flags read by the quadtree selector |
| `planet/` | Quadtree selection (`quadtree::select_and_sync`), GPU tile baking (`bake::TileBakePlugin`, `TileBakeQueue`), `TerrainMaterial`, `WaterMaterial`, and planet helpers (`PlanetView`, `martian_air`, `nearest_planet`, `planet_view`, `set_dust`, `spawn_planet`) |

## Key Public API

- **`PlanetPlugin`**, **`PlanetConfig`**, **`Air`**, **`DebugSettings`**
- **`spawn_planet`**, **`planet_view`**, **`nearest_planet`**, **`set_dust`**, **`martian_air`**, **`PlanetView`**

## Usage

```sh
cargo check -p gearbox-planet
cargo test -p gearbox-planet
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
