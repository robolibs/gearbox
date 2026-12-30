<div align="center">

<h1>gearbox-fields</h1>

<p><strong>Field ground cover for Bevy: grassland, harvested wheat, concrete yards, wheel trample maps, tillage, and gust-map wind.</strong></p>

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

## What is `gearbox-fields`?

`gearbox-fields` layers **interactive agricultural and outdoor ground surfaces** independently on top of a host's terrain geometry in Bevy. It handles instanced grass and wheat stubble vegetation, concrete yards with slab-joint weeds, bare planetary terrain frames, wheel trample deformation maps, tillage/tool contact updates, and shared wind gust maps.

## Main Plugin & System Sets

- **`FieldsPlugin`** — configures layout and vegetation densities, registers all embedded WESL shader libraries (`interaction.wesl`, `surface_detail.wesl`, `wind.wesl`, `canopy.wesl`, `ground.wesl`), and attaches field systems.
  - `layout: FieldLayout`
  - `grass_density: f32`
  - `stubble_density: f32`
  - `concrete_weed_density: f32`
- **`CoverUpdates`** (`SystemSet`) — orders field cover updates after host terrain updates.
- **`FieldInteractionUpdates`** (`SystemSet`) — orders wheel trample and tillage interaction systems.

## Environment Configuration

When initialized with `FieldsPlugin::default()`:

| Env Variable | Default | Purpose |
| --- | --- | --- |
| `GEARBOX_GRASS_DENSITY` | `6000.0` | Grassland instanced vegetation density |
| `GEARBOX_STUBBLE_DENSITY` | `6000.0` | Harvested-wheat stubble density |
| `GEARBOX_CONCRETE_WEEDS` | `36.0` | Weeds per m² rooted in concrete slab joints |

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `grassland/` & `harvested_wheat/` | Bundled agricultural field surface definitions and vegetation |
| `concrete/` & `bare/` | Concrete yard slabs (with joint weeds) and bare planetary surface frames (`PlanetSurfaceFrame`, `PlanetSurfaceUpdates`) |
| `blades.rs`, `canopy.rs`, `clumps/`, `sieve.rs` | Instanced blade/clump geometry, canopy shading, and placement filtering |
| `contacts.rs` & `trample.rs` | Wheel contact tracking (`WheelContact`, `WheelContacts`) and deformable trample maps |
| `tillage/` | Soil/implement interaction (`ToolContact`, `ToolContacts`, `ToolKind`) |
| `wind_map.rs` | Shared gust-map wind field driving vegetation sway |
| `heights.rs` & `host.rs` | Terrain height grid bridge (`HeightGrid`, `HeightSource`, `CoverTerrain`, `CoverHeights`, `CoverSurfaceMesh`, `CoverBackdrop`, `CoverWind`, `CoverTerrainRoots`) |
| `layout.rs` / `layout/` / `layouts/` | Field bounds, hollows, and relief (`FieldBounds`, `FieldLayout`, `Hollows`, `ReliefSpec`) |
| `profile.rs` | Ground/material/vegetation profile definitions (`FieldProfile`, `FieldProfiles`, `GroundSurface`, `MaterialSurface`, `SurfaceGeometry`, `VegetationLayer`, `WheelMapParams`, `WheelResponse`) |
| `render.rs`, `runtime.rs`, `reset.rs`, `textures.rs` | Rendering helpers (`NoVegetation`), runtime image helpers (`CoverPending`, `heightmap_image`), and `reset_field_interactions` |
| `shaders/` | WESL shader libraries loaded by `FieldsPlugin` |

## Usage

```sh
cargo check -p gearbox-fields
cargo test -p gearbox-fields
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
