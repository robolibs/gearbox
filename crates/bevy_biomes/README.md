<div align="center">

<h1>bevy_biomes</h1>

<p><strong>Ground cover, biome transitions, and airborne motes (dust, pollen, chaff) for Bevy scenes.</strong></p>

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

## What is `bevy_biomes`?

`bevy_biomes` is a package in the **`robolibs/gearbox`** simulation workspace responsible for **defining what covers the ground at any point in a Bevy world, how neighboring biomes blend into each other, and what particles drift in the air above them** (such as dust, pollen, and chaff) so scenes look natural instead of sterile.

It works as a self-contained Bevy plugin (`BiomesPlugin`) that registers the resources and particle systems needed by higher-level crates such as `gearbox-fields`.

## Main Plugin & Resources

- **`BiomesPlugin`** — Bevy `Plugin` that initializes:
  - `Covers` resource (layer-by-layer definitions of each ground cover)
  - `AmbientWind` resource (wind driving airborne particles)
  - `MoteBudget` resource (limits active mote/particle counts)
  - `motes::MotesPlugin` (spawns and updates drifting dust, pollen, and chaff)

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `biome.rs` | Core biome definitions: `Biome`, `Border`, `Field`, and `Land` |
| `climate.rs` | Local climate parameters and moisture helpers (`Climate`, `damp`) |
| `blend.rs` | Spatial lookup and smooth transitions between biomes (`Biomes`, `Mix`, `Region`, `MOST`) |
| `layer.rs` | Vertical cover descriptions and particle/plant metadata (`Cover`, `Covers`, `Plants`, `Motes`, `MoteKind`) |
| `motes.rs` | Airborne mote simulation and rendering plugin (`MotesPlugin`, `AmbientWind`, `MoteBudget`) |
| `shaders/` | GPU shaders used for biome blending and airborne motes |

## The Two Biome Families (`Land` vs `Field`)

`bevy_biomes` deliberately separates natural ground from worked/paved ground because **they meet differently**:

- **`Land` (19 natural biomes)** — what grows on its own when nobody tends it; adjacent lands blend gradually over tens of metres:
  `Grassland`, `Steppe`, `Savanna`, `Tundra`, `Taiga`, `TemperateForest`, `TropicalForest`, `Chaparral`, `MediterraneanShrubland`, `XericShrubland`, `Wetland`, `Mangrove`, `Desert`, `ColdDesert`, `Alpine`, `Volcanic`, `IceCap`, `Barren`, `Ocean`
- **`Field` (17 worked or paved parcels)** — land someone farms or paves; fields keep a **crisp plough/kerb edge**:
  `Meadow`, `Pasture`, `Wheat`, `Stubble`, `Maize`, `Rapeseed`, `Potato`, `Beet`, `Ploughed`, `Seeded`, `Orchard`, `Vineyard`, `Yard`, `Gravel`, `Track`, `Asphalt`, `Pond`

## Key Public API

| Category | Exports |
| --- | --- |
| **Plugin** | `BiomesPlugin` |
| **Biome Types** | `Biome`, `Border`, `Field`, `Land` |
| **Blending & Lookup** | `Biomes`, `Mix`, `Region`, `MOST` |
| **Climate** | `Climate`, `damp` |
| **Covers & Air** | `Cover`, `Covers`, `Plants`, `Motes`, `MoteKind`, `AmbientWind`, `MoteBudget` |

## Prerequisites

- Rust toolchain (Edition `2024`)
- Full clone of [`robolibs/gearbox`](https://github.com/robolibs/gearbox) (with submodules)

## Usage

Register `BiomesPlugin` on your Bevy `App`:

```rust
use bevy::prelude::*;
use bevy_biomes::BiomesPlugin;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(BiomesPlugin)
        .run();
}
```

Check or test just this crate from the `gearbox` workspace root:

```sh
cargo check -p bevy_biomes
cargo test -p bevy_biomes
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
