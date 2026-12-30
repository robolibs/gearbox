<div align="center">

<h1>gearbox-greenhouse</h1>

<p><strong>Off-Earth plant growth chamber simulation using NASA's Modified Energy Cascade crop model.</strong></p>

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

## What is `gearbox-greenhouse`?

`gearbox-greenhouse` is a pure-simulation crate (no rendering dependency) that models **a controlled-environment plant growth chamber off Earth** as deterministic numbers stepped over world time.

Crops grow according to **NASA's Modified Energy Cascade (MEC)** model, exchanging **CO₂, O₂, and water** with the room atmosphere. Grow lamps light the trays and draw electrical power; roots draw from nutrient tanks. A top-level **`House`** ties rooms, trays, lamps, tanks, power buses, faults, and repairs (by crew or robots) together.

## Module Breakdown

| Module | Exports | Responsibility |
| --- | --- | --- |
| `species.rs` | `Species`, `Edible`, `Form`, `Nutrition` | Crop species parameters and edible yield/nutrition data |
| `plant.rs` | `Plant`, `Stage`, `Exchange`, `Surroundings` | Per-plant growth stages and gas/water exchange using MEC |
| `air.rs` | `Air`, `Climate`, `Outside` | Room atmosphere (CO₂, O₂, humidity/climate) and external boundary |
| `lamp.rs` | `Lamp`, `Channels` | Multi-channel grow lamps and light delivery |
| `power.rs` | `Power` | Electrical power bus and load accounting |
| `water.rs` | `Tank`, `Medium` | Nutrient solution tanks and growing media |
| `house.rs` | `House`, `Room`, `Tray`, `Store`, `PlantId`, `Fault`, `Event` | Top-level greenhouse coordinator stepped on world time, including faults and repairs |

## Scientific Basis & Growth Forms

Crop response curves in `species.rs` follow **NASA's Modified Energy Cascade (MEC)** — *Life Support Baseline Values and Assumptions Document*, **NASA/TP-2015-218570 Rev1 (2018)**, §4.14, Tables 4-97 and 4-103 to 4-128 (after Cavazzoni, 2001). Each species uses a 5×5 bivariate polynomial `Fit([[f64; 5]; 5])` in photon flux (`PPF`, µmol/m²/s) and CO₂ concentration (µmol/mol), plus cardinal temperatures.

Plant geometry is categorized by `Form`: `Rosette`, `Vine`, `Bush`, `Grass`, `Legume`, `Creeper`, and root-crop rosette forms.

## Usage

```sh
cargo check -p gearbox-greenhouse
cargo test -p gearbox-greenhouse
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
