<div align="center">

<h1>gearbox-globe</h1>

<p><strong>Double-precision planetary coordinates, WGS84/ECEF tangent site frames (<code>Datum</code>), and shared global terrain height.</strong></p>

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

## What is `gearbox-globe`?

Global coordinates (WGS84 latitude/longitude/altitude or ECEF metres from Earth's centre) are exact, but awkward for physics and rendering because ECEF values are ~6.3 million metres with axes that don't match local ground.

`gearbox-globe` solves this by representing the planet as **local flat tangent frames (`Datum`)** — each anchored at a latitude/longitude with **+X north, +Y up, +Z east** — built on top of `robolibs/concord` (`to_ecf` / `to_wgs`). It also provides a single consistent terrain height model over the whole globe and supports non-Earth bodies via `Body`.

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `lib.rs` | `Geodetic`, `Datum` conversion math, and planetary frame constants |
| `body.rs` | Celestial body definition and active body selection (`Body`) |
| `terrain.rs` | Unified global terrain height model (`Terrain`, `PAD_FLAT_M`, `PAD_RELIEF_M`, `RELIEF_M`) |
| `noise.rs` / `regolith_noise.rs` | Procedural terrain and regolith height noise |
| `regolith.rs` | Regolith surface properties |
| `rocks.rs` | Procedural rock placement/definitions |
| `surface.rs` & `surface.wesl` | Shared planetary surface shader plugin (`surface::PlanetSurfaceShaderPlugin`) |

## Supported Celestial Bodies (`Body`)

Selected via `GEARBOX_PLANET=earth|mars|moon` (defaults to `Earth`):

| `Body` | Radius | Gravity |
| --- | ---: | ---: |
| `Earth` (`0`, default) | `6,371,000 m` | `9.81 m/s²` |
| `Mars` (`1`) | `3,389,500 m` | `3.711 m/s²` |
| `Moon` (`2`) | `1,737,400 m` | `1.62 m/s²` |

## Key Constants

| Constant | Value | Meaning |
| --- | --- | --- |
| `PLANET_RADIUS_M` | `6_371_000.0` | Mean sphere radius drawn for Earth and sky |
| `INSCRIBED_RADIUS_M` | `6_356_752.314_245` | Semi-minor WGS84 axis (largest sphere that fits inside the ellipsoid without poking through at high latitudes) |
| `DATUM_REACH_M` | `25_000.0` | Valid radius around a local `Datum` before curvature leans too far from true vertical |
| `REGION_SPACING_M` | `1.0e6` | Spacing between datums along X in the shared physics world |

## Key Public API

- **`Geodetic`** — `new(lat, lon, alt)`, `ecef()`, `ecef_on(body)`, `of_ecef(ecef)`, `of_ecef_on(ecef, body)`
- **`Body`** — selects Earth or non-Earth bodies (`Body::active()`)
- **`Terrain`** — shared height model with `PAD_FLAT_M`, `PAD_RELIEF_M`, `RELIEF_M`
- **`pub mod rocks`**, **`pub mod surface`**

## Usage

```sh
cargo check -p gearbox-globe
cargo test -p gearbox-globe
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
