<div align="center">

<h1>bevy_weather</h1>

<p><strong>Sun position by calendar and hour, daylight colour, atmospheric haze, volumetric clouds, dust, rain, and wind for Bevy.</strong></p>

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

## What is `bevy_weather`?

`bevy_weather` is a package in **`robolibs/gearbox`** that handles **sky, lighting, atmosphere, clouds, precipitation, and wind** for a Bevy scene — completely independent of the terrain underneath. It supports both **Earth** weather (including rain and soil moisture) and **Mars** skies (with optical dust depth `dust_tau`).

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `calendar.rs` | Planetary solar calendar and sun-angle calculation (`Planet`, `SolarCalendar`) |
| `clouds/` | Volumetric cloud rendering and configuration (`CloudsConfig`) |
| `daylight.rs` | Daylight color, illuminance, exposure, and sun-driven lighting updates |
| `sky.rs` | Sky rendering helpers, camera look utilities, and opt-out marker (`WeatherOptOut`, `camera_look`, `sensor_camera_look`) |

## Key Resource: `WeatherSettings`

The central Bevy `Resource` controlling atmospheric and weather state:

- **Solar & Sky:** `sky_kind` (`SkyKind`), `calendar` (`SolarCalendar`), `sun_override`, `sun_position`, `sun_color`, `illuminance`, `indirect_intensity`, `exposure_ev100`, `bloom_intensity`, `planet_from_site`
- **Haze & Clouds:** `fog_color`, `haze_visibility_km`, `clouds` (`CloudsConfig`), `cloud_drift_mps`
- **Wind:** `wind_heading_deg`, `wind_speed_mps`, `wind_gustiness`
- **Mars Dust:** `dust_tau` (vertical optical depth: ~0.3–1 clear, 2–5 regional storm, ~10.8 global storm)
- **Earth Surface Weather:** `precipitation` (0 dry to 1 heavy downpour), `soil_moisture` (0 dry to 1 saturated mud — couples into tyre grip and wheel rut depth)

## Supported Planetary Calendars (`Planet`)

| `Planet` | Mean Solar Day | Days per Year | Day Name |
| --- | ---: | ---: | --- |
| `Earth` *(default)* | `86,400.0 s` | `365` | `day` |
| `Mars` | `88,775.244 s` | `669` (`668.5991` sols) | `sol` |
| `Moon` | `2,551,442.9 s` | `13` (`12.3687`) | `lunar day` |

## Render Layers

| Constant | Value | Purpose |
| --- | --- | --- |
| `SKY_LAYER` | `2` | Cloud skybox planes drawn from the dedicated clouds camera image |
| `LEAN_LAYER` | `3` | Lean views (sensor cameras) lit by a shadowless twin of the sun so shadow cascades only run for main views |

## Key Public API

- `WeatherSettings`, `SkyKind`, `Planet`, `SolarCalendar`, `CloudsConfig`
- `WeatherOptOut`, `camera_look`, `sensor_camera_look`
- `SKY_LAYER`, `LEAN_LAYER`
- `pub mod clouds`

## Usage

```sh
cargo check -p bevy_weather
cargo test -p bevy_weather
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
