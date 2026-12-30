<div align="center">

<h1>gearbox-controls</h1>

<p><strong>Engine-independent layered gamepad input routing for camera, vehicle, and machine control.</strong></p>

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

## What is `gearbox-controls`?

`gearbox-controls` is a lightweight, **engine-independent Rust crate** (no Bevy or physics dependency) that routes raw gamepad input into clean, safety-gated control layers for a simulator: **Camera**, **Vehicle**, **Machine**, or **Inactive**.

## How the Layered Routing Works

`Router::update(input: Input) -> Frame` evaluates controls in strict safety priority order:

| Condition | Active `Layer` | Behavior |
| --- | --- | --- |
| `!connected` or `!focused` | `Layer::Inactive` | Disarms drive (`require_release()`) and zeroes outputs |
| `stop` pressed | `Layer::Inactive` | Immediately disarms drive (`require_release()`) |
| `l1` held | `Layer::Machine` | Disarms vehicle drive and switches to machine/implement layer |
| `r1` held | `Layer::Vehicle` | Sends deadzoned `throttle` (`left[1]`) and `steering` (`-left[0]`) **only if armed** (i.e. `r1` was released since last disconnect/stop/mode switch) |
| Default | `Layer::Camera` | Maps right stick to `orbit`, left stick to `pan`/`forward`, triggers (`r2 - l2`) to `lift`, and previous/next buttons to `select_step` |

That **arm-on-release** interlock prevents unintended vehicle motion when a controller reconnects, regains focus, or exits emergency stop while `R1` is still held.

## Key Public Types & Methods

- **`Layer`** — `Camera` (default), `Vehicle`, `Machine`, `Inactive`
- **`Input`** — raw gamepad snapshot (`connected`, `focused`, `r1`, `l1`, `r2`, `l2`, `stop`, `left`, `right`, `previous_pressed`, `next_pressed`, `follow_pressed`, `cinematic_pressed`)
- **`CameraInput`** — `orbit`, `pan`, `forward`, `lift`, with helpers `.for_view(invert_y)` and `.active()`
- **`Frame`** — routed output for the current tick (`layer`, `drive_enabled`, `throttle`, `steering`, `camera`, `select_step`, `toggle_follow`, `toggle_cinematic`)
- **`Router`** — stateful router with `.update(input)` and `.require_release()`

## Usage

```sh
cargo check -p gearbox-controls
cargo test -p gearbox-controls
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
