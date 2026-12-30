<div align="center">

<h1>molla-arm-demos</h1>

<p><strong>Robotic arm, dexterous hand, tendon-pulley, and contact simulation demos inside the Gearbox workspace.</strong></p>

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

## What is `molla-arm-demos`?

`molla-arm-demos` is a collection of **manipulation and physics demonstration scenes** inside the `robolibs/gearbox` workspace. It covers single and multi-arm Franka setups, dexterous hand modeling (Sharpa hand), suction grasping, tendon-pulley mechanisms, and contact-rich scenes.

## Demo & Source Modules

| File (`src/`) | Purpose |
| --- | --- |
| `franka_arm.rs` | Single Franka robotic arm demo |
| `franka_swarm.rs` | Multiple Franka arms running together |
| `franka_contacts_swarm.rs` | Multi-arm Franka contact stress/interaction demo |
| `sharpa_hand.rs` | Sharpa dexterous robotic hand demo |
| `sharpa_model.rs` | Model definition/helpers for the Sharpa hand |
| `apple_suction_demo.rs` | Apple suction-gripper manipulation demo |
| `tendon_pulley_demo.rs` | Tendon and pulley actuation demo |
| `convex_cones_demo.rs` | Convex-cone contact/collision geometry demo |
| `common.rs` | Shared setup and helper utilities across demos |

## Usage

From the `gearbox` workspace root:

```sh
cargo check -p molla-arm-demos
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
