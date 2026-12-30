<div align="center">

<h1>gearbox-cli</h1>

<p><strong>Command-line dispatch library for launching, spawning, driving, and inspecting Gearbox simulations.</strong></p>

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

## What is `gearbox-cli`?

`gearbox-cli` provides the **command-line front door** for the `gearbox` simulator (launch, spawn, drive, and inspect).

Its `main.rs` is intentionally a lightweight **dev/test entry point** that simply calls `gearbox_cli::run()` — so `cargo test -p gearbox-cli` can test CLI dispatch logic quickly **without compiling Bevy or the entire rendering dependency graph**. The shipped production binary is the merged `gearbox` executable under `bin/gearbox`, which also calls directly into `gearbox_cli::run()`.

## Module Breakdown

| Module | Responsibility |
| --- | --- |
| `cli/` | Subcommand definitions, argument parsing, and dispatch handlers |
| `ctx.rs` | Shared execution context passed to commands |
| `error.rs` | CLI error types and exit handling |
| `out.rs` | Output formatting helpers |
| `paths.rs` | Workspace, asset, and runtime path resolution |
| `lib.rs` | Public library entry point (`gearbox_cli::run()`) |
| `main.rs` | Lightweight dev/test binary wrapper around `gearbox_cli::run()` |

## Subcommand Modules (`src/cli/`)

`access.rs` • `api.rs` • `clear.rs` • `draw.rs` • `draw_data.rs` • `env.rs` • `extension.rs` • `greenhouse.rs` • `instance.rs` • `machine.rs` • `peer.rs` • `run.rs` • `scene.rs` • `select.rs` • `spawn.rs`

## Usage

From the `gearbox` workspace root:

```sh
cargo run -p gearbox-cli -- --help
cargo test -p gearbox-cli
```

## License

MIT — inherited from the `gearbox` workspace (`workspace = true`).
