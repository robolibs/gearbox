//! gearbox — USD tractor simulator. mara owns the window, ribbons and panes;
//! Bevy renders the world into mara's viewport. The simulator surface
//! (planet world, multi-USD loader, machines, physics, tool API) is wired in
//! `app`, the panes in `host`, the per-frame viewer state in `viewer`.

#![allow(
    dead_code,
    clippy::collapsible_if,
    clippy::field_reassign_with_default,
    clippy::needless_borrow,
    clippy::needless_borrows_for_generic_args,
    clippy::too_many_arguments,
    clippy::type_complexity,
    clippy::unnecessary_cast,
    clippy::unnecessary_map_or,
    clippy::useless_conversion
)]

mod app;
mod ares;
mod attach;
mod controller;
mod devices;
mod draw;
mod environment;
mod biomes;
mod globe;
mod greenhouse;
mod headless;
mod headless_physics;
mod host;
mod links;
mod load;
mod joint_control;
mod machine_model;
mod physics;
mod prim_index;
mod propagation;
mod physics_debug;
mod planet_rocks;
mod sensor_cameras;
mod sensor_capture;
mod sensor_generic;
mod sensor_radio;
mod sensors;
mod services;
mod terrain;
mod usd_ext;
mod viewer;
mod world;

use viewer::log::{LoaderLog, LoaderLogLayer};

/// Trace, panics and backtraces are mirrored here so a crash that takes the
/// window is still readable afterwards.
fn log_file() -> &'static std::path::Path {
    static PATH: std::sync::OnceLock<std::path::PathBuf> = std::sync::OnceLock::new();
    PATH.get_or_init(|| {
        std::env::var_os("GEARBOX_LOG_FILE")
            .filter(|path| !path.is_empty())
            .map(std::path::PathBuf::from)
            .unwrap_or_else(|| "/tmp/gearbox-sim.log".into())
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // No arguments, or an explicit `launch`, boots the sim; anything else is
    // a CLI command handled by `gearbox_cli::run()` in this same process —
    // there is no separate CLI binary any more.
    match args.first().map(String::as_str) {
        Some("audit-machines") => std::process::exit(machine_model::audit::main(&args[1..])),
        Some("describe-machines") => std::process::exit(machine_model::audit::describe_main(&args[1..])),
        _ => {}
    }
    let launching = args.is_empty() || args.first().map(String::as_str) == Some("launch");
    if !launching {
        std::process::exit(gearbox_cli::run());
    }
    if !args.is_empty() {
        args.remove(0);
    }
    let (planet, args, ares) = parse_launch_options(args, gearbox_globe::Body::from_env)?;
    unsafe { std::env::set_var("GEARBOX_PLANET", planet.name()); }
    if ares {
        unsafe { std::env::set_var("GEARBOX_SCENARIO", "ares"); }
    }
    let cli_paths: Vec<std::path::PathBuf> = args
        .iter()
        .map(|s| {
            let p = std::path::PathBuf::from(&s);
            if p.is_absolute() {
                p
            } else {
                std::env::current_dir().unwrap_or_default().join(p)
            }
        })
        .collect();
    let log = LoaderLog::default();
    let fd_bump = raise_open_file_limit();
    init_tracing(&log);
    install_panic_logger();
    tracing::info!(target: "gearbox", "gearbox-sim starting — full log at {}", log_file().display());
    if let Some((before, after)) = fd_bump {
        tracing::info!(target: "gearbox", "raised open-file soft limit: {before} -> {after}");
    }
    tracing::info!("planet: {} radius={} m gravity={} m/s²", planet.name(), planet.radius_m(), planet.gravity_mps2());
    if headless_physics::enabled() {
        headless_physics::run(cli_paths)
    } else {
        match headless::size() {
            Some(size) => headless::run(cli_paths, size?),
            None => host::run(cli_paths, log),
        }
    }
}

fn parse_launch_options(args: Vec<String>, fallback: impl FnOnce() -> Result<gearbox_globe::Body, String>) -> Result<(gearbox_globe::Body, Vec<String>, bool), String> {
    let mut body = None;
    let mut ares = false;
    let mut paths = Vec::new();
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        if arg == "--" {
            paths.extend(args);
            break;
        } else if arg == "--planet" {
            body = Some(args.next().ok_or("--planet requires earth, mars or moon")?.parse()?);
        } else if let Some(value) = arg.strip_prefix("--planet=") {
            body = Some(value.parse()?);
        } else if arg == "--scenario" || arg.starts_with("--scenario=") {
            let scenario = if arg == "--scenario" {
                args.next().ok_or("--scenario requires ares")?
            } else {
                arg.trim_start_matches("--scenario=").to_owned()
            };
            if scenario != "ares" {
                return Err(format!("unknown scenario {scenario:?}; use --scenario ares"));
            }
            ares = true;
        } else if arg.starts_with('-') {
            return Err(format!("unknown launch option {arg:?}; use --planet earth|mars|moon or --scenario ares [USD ...]"));
        } else {
            paths.push(arg);
        }
    }
    let planet = if ares {
        if body.is_some_and(|body| body != gearbox_globe::Body::Mars) {
            return Err("the Ares scenario requires Mars".into());
        }
        gearbox_globe::Body::Mars
    } else {
        body.map(Ok).unwrap_or_else(fallback)?
    };
    Ok((planet, paths, ares))
}

#[cfg(test)]
mod planet_tests {
    use super::*;
    use gearbox_globe::Body;

    fn parse_launch_planet(args: Vec<String>, fallback: impl FnOnce() -> Result<Body, String>) -> Result<(Body, Vec<String>), String> {
        parse_launch_options(args, fallback).map(|(body, paths, _)| (body, paths))
    }

    #[test]
    fn ares_selects_mars_and_respects_the_argument_separator() {
        let (body, paths, ares) = parse_launch_options(
            vec!["--scenario=ares".into(), "--".into(), "--planet=earth".into()],
            || Ok(Body::Earth),
        ).unwrap();
        assert_eq!((body, paths, ares), (Body::Mars, vec!["--planet=earth".to_owned()], true));
        assert!(parse_launch_options(vec!["--scenario=ares".into(), "--planet=earth".into()], || Ok(Body::Mars)).is_err());
    }

    #[test]
    fn direct_planet_flag_overrides_environment_and_preserves_paths() {
        let (body, paths) = parse_launch_planet(vec!["--planet=mars".into(),"rover.usdz".into(),"--".into(),"--asset.usd".into()], || Err("invalid inherited planet".into())).unwrap();
        assert_eq!(body, Body::Mars);
        assert_eq!(paths, ["rover.usdz","--asset.usd"]);
        assert_eq!(parse_launch_planet(vec![], || Ok(Body::Earth)).unwrap().0, Body::Earth);
        assert_eq!(parse_launch_planet(vec![], || Ok(Body::Moon)).unwrap().0, Body::Moon);
        assert!(parse_launch_planet(vec![], || Err("bad env".into())).is_err());
        assert!(parse_launch_planet(vec!["--planet".into()], || Ok(Body::Earth)).is_err());
        assert!(parse_launch_planet(vec!["--planet=marz".into()], || Ok(Body::Earth)).is_err());
    }

    #[test]
    fn persistent_log_file_writes_without_reopening_or_panicking() {
        use std::io::Write;
        use tracing_subscriber::fmt::MakeWriter;
        let path = std::env::temp_dir().join(format!("gearbox_log_test_{}.log", std::process::id()));
        let writer = PersistentLogFile::open(&path);
        for i in 0..32 {
            let mut g = writer.make_writer();
            writeln!(g, "line-{i}").unwrap();
        }
        let body = std::fs::read_to_string(&path).unwrap();
        assert!(body.contains("line-0") && body.contains("line-31"));
        let _ = std::fs::remove_file(&path);

        // Unwritable path falls back silently instead of panicking.
        let bad = PersistentLogFile::open(std::path::Path::new("/nonexistent_gearbox_dir_xyz/test.log"));
        let mut g = bad.make_writer();
        assert!(writeln!(g, "discarded").is_ok());
    }
}

/// Raise the soft open-file limit (`RLIMIT_NOFILE`) on Unix so multi-machine
/// fleets with per-machine peerbus agents do not hit the default 1024 FD cap.
/// Returns `Some((before, after))` when the limit was raised.
fn raise_open_file_limit() -> Option<(u64, u64)> {
    #[cfg(unix)]
    {
        const TARGET_SOFT_NOFILE: libc::rlim_t = 16_384;
        let mut lim = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
        // SAFETY: `getrlimit` / `setrlimit` operate on a valid stack-allocated `rlimit`.
        unsafe {
            if libc::getrlimit(libc::RLIMIT_NOFILE, &mut lim) != 0 {
                return None;
            }
            let target = TARGET_SOFT_NOFILE.min(lim.rlim_max);
            if lim.rlim_cur >= target {
                return None;
            }
            let before = lim.rlim_cur as u64;
            lim.rlim_cur = target;
            if libc::setrlimit(libc::RLIMIT_NOFILE, &lim) == 0 {
                return Some((before, target as u64));
            }
        }
        None
    }
    #[cfg(not(unix))]
    {
        None
    }
}

/// Shared persistent file handle for tracing so log lines never open/close an
/// FD per event or panic on `EMFILE`.
#[derive(Clone)]
struct PersistentLogFile {
    file: std::sync::Arc<std::sync::Mutex<Option<std::fs::File>>>,
}

impl PersistentLogFile {
    fn open(path: &std::path::Path) -> Self {
        let file = std::fs::OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(path)
            .ok();
        Self { file: std::sync::Arc::new(std::sync::Mutex::new(file)) }
    }
}

struct PersistentLogGuard<'a> {
    guard: std::sync::MutexGuard<'a, Option<std::fs::File>>,
}

impl std::io::Write for PersistentLogGuard<'_> {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        match self.guard.as_mut() {
            Some(file) => file.write(buf),
            None => Ok(buf.len()),
        }
    }

    fn flush(&mut self) -> std::io::Result<()> {
        match self.guard.as_mut() {
            Some(file) => file.flush(),
            None => Ok(()),
        }
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for PersistentLogFile {
    type Writer = PersistentLogGuard<'a>;

    fn make_writer(&'a self) -> Self::Writer {
        let guard = match self.file.lock() {
            Ok(g) => g,
            Err(poisoned) => poisoned.into_inner(),
        };
        PersistentLogGuard { guard }
    }
}

/// Tracing to stderr, the log file and the Log pane. The embedded Bevy app
/// has no `LogPlugin`, so this is the only subscriber. `RUST_LOG` overrides
/// the filter.
fn init_tracing(log: &LoaderLog) {
    use tracing_subscriber::fmt::writer::MakeWriterExt;
    use tracing_subscriber::layer::SubscriberExt;
    use tracing_subscriber::util::SubscriberInitExt;
    use tracing_subscriber::{EnvFilter, fmt};

    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| {
        EnvFilter::new(
            "warn,gearbox=info,gearbox_api=info,usd_bevy=info,bevy_diagnostic=info,agentio=error",
        )
    });
    let to_file = PersistentLogFile::open(log_file());
    // A fresh layer per subscriber: its type depends on the layers under it.
    macro_rules! fmt_layer {
        () => {
            fmt::layer()
                .with_target(true)
                .with_ansi(false)
                .with_writer(std::io::stderr.and(to_file.clone()))
        };
    }
    // Profiling: the trace sees every span; the log filter moves onto the logs.
    #[cfg(feature = "profile")]
    if let Ok(path) = std::env::var("GEARBOX_TRACE") {
        use tracing_subscriber::Layer;
        let _ = tracing_subscriber::registry()
            .with(chrome_layer(path))
            .with(LoaderLogLayer::new(log).and_then(fmt_layer!()).with_filter(filter))
            .try_init();
        return;
    }
    let _ = tracing_subscriber::registry()
        .with(filter)
        .with(LoaderLogLayer::new(log))
        .with(fmt_layer!())
        .try_init();
}

/// Chrome trace of every Bevy system and render stage (`profile` feature and
/// `GEARBOX_TRACE=path`), written for `GEARBOX_TRACE_SECONDS` (default 60)
/// and then flushed; open it in ui.perfetto.dev.
#[cfg(feature = "profile")]
fn chrome_layer<S>(path: String) -> impl tracing_subscriber::Layer<S>
where
    S: tracing::Subscriber + for<'a> tracing_subscriber::registry::LookupSpan<'a> + Send + Sync,
{
    use tracing_subscriber::Layer;
    let seconds = std::env::var("GEARBOX_TRACE_SECONDS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(60);
    let (layer, guard) = tracing_chrome::ChromeLayerBuilder::new()
        .file(path)
        .include_args(true)
        .build();
    std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_secs(seconds));
        drop(guard);
    });
    // Parry, under Molla's geometry, traces every query; recording them costs more than solving.
    layer.with_filter(tracing_subscriber::EnvFilter::new(
        std::env::var("GEARBOX_TRACE_FILTER")
            .unwrap_or_else(|_| "info,parry3d_f64=warn".into()),
    ))
}

/// Panics (message and backtrace) go to the log file and stderr; a panic in
/// the embedded app would otherwise vanish with the window.
fn install_panic_logger() {
    unsafe {
        if std::env::var_os("RUST_BACKTRACE").is_none() {
            std::env::set_var("RUST_BACKTRACE", "full");
        }
    }
    let prev = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let backtrace = std::backtrace::Backtrace::force_capture();
        let msg = format!("\n==== gearbox-sim PANIC ====\n{info}\n{backtrace}\n");
        tracing::error!(target: "gearbox", "PANIC: {info}");
        eprint!("{msg}");
        use std::io::Write;
        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(log_file())
        {
            let _ = f.write_all(msg.as_bytes());
        }
        prev(info);
    }));
}
