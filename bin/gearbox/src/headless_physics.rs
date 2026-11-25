//! Pure-CPU physics-only simulator mode (`gearbox run --no-render` /
//! `GEARBOX_NO_RENDER=1`): no window, no Vulkan/wgpu device, no render pipeline.
//!
//! Runs the full Molla physics world, USD loader, procedural terrain + friction
//! grid, machine controllers, attachments, services, greenhouse, weather, and
//! peerbus Tool API on CPU alone. In lockstep (`clock step N`) or free-running
//! play mode, physics steps at uncapped CPU speed (10x-100x real time) and
//! supports instant `scene clear` resets without restarting the process.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use bevy::app::{AppExit, TerminalCtrlCHandlerPlugin};
use bevy::asset::{AssetApp, AssetPlugin, UnapprovedPathMode};
use bevy::ecs::message::Messages;
use bevy::prelude::*;

use crate::{
    attach, controller, devices, environment, globe, greenhouse, load, physics, services, terrain,
    world,
};

/// Whether physics-only (`--no-render`) mode was requested via `GEARBOX_NO_RENDER`.
pub fn enabled() -> bool {
    parse_enabled(std::env::var("GEARBOX_NO_RENDER").ok().as_deref())
}

fn parse_enabled(value: Option<&str>) -> bool {
    value.is_some_and(|v| {
        matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        )
    })
}

fn build_app(cli_paths: Vec<PathBuf>, config: gearbox_api::HostConfig) -> App {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        AssetPlugin {
            file_path: "/".to_string(),
            unapproved_path_mode: UnapprovedPathMode::Allow,
            ..default()
        },
        TerminalCtrlCHandlerPlugin,
    ))
    // CPU asset stores required by usd_bevy, world, and terrain without RenderPlugin.
    .init_asset::<Mesh>()
    .init_asset::<Image>()
    .init_asset::<StandardMaterial>()
    .init_asset::<bevy::mesh::skinning::SkinnedMeshInverseBindposes>()
    .init_asset::<bevy::shader::Shader>()
    .init_resource::<mara::ui::modules::bevy::BevyViewportInput>()
    .init_resource::<bevy::input::ButtonInput<KeyCode>>()
    .init_resource::<crate::viewer::systems::GizmoGrab>()
    .init_resource::<crate::viewer::machine_context::MachineHover>()
    .init_resource::<crate::viewer::drive::MachinePanel>()
    .init_resource::<crate::viewer::state::FollowTarget>()
    .init_resource::<crate::viewer::state::ChaseCameraFly>()
    // USD pipeline + Molla physics (synchronous main-thread fast-forward).
    .add_plugins(usd_bevy::UsdPlugin)
    .add_plugins(usd_bevy::asset::UsdAssetPlugin)
    .init_resource::<usd_bevy::asset::UsdSceneTimings>()
    .insert_resource(crate::app::projection_budget_from_env())
    .add_plugins(physics::PhysicsPlugin)
    .insert_resource(physics::PhysicsFastForward(true))
    .insert_resource(gearbox_api::PhysicsActive(false))
    // Tool API host + loaders.
    .add_plugins(gearbox_api::GearboxBusPlugin { config })
    .insert_resource(gearbox_api::UsdAssetRoot(load::default_asset_root()))
    .add_plugins(gearbox_api::UsdLoaderPlugin)
    .add_plugins(gearbox_api::UsdMarkerPlugin)
    .add_plugins(gearbox_api::DrawServicePlugin)
    // Pure-CPU field layout, weather, soil contacts, and terrain.
    .add_plugins(globe::GlobePlugin)
    .add_plugins(world::WorldPlugin)
    .insert_resource(environment::planetary_weather())
    .insert_resource(environment::world_clock())
    .init_resource::<environment::WorldStep>()
    .insert_resource(environment::planetary_fields().layout)
    .insert_resource(gearbox_fields::FieldProfiles::builtin_headless())
    .init_resource::<gearbox_fields::CoverPending>()
    .init_resource::<gearbox_fields::PlanetSurfaceFrame>()
    .init_resource::<gearbox_fields::CoverTerrainRoots>()
    .init_resource::<gearbox_fields::CoverWind>()
    .init_resource::<gearbox_fields::WheelContacts>()
    .init_resource::<gearbox_fields::ToolContacts>()
    .init_resource::<gearbox_fields::tillage::WorkedCells>()
    .add_plugins(terrain::TerrainPlugin)
    .add_plugins(greenhouse::GreenhousePlugin)
    .add_systems(
        Update,
        (
            terrain::publish_cover_terrain.in_set(terrain::TerrainUpdates),
            (
                environment::apply_weather_requests,
                environment::report_weather,
            )
                .chain(),
            (environment::advance_world_clock, environment::advance_sun)
                .chain()
                .in_set(environment::WorldTime)
                .after(physics::step_physics),
        ),
    )
    .add_plugins(controller::ControllerDiscoveryPlugin)
    .add_plugins(attach::AttachPlugin)
    .add_plugins(services::ServicesPlugin)
    .add_plugins(devices::DevicesPlugin)
    .add_plugins(load::LoadPlugin { cli_paths });
    app
}

pub fn run(cli_paths: Vec<PathBuf>) -> Result<(), Box<dyn std::error::Error>> {
    tracing::info!(
        target: "gearbox",
        "gearbox-sim --no-render: running pure-CPU physics lockstep (no GPU / renderer)"
    );
    let mut app = build_app(
        cli_paths,
        gearbox_api::HostConfig::from_env(env!("CARGO_PKG_VERSION")),
    );
    let cap_fps = std::env::var("GEARBOX_HEADLESS_FPS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|v| v.is_finite() && *v > 0.0);

    loop {
        let started = Instant::now();
        app.update();
        let world = app.world();
        if world
            .get_resource::<Messages<AppExit>>()
            .is_some_and(|exit| !exit.is_empty())
        {
            tracing::info!(target: "gearbox", "gearbox-sim --no-render: shutting down");
            return Ok(());
        }
        let active = world
            .get_resource::<gearbox_api::PhysicsActive>()
            .is_some_and(|a| a.0);
        let budgeted = world
            .get_resource::<gearbox_api::PhysicsStepBudget>()
            .is_some_and(|b| b.0.is_some());
        if !active && !budgeted {
            // Idle wait for RPC commands (clock step, load, clear) at ~1 ms latency.
            std::thread::sleep(Duration::from_millis(1));
        } else if let Some(fps) = cap_fps {
            let frame = Duration::from_secs_f64(1.0 / fps);
            std::thread::sleep(frame.saturating_sub(started.elapsed()));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::parse_enabled;

    #[test]
    fn parses_no_render_env_flag() {
        assert!(!parse_enabled(None));
        assert!(!parse_enabled(Some("")));
        assert!(!parse_enabled(Some("0")));
        assert!(!parse_enabled(Some("false")));
        assert!(parse_enabled(Some("1")));
        assert!(parse_enabled(Some("true")));
        assert!(parse_enabled(Some("YES")));
    }

    #[test]
    fn no_render_app_builds_and_ticks_without_gpu_or_missing_resources() {
        let mut config = gearbox_api::HostConfig::from_env(env!("CARGO_PKG_VERSION"));
        config.instance = format!("no-render-unit-test-{}", std::process::id());
        let mut app = super::build_app(Vec::new(), config);
        for _ in 0..3 {
            app.update();
        }
    }
}
