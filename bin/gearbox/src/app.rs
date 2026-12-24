//! The embedded Bevy app: every simulator plugin, wired into the app the
//! mara viewport owns. There is no window here; mara's renderer builds the
//! `DefaultPlugins` without winit and hands the camera a render target.

use std::path::PathBuf;

use bevy::app::PluginGroupBuilder;
use bevy::asset::{AssetPlugin, UnapprovedPathMode};
use bevy::prelude::*;
use mara::ui::modules::bevy::BevyViewportInput;

use crate::{
    attach, controller, environment, load, physics, physics_debug, sensors, services, terrain,
    viewer, world,
};

/// USD files are addressed by absolute path, so the asset root is `/`.
/// Ctrl-C, SIGTERM and SIGHUP end the app with an AppExit, a second one at once.
///
/// `PipelinedRenderingPlugin` is disabled because `mara` / `egui-wgpu` shares
/// the `wgpu::Device` and calls `Surface::configure` on the main thread during
/// `WindowEvent::Resized`. When a background Bevy render thread submits to the
/// same queue concurrently, `wgpu-core`'s `Surface::configure` wait-for-empty-queue
/// check aborts with `ConfigureSurfaceError::GpuWaitTimeout`, leaving the
/// swapchain stuck at the previous size and triggering a `set_scissor_rect`
/// validation error on the next frame.
pub fn configure_plugins(group: PluginGroupBuilder) -> PluginGroupBuilder {
    // big_space propagates transforms in the stock plugin's place.
    group
        .set(AssetPlugin {
            file_path: "/".to_string(),
            unapproved_path_mode: UnapprovedPathMode::Allow,
            ..default()
        })
        .disable::<TransformPlugin>()
        .disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>()
        .enable::<bevy::app::TerminalCtrlCHandlerPlugin>()
}

pub fn configure(app: &mut App, cli_paths: Vec<PathBuf>, wireframe_supported: bool) {
    app.insert_resource(bevy::render::error_handler::RenderErrorHandler(handle_render_error));
    app.insert_resource(viewer::overlays::WireframeAvailable(wireframe_supported));
    if wireframe_supported {
        app.add_plugins(bevy::pbr::wireframe::WireframePlugin::default());
    } else {
        app.init_resource::<bevy::pbr::wireframe::WireframeConfig>();
        warn!("wireframe unavailable: shared GPU device lacks line mode or 16-byte immediates");
    }
    // Per-pass CPU and GPU render times in the same log, for profiling
    // (GPU times need MARA_GPU_TIMESTAMPS=1 as well).
    if std::env::var_os("GEARBOX_RENDER_DIAGNOSTICS").is_some() {
        app.add_plugins(bevy::render::diagnostic::RenderDiagnosticsPlugin);
    }
    app.init_resource::<BevyViewportInput>()
        // Frame time and fps land in the log every ten seconds.
        .add_plugins((
            bevy::diagnostic::FrameTimeDiagnosticsPlugin::default(),
            bevy::diagnostic::LogDiagnosticsPlugin {
                wait_duration: std::time::Duration::from_secs(10),
                ..default()
            },
        ))
        // USD pipeline (live stage projection) + gearbox's Molla world.
        .add_plugins(usd_bevy::UsdPlugin)
        .add_plugins(usd_bevy::asset::UsdAssetPlugin)
        // Accumulates open / override / validation / projection time per
        // load; the loader logs it when a root becomes ready.
        .init_resource::<usd_bevy::asset::UsdSceneTimings>()
        .insert_resource(projection_budget_from_env())
        .add_plugins(physics::PhysicsPlugin)
        .add_plugins(physics::PhysicsThreadPlugin)
        .add_plugins(physics::fem::surface::FemSurfacePlugin)
        .insert_resource(gearbox_api::PhysicsActive(false))
        // Tool API: one host agent per process, one agent per machine.
        .add_plugins(gearbox_api::GearboxBusPlugin {
            config: gearbox_api::HostConfig::from_env(env!("CARGO_PKG_VERSION")),
        })
        .insert_resource(gearbox_api::UsdAssetRoot(load::default_asset_root()))
        .add_plugins(gearbox_api::UsdLoaderPlugin)
        .add_plugins(gearbox_api::UsdMarkerPlugin)
        .add_plugins(gearbox_api::DrawServicePlugin)
        .add_plugins(crate::draw::DrawPlugin)
        // Simulator surface: planet world, machines, links, services.
        .add_plugins(crate::globe::GlobePlugin)
        .add_plugins(gearbox_planet::PlanetPlugin)
        .add_plugins(world::WorldPlugin)
        .insert_resource(environment::planetary_weather())
        .insert_resource(environment::world_clock())
        .init_resource::<environment::WorldStep>()
        .add_plugins(environment::WeatherPlugin)
        .init_resource::<environment::ViewerLens>()
        .add_plugins(environment::planetary_fields())
        .add_plugins(terrain::TerrainPlugin)
        .add_plugins(crate::planet_rocks::PlanetRocksPlugin)
        .add_plugins(crate::greenhouse::GreenhousePlugin)
        .add_plugins(crate::ares::AresPlugin {
            launch: std::env::var("GEARBOX_SCENARIO").as_deref() == Ok("ares"),
        })
        .configure_sets(
            Update,
            gearbox_fields::CoverUpdates.after(terrain::TerrainUpdates),
        )
        .add_systems(
            Update,
            (
                terrain::publish_cover_terrain.in_set(terrain::TerrainUpdates),
                environment::sync_cover_wind,
                environment::sync_lens,
                environment::sync_camera_lens,
                (environment::apply_weather_requests, environment::report_weather, environment::sync_martian_dust)
                    .chain()
                    .before(environment::DaylightUpdate),
                (environment::advance_world_clock, environment::advance_sun)
                    .chain()
                    .in_set(environment::WorldTime)
                    .after(physics::step_physics)
                    .before(environment::DaylightUpdate),
            ),
        )
        .add_systems(Startup, (log_render_adapter, use_cpu_light_clustering))
        .add_plugins(controller::ControllerDiscoveryPlugin)
        .add_plugins(attach::AttachPlugin)
        .add_plugins(services::ServicesPlugin)
        .add_plugins(sensors::SensorsPlugin)
        .add_plugins(crate::devices::DevicesPlugin)
        .add_plugins(physics_debug::PhysicsDebugPlugin)
        .add_plugins(load::LoadPlugin { cli_paths })
        // Viewer state the mara panes read and drive.
        .add_plugins(viewer::systems::ViewerSystemsPlugin)
        .add_plugins(viewer::drive::DrivePlugin)
        .add_plugins(viewer::camera_requests::CameraRequestsPlugin)
        .add_plugins(viewer::tf_overlay::TfOverlayPlugin)
        .add_plugins(viewer::screenshot::ScreenshotPlugin)
        .add_plugins(viewer::recorder::RecorderPlugin)
        .add_plugins(viewer::overlays::OverlaysPlugin)
        .add_plugins(viewer::physics_overlay::PhysicsOverlayPlugin);
    if gearbox_globe::Body::active() == gearbox_globe::Body::Earth {
        app.add_plugins(crate::biomes::WorldBiomesPlugin);
    }
}

/// How much of a frame the loader may spend projecting prims:
/// `GEARBOX_PROJECTION_BUDGET_MS`, unbounded by default. usd_bevy's 10 ms
/// keeps an editor smooth but stretches a 4000-prim machine over a minute,
/// and the stage parse blocks the frame anyway, so a simulator finishes the
/// projection in that same frame.
/// Which GPU and backend the window renders with; the wrong one is the
/// first thing to rule out when frames are slow.
/// The scene is lit by the sun, which needs no clusters. Bevy's GPU
/// clustering rebuilt its buffers every frame (~30 ms at a far plane of
/// 80 km); CPU clustering still serves any point or spot lights a USD brings.
fn use_cpu_light_clustering(settings: Option<ResMut<bevy::light::cluster::GlobalClusterSettings>>) {
    if let Some(mut settings) = settings {
        settings.gpu_clustering = None;
        info!("light clustering: CPU");
    }
}

fn log_render_adapter(adapter: Option<Res<bevy::render::renderer::RenderAdapterInfo>>) {
    match adapter {
        Some(info) => info!(
            "render adapter: {} ({:?}, {:?}, driver {})",
            info.name, info.backend, info.device_type, info.driver_info
        ),
        None => warn!("render adapter: unknown"),
    }
}

pub(crate) fn projection_budget_from_env() -> usd_bevy::UsdProjectionBudget {
    const DEFAULT_MS: u64 = 0;
    let millis = std::env::var("GEARBOX_PROJECTION_BUDGET_MS")
        .ok()
        .and_then(|value| value.parse::<u64>().ok())
        .unwrap_or(DEFAULT_MS);
    let budget = if millis == 0 {
        std::time::Duration::MAX
    } else {
        std::time::Duration::from_millis(millis)
    };
    usd_bevy::UsdProjectionBudget(budget)
}

/// On Wayland + NVIDIA, resizing or switching workspaces while sensor compute
/// and render readbacks are in flight can trigger wgpu's transient
/// `ConfigureSurfaceError::GpuWaitTimeout` (classified as `Validation`). Ignore
/// that transient timeout so mara reconfigures on the next frame instead of
/// killing the simulator; all other render errors keep Bevy's default exit.
fn is_transient_surface_configure_timeout(error: &bevy::render::error_handler::RenderError) -> bool {
    error.ty == bevy::render::error_handler::ErrorType::Validation
        && error.description.contains("Surface::configure")
        && error.description.contains("Failed to wait for GPU to come idle")
}

fn handle_render_error(
    error: &bevy::render::error_handler::RenderError,
    main_world: &mut World,
    _render_world: &mut World,
) -> bevy::render::error_handler::RenderErrorPolicy {
    if is_transient_surface_configure_timeout(error) {
        warn!("transient wgpu Surface::configure GPU-idle timeout; continuing rendering");
        return bevy::render::error_handler::RenderErrorPolicy::Ignore;
    }
    error!("Quitting the application due to {:?} RenderError: {}", error.ty, error.description);
    main_world.write_message(AppExit::error());
    bevy::render::error_handler::RenderErrorPolicy::StopRendering
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::render::error_handler::{ErrorType, RenderError};

    #[test]
    fn transient_surface_configure_timeout_is_ignored_while_real_errors_quit() {
        let timeout = RenderError {
            ty: ErrorType::Validation,
            description: "In Surface::configure\n  Failed to wait for GPU to come idle before reconfiguring the Surface".into(),
            source: None,
        };
        assert!(is_transient_surface_configure_timeout(&timeout));

        let real_validation = RenderError {
            ty: ErrorType::Validation,
            description: "In Device::create_shader_module: invalid WGSL".into(),
            source: None,
        };
        assert!(!is_transient_surface_configure_timeout(&real_validation));

        let device_lost = RenderError {
            ty: ErrorType::DeviceLost,
            description: "In Surface::configure\n  Failed to wait for GPU to come idle".into(),
            source: None,
        };
        assert!(!is_transient_surface_configure_timeout(&device_lost));
    }
}
