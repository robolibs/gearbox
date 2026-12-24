//! High-end Bevy 0.20 rendering backends for Gearbox, selected via
//! `GEARBOX_RENDERER`:
//!
//! - `deferred` (default): Unified Deferred PBR + GTAO (`ScreenSpaceAmbientOcclusion`)
//!   + Screen-Space Reflections (`ScreenSpaceReflections`) + Temporal Shadow
//!   Filtering (`ShadowFilteringMethod::Temporal`) + TAA + Contrast Adaptive
//!   Sharpening + filmic AgX color grading, paired with `bevy_weather`'s
//!   pre-convolved dual-cubemap sky/ground IBL. Every surface (machines, tyres,
//!   implements, terrain, 3D grass, clouds, fog) shares one noise-free,
//!   cohesive lighting pipeline at high frame rates.
//! - `solari`: Experimental hardware ray-traced GI (`bevy_solari` ReSTIR DI/GI
//!   + world radiance cache) on RT-capable GPUs.
//! - `pathtracer`: Non-realtime reference path tracer (`PathtracingPlugin`).
//! - `pbr` / `forward`: Legacy Bevy forward PBR + MSAA4.

use std::collections::HashMap;

use bevy::anti_alias::contrast_adaptive_sharpening::ContrastAdaptiveSharpening;
use bevy::anti_alias::smaa::{Smaa, SmaaPreset};
use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::camera::CameraMainTextureUsages;
use bevy::core_pipeline::prepass::{DeferredPrepass, DepthPrepass};
use bevy::light::{
    CascadeShadowConfig, CascadeShadowConfigBuilder, DirectionalLightShadowMap,
    ShadowFilteringMethod, SunDisk,
};
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::pbr::{
    DefaultOpaqueRendererMethod, ScreenSpaceAmbientOcclusion,
    ScreenSpaceAmbientOcclusionQualityLevel, ScreenSpaceReflections,
};
use bevy::prelude::*;
use bevy::render::render_resource::TextureUsages;
use bevy::render::view::{ColorGrading, ColorGradingGlobal, ColorGradingSection};
use bevy::solari::SolariPlugins;
use bevy::solari::pathtracer::{Pathtracer, PathtracingPlugin};
use bevy::solari::prelude::{RaytracingMesh3d, SolariLighting};
use bevy::solari::scene::RaytracingScenePlugin;
use mara::ui::modules::bevy::ChaseCamera;

use crate::environment::DaylightUpdate;
use crate::globe::PlanetBall;
use crate::sensor_cameras::SensorCamera;
use crate::terrain::{TerrainBackdrop, TerrainSurfaceMesh};
use crate::viewer::tyre_gpu::TyreMaterial;

/// Active renderer backend selected at startup.
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub enum RendererMode {
    /// Unified Deferred PBR + GTAO + SSR + Temporal Shadows + TAA + CAS (default).
    Deferred,
    /// Experimental hardware ray-traced lighting (`bevy_solari` ReSTIR DI/GI).
    Solari,
    /// Reference non-realtime path tracer (`bevy_solari::pathtracer`).
    Pathtracer,
    /// Legacy Bevy forward PBR + MSAA4 + cascaded shadow maps.
    Pbr,
}

impl RendererMode {
    pub fn requested_from_env() -> Self {
        parse_mode(std::env::var("GEARBOX_RENDERER").ok().as_deref())
    }

    pub fn resolve(solari_supported: bool) -> Self {
        let requested = Self::requested_from_env();
        if !solari_supported && matches!(requested, Self::Solari | Self::Pathtracer) {
            warn!(
                "GEARBOX_RENDERER={requested:?} requested, but GPU lacks required Solari \
                 ray-tracing features; falling back to deferred PBR"
            );
            return Self::Deferred;
        }
        requested
    }
}

fn parse_mode(value: Option<&str>) -> RendererMode {
    match value.map(|v| v.trim().to_ascii_lowercase()).as_deref() {
        Some("pbr") | Some("forward") | Some("legacy") | Some("off") => RendererMode::Pbr,
        Some("pathtracer") | Some("pt") | Some("path") => RendererMode::Pathtracer,
        Some("solari") | Some("rt") | Some("raytrace") => RendererMode::Solari,
        Some("deferred") | Some("high") | Some("default") | None | Some("") => {
            RendererMode::Deferred
        }
        Some(other) => {
            warn!("unknown GEARBOX_RENDERER=`{other}`; defaulting to deferred");
            RendererMode::Deferred
        }
    }
}

fn restir_enabled_from_env() -> bool {
    !matches!(
        std::env::var("GEARBOX_SOLARI_RESTIR")
            .ok()
            .map(|v| v.trim().to_ascii_lowercase())
            .as_deref(),
        Some("0") | Some("false") | Some("off") | Some("no")
    )
}

fn solari_uses_smaa_from_env() -> bool {
    matches!(
        std::env::var("GEARBOX_SOLARI_AA")
            .ok()
            .map(|v| v.trim().to_ascii_lowercase())
            .as_deref(),
        Some("smaa") | Some("spatial") | Some("off")
    )
}

fn env_flag_enabled(name: &str) -> bool {
    matches!(
        std::env::var(name)
            .ok()
            .map(|v| v.trim().to_ascii_lowercase())
            .as_deref(),
        Some("1") | Some("true") | Some("yes") | Some("on")
    )
}

/// Plugin that wires Gearbox's selected renderer backend (`Deferred`, `Solari`,
/// `Pathtracer`, or legacy forward `Pbr`).
pub struct SolariRendererPlugin {
    pub mode: RendererMode,
}

impl Plugin for SolariRendererPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(self.mode);
        match self.mode {
            RendererMode::Pbr => {
                info!("renderer: Forward PBR + MSAA4 + Gaussian Shadows + CAS");
                app.add_systems(
                    Update,
                    configure_pbr_viewer_camera.after(DaylightUpdate),
                );
            }
            RendererMode::Deferred => {
                info!("renderer: Deferred PBR + Gaussian Shadows + SMAA + CAS");
                app.insert_resource(DefaultOpaqueRendererMethod::deferred())
                    .add_systems(
                        Update,
                        configure_deferred_viewer_camera.after(DaylightUpdate),
                    );
            }
            RendererMode::Solari => {
                info!(
                    "renderer: Bevy Solari hardware ray-traced GI (ReSTIR={})",
                    restir_enabled_from_env()
                );
                app.add_plugins(SolariPlugins)
                    .init_resource::<RtMeshCache>()
                    .init_resource::<TerrainRtMaterial>()
                    .init_resource::<TyreRtMaterial>()
                    .add_systems(
                        Update,
                        (
                            configure_solari_viewer_camera,
                            tune_foliage_sun_shadow_map,
                            sync_solari_weather_lighting,
                            attach_raytracing_meshes,
                            attach_tyre_raytracing_proxies,
                            attach_terrain_raytracing_proxies,
                        )
                            .after(DaylightUpdate),
                    )
                    .add_systems(
                        PostUpdate,
                        reset_solari_temporal_on_camera_jump
                            .after(bevy::transform::TransformSystems::Propagate),
                    );
            }
            RendererMode::Pathtracer => {
                info!("renderer: Bevy Solari reference pathtracer");
                app.add_plugins((RaytracingScenePlugin, PathtracingPlugin))
                    .init_resource::<RtMeshCache>()
                    .init_resource::<TerrainRtMaterial>()
                    .init_resource::<TyreRtMaterial>()
                    .add_systems(
                        Update,
                        (
                            configure_pathtracer_viewer_camera,
                            disable_legacy_sun_shadow_maps,
                            attach_raytracing_meshes,
                            attach_tyre_raytracing_proxies,
                            attach_terrain_raytracing_proxies,
                        )
                            .after(DaylightUpdate),
                    );
            }
        }
    }
}

/// Cache of original `AssetId<Mesh>` -> Solari-compatible normalized `Handle<Mesh>`
/// so repeated USD instances share a single BLAS.
#[derive(Resource, Default)]
struct RtMeshCache {
    normalized: HashMap<AssetId<Mesh>, Option<Handle<Mesh>>>,
}

/// Matte field-matched `StandardMaterial`s used by hidden `TerrainRtProxy`
/// entities so the procedural terrain tiles cast shadows and bounce realistic
/// warm stubble or meadow ground GI onto machine undersides inside Solari's
/// TLAS without double-drawing over `gearbox-fields`'s terrain shader.
#[derive(Resource, Default)]
struct TerrainRtMaterial {
    meadow: Option<Handle<StandardMaterial>>,
    stubble: Option<Handle<StandardMaterial>>,
}

/// Dark rubber `StandardMaterial` used by hidden `TyreRtProxy` children so GPU-
/// deformed tyres (`TyreMaterial`) remain in Solari's TLAS after `tyre_mesh.rs`
/// swaps off `StandardMaterial`.
#[derive(Resource, Default)]
struct TyreRtMaterial(Option<Handle<StandardMaterial>>);

#[derive(Component)]
struct SolariCameraConfigured;

#[derive(Component)]
struct TerrainRtProxyAttached;

#[derive(Component)]
struct TerrainRtProxy;

#[derive(Component)]
struct TyreRtProxyAttached;

#[derive(Component)]
struct TyreRtProxy;

/// Filmic AgX color grading shared across Gearbox's high-end renderers: deep
/// unlifted blacks (zero milky shadow wash) for strong tyre-to-ground contact
/// grounding, natural midtone contrast, and subtle outdoor sunlight warmth.
pub(crate) fn filmic_color_grading() -> ColorGrading {
    ColorGrading {
        global: ColorGradingGlobal {
            post_saturation: 1.06,
            temperature: 0.008,
            ..default()
        },
        shadows: ColorGradingSection {
            gamma: 1.0,
            lift: 0.0,
            ..default()
        },
        midtones: ColorGradingSection {
            gamma: 1.02,
            ..default()
        },
        highlights: ColorGradingSection {
            gain: 1.04,
            ..default()
        },
    }
}

/// Configures the main viewer camera for Forward PBR + MSAA4 with single-frame
/// Gaussian shadow filtering, CAS sharpening, and filmic AgX color grading.
fn configure_pbr_viewer_camera(
    mut commands: Commands,
    cameras: Query<
        Entity,
        (
            With<ChaseCamera>,
            Without<SensorCamera>,
            Without<SolariCameraConfigured>,
        ),
    >,
) {
    for entity in &cameras {
        commands.entity(entity).insert((
            SolariCameraConfigured,
            ShadowFilteringMethod::Gaussian,
            ContrastAdaptiveSharpening {
                enabled: true,
                sharpening_strength: 0.25,
                denoise: false,
            },
            filmic_color_grading(),
        ));
        info!("renderer: attached Forward PBR + MSAA4 + Gaussian Shadows + CAS to viewer camera");
    }
}

/// Configures the main viewer camera for Gearbox's Deferred PBR pipeline with
/// strictly single-frame passes (SMAA, Gaussian shadows, CAS, AgX grading) so
/// moving machines, wheels, and 3D grass never leave temporal ghost fragments.
/// Optional temporal/screen-space extras remain opt-in via env vars
/// (`GEARBOX_DEFERRED_TAA`, `GEARBOX_DEFERRED_SSAO`, `GEARBOX_DEFERRED_SSR`).
fn configure_deferred_viewer_camera(
    mut commands: Commands,
    cameras: Query<
        Entity,
        (
            With<ChaseCamera>,
            Without<SensorCamera>,
            Without<SolariCameraConfigured>,
        ),
    >,
) {
    let use_taa = env_flag_enabled("GEARBOX_DEFERRED_TAA");
    let use_ssao = env_flag_enabled("GEARBOX_DEFERRED_SSAO");
    let use_ssr = env_flag_enabled("GEARBOX_DEFERRED_SSR");
    for entity in &cameras {
        let mut cam = commands.entity(entity);
        cam.insert((
            SolariCameraConfigured,
            Msaa::Off,
            DepthPrepass,
            DeferredPrepass,
            ContrastAdaptiveSharpening {
                enabled: true,
                sharpening_strength: 0.25,
                denoise: false,
            },
            if use_taa {
                ShadowFilteringMethod::Temporal
            } else {
                ShadowFilteringMethod::Gaussian
            },
            filmic_color_grading(),
        ));
        if use_taa {
            cam.insert(TemporalAntiAliasing::default());
        } else {
            cam.insert(Smaa {
                preset: SmaaPreset::High,
            });
        }
        if use_ssao {
            cam.insert(ScreenSpaceAmbientOcclusion {
                quality_level: ScreenSpaceAmbientOcclusionQualityLevel::High,
                radius: 2.2,
                constant_object_thickness: 0.65,
            });
        }
        if use_ssr {
            cam.insert(ScreenSpaceReflections {
                min_perceptual_roughness: 0.03..0.08,
                max_perceptual_roughness: 0.30..0.42,
                thickness: 0.25,
                linear_steps: 12,
                linear_march_exponent: 1.5,
                edge_fadeout: 0.05..0.15,
                bisection_steps: 3,
                use_secant: true,
            });
        }
        info!(
            "renderer: attached Deferred PBR (aa={}, shadows={}, ssao={}, ssr={}) + CAS + AgX to viewer camera",
            if use_taa { "TAA" } else { "SMAA" },
            if use_taa { "Temporal" } else { "Gaussian" },
            use_ssao,
            use_ssr,
        );
    }
}

/// Configures the main viewer camera for Solari realtime ray-traced lighting:
/// `Msaa::Off`, `STORAGE_BINDING` on main texture, tuned `SolariLighting`
/// (requiring `Hdr + DeferredPrepass + DepthPrepass + MotionVectorPrepass`),
/// TAA, CAS denoising/sharpening, and filmic AgX color grading.
fn configure_solari_viewer_camera(
    mut commands: Commands,
    cameras: Query<
        Entity,
        (
            With<ChaseCamera>,
            Without<SensorCamera>,
            Without<SolariCameraConfigured>,
        ),
    >,
) {
    let restir = restir_enabled_from_env();
    let use_smaa = solari_uses_smaa_from_env();
    for entity in &cameras {
        let mut cam = commands.entity(entity);
        cam.insert((
            SolariCameraConfigured,
            Msaa::Off,
            CameraMainTextureUsages::default().with(TextureUsages::STORAGE_BINDING),
            SolariLighting {
                restir,
                // Keep temporal history snappy so orbiting cameras and moving
                // machines clear lighting/shadow lag quickly, while higher
                // per-frame DI sample counts keep direct lighting clean.
                confidence_weight_cap: 8.0,
                max_bounces: 3,
                primary_di_samples: 8,
                secondary_di_samples: 4,
                world_cache_max_temporal_samples: 24.0,
                world_cache_direct_light_sample_count: 32,
                world_cache_max_gi_ray_distance: 60.0,
                world_cache_cell_updates_soft_target: 60_000,
                world_cache_position_base_cell_size: 0.12,
                world_cache_position_lod_scale: 18.0,
                ..default()
            },
            ContrastAdaptiveSharpening {
                enabled: true,
                sharpening_strength: 0.25,
                denoise: true,
            },
            filmic_color_grading(),
        ));
        if use_smaa {
            cam.insert(Smaa {
                preset: SmaaPreset::High,
            });
            info!(
                "solari: attached SolariLighting (restir={restir}) + SMAA + CAS + AgX grading to viewer camera"
            );
        } else {
            cam.insert(TemporalAntiAliasing::default());
            info!(
                "solari: attached SolariLighting (restir={restir}) + TAA (auto-reset) + CAS + AgX grading to viewer camera"
            );
        }
    }
}

/// Clears ReSTIR and TAA temporal history on sudden camera cuts or large
/// single-frame jumps so reprojection never leaves stale ghost silhouettes.
fn reset_solari_temporal_on_camera_jump(
    mut cameras: Query<
        (
            &GlobalTransform,
            &mut SolariLighting,
            Option<&mut TemporalAntiAliasing>,
        ),
        With<SolariCameraConfigured>,
    >,
    mut last_pose: Local<Option<(Vec3, Quat)>>,
) {
    for (gtf, mut solari, taa) in &mut cameras {
        let pos = gtf.translation();
        let rot = gtf.to_scale_rotation_translation().1;
        let jumped = last_pose.is_some_and(|(prev_pos, prev_rot)| {
            prev_pos.distance_squared(pos) > 0.25 || prev_rot.angle_between(rot) > 0.12
        });
        *last_pose = Some((pos, rot));
        if jumped {
            solari.reset = true;
            if let Some(mut taa) = taa {
                taa.reset = true;
            }
        }
    }
}

fn configure_pathtracer_viewer_camera(
    mut commands: Commands,
    cameras: Query<
        Entity,
        (
            With<ChaseCamera>,
            Without<SensorCamera>,
            Without<SolariCameraConfigured>,
        ),
    >,
) {
    for entity in &cameras {
        commands.entity(entity).insert((
            SolariCameraConfigured,
            Msaa::Off,
            CameraMainTextureUsages::default().with(TextureUsages::STORAGE_BINDING),
            Pathtracer::default(),
            filmic_color_grading(),
        ));
        info!("solari: attached Pathtracer to viewer camera");
    }
}

/// Solari ray-traces shadows on all deferred surfaces (machines, implements,
/// terrain), so the heavy 4-cascade far shadow map is unnecessary. Keep a
/// single sharp 2048x2048 near cascade (28 m, ~1.3 cm texels) with tight bias
/// so forward-rendered 3D grass blades and wheat stalks right under and around
/// tyres receive crisp shadows matching Solari's ray-traced ground shadows, and
/// gently soften the solar disc penumbra for physically grounded RT shadows.
fn tune_foliage_sun_shadow_map(
    mut shadow_map: Option<ResMut<DirectionalLightShadowMap>>,
    mut cascades: Query<(&mut DirectionalLight, &mut CascadeShadowConfig, &mut SunDisk)>,
    mut applied: Local<bool>,
) {
    if *applied {
        return;
    }
    if let Some(ref mut map) = shadow_map
        && map.size != 2048
    {
        map.size = 2048;
    }
    let mut updated = false;
    for (mut light, mut config, mut disk) in &mut cascades {
        light.shadow_depth_bias = 0.008;
        light.shadow_normal_bias = 0.5;
        if disk.angular_size > 0.0 && disk.angular_size < 0.014 {
            disk.angular_size = 0.014;
        }
        *config = CascadeShadowConfigBuilder {
            num_cascades: 1,
            minimum_distance: 0.1,
            maximum_distance: 28.0,
            first_cascade_far_bound: 28.0,
            ..default()
        }
        .build();
        updated = true;
    }
    if updated {
        *applied = true;
    }
}

/// `bevy_solari` ignores `DirectionalLightTexture` (cloud shadow projection), so
/// on overcast days the ray-traced sun would stay at full desert illuminance and
/// razor-sharp angular size unless modulated here. Scale direct sun illuminance
/// and widen `SunDisk::angular_size` under heavy cloud cover so overcast weather
/// casts natural, soft, diffused shadows while clear/partly-cloudy skies keep
/// crisp sunlight.
fn sync_solari_weather_lighting(
    weather: Option<Res<bevy_weather::WeatherSettings>>,
    sky_light: Option<Res<bevy_weather::SkyLight>>,
    mut suns: Query<(&mut DirectionalLight, &mut SunDisk, &bevy_weather::OriginalIlluminance)>,
    mut last_key: Local<Option<(u32, u32)>>,
) {
    let (Some(weather), Some(sky_light)) = (weather, sky_light) else {
        return;
    };
    let cover = weather.clouds.clouds_coverage.clamp(0.0, 1.0);
    let key = (cover.to_bits(), sky_light.mean_direct.to_bits());
    if !weather.is_changed() && !sky_light.is_changed() && *last_key == Some(key) {
        return;
    }
    // Keep clear and scattered-cumulus skies vivid; smoothly attenuate direct
    // beam under continuous overcast decks where cloud shadows cover the ground.
    let overcast = ((cover - 0.45) / 0.50).clamp(0.0, 1.0);
    let overcast_smooth = overcast * overcast * (3.0 - 2.0 * overcast);
    let direct_scale = 1.0 + (sky_light.mean_direct.max(0.06) - 1.0) * overcast_smooth;
    // Soften solar penumbra from crisp natural sun (0.015 rad) under clear sky
    // to broad diffused skylight (0.28 rad) under full overcast.
    let target_angular = 0.015 + 0.265 * overcast_smooth;
    let mut updated = false;
    for (mut light, mut disk, original) in &mut suns {
        light.illuminance = original.0 * direct_scale;
        if disk.angular_size > 0.0 {
            disk.angular_size = disk.angular_size.max(target_angular);
        }
        updated = true;
    }
    if updated {
        *last_key = Some(key);
    }
}

/// Pathtracer replaces all directional shadow maps completely.
fn disable_legacy_sun_shadow_maps(mut lights: Query<&mut DirectionalLight>) {
    for mut light in &mut lights {
        if light.shadow_maps_enabled {
            light.shadow_maps_enabled = false;
        }
    }
}

/// Maximum bounding extent (metres) for a mesh to enter Solari's BLAS/TLAS.
/// Keeps 10 km flat ground slabs, 400 km horizon rings, and 6 371 km planet
/// spheres out of the acceleration structure so BVH traversal precision stays
/// sharp around machines and local terrain tiles.
const MAX_RT_MESH_EXTENT_M: f32 = 500.0;

/// Maximum horizontal distance (metres) from the local ground origin for a
/// terrain tile to spawn a `TerrainRtProxy`. Keeps TLAS instance counts small
/// (~50 local tiles instead of 576 across 1.2 km) for fast BVH traversal.
const TERRAIN_RT_MAX_RADIUS_M: f32 = 200.0;

/// Minimal downward bias (metres) for hidden `TerrainRtProxy` meshes so rays
/// spawned from normal-mapped terrain GBuffer hits never self-intersect the
/// underlying smooth triangle plane while keeping tyre-to-ground contact tight
/// with zero sky light leaking underneath wheels.
const TERRAIN_RT_PROXY_BIAS_M: f32 = -0.012;

fn mesh_aabb_min_max(mesh: &Mesh) -> Option<(Vec3, Vec3)> {
    let VertexAttributeValues::Float32x3(positions) = mesh.attribute(Mesh::ATTRIBUTE_POSITION)?
    else {
        return None;
    };
    if positions.is_empty() {
        return None;
    }
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    for &p in positions {
        let v = Vec3::from(p);
        min = min.min(v);
        max = max.max(v);
    }
    Some((min, max))
}

fn mesh_within_rt_extent(mesh: &Mesh) -> bool {
    mesh_aabb_min_max(mesh)
        .is_some_and(|(min, max)| (max - min).max_element() <= MAX_RT_MESH_EXTENT_M)
}

/// Automatically attaches `RaytracingMesh3d` to every visible opaque
/// `StandardMaterial` mesh in the scene (USD machines, implements, props,
/// buildings, greenhouse), normalizing vertex layout and indices to Solari's
/// exact BLAS contract while excluding planetary/horizon backdrop geometry.
fn attach_raytracing_meshes(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    materials: Res<Assets<StandardMaterial>>,
    mut cache: ResMut<RtMeshCache>,
    candidates: Query<
        (
            Entity,
            &Mesh3d,
            &MeshMaterial3d<StandardMaterial>,
            Option<&Visibility>,
        ),
        (
            Without<RaytracingMesh3d>,
            Without<TerrainRtProxy>,
            Without<TyreRtProxy>,
            Without<PlanetBall>,
            Without<TerrainBackdrop>,
            Without<gearbox_fields::CoverBackdrop>,
        ),
    >,
) {
    for (entity, mesh3d, mat3d, visibility) in &candidates {
        if matches!(visibility, Some(Visibility::Hidden)) {
            continue;
        }
        let Some(mat) = materials.get(&mat3d.0) else {
            continue;
        };
        // Skip transparent / blended materials (e.g. cab glass) so rays pass through.
        if !matches!(mat.alpha_mode, AlphaMode::Opaque | AlphaMode::Mask(_)) {
            continue;
        }
        let orig_id = mesh3d.0.id();
        let rt_handle = if let Some(cached) = cache.normalized.get(&orig_id) {
            cached.clone()
        } else {
            let Some(orig_mesh) = meshes.get(orig_id) else {
                continue;
            };
            let resolved = if !mesh_within_rt_extent(orig_mesh) {
                None
            } else if is_solari_blas_compatible(orig_mesh) {
                Some(mesh3d.0.clone())
            } else {
                build_solari_blas_mesh(orig_mesh).map(|m| meshes.add(m))
            };
            cache.normalized.insert(orig_id, resolved.clone());
            resolved
        };
        if let Some(handle) = rt_handle {
            commands.entity(entity).insert(RaytracingMesh3d(handle));
        }
    }
}

/// Keeps GPU-deformed tyres (`TyreMaterial`) inside Solari's TLAS via hidden
/// `TyreRtProxy` children after `tyre_mesh.rs` replaces `StandardMaterial`.
fn attach_tyre_raytracing_proxies(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut cache: ResMut<RtMeshCache>,
    mut tyre_mat: ResMut<TyreRtMaterial>,
    tyres: Query<
        (Entity, &Mesh3d),
        (
            With<MeshMaterial3d<TyreMaterial>>,
            Without<MeshMaterial3d<StandardMaterial>>,
            Without<TyreRtProxyAttached>,
        ),
    >,
) {
    if tyres.is_empty() {
        return;
    }
    let mat_handle = tyre_mat
        .0
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::linear_rgb(0.018, 0.018, 0.020),
                perceptual_roughness: 0.78,
                metallic: 0.0,
                reflectance: 0.04,
                ..default()
            })
        })
        .clone();

    for (entity, mesh3d) in &tyres {
        let orig_id = mesh3d.0.id();
        let rt_handle = if let Some(cached) = cache.normalized.get(&orig_id) {
            cached.clone()
        } else {
            let Some(orig_mesh) = meshes.get(orig_id) else {
                continue;
            };
            let resolved = if !mesh_within_rt_extent(orig_mesh) {
                None
            } else if is_solari_blas_compatible(orig_mesh) {
                Some(mesh3d.0.clone())
            } else {
                build_solari_blas_mesh(orig_mesh).map(|m| meshes.add(m))
            };
            cache.normalized.insert(orig_id, resolved.clone());
            resolved
        };
        commands.entity(entity).insert(TyreRtProxyAttached);
        if let Some(handle) = rt_handle {
            commands.spawn((
                Name::new("TyreRtProxy"),
                TyreRtProxy,
                ChildOf(entity),
                Transform::IDENTITY,
                Visibility::Hidden,
                RaytracingMesh3d(handle),
                MeshMaterial3d(mat_handle.clone()),
            ));
        }
    }
}

/// Mirrors nearby local procedural terrain tiles (`TerrainSurfaceMesh`, within
/// `TERRAIN_RT_MAX_RADIUS_M`) into Solari's TLAS as hidden child proxies
/// carrying matte soil `StandardMaterial`, offset slightly below the visible
/// surface so normal-mapped ground hits never self-shadow.
fn attach_terrain_raytracing_proxies(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut cache: ResMut<RtMeshCache>,
    mut terrain_mat: ResMut<TerrainRtMaterial>,
    tiles: Query<
        (Entity, &Mesh3d),
        (
            With<TerrainSurfaceMesh>,
            Without<TerrainRtProxyAttached>,
            Without<RaytracingMesh3d>,
            Without<TerrainBackdrop>,
            Without<gearbox_fields::CoverBackdrop>,
        ),
    >,
) {
    if tiles.is_empty() {
        return;
    }
    let meadow_mat = terrain_mat
        .meadow
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::linear_rgb(0.17, 0.22, 0.09),
                perceptual_roughness: 0.95,
                metallic: 0.0,
                reflectance: 0.04,
                ..default()
            })
        })
        .clone();
    let stubble_mat = terrain_mat
        .stubble
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::linear_rgb(0.32, 0.25, 0.12),
                perceptual_roughness: 0.96,
                metallic: 0.0,
                reflectance: 0.04,
                ..default()
            })
        })
        .clone();

    for (entity, mesh3d) in &tiles {
        let orig_id = mesh3d.0.id();
        let Some(orig_mesh) = meshes.get(orig_id) else {
            continue;
        };
        let Some((min, max)) = mesh_aabb_min_max(orig_mesh) else {
            commands.entity(entity).insert(TerrainRtProxyAttached);
            continue;
        };
        let extent_ok = (max - min).max_element() <= MAX_RT_MESH_EXTENT_M;
        let center_xz = Vec2::new((min.x + max.x) * 0.5, (min.z + max.z) * 0.5);
        if !extent_ok || center_xz.length() > TERRAIN_RT_MAX_RADIUS_M {
            commands.entity(entity).insert(TerrainRtProxyAttached);
            continue;
        }
        let tile_mat = if center_xz.x >= 0.0 && center_xz.y.abs() <= 160.0 {
            stubble_mat.clone()
        } else {
            meadow_mat.clone()
        };
        let rt_handle = if let Some(cached) = cache.normalized.get(&orig_id) {
            cached.clone()
        } else {
            let resolved = if is_solari_blas_compatible(orig_mesh) {
                Some(mesh3d.0.clone())
            } else {
                build_solari_blas_mesh(orig_mesh).map(|m| meshes.add(m))
            };
            cache.normalized.insert(orig_id, resolved.clone());
            resolved
        };
        commands.entity(entity).insert(TerrainRtProxyAttached);
        if let Some(handle) = rt_handle {
            commands.spawn((
                Name::new("TerrainRtProxy"),
                TerrainRtProxy,
                ChildOf(entity),
                Transform::from_xyz(0.0, TERRAIN_RT_PROXY_BIAS_M, 0.0),
                Visibility::Hidden,
                RaytracingMesh3d(handle),
                MeshMaterial3d(tile_mat),
            ));
        }
    }
}

/// Exact mesh compatibility contract enforced by `bevy_solari::scene::blas`.
pub(crate) fn is_solari_blas_compatible(mesh: &Mesh) -> bool {
    let triangle_list = mesh.primitive_topology() == PrimitiveTopology::TriangleList;
    let vertex_attributes = mesh
        .attributes()
        .map(|(attribute, _)| (attribute.id, attribute.format))
        .eq([
            (Mesh::ATTRIBUTE_POSITION.id, Mesh::ATTRIBUTE_POSITION.format),
            (Mesh::ATTRIBUTE_NORMAL.id, Mesh::ATTRIBUTE_NORMAL.format),
            (Mesh::ATTRIBUTE_UV_0.id, Mesh::ATTRIBUTE_UV_0.format),
            (Mesh::ATTRIBUTE_TANGENT.id, Mesh::ATTRIBUTE_TANGENT.format),
        ]);
    let indexed_32 = matches!(mesh.indices(), Some(Indices::U32(..)));
    mesh.enable_raytracing && triangle_list && vertex_attributes && indexed_32
}

/// Builds a Solari BLAS-compatible copy of `source` with `TriangleList`,
/// `Indices::U32`, and exact 48-byte `[POSITION, NORMAL, UV_0, TANGENT]` vertex
/// attributes.
pub(crate) fn build_solari_blas_mesh(source: &Mesh) -> Option<Mesh> {
    if source.primitive_topology() != PrimitiveTopology::TriangleList {
        return None;
    }
    let positions: Vec<[f32; 3]> = match source.attribute(Mesh::ATTRIBUTE_POSITION)? {
        VertexAttributeValues::Float32x3(v) => v.clone(),
        _ => return None,
    };
    let n = positions.len();
    if n < 3 {
        return None;
    }
    let indices: Vec<u32> = match source.indices() {
        Some(Indices::U32(idx)) => idx.clone(),
        Some(Indices::U16(idx)) => idx.iter().map(|&i| u32::from(i)).collect(),
        None => (0..n as u32).collect(),
    };
    if indices.len() < 3 || indices.len() % 3 != 0 {
        return None;
    }

    let normals: Vec<[f32; 3]> = match source.attribute(Mesh::ATTRIBUTE_NORMAL) {
        Some(VertexAttributeValues::Float32x3(v)) if v.len() == n => v.clone(),
        _ => compute_smooth_normals(&positions, &indices),
    };
    let uvs: Vec<[f32; 2]> = match source.attribute(Mesh::ATTRIBUTE_UV_0) {
        Some(VertexAttributeValues::Float32x2(v)) if v.len() == n => v.clone(),
        _ => vec![[0.0, 0.0]; n],
    };
    let existing_tangents: Option<Vec<[f32; 4]>> = match source.attribute(Mesh::ATTRIBUTE_TANGENT) {
        Some(VertexAttributeValues::Float32x4(v)) if v.len() == n => Some(v.clone()),
        _ => None,
    };

    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, source.asset_usage);
    mesh.enable_raytracing = true;
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals.clone());
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));

    if let Some(tangents) = existing_tangents {
        mesh.insert_attribute(Mesh::ATTRIBUTE_TANGENT, tangents);
    } else if mesh.generate_tangents().is_err() {
        // Fallback orthonormal tangent basis when UVs are degenerate.
        let tangents: Vec<[f32; 4]> = normals
            .iter()
            .map(|&n_arr| {
                let n = Vec3::from(n_arr).normalize_or(Vec3::Y);
                let up = if n.y.abs() < 0.99 { Vec3::Y } else { Vec3::X };
                let t = up.cross(n).normalize_or(Vec3::X);
                [t.x, t.y, t.z, 1.0]
            })
            .collect();
        mesh.insert_attribute(Mesh::ATTRIBUTE_TANGENT, tangents);
    }

    is_solari_blas_compatible(&mesh).then_some(mesh)
}

fn compute_smooth_normals(positions: &[[f32; 3]], indices: &[u32]) -> Vec<[f32; 3]> {
    let mut accum = vec![Vec3::ZERO; positions.len()];
    for tri in indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= positions.len() || i1 >= positions.len() || i2 >= positions.len() {
            continue;
        }
        let a = Vec3::from(positions[i0]);
        let b = Vec3::from(positions[i1]);
        let c = Vec3::from(positions[i2]);
        let n = (b - a).cross(c - a);
        accum[i0] += n;
        accum[i1] += n;
        accum[i2] += n;
    }
    accum
        .into_iter()
        .map(|n| n.normalize_or(Vec3::Y).to_array())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::asset::RenderAssetUsages;

    #[test]
    fn parses_renderer_mode_env() {
        assert_eq!(parse_mode(None), RendererMode::Deferred);
        assert_eq!(parse_mode(Some("")), RendererMode::Deferred);
        assert_eq!(parse_mode(Some("deferred")), RendererMode::Deferred);
        assert_eq!(parse_mode(Some("high")), RendererMode::Deferred);
        assert_eq!(parse_mode(Some("solari")), RendererMode::Solari);
        assert_eq!(parse_mode(Some("RT")), RendererMode::Solari);
        assert_eq!(parse_mode(Some("pbr")), RendererMode::Pbr);
        assert_eq!(parse_mode(Some("forward")), RendererMode::Pbr);
        assert_eq!(parse_mode(Some("pathtracer")), RendererMode::Pathtracer);
    }

    #[test]
    fn normalizes_u16_unindexed_and_extra_attribute_meshes_for_solari_blas() {
        // Mesh with U16 indices, extra COLOR_0 attribute, and no TANGENT.
        let mut raw = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
        raw.insert_attribute(
            Mesh::ATTRIBUTE_POSITION,
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        );
        raw.insert_attribute(
            Mesh::ATTRIBUTE_COLOR,
            vec![[1.0, 0.0, 0.0, 1.0]; 3],
        );
        raw.insert_indices(Indices::U16(vec![0, 1, 2]));
        assert!(!is_solari_blas_compatible(&raw));

        let normalized = build_solari_blas_mesh(&raw).expect("normalized mesh");
        assert!(is_solari_blas_compatible(&normalized));
        assert!(matches!(normalized.indices(), Some(Indices::U32(idx)) if idx == &[0, 1, 2]));
    }
}
