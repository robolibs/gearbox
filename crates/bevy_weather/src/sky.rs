//! Volumetric clouds, scene sunlight, ambient fill, and camera rendering settings.

use super::daylight::Daylight;
use super::{DaylightUpdate, SkyLight, WeatherSettings};
use crate::OriginalIlluminance;
use bevy::asset::RenderAssetUsages;
use bevy::camera::visibility::RenderLayers;
use bevy::camera::{Exposure, Hdr};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::image::{ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
use bevy::light::{
    AtmosphereEnvironmentMapLight, CascadeShadowConfigBuilder, DirectionalLightShadowMap,
    DirectionalLightTexture, EnvironmentMapLight, SunDisk,
};
use bevy::pbr::{AtmosphereSettings, DistanceFog, FogFalloff};
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::render::render_resource::{
    Extent3d, TextureDataOrder, TextureDimension, TextureFormat, TextureViewDescriptor,
    TextureViewDimension,
};
use bevy::render::view::DebandDither;
use crate::clouds::config::CloudsConfig;
use crate::clouds::{CloudsCamera, CloudsPlugin};

#[derive(Component)]
struct Sun;

/// The sun as lean views see it: the same light, without shadow maps.
#[derive(Component)]
struct LeanSun;

pub(super) struct SkyPlugin;

impl Plugin for SkyPlugin {
    fn build(&self, app: &mut App) {
        let settings = app.world().resource::<WeatherSettings>();
        let clouds = CloudsConfig {
            sun_dir: Daylight::from_settings(settings).direction.extend(0.0),
            wind_velocity: cloud_drift(settings),
            ..settings.clouds
        };
        // A scattered sky is drawn by the scene's atmosphere, and carries no clouds.
        if settings.sky_kind != super::SkyKind::Mars {
            app.add_plugins(CloudsPlugin);
        }
        app.insert_resource(clouds)
            .insert_resource(DirectionalLightShadowMap { size: 2048 })
            .add_systems(Startup, spawn_daylight)
            .add_systems(
                Update,
                (
                    configure_cameras,
                    carry_cloud_shadows,
                    synchronize_daylight,
                    follow_with_cloud_shadows,
                    thin_air_with_height,
                    mirror_lean_sun,
                    draw_meshes_for_lean_views,
                )
                    .chain()
                    .in_set(DaylightUpdate),
            );
    }
}

/// Lean views draw every mesh that authors no layers of its own.
fn draw_meshes_for_lean_views(
    mut commands: Commands,
    meshes: Query<Entity, (Added<Mesh3d>, Without<RenderLayers>)>,
) {
    for mesh in &meshes {
        commands
            .entity(mesh)
            .insert(RenderLayers::from_layers(&[0, crate::LEAN_LAYER]));
    }
}

/// The lean sun follows the sun: direction, colour, strength and the cloud
/// shadow it carries. It stays `Visibility::Hidden` whenever no camera renders
/// `LEAN_LAYER` so ray-tracing backends (which inspect every extracted
/// `DirectionalLight` without filtering `RenderLayers`) never see a duplicate
/// sun.
fn mirror_lean_sun(
    mut commands: Commands,
    suns: Query<(&Transform, &DirectionalLight, Option<&DirectionalLightTexture>, &SunDisk), With<Sun>>,
    lean_cameras: Query<&RenderLayers, With<Camera3d>>,
    mut lean: Query<
        (
            Entity,
            &mut Transform,
            &mut DirectionalLight,
            &mut SunDisk,
            &mut Visibility,
            Option<&DirectionalLightTexture>,
        ),
        (With<LeanSun>, Without<Sun>),
    >,
) {
    let Some((transform, light, texture, disk)) = suns.iter().next() else {
        return;
    };
    let need_lean = lean_cameras
        .iter()
        .any(|layers| layers.intersects(&RenderLayers::layer(crate::LEAN_LAYER)));
    let target_vis = if need_lean {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    for (entity, mut lean_transform, mut lean_light, mut lean_disk, mut vis, lean_texture) in &mut lean {
        if *vis != target_vis {
            *vis = target_vis;
        }
        *lean_transform = *transform;
        lean_light.color = light.color;
        lean_light.illuminance = light.illuminance;
        *lean_disk = disk.clone();
        if let (Some(texture), None) = (texture, lean_texture) {
            commands.entity(entity).insert(texture.clone());
        }
    }
}

fn spawn_daylight(mut commands: Commands, settings: Res<WeatherSettings>) {
    commands.insert_resource(ClearColor(settings.fog_color));
    commands.spawn((
        Sun,
        Name::new("Sun"),
        OriginalIlluminance(settings.illuminance),
        Transform::default(),
        DirectionalLight {
            illuminance: settings.illuminance,
            color: settings.sun_color,
            shadow_maps_enabled: sun_shadows(),
            shadow_depth_bias: 0.008,
            shadow_normal_bias: 0.6,
            ..default()
        },
        sun_disk(&settings),
        CascadeShadowConfigBuilder {
            num_cascades: 4,
            minimum_distance: 0.1,
            maximum_distance: 450.0,
            first_cascade_far_bound: 14.0,
            overlap_proportion: 0.2,
        }
        .build(),
    ));
    commands.spawn((
        LeanSun,
        Name::new("Lean sun"),
        Transform::default(),
        Visibility::Hidden,
        DirectionalLight {
            illuminance: settings.illuminance,
            color: settings.sun_color,
            shadow_maps_enabled: false,
            ..default()
        },
        sun_disk(&settings),
        RenderLayers::layer(crate::LEAN_LAYER),
    ));
}

/// The sun's disc as a scattered sky draws it: smaller from farther out, by
/// the square root of the light it brings.
fn sun_disk(settings: &WeatherSettings) -> SunDisk {
    let mean = match settings.calendar.planet {
        super::Planet::Mars => SunDisk::EARTH.angular_size / 1.523_679,
        super::Planet::Earth | super::Planet::Moon => SunDisk::EARTH.angular_size,
    };
    SunDisk { angular_size: mean * settings.calendar.irradiance_scale().sqrt(), intensity: 1.0 }
}

fn synchronize_daylight(
    settings: Res<WeatherSettings>,
    mut sky_light: ResMut<SkyLight>,
    mut clouds: ResMut<CloudsConfig>,
    mut sun: Query<
        (
            &mut Transform,
            &mut DirectionalLight,
            &mut OriginalIlluminance,
            &mut SunDisk,
        ),
        With<Sun>,
    >,
    mut cameras: Query<
        (
            &mut DistanceFog,
            &mut AmbientLight,
            Option<&mut EnvironmentMapLight>,
        ),
        (With<WeatherLook>, Without<AtmosphereEnvironmentMapLight>),
    >,
    mut scattered: Query<(&mut DistanceFog, &mut AmbientLight), (With<WeatherLook>, With<AtmosphereEnvironmentMapLight>)>,
    added: Query<Entity, Added<WeatherLook>>,
    mut images: ResMut<Assets<Image>>,
    mut clear: ResMut<ClearColor>,
    mut sky_maps: Local<Option<(Handle<Image>, Handle<Image>)>>,
) {
    if !settings.is_changed() && added.is_empty() {
        return;
    }
    let daylight = Daylight::from_settings(&settings);
    let sky = SkyLight::from_cover(settings.clouds.clouds_coverage);
    if *sky_light != sky {
        *sky_light = sky;
    }
    for (mut transform, mut light, mut original, mut disk) in &mut sun {
        *disk = sun_disk(&settings);
        // Its scale is the reach of the cloud shadow map it carries as a light
        // texture; only its rotation lights and shadows anything.
        *transform = Transform {
            translation: transform.translation,
            rotation: crate::clouds::sun_rotation(daylight.direction),
            scale: transform.scale,
        };
        light.color = daylight.direct_color;
        light.illuminance =
            settings.illuminance * daylight.direct_strength * settings.calendar.irradiance_scale();
        original.0 = light.illuminance;
        light.shadow_maps_enabled = daylight.direct_strength > 0.0 && sun_shadows();
    }
    let (resolution, center, extent) =
        (clouds.render_resolution, clouds.cloud_shadow_center, clouds.cloud_shadow_extent);
    *clouds = settings.clouds;
    clouds.render_resolution = resolution;
    clouds.cloud_shadow_center = center;
    clouds.cloud_shadow_extent = extent;
    clouds.planet_from_site = Mat3::from_quat(settings.planet_from_site);
    clouds.wind_velocity = cloud_drift(&settings);
    clouds.sun_dir = daylight.direction.extend(0.0);
    clouds.sun_color = daylight.sun_radiance;
    clouds.sky_zenith_color = daylight.zenith;
    clouds.sky_horizon_color = daylight.horizon;
    clouds.clouds_ambient_color_top = daylight.cloud_top;
    clouds.clouds_ambient_color_bottom = daylight.cloud_bottom;
    clear.0 = daylight.fog;
    // The atmosphere lights a scattered sky's views itself; only the haze and
    // the fill below the horizon are the weather's.
    for (mut fog, mut ambient) in &mut scattered {
        fog.falloff = body_haze(&settings, settings.haze_visibility_km);
        ambient.color = daylight.ambient;
        // The atmosphere lights the shade itself; this fill only keeps unlit corners from black.
        ambient.brightness = 6.0 * daylight.fill_strength;
    }
    if cameras.is_empty() {
        return;
    }
    // Two dedicated cubemaps for the session, rewritten in place so views never
    // lose their bound image handles: a cosine-convolved Lambertian irradiance
    // diffuse map and a full GGX pre-filtered roughness mip-chain specular map.
    let params = SkyIblParams::from_daylight(&daylight, &settings);
    let diffuse_texels = sky_diffuse_irradiance_texels(&params);
    let specular_texels = sky_specular_prefiltered_texels(&params);
    let (diffuse_handle, specular_handle) = match sky_maps
        .clone()
        .filter(|(d, s)| images.contains(d) && images.contains(s))
    {
        Some((diffuse_handle, specular_handle)) => {
            if let Some(mut image) = images.get_mut(&diffuse_handle) {
                image.data = Some(diffuse_texels);
            }
            if let Some(mut image) = images.get_mut(&specular_handle) {
                image.data = Some(specular_texels);
            }
            (diffuse_handle, specular_handle)
        }
        None => {
            let d = images.add(sky_cubemap_image(
                SKY_DIFFUSE_SIZE,
                1,
                diffuse_texels,
            ));
            let s = images.add(sky_cubemap_image(
                SKY_SPECULAR_SIZE,
                SKY_SPECULAR_MIPS,
                specular_texels,
            ));
            sky_maps.insert((d, s)).clone()
        }
    };
    let map = EnvironmentMapLight {
        diffuse_map: diffuse_handle,
        specular_map: specular_handle,
        intensity: settings.indirect_intensity * daylight.fill_strength * sky.diffuse_gain,
        ..default()
    };
    for (mut fog, mut ambient, environment) in &mut cameras {
        fog.color = daylight.fog;
        fog.falloff = body_haze(&settings, settings.haze_visibility_km);
        // Haze toward the sun takes its colour: the glow that gives a low sun depth.
        fog.directional_light_color = daylight.direct_color.with_alpha(0.45);
        ambient.color = daylight.ambient;
        // Directional sky/ground bounce comes from the convolved diffuse IBL; keep
        // uniform ambient minimal so crevices and contact shadows stay deep.
        ambient.brightness = 8.0 * daylight.fill_strength * sky.diffuse_gain;
        if let Some(mut environment) = environment {
            *environment = map.clone();
        }
    }
}

/// Diffuse irradiance cubemap resolution (per face) and GGX specular mip pyramid.
const SKY_DIFFUSE_SIZE: u32 = 16;
const SKY_SPECULAR_SIZE: u32 = 64;
const SKY_SPECULAR_MIPS: u32 = 7; // 64, 32, 16, 8, 4, 2, 1

struct SkyIblParams {
    top: Vec3,
    mid: Vec3,
    bottom: Vec3,
    cloud_tint: Vec3,
    sun_dir: Vec3,
    sun_glow: Vec3,
    overcast: f32,
}

impl SkyIblParams {
    fn from_daylight(daylight: &Daylight, settings: &WeatherSettings) -> Self {
        let top: LinearRgba = daylight.indirect_top.into();
        let mid: LinearRgba = daylight.indirect_mid.into();
        let bottom: LinearRgba = daylight.indirect_bottom.into();
        let overcast = settings.clouds.clouds_coverage.clamp(0.0, 1.0);
        let wetness = settings.soil_moisture.clamp(0.0, 1.0);
        // Wet soil absorbs more light and bounces slightly cooler/darker fill.
        let ground_scale = 1.0 - 0.30 * wetness;
        let sun_col = daylight.sun_radiance.truncate();
        Self {
            top: Vec3::new(top.red, top.green, top.blue),
            mid: Vec3::new(mid.red, mid.green, mid.blue),
            bottom: Vec3::new(bottom.red, bottom.green, bottom.blue) * ground_scale,
            cloud_tint: daylight.cloud_top.truncate().max(Vec3::splat(0.35)),
            sun_dir: daylight.direction.normalize_or_zero(),
            sun_glow: sun_col * daylight.direct_strength * (1.0 - 0.85 * overcast),
            overcast,
        }
    }

    /// Evaluates physically-inspired sky + cloud deck + broad Mie aureole +
    /// warm field bounce radiance along unit world direction `dir`.
    /// Deliberately omits a sharp solar disc spike because the analytical
    /// `DirectionalLight` already provides direct sunlight; omitting the spike
    /// prevents fireflies when ray-traced GI (Solari) samples mip 0 directly.
    fn sample(&self, dir: Vec3, _include_sun_core: bool) -> Vec3 {
        if dir.y >= 0.0 {
            let elev = dir.y.clamp(0.0, 1.0);
            let t = elev.powf(0.45);
            let mut sky = self.mid.lerp(self.top, t);
            // Soft cloud-deck bounce overhead proportional to cloud cover.
            let cloud_band = (elev * 2.5).clamp(0.0, 1.0) * (1.0 - 0.35 * elev);
            sky = sky.lerp(self.cloud_tint * 0.72, self.overcast * 0.45 * cloud_band);
            let cos_theta = dir.dot(self.sun_dir).clamp(0.0, 1.0);
            let aureole = cos_theta.powf(6.0) * 0.24;
            (sky + self.sun_glow * aureole).max(Vec3::ZERO)
        } else {
            // Smooth horizon-to-field ground bounce under the machine.
            let t = (-dir.y).clamp(0.0, 1.0).powf(0.45);
            self.mid.lerp(self.bottom, t).max(Vec3::ZERO)
        }
    }
}

fn cube_face_direction(face: usize, u: f32, v: f32) -> Vec3 {
    match face {
        0 => Vec3::new(1.0, -v, -u),
        1 => Vec3::new(-1.0, -v, u),
        2 => Vec3::new(u, 1.0, v),
        3 => Vec3::new(u, -1.0, -v),
        4 => Vec3::new(u, -v, 1.0),
        _ => Vec3::new(-u, -v, -1.0),
    }
    .normalize()
}

fn tangent_basis(n: Vec3) -> (Vec3, Vec3) {
    let up = if n.y.abs() < 0.99 { Vec3::Y } else { Vec3::X };
    let t = up.cross(n).normalize();
    let b = n.cross(t);
    (t, b)
}

fn radical_inverse_vdc(mut bits: u32) -> f32 {
    bits = (bits << 16) | (bits >> 16);
    bits = ((bits & 0x5555_5555) << 1) | ((bits & 0xAAAA_AAAA) >> 1);
    bits = ((bits & 0x3333_3333) << 2) | ((bits & 0xCCCC_CCCC) >> 2);
    bits = ((bits & 0x0F0F_0F0F) << 4) | ((bits & 0xF0F0_F0F0) >> 4);
    bits = ((bits & 0x00FF_00FF) << 8) | ((bits & 0xFF00_FF00) >> 8);
    (bits as f32) * 2.328_306_4e-10
}

fn push_f16_rgba(out: &mut Vec<u8>, rgb: Vec3) {
    for c in [rgb.x.max(0.0), rgb.y.max(0.0), rgb.z.max(0.0), 1.0_f32] {
        out.extend_from_slice(&half::f16::from_f32(c).to_le_bytes());
    }
}

/// Cosine-weighted Lambertian hemisphere irradiance cubemap (`16x16x6`) so
/// diffuse surfaces receive smooth sky-blue top fill and earthy ground bounce.
fn sky_diffuse_irradiance_texels(params: &SkyIblParams) -> Vec<u8> {
    const SAMPLES: u32 = 48;
    let n = SKY_DIFFUSE_SIZE as usize;
    let mut out = Vec::with_capacity(6 * n * n * 4 * 2);
    for face in 0..6 {
        for py in 0..n {
            let v = 2.0 * ((py as f32 + 0.5) / n as f32) - 1.0;
            for px in 0..n {
                let u = 2.0 * ((px as f32 + 0.5) / n as f32) - 1.0;
                let normal = cube_face_direction(face, u, v);
                let (tangent, bitangent) = tangent_basis(normal);
                let mut accum = Vec3::ZERO;
                for i in 0..SAMPLES {
                    // Malley's cosine-weighted hemisphere sampling.
                    let xi1 = (i as f32 + 0.5) / SAMPLES as f32;
                    let xi2 = radical_inverse_vdc(i);
                    let r = xi1.sqrt();
                    let phi = std::f32::consts::TAU * xi2;
                    let lx = r * phi.cos();
                    let ly = r * phi.sin();
                    let lz = (1.0 - xi1).max(0.0).sqrt();
                    let dir = (tangent * lx + bitangent * ly + normal * lz).normalize();
                    accum += params.sample(dir, false);
                }
                push_f16_rgba(&mut out, accum / SAMPLES as f32);
            }
        }
    }
    out
}

/// Full 7-level GGX importance-sampled pre-filtered specular cubemap (`64x64x6`,
/// `TextureDataOrder::LayerMajor`) so paint, chrome, glass, and rubber tyres
/// reflect accurate sharpness for their roughness.
fn sky_specular_prefiltered_texels(params: &SkyIblParams) -> Vec<u8> {
    let mut mip_texels = 0usize;
    for mip in 0..SKY_SPECULAR_MIPS {
        let s = (SKY_SPECULAR_SIZE >> mip).max(1) as usize;
        mip_texels += s * s;
    }
    let mut out = Vec::with_capacity(6 * mip_texels * 4 * 2);
    for face in 0..6 {
        for mip in 0..SKY_SPECULAR_MIPS {
            let size = (SKY_SPECULAR_SIZE >> mip).max(1) as usize;
            let roughness = mip as f32 / (SKY_SPECULAR_MIPS - 1) as f32;
            let a = (roughness * roughness).max(0.001);
            let a2 = a * a;
            let samples: u32 = match mip {
                0 => 1,
                1..=2 => 16,
                _ => 24,
            };
            for py in 0..size {
                let v = 2.0 * ((py as f32 + 0.5) / size as f32) - 1.0;
                for px in 0..size {
                    let u = 2.0 * ((px as f32 + 0.5) / size as f32) - 1.0;
                    let r_dir = cube_face_direction(face, u, v);
                    if mip == 0 {
                        push_f16_rgba(&mut out, params.sample(r_dir, true));
                        continue;
                    }
                    let (tangent, bitangent) = tangent_basis(r_dir);
                    let mut accum = Vec3::ZERO;
                    let mut total_w = 0.0_f32;
                    for i in 0..samples {
                        let xi1 = (i as f32 + 0.5) / samples as f32;
                        let xi2 = radical_inverse_vdc(i);
                        let phi = std::f32::consts::TAU * xi1;
                        let cos_theta =
                            ((1.0 - xi2) / (1.0 + (a2 - 1.0) * xi2).max(1e-5)).clamp(0.0, 1.0).sqrt();
                        let sin_theta = (1.0 - cos_theta * cos_theta).max(0.0).sqrt();
                        let h = (tangent * (phi.cos() * sin_theta)
                            + bitangent * (phi.sin() * sin_theta)
                            + r_dir * cos_theta)
                            .normalize();
                        let l = (2.0 * r_dir.dot(h) * h - r_dir).normalize();
                        let n_dot_l = r_dir.dot(l).max(0.0);
                        if n_dot_l > 0.0 {
                            accum += params.sample(l, mip <= 2) * n_dot_l;
                            total_w += n_dot_l;
                        }
                    }
                    let color = if total_w > 0.0 {
                        accum / total_w
                    } else {
                        params.sample(r_dir, false)
                    };
                    push_f16_rgba(&mut out, color);
                }
            }
        }
    }
    out
}

fn sky_cubemap_image(size: u32, mip_level_count: u32, texels: Vec<u8>) -> Image {
    let mut image = Image::new(
        Extent3d {
            width: size,
            height: size,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        texels,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::default(),
    );
    image.texture_descriptor.mip_level_count = mip_level_count;
    image.data_order = TextureDataOrder::LayerMajor;
    image.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        mip_level_count: Some(mip_level_count),
        ..default()
    });
    image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        ..default()
    });
    image
}

// Air scatters blue out of what lies behind it and scatters sky blue in, so
// distant land cools and pales toward the sky instead of greying.
fn haze_falloff(visibility_km: f32) -> FogFalloff {
    FogFalloff::from_visibility_colors(
        visibility_km * 1000.0,
        Color::srgb(0.35, 0.5, 0.66),
        Color::srgb(0.8, 0.844, 1.0),
    )
}

fn body_haze(settings: &WeatherSettings, visibility_km: f32) -> FogFalloff {
    match settings.sky_kind {
        super::SkyKind::Earth => haze_falloff(visibility_km),
        // The atmosphere's own aerial perspective hazes the land.
        super::SkyKind::Mars | super::SkyKind::Airless => FogFalloff::Exponential { density: 0.0 },
    }
}

/// A camera that sets up its own look: the weather gives it no clouds or sky
/// planes (e.g. an offscreen sensor camera, which adds [`camera_look`] itself).
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct WeatherOptOut;

fn configure_cameras(
    mut commands: Commands,
    cameras: Query<Entity, (Added<Camera3d>, Without<WeatherOptOut>)>,
    settings: Res<WeatherSettings>,
) {
    for entity in &cameras {
        let mut camera = commands.entity(entity);
        camera.insert(CloudsCamera);
        camera_look(&mut camera, &settings, false);
    }
}

/// A camera whose haze, ambient and environment light follow the daylight.
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct WeatherLook;

/// Gives a camera the exposure, tonemapping, haze and ambient light that
/// match the weather, kept in step with the daylight. `lean` leaves out
/// bloom and multisampling.
pub fn camera_look(camera: &mut EntityCommands, settings: &WeatherSettings, lean: bool) {
    insert_weather_look(camera, settings);
    if lean {
        camera.insert((Msaa::Off, RenderLayers::layer(crate::LEAN_LAYER)));
    } else {
        camera.insert((
            Msaa::Sample4,
            Bloom {
                intensity: settings.bloom_intensity,
                ..Bloom::NATURAL
            },
        ));
    }
}

/// Gives an offscreen `full` sensor camera the same weather lighting, fog, AgX
/// tonemapping, Bloom and 4x MSAA (for `alpha_to_coverage` vegetation clumps
/// and smooth grass blades) as the viewer camera. When `shadows` is false, the
/// camera renders on [`crate::LEAN_LAYER`] using the shadowless twin of the sun
/// (`LeanSun`, which still carries cloud shadows without rendering 4x4096
/// directional shadow cascades per sensor frame).
pub fn sensor_camera_look(camera: &mut EntityCommands, settings: &WeatherSettings, shadows: bool) {
    insert_weather_look(camera, settings);
    camera.insert((
        Msaa::Sample4,
        Bloom {
            intensity: settings.bloom_intensity,
            ..Bloom::NATURAL
        },
    ));
    if !shadows {
        camera.insert(RenderLayers::layer(crate::LEAN_LAYER));
    }
}

fn insert_weather_look(camera: &mut EntityCommands, settings: &WeatherSettings) {
    camera.insert((
        WeatherLook,
        Hdr,
        Exposure {
            ev100: settings.exposure_ev100,
        },
        Tonemapping::AgX,
        DebandDither::Enabled,
        DistanceFog {
            color: settings.fog_color,
            falloff: body_haze(settings, settings.haze_visibility_km),
            directional_light_exponent: 24.0,
            ..default()
        },
        AmbientLight {
            color: Color::srgb(0.80, 0.88, 1.0),
            brightness: 50.0,
            ..default()
        },
    ));
    if settings.sky_kind == super::SkyKind::Mars {
        // Dusty air is marched per pixel: the precomputed sky goes wrong in a
        // dense atmosphere (Schneegans et al. 2024) and tints the horizon teal.
        // The aerial view still reaches as far as hills stand across the plain.
        let settings = AtmosphereSettings {
            aerial_view_lut_max_distance: 1.2e5,
            rendering_method: bevy::pbr::AtmosphereMode::Raymarched,
            sky_max_samples: 24,
            ..default()
        };
        camera.insert((settings, AtmosphereEnvironmentMapLight::default()));
    } else {
        camera.insert(EnvironmentMapLight::default());
    }
}

/// The sun carries the clouds' shadow as its light texture, so a cloud dims
/// the direct light of everything under it alike — land, plants and
/// machines — and leaves the sky's light alone.
fn carry_cloud_shadows(
    mut commands: Commands,
    shadows: Option<Res<crate::clouds::CloudShadowMap>>,
    suns: Query<Entity, (With<Sun>, Without<DirectionalLightTexture>)>,
) {
    let Some(shadows) = shadows else {
        return;
    };
    for sun in &suns {
        commands.entity(sun).insert(DirectionalLightTexture {
            image: shadows.image.clone(),
            // Tiled: outside an untiled texture the light is simply off, and the
            // land past the map should repeat distant shadows, not lose its sun.
            tiled: true,
        });
    }
}

// Clouds ride the wind: its heading, at their own speed aloft.
fn cloud_drift(settings: &WeatherSettings) -> Vec3 {
    let (sin, cos) = settings.wind_heading_deg.to_radians().sin_cos();
    Vec3::new(cos, 0.0, sin) * settings.cloud_drift_mps.max(0.0)
}

/// The cloud shadow map follows the view, as engines' cloud shadows do, so its
/// texels are spent where they are seen: it centres on the ground the camera
/// looks at and reaches further as the camera climbs. The centre moves a whole
/// texel at a time and the reach in steps, because a map that slid or
/// stretched smoothly would make every shadow edge crawl.
fn follow_with_cloud_shadows(
    settings: Res<WeatherSettings>,
    shadows: Option<Res<crate::clouds::CloudShadowMap>>,
    cameras: Query<&GlobalTransform, With<CloudsCamera>>,
    mut clouds: ResMut<CloudsConfig>,
    mut suns: Query<&mut Transform, With<Sun>>,
) {
    let (Some(shadows), Some(camera)) = (shadows, cameras.iter().next()) else {
        return;
    };
    let (eye, forward) = (camera.translation(), camera.forward().as_vec3());
    // The map reaches past the horizon, so its repeat falls on ground that
    // cannot be seen from here. That is the whole of the seam problem: the map
    // is the sun's light texture and the light reads it wrapped, so wherever a
    // repeat lands in view it draws a line — and every way of dressing that
    // line up only changes what kind of line it is. Put the repeat beyond the
    // horizon and there is nothing to dress.
    //
    // The horizon on a sphere is sqrt(2Rh); the margin covers hills standing
    // past it and a low sun, whose square falls obliquely on the ground and so
    // reaches less far along its own azimuth than across it. It still grows in
    // half-steps, so the map is rebuilt on a change of scale rather than
    // continuously, and its texels stay put between times.
    let horizon = (2.0 * clouds.planet_radius * eye.y.max(1.0)).sqrt();
    let wanted = (horizon * 2.0).max(4_000.0) / shadows.half_extent;
    let half = shadows.half_extent * 2f32.powf((wanted.log2() * 2.0).ceil() / 2.0);
    // The ground in the middle of the view, or a way ahead when the view
    // never meets it.
    let ahead = if forward.y < -0.05 { eye.y.max(0.0) / -forward.y } else { f32::MAX };
    let focus = eye + forward * ahead.min(0.6 * half);
    let texel = 2.0 * half / shadows.resolution as f32;
    for mut sun in &mut suns {
        let (right, up) = (sun.rotation * Vec3::X, sun.rotation * Vec3::Y);
        let snap = |along: Vec3| (focus.dot(along) / texel).round() * texel;
        let center = right * snap(right) + up * snap(up);
        if sun.translation != center || sun.scale != Vec3::splat(half) {
            sun.translation = center;
            sun.scale = Vec3::splat(half);
        }
        if clouds.cloud_shadow_center != center || clouds.cloud_shadow_extent != 2.0 * half {
            clouds.cloud_shadow_center = center;
            clouds.cloud_shadow_extent = 2.0 * half;
        }
        // From high enough no single cloud's shadow can be made out, and the
        // map's repeats would show as a grid instead: the shadows fade away.
        let opacity = settings.clouds.cloud_shadow_opacity
            * (1.0 - ((eye.y - 8_000.0) / 22_000.0).clamp(0.0, 1.0));
        if (clouds.cloud_shadow_opacity - opacity).abs() > 0.005 {
            clouds.cloud_shadow_opacity = opacity;
        }
    }
}

/// Haze and sky blue are the air between the eye and the scene, and the air
/// thins with height: its haze layer is some 1.5 km deep, so a camera well
/// above it looks down through a fixed depth of haze however far it climbs,
/// and the blue overhead fades out with the pressure, to black in orbit.
fn thin_air_with_height(
    settings: Res<WeatherSettings>,
    mut cameras: Query<(&GlobalTransform, &mut DistanceFog), With<CloudsCamera>>,
    mut clouds: ResMut<CloudsConfig>,
    mut applied: Local<Option<f32>>,
) {
    const HAZE_DEPTH_M: f32 = 1_500.0;
    const SKY_SCALE_HEIGHT_M: f32 = 8_400.0;
    let Some(height) = cameras.iter().map(|(at, _)| at.translation().y.max(1.0)).reduce(f32::max)
    else {
        return;
    };
    // Mean haze along a sight line to the ground, against haze at the ground.
    let haze = HAZE_DEPTH_M / height * (1.0 - (-height / HAZE_DEPTH_M).exp());
    if !settings.is_changed() && applied.is_some_and(|was| (was - haze).abs() < 0.01 * was) {
        return;
    }
    *applied = Some(haze);
    for (_, mut fog) in &mut cameras {
        fog.falloff = body_haze(&settings, settings.haze_visibility_km / haze);
    }
    let scale_height = if settings.sky_kind == super::SkyKind::Mars { 11_100.0 } else { SKY_SCALE_HEIGHT_M };
    let sky = (-height / scale_height).exp();
    let daylight = Daylight::from_settings(&settings);
    clouds.sky_zenith_color = daylight.zenith * sky;
    clouds.sky_horizon_color = daylight.horizon * sky;
}

/// Sun shadow maps, unless `GEARBOX_NO_SUN_SHADOWS` switches them off for
/// profiling.
fn sun_shadows() -> bool {
    std::env::var_os("GEARBOX_NO_SUN_SHADOWS").is_none()
}
