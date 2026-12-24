use std::path::PathBuf;
use std::time::Duration;

use anyhow::{Context, Result, ensure};
use bevy::app::ScheduleRunnerPlugin;
use bevy::asset::RenderAssetUsages;
use bevy::camera::{RenderTarget, ShadowLodOrigin};
use bevy::prelude::*;
use bevy::render::RenderPlugin;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
use bevy::render::view::screenshot::Screenshot;
use bevy::window::{ExitCondition, WindowPlugin};
use bevy::winit::WinitPlugin;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneRoot, UsdSceneState, UsdSource};

use super::{Capture, write_preview};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AssetShot {
    Assembly,
    Habitat,
    Interior,
    Service,
    Arm,
    Carriage,
    Rail,
    Hand,
}

impl AssetShot {
    pub fn from_name(name: &str) -> Result<Self> {
        Ok(match name {
            "assembly" => Self::Assembly,
            "habitat" => Self::Habitat,
            "interior" => Self::Interior,
            "service" => Self::Service,
            "arm" => Self::Arm,
            "carriage" => Self::Carriage,
            "rail" => Self::Rail,
            "hand" => Self::Hand,
            _ => anyhow::bail!(
                "asset must be assembly, habitat, interior, service, arm, carriage, rail, or hand"
            ),
        })
    }
    fn file(self) -> &'static str {
        match self {
            Self::Assembly | Self::Interior | Self::Service => "ares_greenhouse.usda",
            Self::Habitat => "habitat.usda",
            Self::Arm => "rail_arm.usda",
            Self::Carriage => "rail_carriage.usda",
            Self::Rail => "rail_interface.usda",
            Self::Hand => "sharpa_tool.usda",
        }
    }
    fn studio(self) -> bool {
        matches!(self, Self::Arm | Self::Carriage | Self::Rail | Self::Hand)
    }
}

#[derive(Resource)]
struct Plate {
    shot: AssetShot,
    scene: Option<UsdSource>,
}

#[derive(Component)]
struct PlateRoot;

const SIZE: UVec2 = UVec2::new(1680, 1050);

fn setup(
    mut commands: Commands,
    mut plate: ResMut<Plate>,
    mut cap: ResMut<Capture>,
    mut scenes: ResMut<Assets<UsdScene>>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let s = plate.shot;
    let handle = scenes.add(UsdScene {
        source: plate.scene.take().expect("prepared USD"),
        textures: default(),
    });
    commands.spawn((
        PlateRoot,
        UsdSceneRoot(handle),
        Transform::IDENTITY,
        Visibility::default(),
    ));

    let (eye, target, fov) = match s {
        AssetShot::Assembly | AssetShot::Habitat => {
            (Vec3::new(22.7, 14.4, 22.4), Vec3::new(1.0, 3.8, 0.50), 0.69)
        }
        AssetShot::Interior => (
            Vec3::new(3.0, 2.66, 6.42),
            Vec3::new(-0.74, 2.39, -2.35),
            0.87,
        ),
        AssetShot::Service => (
            Vec3::new(-19.1, 10.1, -24.8),
            Vec3::new(-0.2, 3.48, -0.5),
            0.69,
        ),
        AssetShot::Arm => (Vec3::new(2.4, 0.82, 3.32), Vec3::new(0.0, -0.79, 0.0), 0.63),
        AssetShot::Carriage => (
            Vec3::new(0.37, 0.25, 0.44),
            Vec3::new(0.0, -0.097, 0.0),
            0.65,
        ),
        AssetShot::Rail => (
            Vec3::new(0.57, 0.29, 0.86),
            Vec3::new(0.0, -0.184, 0.0),
            0.64,
        ),
        AssetShot::Hand => (
            Vec3::new(0.33, 0.15, 0.46),
            Vec3::new(0.0, -0.111, 0.0),
            0.67,
        ),
    };
    commands.insert_resource(GlobalAmbientLight {
        color: if s.studio() {
            Color::srgb(0.82, 0.92, 1.0)
        } else {
            Color::srgb(0.83, 0.88, 1.0)
        },
        brightness: if s.studio() { 660.0 } else { 690.0 },
        ..default()
    });
    for (p, power, color, shadow) in [
        (
            if s == AssetShot::Service {
                Vec3::new(-3.9, 3.1, -2.6)
            } else {
                Vec3::new(2.6, 6.0, 5.0)
            },
            if s.studio() {
                10_800.0
            } else if s == AssetShot::Interior {
                7_200.0
            } else {
                15_200.0
            },
            Color::srgb(1.0, 0.88, 0.77),
            true,
        ),
        (
            Vec3::new(-2.9, 3.5, -4.0),
            if s.studio() { 9_400.0 } else { 2_950.0 },
            Color::srgb(0.55, 0.79, 1.0),
            false,
        ),
        (
            Vec3::new(-3.0, 2.8, 4.0),
            if s.studio() { 4_900.0 } else { 1_500.0 },
            Color::srgb(0.81, 0.93, 0.98),
            false,
        ),
    ] {
        if s == AssetShot::Interior && !shadow {
            continue;
        }
        commands.spawn((
            DirectionalLight {
                illuminance: power,
                color,
                shadow_maps_enabled: shadow,
                ..default()
            },
            Transform::from_translation(p).looking_at(Vec3::ZERO, Vec3::Y),
        ));
    }
    if s == AssetShot::Interior
        && let Ok(design) = super::super::design::Design::load()
    {
        for tray in &design.trays {
            commands.spawn((
                PointLight {
                    intensity: 4100.0,
                    color: Color::srgb(1.0, 0.94, 0.86),
                    range: 3.2,
                    radius: 0.17,
                    ..default()
                },
                Transform::from_xyz(tray.p[0] as f32, 1.60, tray.p[2] as f32),
            ));
        }
        for x in [-4.3, 0.0, 4.3] {
            commands.spawn((
                PointLight {
                    intensity: 9400.0,
                    range: 11.0,
                    radius: 0.27,
                    color: Color::srgb(0.82, 0.91, 1.0),
                    ..default()
                },
                Transform::from_xyz(x, 4.06, 1.55),
            ));
        }
    }
    if s.studio() {
        let y = match s {
            AssetShot::Arm => -2.15,
            AssetShot::Carriage => -0.272,
            AssetShot::Rail => -0.38,
            _ => -0.312,
        };
        let mat = materials.add(StandardMaterial {
            base_color: Color::srgb(0.17, 0.23, 0.25),
            perceptual_roughness: 0.80,
            ..default()
        });
        commands.spawn((
            Mesh3d(meshes.add(Plane3d::default().mesh().size(1000.0, 1000.0))),
            MeshMaterial3d(mat),
            Transform::from_xyz(0.0, y, 0.0),
        ));
    }
    let mut image = Image::new_uninit(
        Extent3d {
            width: SIZE.x,
            height: SIZE.y,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_descriptor.usage =
        TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_SRC | TextureUsages::RENDER_ATTACHMENT;
    let target_handle = images.add(image);
    cap.target = Some(target_handle.clone());
    commands.spawn((
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection { fov, ..default() }),
        RenderTarget::Image(target_handle.into()),
        ShadowLodOrigin,
        Transform::from_translation(eye).looking_at(target, Vec3::Y),
    ));
}

fn ready(
    mut commands: Commands,
    state: Query<&UsdSceneState, With<PlateRoot>>,
    meshes: Query<&Mesh3d, With<usd_bevy::UsdPrimRef>>,
    mut cap: ResMut<Capture>,
    mut exit: MessageWriter<AppExit>,
) {
    if cap.sent {
        return;
    }
    match state.single() {
        Ok(UsdSceneState::Failed(e)) => {
            error!("authored USD did not load: {e}");
            exit.write(AppExit::error());
        }
        Ok(UsdSceneState::Ready) => {
            let count = meshes.iter().count();
            if count == 0 {
                error!("USD opened but did not project any authored mesh");
                exit.write(AppExit::error());
                return;
            }
            cap.frames += 1;
            if cap.frames == 16 {
                let target = cap.target.clone().expect("asset render target");
                println!("Ares USD asset projected {count} meshes");
                commands
                    .spawn(Screenshot::image(target))
                    .observe(write_preview);
                cap.sent = true;
            }
        }
        _ => {}
    }
}

pub fn render(shot: AssetShot, output: PathBuf) -> Result<()> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples/mars_greenhouse/assets")
        .join(shot.file());
    let bytes = Context::with_context(std::fs::read(&path), || {
        format!("read USD {}", path.display())
    })?;
    let source = Context::with_context(UsdSource::new(&path, bytes), || {
        format!("open USD {}", path.display())
    })?;
    let mut app = App::new();
    app.add_plugins((
        DefaultPlugins
            .set(WindowPlugin {
                primary_window: None,
                exit_condition: ExitCondition::DontExit,
                ..default()
            })
            .set(RenderPlugin {
                synchronous_pipeline_compilation: true,
                ..default()
            })
            .disable::<WinitPlugin>()
            .disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>(),
        Updater,
        ScheduleRunnerPlugin::run_loop(Duration::from_millis(12)),
    ));
    app.insert_resource(ClearColor(if shot.studio() {
        Color::srgb(0.17, 0.23, 0.25)
    } else {
        Color::srgb(0.54, 0.39, 0.32)
    }))
    .insert_resource(Plate {
        shot,
        scene: Some(source),
    })
    .insert_resource(Capture {
        path: output,
        target: None,
        frames: 0,
        sent: false,
    })
    .add_systems(Startup, setup)
    .add_systems(Update, ready);
    ensure!(
        matches!(app.run(), AppExit::Success),
        "Ares asset render failed"
    );
    Ok(())
}

struct Updater;
impl Plugin for Updater {
    fn build(&self, app: &mut App) {
        app.add_plugins((UsdPlugin, usd_bevy::asset::UsdAssetPlugin));
    }
}
