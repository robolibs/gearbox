use std::path::PathBuf;
use std::time::Duration;

use anyhow::{Result, ensure};
use bevy::app::ScheduleRunnerPlugin;
use bevy::asset::RenderAssetUsages;
use bevy::camera::{RenderTarget, ShadowLodOrigin};
use bevy::ecs::schedule::ScheduleLabel;
use bevy::prelude::*;
use bevy::render::RenderPlugin;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
use bevy::render::view::screenshot::{Screenshot, ScreenshotCaptured};
use bevy::time::TimeUpdateStrategy;
use bevy::window::{ExitCondition, PrimaryWindow};
use bevy::winit::WinitPlugin;
use gearbox_greenhouse::{Edible, PlantId};
use glam::{DQuat, DVec3};

use super::control::HeadHealth;
use super::design::{AccessTour, Design};
use super::farm::Cargo;
use super::hud::{Hud, HudPlane};
use super::mission::Mission;

#[path = "art.rs"]
mod art;
#[path = "asset_view.rs"]
pub mod asset_view;
#[path = "plant_art.rs"]
mod plant_art;

const VIEW_SIZE: UVec2 = UVec2::new(1440, 900);
const AIR: Color = Color::srgb(0.61, 0.36, 0.26);
const STEP: f64 = 1.0 / 60.0;
const FOV: f32 = 0.76;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shot {
    Overview,
    Inside,
    Aisle,
    Hands,
    Rack,
    Grid,
    HandDetail,
}

#[derive(Resource)]
struct WorldView {
    mission: Mission,
    shot: Shot,
    cutaway: bool,
    paused: bool,
    pending: f64,
    error: Option<String>,
}

#[derive(Resource, Clone, Copy, Default)]
struct ScenePlacement(Option<Entity>);

#[derive(ScheduleLabel, Clone, Copy, Debug, Eq, PartialEq, Hash)]
struct SetupSharedScene;

#[derive(Resource)]
struct Capture {
    path: PathBuf,
    target: Option<Handle<Image>>,
    frames: u32,
    sent: bool,
}

#[derive(Component)]
struct CameraRig;
#[derive(Component)]
struct Daylight;
#[derive(Component)]
struct GrowLight(usize);
#[derive(Component)]
struct Dynamic(Item);

#[derive(Clone, Copy)]
enum Item {
    Status { arm: usize, index: usize },
    Payload(u8),
    Plant { plant: PlantId, index: u8 },
}

#[derive(Resource)]
struct ModelMaterials {
    payload: [Handle<StandardMaterial>; 3],
    status: [Handle<StandardMaterial>; 4],
}

fn v(p: DVec3) -> Vec3 {
    Vec3::new(p.x as f32, p.y as f32, p.z as f32)
}
fn q(r: DQuat) -> Quat {
    Quat::from_xyzw(r.x as f32, r.y as f32, r.z as f32, r.w as f32)
}

fn mesh(
    commands: &mut Commands,
    parent: Option<Entity>,
    m: &Handle<Mesh>,
    mat: &Handle<StandardMaterial>,
    i: Item,
) {
    let mut entity = commands.spawn((
        Mesh3d(m.clone()),
        MeshMaterial3d(mat.clone()),
        Transform::default(),
        Dynamic(i),
    ));
    if let Some(parent) = parent {
        entity.insert(ChildOf(parent));
    }
}

fn colored(
    materials: &mut Assets<StandardMaterial>,
    c: [f32; 3],
    metallic: f32,
) -> Handle<StandardMaterial> {
    materials.add(StandardMaterial {
        base_color: Color::srgb(c[0], c[1], c[2]),
        metallic,
        perceptual_roughness: 0.51,
        ..default()
    })
}

fn setup_scene(
    mut commands: Commands,
    state: Res<WorldView>,
    placement: Res<ScenePlacement>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let sphere = meshes.add(Sphere::new(0.5).mesh().uv(14, 8));
    let original = &state.mission.design;
    if placement.0.is_none() {
        commands.insert_resource(GlobalAmbientLight {
            color: Color::srgb(0.98, 0.96, 0.91),
            brightness: 785.0,
            ..default()
        });
        commands.spawn((
            DirectionalLight {
                illuminance: 17_500.0,
                shadow_maps_enabled: true,
                color: Color::srgb(1.0, 0.78, 0.61),
                ..default()
            },
            Transform::from_xyz(-12.0, 22.0, 12.0).looking_at(Vec3::ZERO, Vec3::Y),
            Daylight,
        ));
    }
    for (i, tray) in original.trays.iter().enumerate() {
        let (intensity, range, rise) = if tray.service {
            (1130.0, 3.2, 0.94)
        } else if tray.perimeter {
            (860.0, 2.2, 0.50)
        } else {
            (540.0, 1.65, 0.385)
        };
        let mut lamp = commands.spawn((
            PointLight {
                intensity,
                range,
                color: Color::srgb(0.99, 0.97, 0.90),
                ..default()
            },
            Transform::from_xyz(tray.p[0] as f32, tray.p[1] as f32 + rise, tray.p[2] as f32),
            GrowLight(i),
        ));
        if let Some(parent) = placement.0 {
            lamp.insert(ChildOf(parent));
        }
    }

    let status = [
        [0.34, 1.0, 0.64],
        [0.2, 0.66, 1.0],
        [1.0, 0.19, 0.15],
        [1.0, 0.59, 0.1],
    ]
    .map(|[r, g, b]| {
        mats.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            emissive: LinearRgba::new(r * 1.6, g * 1.6, b * 1.6, 1.0),
            unlit: true,
            ..default()
        })
    });
    for arm in 0..2 {
        for index in 0..2 {
            mesh(
                &mut commands,
                placement.0,
                &sphere,
                &status[0],
                Item::Status { arm, index },
            );
        }
    }
    commands.insert_resource(plant_art::CropLibrary::new(
        original.trays.iter().map(|t| t.species.as_str()),
        &mut meshes,
        &mut mats,
        &mut images,
    ));
    let payload = [
        colored(&mut mats, [0.90, 0.55, 0.18], 0.0),
        colored(&mut mats, [0.20, 0.29, 0.12], 0.0),
        colored(&mut mats, [0.48, 0.245, 0.152], 0.0),
    ];
    let plug = meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(28));
    mesh(
        &mut commands,
        placement.0,
        &plug,
        &payload[0],
        Item::Payload(0),
    );
    for i in 1..=3 {
        mesh(
            &mut commands,
            placement.0,
            &sphere,
            &payload[1],
            Item::Payload(i),
        );
    }
    for (tray, t) in original.trays.iter().enumerate() {
        for slot in 0..t.slots.len() {
            let plant = PlantId { tray, slot };
            for index in 0..3 {
                mesh(
                    &mut commands,
                    placement.0,
                    &sphere,
                    &payload[1],
                    Item::Plant { plant, index },
                );
            }
        }
    }
    commands.insert_resource(ModelMaterials { payload, status });
}

fn setup_preview(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut capture: ResMut<Capture>,
) {
    Hud::spawn(&mut commands, &mut images, &mut meshes, &mut mats);

    let camera =
        Transform::from_xyz(19.0, 14.4, 22.0).looking_at(Vec3::new(0.0, 3.1, 0.0), Vec3::Y);
    let mut image = Image::new_uninit(
        Extent3d {
            width: VIEW_SIZE.x,
            height: VIEW_SIZE.y,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_descriptor.usage =
        TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_SRC | TextureUsages::RENDER_ATTACHMENT;
    let target = images.add(image);
    capture.target = Some(target.clone());
    commands.spawn((
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            fov: FOV,
            ..default()
        }),
        camera,
        CameraRig,
        ShadowLodOrigin,
        RenderTarget::Image(target.into()),
    ));
}

fn simulate(time: Res<Time>, art: Res<art::ArtReady>, mut state: ResMut<WorldView>) {
    if state.paused || state.error.is_some() || !art.ready {
        return;
    }
    state.pending += time.delta_secs_f64().min(0.10);
    while state.pending >= STEP {
        if let Err(error) = state.mission.step(STEP) {
            error!("Ares controller stopped: {error:#}");
            state.error = Some(format!("{error:#}"));
            break;
        }
        state.pending -= STEP;
    }
}

fn show_scene(
    state: Res<WorldView>,
    placement: Res<ScenePlacement>,
    materials: Res<ModelMaterials>,
    crops: Res<plant_art::CropLibrary>,
    mut set: ParamSet<(
        Query<(
            &Dynamic,
            &mut Transform,
            &mut Visibility,
            &mut MeshMaterial3d<StandardMaterial>,
            &mut Mesh3d,
        )>,
        Query<&mut Transform, With<CameraRig>>,
    )>,
    mut win: Query<&mut Window, With<PrimaryWindow>>,
) {
    let sim = &state.mission;
    let pose = sim.motion.pose;
    let tool = v(pose.tool.p);
    let rt = q(pose.tool.q);
    let to_tool = |p: Vec3| tool + rt * p;
    let tcp = v(super::rig::TCP_LOCAL);
    for (item, mut tf, mut vis, mut mat, mut geometry) in &mut set.p0() {
        if let Item::Plant { plant, index } = item.0 {
            let deck = &sim.design.trays[plant.tray];
            let compact = !deck.service || plant.slot >= super::design::SERVICE_SITES;
            let Some((p, m, color)) = sim.farm.house.plant(plant).and_then(|p| {
                crops
                    .bedding(p, index, compact)
                    .map(|(m, color)| (p, m, color))
            }) else {
                vis.set_if_neq(Visibility::Hidden);
                continue;
            };
            vis.set_if_neq(Visibility::Visible);
            if geometry.0 != m {
                geometry.0 = m;
            }
            if mat.0 != color {
                mat.0 = color;
            }
            let rotation = (plant.tray * 13 + plant.slot * 17) as f32 * 2.399_963;
            let growth = (0.80 + 0.23 * p.health) as f32;
            let width = if compact {
                0.76 + ((plant.tray * 11 + plant.slot * 3) % 7) as f32 * 0.025
            } else {
                1.0
            } * if deck.perimeter { 0.91 } else { 1.0 };
            tf.set_if_neq(
                Transform::from_translation(v(sim.design.slot(plant)))
                    .with_rotation(Quat::from_rotation_y(rotation))
                    .with_scale(growth * Vec3::new(width, 1.0, width)),
            );
            continue;
        }
        *vis = Visibility::Visible;
        *tf = match item.0 {
            Item::Status { arm, index } => {
                let frame = pose.head_frame(arm, index);
                let health = match sim.drive.health(arm, index) {
                    HeadHealth::Leader => 0,
                    HeadHealth::Standby => 1,
                    HeadHealth::Offline => 2,
                    HeadHealth::Isolated => 3,
                };
                mat.0 = materials.status[health].clone();
                Transform::from_translation(v(frame.p + frame.q * DVec3::new(-0.063, 0.151, 0.135)))
                    .with_scale(Vec3::splat(0.012))
            }
            Item::Payload(index) => {
                let Some(payload) = sim.cargo() else {
                    *vis = Visibility::Hidden;
                    continue;
                };
                if index == 0 {
                    let (i, size, offset) = match payload {
                        Cargo::Seed => (0, Vec3::new(0.019, 0.013, 0.019), 0.0),
                        Cargo::Plug(_) => (2, Vec3::new(0.108, 0.072, 0.108), -0.044),
                        Cargo::Waste => (2, Vec3::new(0.088, 0.047, 0.088), -0.032),
                        Cargo::Produce(_) => {
                            *vis = Visibility::Hidden;
                            continue;
                        }
                    };
                    mat.0 = materials.payload[i].clone();
                    Transform::from_translation(to_tool(tcp + Vec3::Y * offset))
                        .with_rotation(rt)
                        .with_scale(size)
                } else {
                    let part = index - 1;
                    let look = match payload {
                        Cargo::Plug(plant) => crops.plant(plant, part),
                        Cargo::Produce(item)
                            if item.species.edible == Edible::Fruit && part != 2 =>
                        {
                            None
                        }
                        Cargo::Produce(item) => crops.part(item.species, 0.93, true, true, part),
                        _ => None,
                    };
                    let Some((m, color)) = look else {
                        *vis = Visibility::Hidden;
                        continue;
                    };
                    geometry.0 = m;
                    mat.0 = color;
                    Transform::from_translation(to_tool(tcp - Vec3::Y * 0.012)).with_rotation(rt)
                }
            }
            Item::Plant { .. } => unreachable!(),
        };
    }
    if placement.0.is_some() {
        return;
    }
    for mut tf in &mut set.p1() {
        let (p, target) = match state.shot {
            Shot::Overview => (Vec3::new(19.0, 14.4, 22.0), Vec3::new(0.0, 2.55, 0.0)),
            Shot::Inside => (Vec3::new(9.8, 7.8, 13.4), Vec3::new(-0.5, 2.0, -0.5)),
            Shot::Aisle => (Vec3::new(0.0, 2.77, 7.26), Vec3::new(0.0, 1.08, -3.45)),
            Shot::Rack => (Vec3::new(8.15, 3.62, -10.8), Vec3::new(3.92, 2.22, -5.93)),
            Shot::Grid => {
                let p = pose
                    .lateral_rider()
                    .map(|(arm, _)| {
                        v(pose.arms[arm][0]
                            .frame
                            .p
                            .lerp(pose.arms[arm][1].frame.p, 0.5))
                    })
                    .unwrap_or(Vec3::new(-1.6, 3.2, 0.0));
                (p + Vec3::new(4.4, -1.32, 4.65), p + Vec3::Y * 0.34)
            }
            Shot::Hands if pose.wall_contact().is_some() => {
                let (arm, head) = pose.wall_contact().unwrap();
                let p = v(pose.arms[arm][0]
                    .frame
                    .p
                    .lerp(pose.arms[arm][1].frame.p, 0.5))
                    + Vec3::Y * 0.24;
                let inward = v(head.frame.normal());
                let mut eye = p + inward * 4.45 + Vec3::Y.cross(inward) * 1.52;
                eye.y = (p.y + 0.72).clamp(2.62, 3.55);
                (eye, p)
            }
            Shot::Hands => (
                Vec3::new(tool.x + 1.12, (tool.y + 0.52).max(2.68), tool.z + 5.25),
                tool + Vec3::Y * 0.50,
            ),
            Shot::HandDetail => (
                tool + Vec3::new(0.39, 0.16, 0.62),
                tool + Vec3::new(0.033, -0.075, 0.0),
            ),
        };
        *tf = Transform::from_translation(p).looking_at(target, Vec3::Y);
    }
    for mut window in &mut win {
        let room = &sim.farm.house.rooms[0].air;
        let title = format!(
            "Ares | sol {:.2} | {:.1} kPa | {} | {} | 1–3 cameras, 4–8 access, H head fault, J restore, F pump fault",
            sim.farm.sol,
            room.pressure_kpa,
            sim.active().map_or_else(
                || sim.access_active().map_or("idle", |a| a.name()),
                |a| a.name()
            ),
            state.error.as_deref().unwrap_or(pose.phase)
        );
        if window.title != title {
            window.title = title;
        }
    }
}

fn paint_hud(
    state: Res<WorldView>,
    mut images: ResMut<Assets<Image>>,
    mut hud: ResMut<Hud>,
    camera: Query<&Transform, (With<CameraRig>, Without<HudPlane>)>,
    mut plane: Query<&mut Transform, (With<HudPlane>, Without<CameraRig>)>,
    window: Query<&Window, With<PrimaryWindow>>,
    capture: Option<Res<Capture>>,
) {
    let (Ok(camera), Ok(mut plane)) = (camera.single(), plane.single_mut()) else {
        return;
    };
    let aspect = window
        .single()
        .map_or(VIEW_SIZE.x as f32 / VIEW_SIZE.y as f32, |w| {
            w.width() / w.height().max(1.0)
        });
    let depth = 0.25;
    let h = 2.0 * depth * (FOV * 0.5).tan();
    *plane = camera.mul_transform(Transform::from_xyz(0.0, 0.0, -depth).with_scale(Vec3::new(
        h * aspect,
        h,
        1.0,
    )));
    hud.paint(
        &mut images,
        &state.mission,
        state.paused && capture.is_none(),
    );
}

fn lights(
    state: Res<WorldView>,
    mut sun: Query<&mut DirectionalLight, With<Daylight>>,
    mut sky: ResMut<ClearColor>,
) {
    let farm = &state.mission.farm;
    let ground = (farm.sun / 390.0).clamp(0.0, 1.0) as f32;
    for mut light in &mut sun {
        light.illuminance = 550.0 + 16700.0 * ground;
    }
    sky.0 = Color::srgb(
        0.085 + 0.525 * ground,
        0.077 + 0.283 * ground,
        0.102 + 0.158 * ground,
    );
}

fn grow_lamps(state: Res<WorldView>, mut lamps: Query<(&GrowLight, &mut PointLight)>) {
    let farm = &state.mission.farm;
    let hour = farm.sol.rem_euclid(1.0) * farm.house.cycle_hours;
    for (id, mut light) in &mut lamps {
        let lamp = &farm.house.lamps[id.0];
        light.intensity =
            (lamp.ppfd(hour, farm.house.cycle_hours, farm.house.lamp_power) * 5.7) as f32;
    }
}

fn capture_frame(mut commands: Commands, art: Res<art::ArtReady>, mut cap: ResMut<Capture>) {
    if cap.sent || !art.ready {
        return;
    }
    cap.frames += 1;
    if cap.frames < 20 {
        return;
    }
    let Some(target) = cap.target.clone() else {
        return;
    };
    commands
        .spawn(Screenshot::image(target))
        .observe(write_preview);
    cap.sent = true;
}

fn write_preview(
    event: On<ScreenshotCaptured>,
    cap: Res<Capture>,
    mut exit: MessageWriter<AppExit>,
) {
    let result = event
        .image
        .clone()
        .try_into_dynamic()
        .map_err(|e| e.to_string())
        .and_then(|image| image.into_rgb8().save(&cap.path).map_err(|e| e.to_string()));
    match result {
        Ok(()) => {
            println!("Ares rendered {}", cap.path.display());
            exit.write(AppExit::Success);
        }
        Err(e) => {
            error!("capture failed: {e}");
            exit.write(AppExit::error());
        }
    }
}

fn shared_pause(active: Res<gearbox_api::PhysicsActive>, mut state: ResMut<WorldView>) {
    state.paused = !active.0;
}

pub(crate) fn configure_shared(app: &mut App) {
    app.init_schedule(SetupSharedScene)
        .add_systems(SetupSharedScene, (setup_scene, art::spawn).chain())
        .add_systems(
            Update,
            (
                shared_pause,
                art::bind,
                simulate,
                art::drive,
                show_scene,
                grow_lamps,
            )
                .chain()
                .run_if(resource_exists::<WorldView>),
        );
}

pub(crate) fn begin_shared(world: &mut World, parent: Entity) -> Result<()> {
    let sources = art::Sources::load()?;
    let mut mission = Mission::from_design(Design::load()?);
    mission.enable_route_guards()?;
    mission.request_access(AccessTour::Grid);
    world.insert_resource(sources);
    world.insert_resource(ScenePlacement(Some(parent)));
    world.init_resource::<art::ArtReady>();
    world.insert_resource(WorldView {
        mission,
        shot: Shot::Inside,
        cutaway: false,
        paused: false,
        pending: 0.0,
        error: None,
    });
    world.run_schedule(SetupSharedScene);
    Ok(())
}

pub(crate) struct SharedStatus<'a> {
    pub mission: &'a Mission,
    pub cutaway: bool,
    pub ready: bool,
    pub error: Option<&'a str>,
}

pub(crate) fn status(world: &World) -> Option<SharedStatus<'_>> {
    let state = world.get_resource::<WorldView>()?;
    Some(SharedStatus {
        mission: &state.mission,
        cutaway: state.cutaway,
        ready: world.resource::<art::ArtReady>().ready,
        error: state.error.as_deref(),
    })
}

pub(crate) enum Action {
    Cutaway,
    Pump,
    CutComputer,
    RestoreComputer,
    Route(AccessTour),
}

pub(crate) fn dispatch(world: &mut World, action: Action) {
    let Some(mut state) = world.get_resource_mut::<WorldView>() else {
        return;
    };
    match action {
        Action::Cutaway => state.cutaway = !state.cutaway,
        Action::Pump => {
            state
                .mission
                .farm
                .house
                .raise(gearbox_greenhouse::Fault::Pump(0));
        }
        Action::CutComputer => state.mission.cut_computer(),
        Action::RestoreComputer => state.mission.drive.restore(),
        Action::Route(tour) => state.mission.request_access(tour),
    }
}

pub fn run(mission: Mission, shot: Shot, path: PathBuf) -> Result<()> {
    let sources = art::Sources::load()?;
    let mut app = App::new();
    app.add_plugins((
        DefaultPlugins
            .set(RenderPlugin {
                synchronous_pipeline_compilation: true,
                ..default()
            })
            .set(WindowPlugin {
                primary_window: None,
                exit_condition: ExitCondition::DontExit,
                ..default()
            })
            .disable::<WinitPlugin>()
            .disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>(),
        usd_bevy::UsdPlugin,
        usd_bevy::asset::UsdAssetPlugin,
        ScheduleRunnerPlugin::run_loop(Duration::from_millis(16)),
    ))
    .insert_resource(sources)
    .init_resource::<ScenePlacement>()
    .init_resource::<art::ArtReady>()
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_millis(
        16,
    )))
    .insert_resource(Capture {
        path,
        target: None,
        frames: 0,
        sent: false,
    })
    .insert_resource(ClearColor(AIR))
    .insert_resource(WorldView {
        mission,
        shot,
        cutaway: shot != Shot::Aisle,
        paused: true,
        pending: 0.0,
        error: None,
    })
    .add_systems(Startup, (setup_scene, art::spawn, setup_preview).chain())
    .add_systems(
        Update,
        (
            art::bind,
            art::drive,
            show_scene,
            lights,
            grow_lamps,
            paint_hud,
            capture_frame,
        )
            .chain(),
    );
    ensure!(
        matches!(app.run(), AppExit::Success),
        "Ares exited with an error"
    );
    Ok(())
}
