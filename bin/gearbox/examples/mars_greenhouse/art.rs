use std::path::PathBuf;

use anyhow::{Context, Result};
use bevy::prelude::*;
use usd_bevy::{UsdPrimRef, UsdScene, UsdSceneRoot, UsdSceneState, UsdSource};

use super::super::design::{GANTRY_RAILS, GRID_SWITCHES, WALL_RAILS};
use super::super::farm::Cargo;
use super::super::hand::{self, Grasp, WaveHand};
use super::{ScenePlacement, Shot, WorldView, q, v};

const FILES: [&str; 5] = [
    "habitat.usda",
    "rail_arm.usda",
    "sharpa_tool.usda",
    "rail_carriage.usda",
    "rack_mast.usda",
];

#[derive(Resource)]
pub(super) struct Sources([UsdSource; FILES.len()]);

impl Sources {
    pub fn load() -> Result<Self> {
        let directory =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/mars_greenhouse/assets");
        let mut sources = Vec::new();
        for filename in FILES {
            let path = directory.join(filename);
            let bytes = Context::with_context(std::fs::read(&path), || {
                format!("load Ares asset {filename}")
            })?;
            sources.push(Context::with_context(UsdSource::new(&path, bytes), || {
                format!("open Ares stage {filename}")
            })?);
        }
        Ok(Self(sources.try_into().unwrap_or_else(|_| unreachable!())))
    }
}

#[derive(Clone, Copy, Debug, Component)]
pub(super) enum Model {
    Habitat,
    Arm(usize),
    Tool,
    RoofCarriage(usize),
    WallCarriage(usize),
    RackMast,
    RackBogie,
    GridTrolley,
}

#[derive(Resource, Default)]
pub(super) struct ArtReady {
    pub ready: bool,
}

#[derive(Clone, Copy, Debug, Component)]
pub(super) enum Part {
    Wrist(usize, usize),
    Neck(usize, usize),
    Pitch(usize, usize),
    Elbow(usize),
    Link(usize, usize),
    HandLink(usize),
    HandPad(usize, Transform),
    SwitchRotor(usize, Transform),
    CarriageSwivel(Model, Transform),
    Shell { behind: bool, skin: bool },
}

pub(super) fn spawn(
    mut commands: Commands,
    mut stages: ResMut<Assets<UsdScene>>,
    source: Res<Sources>,
    placement: Res<ScenePlacement>,
) {
    let handles = source.0.each_ref().map(|source| {
        stages.add(UsdScene {
            source: source.clone(),
            textures: default(),
        })
    });
    let models = [
        (Model::Habitat, 0),
        (Model::Arm(0), 1),
        (Model::Arm(1), 1),
        (Model::Tool, 2),
        (Model::RackMast, 4),
        (Model::RackBogie, 3),
        (Model::GridTrolley, 3),
    ];
    let roof = (0..GANTRY_RAILS).map(|i| (Model::RoofCarriage(i), 3));
    let walls = (0..WALL_RAILS).map(|i| (Model::WallCarriage(i), 3));
    for (model, index) in models.into_iter().chain(roof).chain(walls) {
        let mut entity = commands.spawn((
            model,
            UsdSceneRoot(handles[index].clone()),
            Transform::IDENTITY,
            Visibility::Inherited,
        ));
        if let Some(parent) = placement.0 {
            entity.insert(ChildOf(parent));
        }
    }
}

fn model_owner(
    mut entity: Entity,
    parents: &Query<&ChildOf>,
    models: &Query<(&Model, &UsdSceneState)>,
) -> Option<Model> {
    for _ in 0..10 {
        if let Ok((model, _)) = models.get(entity) {
            return Some(*model);
        }
        entity = parents.get(entity).ok()?.parent();
    }
    None
}

pub(super) fn bind(
    mut commands: Commands,
    mut ready: ResMut<ArtReady>,
    placement: Res<ScenePlacement>,
    models: Query<(&Model, &UsdSceneState)>,
    parents: Query<&ChildOf>,
    prims: Query<(Entity, &UsdPrimRef, &Transform)>,
    mut state: ResMut<WorldView>,
    mut exit: MessageWriter<AppExit>,
) {
    if ready.ready || state.error.is_some() {
        return;
    }
    let mut count = 0;
    for (_, status) in &models {
        if let UsdSceneState::Failed(e) = status {
            error!("Ares visual kit could not load: {e}");
            state.error = Some(e.to_string());
            if placement.0.is_none() {
                exit.write(AppExit::error());
            }
            return;
        }
        if matches!(status, UsdSceneState::Ready) {
            count += 1;
        }
    }
    if count != 7 + GANTRY_RAILS + WALL_RAILS {
        return;
    }
    let mut articulated = 0;
    let mut links = [None; hand::LINKS];
    let mut pads = Vec::new();
    let mut rotors = [false; GRID_SWITCHES];
    for (entity, r, tf) in &prims {
        let path = r.path.as_str();
        let tail = path.rsplit('/').next().unwrap_or(path);
        if let Some(name) = path.strip_prefix("/AresGreenhouse/Habitat/") {
            if let Some(index) = name
                .strip_prefix("GridRotor_")
                .and_then(|part| part.split_once('_'))
                .and_then(|(i, _)| i.parse::<usize>().ok())
                .and_then(|i| i.checked_sub(1))
                .filter(|&i| i < GRID_SWITCHES)
            {
                rotors[index] = true;
                commands
                    .entity(entity)
                    .insert(Part::SwitchRotor(index, *tf));
            } else if placement.0.is_some()
                && (name == "MarsSurface"
                    || name.starts_with("BasaltRock_")
                    || name.starts_with("Dune_"))
            {
                commands.entity(entity).insert(Visibility::Hidden);
            } else if [
                "Panel_",
                "Bulkhead_",
                "HatchPort_",
                "HatchWindow_",
                "Airlock_",
                "AirlockWindow_",
            ]
            .iter()
            .any(|x| name.starts_with(x))
            {
                commands.entity(entity).insert(Part::Shell {
                    behind: false,
                    skin: true,
                });
            } else if [
                "Rib_",
                "Stringer_",
                "AirlockPost_",
                "AirlockLintel_",
                "SealChannel_",
                "EndGasket_",
            ]
            .iter()
            .any(|x| name.starts_with(x))
            {
                let p = tf.translation;
                commands.entity(entity).insert(Part::Shell {
                    behind: p.z < -5.0 || p.x < -5.5,
                    skin: false,
                });
            }
        } else if path.starts_with("/AresRailCarriage/")
            && ([
                "DockCarrier",
                "DockFlange",
                "DatumRing",
                "SealLand",
                "ContactBed",
                "PilotRecess",
            ]
            .contains(&tail)
                || ["Pogo_", "RingBolt_", "LockWitness_"]
                    .iter()
                    .any(|b| tail.starts_with(b)))
        {
            if let Some(model @ (Model::RoofCarriage(_) | Model::WallCarriage(_))) =
                model_owner(entity, &parents, &models)
            {
                commands
                    .entity(entity)
                    .insert(Part::CarriageSwivel(model, *tf));
            }
        } else if path
            .strip_prefix("/AresInchworm/")
            .is_some_and(|p| !p.contains('/'))
        {
            let Some(Model::Arm(i)) = model_owner(entity, &parents, &models) else {
                continue;
            };
            let item = match tail {
                "Head_A" => Part::Wrist(i, 0),
                "Head_B" => Part::Wrist(i, 1),
                "Neck_A" => Part::Neck(i, 0),
                "Neck_B" => Part::Neck(i, 1),
                "Pitch_A" => Part::Pitch(i, 0),
                "Pitch_B" => Part::Pitch(i, 1),
                "Elbow" => Part::Elbow(i),
                "Link_A" => Part::Link(i, 0),
                "Link_B" => Part::Link(i, 1),
                _ => continue,
            };
            articulated += 1;
            commands.entity(entity).insert(item);
        } else if let Some(name) = path.strip_prefix("/AresSharpa/Hand/")
            && !name.contains('/')
        {
            if let Some(i) = hand::link_index(name) {
                links[i] = Some(*tf);
                commands.entity(entity).insert(Part::HandLink(i));
                articulated += 1;
            } else if let Some(i) = hand::tip_link(name) {
                pads.push((entity, i, *tf));
            }
        }
    }
    for (entity, i, tip) in &pads {
        if let Some(base) = links[*i] {
            let q = base.rotation.inverse();
            let local = Transform::from_translation(q * (tip.translation - base.translation))
                .with_rotation((q * tip.rotation).normalize())
                .with_scale(tip.scale);
            commands.entity(*entity).insert(Part::HandPad(*i, local));
        }
    }
    let hand = WaveHand::new();
    if !rotors.into_iter().all(|loaded| loaded) {
        state.error = Some("Ares grid switch geometry is incomplete".into());
        error!("Ares grid switch geometry is incomplete");
        if placement.0.is_none() {
            exit.write(AppExit::error());
        }
        return;
    }
    if articulated != 18 + hand::LINKS || pads.len() != 5 || hand.is_err() {
        let reason = match hand {
            Ok(_) => format!(
                "expected 18 inchworm groups, 23 Wave links and 5 fingertip pads; found {articulated} groups and {} pads",
                pads.len()
            ),
            Err(error) => format!("could not calibrate the Sharpa Wave: {error:#}"),
        };
        error!("{reason}");
        state.error = Some(reason);
        if placement.0.is_none() {
            exit.write(AppExit::error());
        }
        return;
    }
    println!(
        "Ares: bound {articulated} editable USD groups and {} Sharpa pads in the live scene",
        pads.len()
    );
    commands.insert_resource(hand.unwrap());
    ready.ready = true;
    commands.remove_resource::<Sources>();
}

pub(super) fn drive(
    view: Res<WorldView>,
    time: Res<Time>,
    placement: Res<ScenePlacement>,
    mut travel: Local<f32>,
    mut grip: Local<Grasp>,
    mut wave: Option<ResMut<WaveHand>>,
    mut models: Query<(&Model, &mut Transform), Without<Part>>,
    mut parts: Query<(&Part, &mut Transform, &mut Visibility), Without<Model>>,
) {
    let mission = &view.mission;
    let pose = mission.motion.pose;
    let grasp = matches!(
        mission.active(),
        Some(
            super::super::farm::Work::Harvest(_)
                | super::super::farm::Work::Sow(_)
                | super::super::farm::Work::Transplant { .. }
                | super::super::farm::Work::Clear(_)
        )
    );
    let clamp = mission.cargo().is_some()
        || (grasp && !mission.motion.busy() && pose.phase == "Tool seated at the worksite");
    let target = if clamp { 1.0 } else { 0.0 };
    if let Some(cargo) = mission.cargo() {
        *grip = match cargo {
            Cargo::Seed => Grasp::Seed,
            Cargo::Produce(crop) if crop.species.edible == gearbox_greenhouse::Edible::Fruit => {
                Grasp::Produce
            }
            _ => Grasp::Stem,
        };
    }
    if placement.0.is_none() {
        *travel = target;
    } else if !view.paused {
        let step = (time.delta_secs() / 0.24).clamp(0.0, 1.0);
        *travel += (target - *travel).clamp(-step, step);
    }
    let fingers = wave
        .as_mut()
        .and_then(|hand| hand.frames(*grip, *travel).ok());
    for (model, mut tf) in &mut models {
        match *model {
            Model::Tool => {
                *tf = Transform::from_translation(v(pose.tool.p)).with_rotation(q(pose.tool.q));
            }
            Model::RoofCarriage(i) => {
                *tf = Transform::from_translation(v(pose.roof_mount(&mission.design, i)))
                    .with_rotation(
                        Quat::from_axis_angle(Vec3::NEG_Y, pose.roof_yaw[i] as f32)
                            * Quat::from_mat3(&Mat3::from_cols(Vec3::Z, Vec3::NEG_Y, Vec3::X)),
                    );
            }
            Model::WallCarriage(i) => {
                let wall = &mission.design.wall_rails[i];
                let axis = v(glam::DVec3::from_array(wall.tangent));
                let normal = v(glam::DVec3::from_array(wall.normal));
                let along = if axis.cross(normal).dot(Vec3::Y) > 0.0 {
                    axis
                } else {
                    -axis
                };
                *tf = Transform::from_translation(v(pose.wall_mount(&mission.design, i)))
                    .with_rotation(
                        Quat::from_axis_angle(normal, pose.wall_yaw[i] as f32)
                            * Quat::from_mat3(&Mat3::from_cols(along, normal, along.cross(normal))),
                    );
            }
            Model::RackMast => {
                *tf =
                    Transform::from_xyz(pose.rack_x as f32, 0.0, mission.design.rack.mast_z as f32);
            }
            Model::RackBogie => {
                *tf = Transform::from_translation(v(mission
                    .design
                    .rack
                    .dock(pose.rack_x, pose.rack_y)))
                .with_rotation(Quat::from_mat3(&Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X)));
            }
            Model::GridTrolley => {
                *tf = Transform::from_xyz(
                    pose.rack_x as f32,
                    4.479,
                    mission.design.rack.mast_z as f32,
                )
                .with_rotation(Quat::from_rotation_x(std::f32::consts::PI));
            }
            Model::Habitat | Model::Arm(_) => {}
        }
    }
    for (part, mut tf, mut vis) in &mut parts {
        match *part {
            Part::SwitchRotor(i, rest) => {
                let node = &mission.design.switches[i];
                let swivel =
                    Quat::from_axis_angle(v(node.normal()).normalize(), pose.switch_yaw[i] as f32);
                let pivot = v(node.center());
                tf.set_if_neq(
                    rest.with_translation(pivot + swivel * (rest.translation - pivot))
                        .with_rotation((swivel * rest.rotation).normalize()),
                );
            }
            Part::CarriageSwivel(model, rest) => {
                let angle = match model {
                    Model::RoofCarriage(i) => pose.roof_yaw[i],
                    Model::WallCarriage(i) => pose.wall_yaw[i],
                    _ => unreachable!(),
                };
                let swivel = Quat::from_rotation_y(-angle as f32);
                tf.set_if_neq(
                    rest.with_translation(swivel * rest.translation)
                        .with_rotation((swivel * rest.rotation).normalize()),
                );
            }
            Part::Shell { behind, skin } => {
                *vis = if !view.cutaway
                    || (behind
                        && !skin
                        && !matches!(view.shot, Shot::Hands | Shot::HandDetail | Shot::Rack))
                {
                    Visibility::Inherited
                } else {
                    Visibility::Hidden
                };
            }
            Part::Wrist(i, j) => {
                let frame = pose.head_frame(i, j);
                *tf = Transform::from_translation(v(frame.p)).with_rotation(q(frame.q));
            }
            Part::Link(i, j) => {
                let frame = pose.link_frame(i, j);
                *tf = Transform::from_translation(v(frame.p)).with_rotation(q(frame.q));
            }
            Part::Neck(i, j) => {
                let frame = pose.neck_frame(i, j);
                *tf = Transform::from_translation(v(frame.p)).with_rotation(q(frame.q));
            }
            Part::Pitch(i, j) => {
                let frame = pose.pitch_frame(i, j);
                *tf = Transform::from_translation(v(frame.p)).with_rotation(q(frame.q));
            }
            Part::Elbow(i) => {
                let frame = pose.drive_frame(i, 1);
                *tf = Transform::from_translation(v(frame.p)).with_rotation(q(frame.q));
            }
            Part::HandLink(i) => {
                if let Some(finger) = &fingers {
                    *tf = finger[i];
                }
            }
            Part::HandPad(i, rest) => {
                if let Some(finger) = &fingers {
                    *tf = finger[i].mul_transform(rest);
                }
            }
        }
    }
}
