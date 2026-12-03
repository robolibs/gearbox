//! Interactive Real-CAD Franka Emika Panda 7-DOF Arm + Gripper in Bevy + `usd_bevy` + Molla.
//!
//! Loads `assets/robots/franka_panda/franka_panda.usda` via `usd_bevy` (full PBR
//! CAD meshes) and simulates exact Panda dynamics in Molla (per-joint armature,
//! RNEA gravity compensation, 6-DOF HJCD-LM IK, and sphere obstacle avoidance).
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin franka_arm

mod common;

use std::collections::HashMap;
use std::path::PathBuf;
use std::time::Instant;

use bevy::prelude::*;
use molla_core::{BodyId, WorldId};
use molla_math::{Mat3, Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{BodyParams, Contacts, Control, JointTargetMode, Model, ModelBuilder, State, eval_fk};
use molla_solvers::{
    BatchIkConfig, BatchIkSolver, FeatherstoneSolver, IkSphereObstacle, IkTarget, Solver,
    apply_gravity_compensation,
};
use usd_bevy::instance::UsdInstances;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneState};

const SIM_DT: Real = 1.0 / 240.0;
const HOME_Q: [Real; 9] = [0.0, 0.0, 0.0, -1.5708, 0.0, 1.5708, -0.7854, 0.035, 0.035];

struct PandaLink {
    name: &'static str,
    parent: Option<&'static str>,
    pos: [Real; 3],
    quat_wxyz: [Real; 4],
    mass: Real,
    com: [Real; 3],
    diag_inertia: [Real; 3],
    kind: u8, // 0 = fixed, 1 = revolute Z, 2 = prismatic Y
    limit: [Real; 2],
    kp: Real,
    kd: Real,
}

const PANDA_LINKS: &[PandaLink] = &[
    PandaLink {
        name: "link0",
        parent: None,
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.6298,
        com: [-0.041, 0.0, 0.05],
        diag_inertia: [0.0032, 0.0039, 0.0043],
        kind: 0,
        limit: [0.0, 0.0],
        kp: 0.0,
        kd: 0.0,
    },
    PandaLink {
        name: "link1",
        parent: Some("link0"),
        pos: [0.0, 0.0, 0.333],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 4.9707,
        com: [0.0039, 0.0021, -0.0476],
        diag_inertia: [0.703, 0.707, 0.0091],
        kind: 1,
        limit: [-2.8973, 2.8973],
        kp: 350.0,
        kd: 36.0,
    },
    PandaLink {
        name: "link2",
        parent: Some("link1"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, -1.0, 0.0, 0.0],
        mass: 0.6469,
        com: [-0.0031, -0.0287, 0.0035],
        diag_inertia: [0.008, 0.0281, 0.026],
        kind: 1,
        limit: [-1.7628, 1.7628],
        kp: 350.0,
        kd: 36.0,
    },
    PandaLink {
        name: "link3",
        parent: Some("link2"),
        pos: [0.0, -0.316, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 3.2286,
        com: [0.0275, 0.0393, -0.0665],
        diag_inertia: [0.0372, 0.0362, 0.0108],
        kind: 1,
        limit: [-2.8973, 2.8973],
        kp: 280.0,
        kd: 30.0,
    },
    PandaLink {
        name: "link4",
        parent: Some("link3"),
        pos: [0.0825, 0.0, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 3.5879,
        com: [-0.0532, 0.1044, 0.0275],
        diag_inertia: [0.0259, 0.0196, 0.0283],
        kind: 1,
        limit: [-3.0718, -0.0698],
        kp: 280.0,
        kd: 30.0,
    },
    PandaLink {
        name: "link5",
        parent: Some("link4"),
        pos: [-0.0825, 0.384, 0.0],
        quat_wxyz: [1.0, -1.0, 0.0, 0.0],
        mass: 1.2259,
        com: [-0.012, 0.0411, -0.0384],
        diag_inertia: [0.0355, 0.0295, 0.0086],
        kind: 1,
        limit: [-2.8973, 2.8973],
        kp: 180.0,
        kd: 20.0,
    },
    PandaLink {
        name: "link6",
        parent: Some("link5"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 1.6666,
        com: [0.0601, -0.0141, -0.0105],
        diag_inertia: [0.002, 0.0044, 0.0054],
        kind: 1,
        limit: [-0.0175, 3.7525],
        kp: 180.0,
        kd: 20.0,
    },
    PandaLink {
        name: "link7",
        parent: Some("link6"),
        pos: [0.088, 0.0, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 0.7355,
        com: [0.0105, -0.0043, 0.0616],
        diag_inertia: [0.0125, 0.0100, 0.0048],
        kind: 1,
        limit: [-2.8973, 2.8973],
        kp: 140.0,
        kd: 16.0,
    },
    PandaLink {
        name: "hand",
        parent: Some("link7"),
        pos: [0.0, 0.0, 0.107],
        quat_wxyz: [0.9238795, 0.0, 0.0, -0.3826834],
        mass: 0.73,
        com: [-0.01, 0.0, 0.03],
        diag_inertia: [0.001, 0.0025, 0.0017],
        kind: 0,
        limit: [0.0, 0.0],
        kp: 0.0,
        kd: 0.0,
    },
    PandaLink {
        name: "left_finger",
        parent: Some("hand"),
        pos: [0.0, 0.0, 0.0584],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.015,
        com: [0.0, 0.0, 0.0],
        diag_inertia: [2.4e-6, 2.4e-6, 7.5e-7],
        kind: 2,
        limit: [0.0, 0.04],
        kp: 150.0,
        kd: 10.0,
    },
    PandaLink {
        name: "right_finger",
        parent: Some("hand"),
        pos: [0.0, 0.0, 0.0584],
        quat_wxyz: [0.0, 0.0, 0.0, 1.0],
        mass: 0.015,
        com: [0.0, 0.0, 0.0],
        diag_inertia: [2.4e-6, 2.4e-6, 7.5e-7],
        kind: 2,
        limit: [0.0, 0.04],
        kp: 150.0,
        kd: 10.0,
    },
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum TrajMode {
    Figure8,
    PickPlace,
    ObstacleWeave,
}

impl TrajMode {
    fn label(self) -> &'static str {
        match self {
            Self::Figure8 => "1: 6-DOF Figure-8 Tracking",
            Self::PickPlace => "2: Pick-and-Place with Gripper",
            Self::ObstacleWeave => "3: 6-DOF IK + Obstacle Sphere Avoidance",
        }
    }
}

struct PandaSim {
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    contacts: Contacts,
    solver: FeatherstoneSolver,
    ik: BatchIkSolver,
    body_by_name: HashMap<&'static str, usize>,
    hand_body: usize,
    mode: TrajMode,
    gravity_comp: bool,
    soft_pd: bool,
    paused: bool,
    time_s: Real,
    accumulator: Real,
    target_pos: MVec3,
    target_rot: MQuat,
    obstacle_pos: MVec3,
    last_ik_us: f64,
    last_pos_mm: f64,
    last_rot_deg: f64,
}

impl PandaSim {
    fn new() -> Self {
        let mut b = ModelBuilder::new();
        b.set_world_gravity(WorldId(0), MVec3::new(0.0, 0.0, -9.81));
        b.begin_articulation();

        let mut ids: HashMap<&'static str, BodyId> = HashMap::new();
        let mut body_by_name: HashMap<&'static str, usize> = HashMap::new();
        let mut kps = Vec::new();
        let mut kds = Vec::new();

        for spec in PANDA_LINKS {
            let body = b.add_body(
                BodyParams::new()
                    .with_world(WorldId(0))
                    .with_mass(spec.mass)
                    .with_com(MVec3::from_array(spec.com))
                    .with_inertia(Mat3::from_diagonal(MVec3::from_array(spec.diag_inertia))),
            );
            let q = MQuat::from_xyzw(
                spec.quat_wxyz[1],
                spec.quat_wxyz[2],
                spec.quat_wxyz[3],
                spec.quat_wxyz[0],
            )
            .normalize();
            let x_p = MTransform::new(MVec3::from_array(spec.pos), q);
            let parent = spec.parent.map(|n| ids[n]).unwrap_or(BodyId::NONE);
            match spec.kind {
                0 => {
                    b.add_joint_fixed(parent, body, x_p, MTransform::IDENTITY)
                        .unwrap();
                }
                1 => {
                    let j = b
                        .add_joint_revolute(parent, body, x_p, MTransform::IDENTITY, MVec3::Z)
                        .unwrap();
                    b.set_joint_limits(j, &[spec.limit[0]], &[spec.limit[1]])
                        .unwrap();
                    b.set_joint_armature(j, &[0.1]).unwrap();
                    kps.push(spec.kp);
                    kds.push(spec.kd);
                }
                _ => {
                    let j = b
                        .add_joint_prismatic(parent, body, x_p, MTransform::IDENTITY, MVec3::Y)
                        .unwrap();
                    b.set_joint_limits(j, &[spec.limit[0]], &[spec.limit[1]])
                        .unwrap();
                    b.set_joint_armature(j, &[0.05]).unwrap();
                    kps.push(spec.kp);
                    kds.push(spec.kd);
                }
            }
            ids.insert(spec.name, body);
            body_by_name.insert(spec.name, body.0 as usize);
        }

        let model = b.build().unwrap();
        let mut state_a = model.state().unwrap();
        state_a.joint_q.host_mut().unwrap().copy_from_slice(&HOME_Q);
        eval_fk(&model, &mut state_a).unwrap();
        let state_b = state_a.clone_host().unwrap();

        let mut control = model.control();
        {
            let mode = control.joint_target_mode.host_mut().unwrap();
            let kp = control.joint_target_kp.host_mut().unwrap();
            let kd = control.joint_target_kd.host_mut().unwrap();
            let max_f = control.joint_motor_max_force.host_mut().unwrap();
            let pos = control.joint_target_pos.host_mut().unwrap();
            for d in 0..9 {
                mode[d] = JointTargetMode::Position as u32;
                kp[d] = kps[d];
                kd[d] = kds[d];
                max_f[d] = if d < 7 { 87.0 } else { 100.0 };
                pos[d] = HOME_Q[d];
            }
        }

        let hand_body = body_by_name["hand"];
        let mut ik_cfg = BatchIkConfig::realtime_rl();
        ik_cfg.max_iter = 24;
        ik_cfg.hjcd_sweeps = 2;
        ik_cfg.posture_weight = 0.015;
        ik_cfg.sphere_weight = 40.0;
        let ik = BatchIkSolver::new(&model, 0, hand_body)
            .unwrap()
            .with_config(ik_cfg);

        let hand0 = state_a.body_q.host().unwrap()[hand_body];
        Self {
            model,
            state_a,
            state_b,
            control,
            contacts: Contacts::with_capacity(0),
            solver: FeatherstoneSolver::new().with_stable_motor_feedback(true),
            ik,
            body_by_name,
            hand_body,
            mode: TrajMode::Figure8,
            gravity_comp: true,
            soft_pd: false,
            paused: false,
            time_s: 0.0,
            accumulator: 0.0,
            target_pos: hand0.position + hand0.rotation * MVec3::new(0.0, 0.0, 0.10),
            target_rot: hand0.rotation,
            obstacle_pos: MVec3::new(0.32, 0.0, 0.56),
            last_ik_us: 0.0,
            last_pos_mm: 0.0,
            last_rot_deg: 0.0,
        }
    }

    fn apply_pd_profile(&mut self) {
        let kp = self.control.joint_target_kp.host_mut().unwrap();
        let kd = self.control.joint_target_kd.host_mut().unwrap();
        for d in 0..7 {
            if self.soft_pd {
                kp[d] = 24.0;
                kd[d] = 6.0;
            } else {
                kp[d] = if d < 4 { 320.0 } else { 180.0 };
                kd[d] = if d < 4 { 32.0 } else { 18.0 };
            }
        }
    }

    fn step_physics(&mut self, substeps: usize) {
        let t = self.time_s;
        let mut gripper_open = 0.036;
        // Downward-facing Panda hand orientation (tool Z pointing -Z world).
        let base_rot = MQuat::from_axis_angle(MVec3::X, std::f64::consts::PI);

        match self.mode {
            TrajMode::Figure8 => {
                self.target_pos = MVec3::new(
                    0.46 + 0.08 * (t * 1.1).cos(),
                    0.24 * (t * 1.1).sin(),
                    0.46 + 0.14 * (t * 2.2).sin(),
                );
                let tilt = MQuat::from_axis_angle(MVec3::Y, 0.25 * (t * 1.1).sin());
                self.target_rot = (tilt * base_rot).normalize();
                gripper_open = 0.02 + 0.018 * (t * 2.0).sin().abs();
            }
            TrajMode::PickPlace => {
                let phase = (t * 0.55) % 4.0;
                let pts = [
                    MVec3::new(0.48, -0.26, 0.20),
                    MVec3::new(0.48, -0.26, 0.52),
                    MVec3::new(0.48, 0.26, 0.52),
                    MVec3::new(0.48, 0.26, 0.20),
                ];
                let i = (phase.floor() as usize) % 4;
                let j = (i + 1) % 4;
                let s = phase.fract();
                let smooth = s * s * (3.0 - 2.0 * s);
                self.target_pos = pts[i].lerp(pts[j], smooth);
                self.target_rot = base_rot;
                gripper_open = if (1.0..3.0).contains(&phase) { 0.005 } else { 0.038 };
            }
            TrajMode::ObstacleWeave => {
                self.target_pos = MVec3::new(
                    0.50,
                    0.28 * (t * 1.2).sin(),
                    0.42 + 0.06 * (t * 2.4).cos(),
                );
                self.target_rot = base_rot;
                self.obstacle_pos = MVec3::new(0.32, 0.10 * (t * 0.8).cos(), 0.54);
            }
        }

        let mut target = IkTarget::pose(self.target_pos, self.target_rot);
        target.point_local = MVec3::new(0.0, 0.0, 0.10);
        if self.mode == TrajMode::ObstacleWeave {
            for link in 2..7 {
                target.spheres.push(IkSphereObstacle {
                    link_index: link,
                    point_local: MVec3::ZERO,
                    center: self.obstacle_pos,
                    radius: 0.10,
                    margin: 0.06,
                });
            }
        }

        let q_cur = self.state_a.joint_q.host().unwrap();
        let q0: Vec<Real> = self.ik.chain.dof_indices.iter().map(|&d| q_cur[d]).collect();
        let t_ik = Instant::now();
        let res = self.ik.solve_batch(&[target], &[q0]).unwrap();
        self.last_ik_us = t_ik.elapsed().as_secs_f64() * 1e6;

        let q_t = self.control.joint_target_pos.host_mut().unwrap();
        for (&dof, &qv) in self.ik.chain.dof_indices.iter().zip(res[0].q.iter()) {
            q_t[dof] = qv;
        }
        q_t[7] = gripper_open;
        q_t[8] = gripper_open;

        for _ in 0..substeps {
            if self.gravity_comp {
                let _ = apply_gravity_compensation(&self.model, &self.state_a, &mut self.control, false);
            } else {
                self.control.joint_force.host_mut().unwrap().fill(0.0);
            }
            let _ = self.solver.step(
                &self.model,
                &self.state_a,
                &self.control,
                &self.contacts,
                SIM_DT,
                &mut self.state_b,
            );
            std::mem::swap(&mut self.state_a, &mut self.state_b);
            self.time_s += SIM_DT;
        }

        let hand = self.state_a.body_q.host().unwrap()[self.hand_body];
        let tcp = hand.position + hand.rotation * MVec3::new(0.0, 0.0, 0.10);
        self.last_pos_mm = (tcp - self.target_pos).length() * 1e3;
        let dot = hand.rotation.dot(self.target_rot).abs().clamp(0.0, 1.0);
        self.last_rot_deg = (2.0 * dot.acos()).to_degrees();
    }
}

#[derive(Resource)]
struct PandaState {
    sim: PandaSim,
    usd_root: Entity,
    bound: bool,
    body_map: Vec<(usize, Entity)>,
}

#[derive(Component)]
struct TargetOrb;

#[derive(Component)]
struct ObstacleOrb;

#[derive(Resource, Default)]
struct HudTimer(f32);

fn setup(
    mut commands: Commands,
    mut scenes: ResMut<Assets<UsdScene>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    common::spawn_studio(
        &mut commands,
        &mut meshes,
        &mut materials,
        common::OrbitCamera {
            target: Vec3::new(0.25, 0.45, 0.0),
            yaw: 0.85,
            pitch: 0.34,
            distance: 1.75,
            min_dist: 0.5,
            max_dist: 5.0,
        },
        1.8,
    );

    let usd_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/machines/usd/franka_panda.usdz");
    let usd_root = common::spawn_usd_stage(&mut commands, &mut scenes, &usd_path, Transform::IDENTITY)
        .expect("load franka_panda.usdz");

    commands.spawn((
        TargetOrb,
        Mesh3d(meshes.add(Sphere::new(0.024))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.18, 0.92, 0.72),
            emissive: LinearRgba::new(0.15, 0.85, 0.60, 1.0),
            metallic: 0.3,
            perceptual_roughness: 0.2,
            ..default()
        })),
        Transform::IDENTITY,
    ));

    commands.spawn((
        ObstacleOrb,
        Mesh3d(meshes.add(Sphere::new(0.10))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.92, 0.20, 0.24),
            emissive: LinearRgba::new(0.55, 0.08, 0.10, 1.0),
            metallic: 0.2,
            perceptual_roughness: 0.28,
            ..default()
        })),
        Transform::IDENTITY,
        Visibility::Hidden,
    ));

    commands.init_resource::<HudTimer>();
    commands.insert_resource(PandaState {
        sim: PandaSim::new(),
        usd_root,
        bound: false,
        body_map: Vec::new(),
    });
}

fn bind_usd_links(world: &mut World) {
    let (usd_root, already_bound) = {
        let ps = world.resource::<PandaState>();
        (ps.usd_root, ps.bound)
    };
    if already_bound {
        return;
    }
    if !world
        .get::<UsdSceneState>(usd_root)
        .is_some_and(|s| *s == UsdSceneState::Ready)
    {
        return;
    }
    let prims: Vec<(String, Entity)> = {
        let Some(instances) = world.get_non_send::<UsdInstances>() else {
            return;
        };
        instances
            .prims(usd_root)
            .map(|(p, e)| (p.to_string(), e))
            .collect()
    };
    let body_by_name = world.resource::<PandaState>().sim.body_by_name.clone();
    let mut map = Vec::new();
    for (path, entity) in &prims {
        if let Some(leaf) = path.rsplit('/').next()
            && let Some(&body_idx) = body_by_name.get(leaf)
        {
            map.push((body_idx, *entity));
        }
    }
    info!("Bound {}/{} Franka Panda USD links", map.len(), PANDA_LINKS.len());
    let mut ps = world.resource_mut::<PandaState>();
    ps.body_map = map;
    ps.bound = true;
}

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut ps: ResMut<PandaState>) {
    if keys.just_pressed(KeyCode::Digit1) {
        ps.sim.mode = TrajMode::Figure8;
    }
    if keys.just_pressed(KeyCode::Digit2) {
        ps.sim.mode = TrajMode::PickPlace;
    }
    if keys.just_pressed(KeyCode::Digit3) {
        ps.sim.mode = TrajMode::ObstacleWeave;
    }
    if keys.just_pressed(KeyCode::KeyG) {
        ps.sim.gravity_comp = !ps.sim.gravity_comp;
    }
    if keys.just_pressed(KeyCode::KeyP) {
        ps.sim.soft_pd = !ps.sim.soft_pd;
        ps.sim.apply_pd_profile();
    }
    if keys.just_pressed(KeyCode::Space) {
        ps.sim.paused = !ps.sim.paused;
    }
}

fn step_and_sync(
    time: Res<Time>,
    mut ps: ResMut<PandaState>,
    mut hud_timer: ResMut<HudTimer>,
    parents: Query<&ChildOf>,
    mut transforms: Query<&mut Transform, (Without<TargetOrb>, Without<ObstacleOrb>)>,
    mut target_q: Query<&mut Transform, (With<TargetOrb>, Without<ObstacleOrb>)>,
    mut obs_q: Query<(&mut Transform, &mut Visibility), (With<ObstacleOrb>, Without<TargetOrb>)>,
    mut windows: Query<&mut Window>,
) {
    if !ps.bound {
        return;
    }
    if !ps.sim.paused {
        ps.sim.accumulator += time.delta_secs_f64().min(0.05);
        let substeps = ((ps.sim.accumulator / SIM_DT) as usize).min(12);
        if substeps > 0 {
            ps.sim.accumulator -= substeps as Real * SIM_DT;
            ps.sim.step_physics(substeps);
        }
    }

    let body_q = ps.sim.state_a.body_q.host().unwrap();
    common::sync_molla_bodies_to_entities(
        body_q,
        &ps.body_map,
        Vec3::ZERO,
        &parents,
        &mut transforms,
    );

    if let Ok(mut tf) = target_q.single_mut() {
        tf.translation = common::z_up_to_y_up_vec(ps.sim.target_pos);
    }
    if let Ok((mut tf, mut vis)) = obs_q.single_mut() {
        if ps.sim.mode == TrajMode::ObstacleWeave {
            tf.translation = common::z_up_to_y_up_vec(ps.sim.obstacle_pos);
            *vis = Visibility::Visible;
        } else {
            *vis = Visibility::Hidden;
        }
    }

    hud_timer.0 += time.delta_secs();
    if hud_timer.0 >= 0.2 {
        hud_timer.0 = 0.0;
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "Franka Panda USD | {} | TCP {:.1}mm / {:.1}deg | IK {:.0}us | Grav:{} PD:{} [1..3 G P WASD/Drag]",
                ps.sim.mode.label(),
                ps.sim.last_pos_mm,
                ps.sim.last_rot_deg,
                ps.sim.last_ik_us,
                if ps.sim.gravity_comp { "ON" } else { "OFF" },
                if ps.sim.soft_pd { "SOFT" } else { "STIFF" },
            );
        }
    }
}

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "Molla + usd_bevy | Franka Emika Panda 7-DOF".into(),
                        resolution: (1360, 860).into(),
                        ..default()
                    }),
                    ..default()
                })
                .set(bevy::asset::AssetPlugin {
                    file_path: "/".to_string(),
                    unapproved_path_mode: bevy::asset::UnapprovedPathMode::Allow,
                    ..default()
                }),
            UsdPlugin,
            usd_bevy::asset::UsdAssetPlugin,
        ))
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                bind_usd_links,
                handle_input,
                common::orbit_camera_system,
                step_and_sync.after(bind_usd_links),
            ),
        )
        .run();
}
