//! Interactive Convex Newton Solver, 3D/4D/6D Elliptic Friction Cones & Suction Adhesion Demo.
//!
//! Left lane: two spinning pucks comparing 3D Sliding vs 4D Torsional elliptic friction cones.
//! Front lane: two rolling spheres comparing 3D Sliding vs 6D Rolling elliptic friction cones.
//! Centerpiece: real-CAD Franka Panda (`franka_panda.usdz`) with a glowing `AdhesionActuator`
//! suction pad attached at a named `Site`, lifting a dynamic cube using `ConvexConstraintSolver`
//! with implicit velocity/PD damping (toggle 100 Hz vs 240 Hz with `[H]`) and named `Keyframe`s.
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin convex_cones_demo

mod common;

use std::collections::HashMap;
use std::path::PathBuf;

use bevy::prelude::*;
use molla_actuators::AdhesionActuator;
use molla_core::{BodyId, SiteId, WorldId};
use molla_geometry::CollisionPipeline;
use molla_math::{Mat3, Quat as MQuat, Real, SpatialVector, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{
    BodyParams, ContactConeDim, ContactMaterial, Contacts, Control, JointTargetMode, Keyframe,
    Model, ModelBuilder, State, eval_body_velocities,
};
use molla_solvers::{
    BatchIkConfig, BatchIkSolver, ConvexConstraintSolver, ConvexSolverConfig, IkTarget, Solver,
    apply_gravity_compensation,
};
use usd_bevy::instance::UsdInstances;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneState};

const DOFS: usize = 7;
const HOME_Q: [Real; DOFS] = [0.0, -0.35, 0.0, -2.05, 0.0, 1.72, 0.78];

struct LinkSpec {
    name: &'static str,
    parent: Option<usize>,
    pos: [Real; 3],
    quat_wxyz: [Real; 4],
    mass: Real,
    com: [Real; 3],
    diag_inertia: [Real; 3],
    revolute: bool,
    limit: [Real; 2],
}

const PANDA_SPECS: &[LinkSpec] = &[
    LinkSpec {
        name: "link0",
        parent: None,
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.6298,
        com: [-0.041, 0.0, 0.05],
        diag_inertia: [0.0032, 0.0039, 0.0043],
        revolute: false,
        limit: [0.0, 0.0],
    },
    LinkSpec {
        name: "link1",
        parent: Some(0),
        pos: [0.0, 0.0, 0.333],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 4.9707,
        com: [0.0039, 0.0021, -0.0476],
        diag_inertia: [0.703, 0.707, 0.0091],
        revolute: true,
        limit: [-2.8973, 2.8973],
    },
    LinkSpec {
        name: "link2",
        parent: Some(1),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, -1.0, 0.0, 0.0],
        mass: 0.6469,
        com: [-0.0031, -0.0287, 0.0035],
        diag_inertia: [0.008, 0.0281, 0.026],
        revolute: true,
        limit: [-1.7628, 1.7628],
    },
    LinkSpec {
        name: "link3",
        parent: Some(2),
        pos: [0.0, -0.316, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 3.2286,
        com: [0.0275, 0.0393, -0.0665],
        diag_inertia: [0.0372, 0.0362, 0.0108],
        revolute: true,
        limit: [-2.8973, 2.8973],
    },
    LinkSpec {
        name: "link4",
        parent: Some(3),
        pos: [0.0825, 0.0, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 3.5879,
        com: [-0.0532, 0.1044, 0.0275],
        diag_inertia: [0.0259, 0.0196, 0.0283],
        revolute: true,
        limit: [-3.0718, -0.0698],
    },
    LinkSpec {
        name: "link5",
        parent: Some(4),
        pos: [-0.0825, 0.384, 0.0],
        quat_wxyz: [1.0, -1.0, 0.0, 0.0],
        mass: 1.2259,
        com: [-0.012, 0.0411, -0.0384],
        diag_inertia: [0.0355, 0.0295, 0.0086],
        revolute: true,
        limit: [-2.8973, 2.8973],
    },
    LinkSpec {
        name: "link6",
        parent: Some(5),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 1.6666,
        com: [0.0601, -0.0141, -0.0105],
        diag_inertia: [0.002, 0.0044, 0.0054],
        revolute: true,
        limit: [-0.0175, 3.7525],
    },
    LinkSpec {
        name: "link7",
        parent: Some(6),
        pos: [0.088, 0.0, 0.0],
        quat_wxyz: [1.0, 1.0, 0.0, 0.0],
        mass: 0.7355,
        com: [0.0105, -0.0043, 0.0616],
        diag_inertia: [0.0125, 0.0100, 0.0048],
        revolute: true,
        limit: [-2.8973, 2.8973],
    },
    LinkSpec {
        name: "hand",
        parent: Some(7),
        pos: [0.0, 0.0, 0.107],
        quat_wxyz: [0.9238795, 0.0, 0.0, -0.3826834],
        mass: 0.73,
        com: [-0.01, 0.0, 0.03],
        diag_inertia: [0.001, 0.0025, 0.0017],
        revolute: false,
        limit: [0.0, 0.0],
    },
];

struct ConesLabSim {
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    contacts: Contacts,
    pipeline: CollisionPipeline,
    solver: ConvexConstraintSolver,
    ik: BatchIkSolver,
    suction: AdhesionActuator,
    tcp_site: SiteId,
    puck_3d: BodyId,
    puck_4d: BodyId,
    ball_3d: BodyId,
    ball_6d: BodyId,
    suction_cube: BodyId,
    suction_enabled: bool,
    suction_active_contacts: usize,
    coarse_100hz: bool,
    paused: bool,
    time_s: f64,
    accumulator: f64,
    keyframe_idx: usize,
}

impl ConesLabSim {
    fn new() -> Self {
        let mut b = ModelBuilder::new();
        // World 0: Franka arm + suction cube + ground.
        // World 1: 3D vs 4D spinning pucks + 3D vs 6D rolling spheres.
        b.set_world_gravity(WorldId(0), MVec3::new(0.0, 0.0, -9.81));
        b.set_world_gravity(WorldId(1), MVec3::new(0.0, 0.0, -9.81));

        let ground_shp = b
            .add_shape_plane(BodyId::NONE, MVec3::Z, MTransform::IDENTITY)
            .unwrap();
        b.set_shape_material(ground_shp, 0.85, 0.0).unwrap();

        // Franka arm in World 0.
        b.begin_articulation();
        let mut body_ids = [BodyId::NONE; 9];
        for (idx, spec) in PANDA_SPECS.iter().enumerate() {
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
            let parent = spec.parent.map(|p| body_ids[p]).unwrap_or(BodyId::NONE);
            if spec.revolute {
                let j = b
                    .add_joint_revolute(parent, body, x_p, MTransform::IDENTITY, MVec3::Z)
                    .unwrap();
                b.set_joint_limits(j, &[spec.limit[0]], &[spec.limit[1]])
                    .unwrap();
                b.set_joint_armature(j, &[0.10]).unwrap();
            } else {
                b.add_joint_fixed(parent, body, x_p, MTransform::IDENTITY)
                    .unwrap();
            }
            body_ids[idx] = body;
        }
        let hand_body = body_ids[8];
        let tcp_site = b
            .add_site(
                "suction_tcp",
                hand_body,
                MTransform::from_translation(MVec3::new(0.0, 0.0, 0.115)),
            )
            .unwrap();
        let pad_shape = b
            .add_shape_box(
                hand_body,
                MVec3::new(0.042, 0.042, 0.014),
                MTransform::from_translation(MVec3::new(0.0, 0.0, 0.11)),
            )
            .unwrap();
        b.set_shape_contact_material(
            pad_shape,
            ContactMaterial {
                cone_dim: ContactConeDim::Torsional4D,
                torsional_friction: 0.15,
                ..Default::default()
            },
        )
        .unwrap();

        // Dynamic cube for the Franka suction pad to pick up (World 0).
        let suction_cube = b.add_body(
            BodyParams::new()
                .with_world(WorldId(0))
                .with_mass(0.45)
                .with_inertia(Mat3::from_diagonal(MVec3::splat(0.0012)))
                .with_pose(MTransform::from_translation(MVec3::new(0.46, 0.0, 0.06))),
        );
        let cube_shp = b
            .add_shape_box(suction_cube, MVec3::splat(0.06), MTransform::IDENTITY)
            .unwrap();
        b.set_shape_material(cube_shp, 0.85, 0.0).unwrap();
        b.set_shape_contact_material(
            cube_shp,
            ContactMaterial {
                cone_dim: ContactConeDim::Torsional4D,
                torsional_friction: 0.12,
                ..Default::default()
            },
        )
        .unwrap();

        // World 1: 3D Sliding vs 4D Torsional spinning pucks (side by side at x = -0.55).
        let puck_3d = b.add_body(
            BodyParams::new()
                .with_world(WorldId(1))
                .with_mass(1.0)
                .with_inertia(Mat3::from_diagonal(MVec3::splat(0.018)))
                .with_pose(MTransform::from_translation(MVec3::new(-0.55, 0.25, 0.04))),
        );
        let p3_shp = b
            .add_shape_box(puck_3d, MVec3::new(0.11, 0.11, 0.04), MTransform::IDENTITY)
            .unwrap();
        b.set_shape_material(p3_shp, 0.75, 0.0).unwrap();
        b.set_shape_contact_material(
            p3_shp,
            ContactMaterial {
                cone_dim: ContactConeDim::Sliding3D,
                torsional_friction: 0.0,
                rolling_friction: 0.0,
                ..Default::default()
            },
        )
        .unwrap();

        let puck_4d = b.add_body(
            BodyParams::new()
                .with_world(WorldId(1))
                .with_mass(1.0)
                .with_inertia(Mat3::from_diagonal(MVec3::splat(0.018)))
                .with_pose(MTransform::from_translation(MVec3::new(-0.55, -0.25, 0.04))),
        );
        let p4_shp = b
            .add_shape_box(puck_4d, MVec3::new(0.11, 0.11, 0.04), MTransform::IDENTITY)
            .unwrap();
        b.set_shape_material(p4_shp, 0.75, 0.0).unwrap();
        b.set_shape_contact_material(
            p4_shp,
            ContactMaterial {
                cone_dim: ContactConeDim::Torsional4D,
                torsional_friction: 0.16,
                rolling_friction: 0.0,
                ..Default::default()
            },
        )
        .unwrap();

        // World 1: 3D Sliding vs 6D Rolling spheres launched along +X.
        let r = 0.085;
        let i_sph = 0.4 * 1.0 * r * r;
        let ball_3d = b.add_body(
            BodyParams::new()
                .with_world(WorldId(1))
                .with_mass(1.0)
                .with_inertia(Mat3::from_diagonal(MVec3::splat(i_sph)))
                .with_pose(MTransform::from_translation(MVec3::new(-1.1, 0.65, r))),
        );
        let b3_shp = b.add_shape_sphere(ball_3d, r, MTransform::IDENTITY).unwrap();
        b.set_shape_material(b3_shp, 0.80, 0.0).unwrap();
        b.set_shape_contact_material(
            b3_shp,
            ContactMaterial {
                cone_dim: ContactConeDim::Sliding3D,
                torsional_friction: 0.0,
                rolling_friction: 0.0,
                ..Default::default()
            },
        )
        .unwrap();

        let ball_6d = b.add_body(
            BodyParams::new()
                .with_world(WorldId(1))
                .with_mass(1.0)
                .with_inertia(Mat3::from_diagonal(MVec3::splat(i_sph)))
                .with_pose(MTransform::from_translation(MVec3::new(-1.1, 0.92, r))),
        );
        let b6_shp = b.add_shape_sphere(ball_6d, r, MTransform::IDENTITY).unwrap();
        b.set_shape_material(b6_shp, 0.80, 0.0).unwrap();
        b.set_shape_contact_material(
            b6_shp,
            ContactMaterial {
                cone_dim: ContactConeDim::Rolling6D,
                torsional_friction: 0.05,
                rolling_friction: 0.07,
                ..Default::default()
            },
        )
        .unwrap();

        // Named keyframes on the model.
        b.add_keyframe(Keyframe::from_joint_q("home", HOME_Q.to_vec()))
            .unwrap();
        b.add_keyframe(Keyframe::from_joint_q(
            "ready_left",
            vec![0.55, -0.20, 0.0, -1.85, 0.0, 1.65, 0.78],
        ))
        .unwrap();
        b.add_keyframe(Keyframe::from_joint_q(
            "ready_right",
            vec![-0.55, -0.20, 0.0, -1.85, 0.0, 1.65, 0.78],
        ))
        .unwrap();

        let model = b.build().unwrap();
        let state_a = model.state().unwrap();
        let state_b = model.state().unwrap();

        let mut control = model.control();
        {
            let mode = control.joint_target_mode.host_mut().unwrap();
            let kp = control.joint_target_kp.host_mut().unwrap();
            let kd = control.joint_target_kd.host_mut().unwrap();
            for d in 0..DOFS {
                mode[d] = JointTargetMode::Position as u32;
                kp[d] = if d < 4 { 280.0 } else { 150.0 };
                kd[d] = if d < 4 { 26.0 } else { 14.0 };
            }
        }

        let ik = BatchIkSolver::new(&model, 0, hand_body.index())
            .unwrap()
            .with_config(BatchIkConfig::realtime_rl());
        let suction = AdhesionActuator::new("panda_suction", hand_body, 65.0).with_shape(pad_shape);

        let mut sim = Self {
            model,
            state_a,
            state_b,
            control,
            contacts: Contacts::with_capacity(64),
            pipeline: CollisionPipeline::new(),
            solver: ConvexConstraintSolver::new(ConvexSolverConfig::default()),
            ik,
            suction,
            tcp_site,
            puck_3d,
            puck_4d,
            ball_3d,
            ball_6d,
            suction_cube,
            suction_enabled: true,
            suction_active_contacts: 0,
            coarse_100hz: true,
            paused: false,
            time_s: 0.0,
            accumulator: 0.0,
            keyframe_idx: 0,
        };
        sim.reset_experiment();
        sim
    }

    fn reset_experiment(&mut self) {
        self.time_s = 0.0;
        self.model.apply_keyframe("home", &mut self.state_a).unwrap();
        self.control
            .joint_target_pos
            .host_mut()
            .unwrap()
            .copy_from_slice(&HOME_Q);

        let r = 0.085;
        let bq = self.state_a.body_q.host_mut().unwrap();
        bq[self.suction_cube.index()] = MTransform::from_translation(MVec3::new(0.46, 0.0, 0.06));
        bq[self.puck_3d.index()] = MTransform::from_translation(MVec3::new(-0.55, 0.25, 0.04));
        bq[self.puck_4d.index()] = MTransform::from_translation(MVec3::new(-0.55, -0.25, 0.04));
        bq[self.ball_3d.index()] = MTransform::from_translation(MVec3::new(-1.1, 0.65, r));
        bq[self.ball_6d.index()] = MTransform::from_translation(MVec3::new(-1.1, 0.92, r));

        let bqd = self.state_a.body_qd.host_mut().unwrap();
        bqd[self.suction_cube.index()] = SpatialVector::ZERO;
        // Identical initial spin (12 rad/s about Z) for both pucks.
        bqd[self.puck_3d.index()] = SpatialVector::new(MVec3::ZERO, MVec3::new(0.0, 0.0, 12.0));
        bqd[self.puck_4d.index()] = SpatialVector::new(MVec3::ZERO, MVec3::new(0.0, 0.0, 12.0));
        // Identical pure-rolling launch (+1.1 m/s along +X, omega_y = +v/r) for both spheres.
        let v_roll = 1.1;
        bqd[self.ball_3d.index()] =
            SpatialVector::new(MVec3::new(v_roll, 0.0, 0.0), MVec3::new(0.0, v_roll / r, 0.0));
        bqd[self.ball_6d.index()] =
            SpatialVector::new(MVec3::new(v_roll, 0.0, 0.0), MVec3::new(0.0, v_roll / r, 0.0));

        eval_body_velocities(&self.model, &mut self.state_a).unwrap();
    }

    fn cycle_keyframe(&mut self) {
        let names = ["home", "ready_left", "ready_right"];
        self.keyframe_idx = (self.keyframe_idx + 1) % names.len();
        let name = names[self.keyframe_idx];
        self.model.apply_keyframe(name, &mut self.state_a).unwrap();
        let q = self.state_a.joint_q.host().unwrap().to_vec();
        self.control.joint_target_pos.host_mut().unwrap().copy_from_slice(&q);
    }

    fn step_physics(&mut self, dt: Real) {
        self.time_s += dt;

        // 4-phase suction pick-and-carry cycle (10 s loop).
        let phase = self.time_s % 10.0;
        let cube_pos = self.state_a.body_q.host().unwrap()[self.suction_cube.index()].position;
        let (target_p, want_suction) = if phase < 2.2 {
            (MVec3::new(cube_pos.x, cube_pos.y, 0.132), true)
        } else if phase < 5.5 {
            let s = ((phase - 2.2) / 3.3).clamp(0.0, 1.0);
            let y = 0.28 * (s * std::f64::consts::PI).sin();
            let z = 0.132 + 0.30 * (s * std::f64::consts::PI).sin();
            (MVec3::new(0.46, y, z), true)
        } else if phase < 7.5 {
            (MVec3::new(0.46, 0.0, 0.145), false)
        } else {
            (MVec3::new(0.46, 0.0, 0.36), false)
        };

        let down_rot = MQuat::from_axis_angle(MVec3::X, std::f64::consts::PI);
        let mut target = IkTarget::pose(target_p, down_rot).with_weights(1.0, 0.45);
        target.point_local = MVec3::new(0.0, 0.0, 0.115);

        let q_seed = self.state_a.joint_q.host().unwrap().to_vec();
        if let Ok(sols) = self.ik.solve_batch(&[target], &[q_seed]) {
            self.control
                .joint_target_pos
                .host_mut()
                .unwrap()
                .copy_from_slice(&sols[0].q);
        }

        // Collide all shapes in both worlds.
        self.contacts.clear();
        self.pipeline
            .collide(&self.model, &self.state_a, &mut self.contacts)
            .unwrap();

        // Apply RNEA gravity comp and AdhesionActuator suction across active pad contacts.
        self.control.joint_force.host_mut().unwrap().fill(0.0);
        apply_gravity_compensation(&self.model, &self.state_a, &mut self.control, false).unwrap();

        self.state_a.body_f.host_mut().unwrap().fill(SpatialVector::ZERO);
        let u_suction = if self.suction_enabled && want_suction { 1.0 } else { 0.0 };
        self.suction_active_contacts = self
            .suction
            .apply(&self.model, &self.contacts, u_suction, &mut self.state_a)
            .unwrap();

        // Coupled convex Newton step (simultaneous 3D/4D/6D cones + implicit PD + limits).
        self.solver
            .step(
                &self.model,
                &self.state_a,
                &self.control,
                &self.contacts,
                dt,
                &mut self.state_b,
            )
            .unwrap();
        std::mem::swap(&mut self.state_a, &mut self.state_b);
    }
}

#[derive(Resource)]
struct DemoRes {
    sim: ConesLabSim,
    usd_root: Entity,
    bound: bool,
    link_map: Vec<(usize, Entity)>,
    puck_3d_e: Entity,
    puck_4d_e: Entity,
    ball_3d_e: Entity,
    ball_6d_e: Entity,
    cube_e: Entity,
    pad_e: Entity,
    pad_mat_on: Handle<StandardMaterial>,
    pad_mat_off: Handle<StandardMaterial>,
}

#[derive(Resource, Default)]
struct HudTimer(f32);

fn spawn_striped_body(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    mesh: Handle<Mesh>,
    color: Color,
    stripe_size: Vec3,
    stripe_offset: Vec3,
) -> Entity {
    let root = commands
        .spawn((
            Mesh3d(mesh),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: color,
                metallic: 0.35,
                perceptual_roughness: 0.30,
                ..default()
            })),
            Transform::IDENTITY,
        ))
        .id();
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(stripe_size.x, stripe_size.y, stripe_size.z))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            emissive: LinearRgba::new(0.4, 0.4, 0.4, 1.0),
            ..default()
        })),
        Transform::from_translation(stripe_offset),
        ChildOf(root),
    ));
    root
}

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
            target: Vec3::new(-0.05, 0.25, -0.15),
            yaw: 0.65,
            pitch: 0.42,
            distance: 2.35,
            min_dist: 0.5,
            max_dist: 8.0,
        },
        3.2,
    );

    let usd_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/machines/usd/franka_panda.usdz");
    let usd_root = common::spawn_usd_stage(&mut commands, &mut scenes, &usd_path, Transform::IDENTITY)
        .expect("load franka_panda.usdz");

    let puck_mesh = meshes.add(Cylinder::new(0.11, 0.08));
    // Note: in Bevy Y-up, the Z-up puck's Z axis maps to Y, so a stripe along X shows spin clearly.
    let puck_3d_e = spawn_striped_body(
        &mut commands,
        &mut meshes,
        &mut materials,
        puck_mesh.clone(),
        Color::srgb(0.25, 0.65, 0.98),
        Vec3::new(0.20, 0.015, 0.025),
        Vec3::new(0.0, 0.042, 0.0),
    );
    let puck_4d_e = spawn_striped_body(
        &mut commands,
        &mut meshes,
        &mut materials,
        puck_mesh,
        Color::srgb(0.95, 0.36, 0.22),
        Vec3::new(0.20, 0.015, 0.025),
        Vec3::new(0.0, 0.042, 0.0),
    );

    let ball_mesh = meshes.add(Sphere::new(0.085));
    let ball_3d_e = spawn_striped_body(
        &mut commands,
        &mut meshes,
        &mut materials,
        ball_mesh.clone(),
        Color::srgb(0.22, 0.82, 0.92),
        Vec3::new(0.18, 0.02, 0.02),
        Vec3::ZERO,
    );
    let ball_6d_e = spawn_striped_body(
        &mut commands,
        &mut meshes,
        &mut materials,
        ball_mesh,
        Color::srgb(0.25, 0.92, 0.48),
        Vec3::new(0.18, 0.02, 0.02),
        Vec3::ZERO,
    );

    let cube_e = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(0.12, 0.12, 0.12))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgb(0.98, 0.72, 0.18),
                metallic: 0.25,
                perceptual_roughness: 0.30,
                ..default()
            })),
            Transform::IDENTITY,
        ))
        .id();

    let pad_mat_on = materials.add(StandardMaterial {
        base_color: Color::srgb(0.15, 0.98, 0.65),
        emissive: LinearRgba::new(0.2, 1.8, 1.0, 1.0),
        ..default()
    });
    let pad_mat_off = materials.add(StandardMaterial {
        base_color: Color::srgb(0.35, 0.38, 0.42),
        ..default()
    });
    let pad_e = commands
        .spawn((
            Mesh3d(meshes.add(Cylinder::new(0.042, 0.024))),
            MeshMaterial3d(pad_mat_on.clone()),
            Transform::IDENTITY,
        ))
        .id();

    commands.init_resource::<HudTimer>();
    commands.insert_resource(DemoRes {
        sim: ConesLabSim::new(),
        usd_root,
        bound: false,
        link_map: Vec::new(),
        puck_3d_e,
        puck_4d_e,
        ball_3d_e,
        ball_6d_e,
        cube_e,
        pad_e,
        pad_mat_on,
        pad_mat_off,
    });
}

fn bind_panda(
    mut res: ResMut<DemoRes>,
    scene_states: Query<&UsdSceneState>,
    instances: Option<NonSend<UsdInstances>>,
) {
    if res.bound {
        return;
    }
    if !scene_states
        .get(res.usd_root)
        .is_ok_and(|s| *s == UsdSceneState::Ready)
    {
        return;
    }
    let Some(instances) = instances else { return };
    let mut by_name: HashMap<String, Entity> = HashMap::new();
    for (path, entity) in instances.prims(res.usd_root) {
        if let Some(leaf) = path.rsplit('/').next() {
            by_name.entry(leaf.to_string()).or_insert(entity);
        }
    }
    let mut map = Vec::new();
    for (idx, spec) in PANDA_SPECS.iter().enumerate() {
        if let Some(&e) = by_name.get(spec.name) {
            map.push((idx, e));
        }
    }
    res.link_map = map;
    res.bound = true;
}

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut res: ResMut<DemoRes>) {
    if keys.just_pressed(KeyCode::KeyR) {
        res.sim.reset_experiment();
    }
    if keys.just_pressed(KeyCode::KeyA) {
        res.sim.suction_enabled = !res.sim.suction_enabled;
    }
    if keys.just_pressed(KeyCode::KeyH) {
        res.sim.coarse_100hz = !res.sim.coarse_100hz;
    }
    if keys.just_pressed(KeyCode::KeyK) {
        res.sim.cycle_keyframe();
    }
    if keys.just_pressed(KeyCode::Space) {
        res.sim.paused = !res.sim.paused;
    }
}

fn step_and_sync(
    time: Res<Time>,
    mut res: ResMut<DemoRes>,
    mut hud: ResMut<HudTimer>,
    parents: Query<&ChildOf>,
    mut transforms: Query<&mut Transform>,
    mut mats: Query<&mut MeshMaterial3d<StandardMaterial>>,
    mut windows: Query<&mut Window>,
) {
    if !res.bound {
        return;
    }
    let dt = if res.sim.coarse_100hz { 1.0 / 100.0 } else { 1.0 / 240.0 };
    if !res.sim.paused {
        res.sim.accumulator = (res.sim.accumulator + time.delta_secs() as f64).min(0.05);
        while res.sim.accumulator >= dt {
            res.sim.step_physics(dt);
            res.sim.accumulator -= dt;
        }
    }

    let body_q = res.sim.state_a.body_q.host().unwrap();
    common::sync_molla_bodies_to_entities(body_q, &res.link_map, Vec3::ZERO, &parents, &mut transforms);

    for (bid, ent) in [
        (res.sim.puck_3d, res.puck_3d_e),
        (res.sim.puck_4d, res.puck_4d_e),
        (res.sim.ball_3d, res.ball_3d_e),
        (res.sim.ball_6d, res.ball_6d_e),
        (res.sim.suction_cube, res.cube_e),
    ] {
        if let Ok(mut tf) = transforms.get_mut(ent) {
            *tf = common::z_up_to_y_up_transform(body_q[bid.index()], Vec3::ZERO);
        }
    }

    if let Ok(tcp_pose) = res.sim.model.site_world_pose(res.sim.tcp_site, &res.sim.state_a)
        && let Ok(mut tf) = transforms.get_mut(res.pad_e)
    {
        *tf = common::z_up_to_y_up_transform(tcp_pose, Vec3::ZERO);
    }
    if let Ok(mut m) = mats.get_mut(res.pad_e) {
        m.0 = if res.sim.suction_active_contacts > 0 {
            res.pad_mat_on.clone()
        } else {
            res.pad_mat_off.clone()
        };
    }

    hud.0 += time.delta_secs();
    if hud.0 >= 0.2 {
        hud.0 = 0.0;
        let qd = res.sim.state_a.body_qd.host().unwrap();
        let w3 = qd[res.sim.puck_3d.index()].angular.z.abs();
        let w4 = qd[res.sim.puck_4d.index()].angular.z.abs();
        let v3 = qd[res.sim.ball_3d.index()].linear.x.abs();
        let v6 = qd[res.sim.ball_6d.index()].linear.x.abs();
        let hz = if res.sim.coarse_100hz { 100 } else { 240 };
        let adh = if res.sim.suction_enabled {
            format!("ON({}c)", res.sim.suction_active_contacts)
        } else {
            "OFF".into()
        };
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "Convex Newton ({hz}Hz) | Spin 3D:{w3:.1} vs 4D:{w4:.1} rad/s | Roll 3D:{v3:.2} vs 6D:{v6:.2} m/s | Suction:{adh} [R:Reset A:Suction H:100/240Hz K:Keyframe]",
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
                        title: "Molla + usd_bevy | Convex Newton 3D/4D/6D Cones & Suction".into(),
                        resolution: (1440, 900).into(),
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
                bind_panda,
                handle_input,
                common::orbit_camera_system,
                step_and_sync.after(bind_panda),
            ),
        )
        .run();
}
