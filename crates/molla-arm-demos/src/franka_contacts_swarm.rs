//! Real-CAD Franka Emika Panda Swarm with Zero-Copy GPU Contacts & Domain Randomization.
//!
//! Spawns N (default 500, CLI arg override) real-CAD 7-DOF Franka Pandas instanced from
//! `assets/machines/usd/franka_panda.usdz`, each paired with a workbench table and a
//! dynamic colliding cube. Steps contacts, RNEA gravity compensation, Featherstone ABA,
//! and free-body cube dynamics completely resident on GPU via `GpuMultiWorldStepper`,
//! with live in-place GPU `DomainRandomizer` and masked `WorldResetter`.
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin franka_contacts_swarm -- 500

mod common;

use std::collections::HashMap;
use std::path::PathBuf;
use std::time::Instant;

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::prelude::*;
use molla_compute::Engine;
use molla_core::{BodyId, WorldId};
use molla_kernels::{FeatherstoneExecution, FeatherstoneRounding, GpuWorldContactConfig};
use molla_math::{Mat3, Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{BodyFlags, BodyParams, Control, Model, ModelBuilder, State, eval_fk};
use molla_solvers::{
    ArmController, ArmPdConfig, BatchIkConfig, DomainRandConfig, DomainRandomizer,
    FeatherstoneSolver, GpuGravityComp, GpuMultiWorldStepper, IkTarget, WorldResetter, halton,
};
use usd_bevy::instance::UsdInstances;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneState};

const DEFAULT_NUM_ROBOTS: usize = 500;
const GRID_SPACING: f32 = 1.65;
const DOFS_PER_ARM: usize = 7;
const ARM_BODIES: usize = 9; // link0..link7 + hand
const SIM_DT: Real = 1.0 / 240.0;
const DECIMATION: usize = 3;
const MAX_POS_DELTA: Real = 0.065;
const HOME_Q: [Real; DOFS_PER_ARM] = [-0.42, -0.18, 0.0, -1.95, 0.0, 1.80, 0.78];

struct PandaLinkSpec {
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

const PANDA_SPECS: &[PandaLinkSpec] = &[
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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
    PandaLinkSpec {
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

#[derive(Resource, Copy, Clone)]
struct SwarmConfig {
    num_robots: usize,
    grid_cols: usize,
    grid_rows: usize,
}

impl SwarmConfig {
    fn from_count(num_robots: usize) -> Self {
        let n = num_robots.max(1);
        let grid_cols = ((n as f64 * 1.25).sqrt().ceil() as usize).max(1);
        let grid_rows = n.div_ceil(grid_cols);
        Self {
            num_robots: n,
            grid_cols,
            grid_rows,
        }
    }

    fn grid_offset(&self, robot: usize) -> Vec3 {
        let row = robot / self.grid_cols;
        let col = robot % self.grid_cols;
        let x = (col as f32 - (self.grid_cols as f32 - 1.0) * 0.5) * GRID_SPACING;
        let z = (row as f32 - (self.grid_rows as f32 - 1.0) * 0.5) * GRID_SPACING;
        Vec3::new(x, 0.0, z)
    }
}

struct ContactSwarmSim {
    num_robots: usize,
    engine: Engine,
    backend_name: String,
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    solver: FeatherstoneSolver,
    grav_comp: GpuGravityComp,
    stepper: GpuMultiWorldStepper,
    controller: ArmController,
    resetter: WorldResetter,
    randomizer: DomainRandomizer,
    arm_body_offsets: Vec<usize>,
    cube_bodies: Vec<usize>,
    table_bodies: Vec<usize>,
    cube_mass_tier: Vec<u8>,
    phase: Vec<f64>,
    targets_scratch: Vec<IkTarget>,
    gravity_comp_on: bool,
    domain_rand_active: bool,
    paused: bool,
    cubes_knocked: usize,
    last_step_ms: f64,
    ema_world_sps: f64,
    last_dr_ms: f64,
}

impl ContactSwarmSim {
    fn new(num_robots: usize) -> Self {
        let engine = Engine::new_gpu().expect("franka_contacts_swarm requires a Vulkan/wgpu GPU");
        let backend_name = engine
            .adapter_info()
            .map(|i| format!("GPU ({})", i.name))
            .unwrap_or_else(|| "GPU".into());
        let device = engine.device().unwrap().clone();
        let queue = engine.queue().unwrap().clone();

        let mut b = ModelBuilder::new();
        // Shared ground plane at z = 0 so cubes falling off tables bounce and roll on the floor.
        b.add_shape_plane(BodyId::NONE, MVec3::Z, MTransform::IDENTITY)
            .unwrap();

        let mut arm_body_offsets = Vec::with_capacity(num_robots);
        let mut table_bodies = Vec::with_capacity(num_robots);
        let mut cube_bodies = Vec::with_capacity(num_robots);

        for w in 0..num_robots {
            let wid = WorldId(w as u32);
            b.set_world_gravity(wid, MVec3::new(0.0, 0.0, -9.81));

            // 7-DOF Franka arm with spherical TCP contact bumper.
            b.begin_articulation();
            let arm_start = b.body_count();
            arm_body_offsets.push(arm_start);
            let mut body_ids = [BodyId::NONE; ARM_BODIES];
            for (idx, spec) in PANDA_SPECS.iter().enumerate() {
                let body = b.add_body(
                    BodyParams::new()
                        .with_world(wid)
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
                if idx == ARM_BODIES - 1 {
                    let sid = b
                        .add_shape_sphere(
                            body,
                            0.055,
                            MTransform::from_translation(MVec3::new(0.0, 0.0, 0.09)),
                        )
                        .unwrap();
                    b.set_shape_material(sid, 0.65, 0.0).unwrap();
                    b.set_shape_friction_modes(sid, 0.02, 0.08).unwrap();
                }
                body_ids[idx] = body;
            }

            // Static workbench table top at x = 0.48, top surface at z = 0.25.
            let table = b.add_body(
                BodyParams::new()
                    .with_world(wid)
                    .with_mass(0.0)
                    .with_flags(BodyFlags::FIXED)
                    .with_pose(MTransform::from_translation(MVec3::new(0.48, 0.0, 0.21))),
            );
            let t_sid = b
                .add_shape_box(table, MVec3::new(0.24, 0.28, 0.04), MTransform::IDENTITY)
                .unwrap();
            b.set_shape_material(t_sid, 0.55, 0.0).unwrap();
            table_bodies.push(table.index());

            // Dynamic cube resting on the table (center z = 0.305, half_extent = 0.052).
            let hx = (halton(w as u32 + 1, 2) - 0.5) * 0.08;
            let hy = (halton(w as u32 + 1, 3) - 0.5) * 0.14;
            let cube = b.add_body(
                BodyParams::new()
                    .with_world(wid)
                    .with_mass(0.35)
                    .with_inertia(Mat3::from_diagonal(MVec3::splat(0.0007)))
                    .with_pose(MTransform::from_translation(MVec3::new(
                        0.48 + hx,
                        hy,
                        0.305,
                    ))),
            );
            let c_sid = b
                .add_shape_box(cube, MVec3::splat(0.052), MTransform::IDENTITY)
                .unwrap();
            b.set_shape_material(c_sid, 0.55, 0.0).unwrap();
            b.set_shape_friction_modes(c_sid, 0.03, 0.08).unwrap();
            cube_bodies.push(cube.index());
        }

        let mut model = b.build().unwrap();
        let mut initial = model.state().unwrap();
        {
            let q = initial.joint_q.host_mut().unwrap();
            for w in 0..num_robots {
                q[w * DOFS_PER_ARM..(w + 1) * DOFS_PER_ARM].copy_from_slice(&HOME_Q);
            }
        }
        eval_fk(&model, &mut initial).unwrap();
        model.upload_to_device(&device, &queue).unwrap();

        let mut state_a = initial.clone_host().unwrap();
        let mut state_b = initial.clone_host().unwrap();
        state_a.upload_to_device(&device, &queue).unwrap();
        state_b.upload_to_device(&device, &queue).unwrap();

        let arts: Vec<usize> = (0..num_robots).collect();
        let pd = ArmPdConfig {
            kp: vec![300.0, 300.0, 260.0, 260.0, 180.0, 180.0, 140.0],
            kd: vec![32.0, 32.0, 28.0, 28.0, 20.0, 20.0, 16.0],
            max_force: vec![87.0; DOFS_PER_ARM],
            gravity_compensation: true,
            include_coriolis: false,
        };
        let controller = ArmController::new_gpu(
            &engine,
            &model,
            arts,
            BodyId((ARM_BODIES - 1) as u32),
            BatchIkConfig::realtime_rl(),
            pd,
        )
        .unwrap();

        let mut control = model.control();
        controller.configure_drives(&mut control).unwrap();
        let home_all: Vec<Real> = (0..num_robots).flat_map(|_| HOME_Q).collect();
        controller.set_joint_targets(&home_all, &mut control).unwrap();
        control.upload_to_device(&device, &queue).unwrap();

        let solver = FeatherstoneSolver::new_gpu_with_options(
            &engine,
            &model,
            FeatherstoneRounding::Storage,
            FeatherstoneExecution::FlatScratch,
        )
        .unwrap();
        let grav_comp = GpuGravityComp::new(&engine, &model).unwrap();
        let stepper = GpuMultiWorldStepper::new(
            &engine,
            &model,
            GpuWorldContactConfig {
                stiffness: 1.0e4,
                damping: 70.0,
                friction_stiffness: 700.0,
                ..Default::default()
            },
        )
        .unwrap();
        let resetter = WorldResetter::new_gpu(&engine, &model, initial).unwrap();
        let randomizer = DomainRandomizer::new_gpu(
            &engine,
            &model,
            &control,
            DomainRandConfig {
                mass_scale: (0.45, 2.20),
                shape_friction_scale: (0.40, 1.80),
                kp_scale: (0.75, 1.25),
                ..Default::default()
            },
        )
        .unwrap();

        let phase: Vec<f64> = (0..num_robots)
            .map(|w| halton(w as u32 + 1, 5) * std::f64::consts::TAU)
            .collect();

        Self {
            num_robots,
            engine,
            backend_name,
            model,
            state_a,
            state_b,
            control,
            solver,
            grav_comp,
            stepper,
            controller,
            resetter,
            randomizer,
            arm_body_offsets,
            cube_bodies,
            table_bodies,
            cube_mass_tier: vec![1; num_robots],
            phase,
            targets_scratch: Vec::with_capacity(num_robots),
            gravity_comp_on: true,
            domain_rand_active: false,
            paused: false,
            cubes_knocked: 0,
            last_step_ms: 0.0,
            ema_world_sps: 0.0,
            last_dr_ms: 0.0,
        }
    }

    fn apply_domain_rand(&mut self, restore: bool) {
        let t0 = Instant::now();
        let mask = vec![true; self.num_robots];
        if restore {
            self.randomizer
                .restore_nominal_gpu(&self.engine, &self.model, &self.control, &mask)
                .unwrap();
            self.domain_rand_active = false;
            self.cube_mass_tier.fill(1);
        } else {
            self.randomizer
                .randomize_gpu(&self.engine, &self.model, &self.control, &mask)
                .unwrap();
            self.domain_rand_active = true;
            let device = self.engine.device().unwrap();
            let queue = self.engine.queue().unwrap();
            self.model.body_mass.download(device, queue).unwrap();
            let masses = self.model.body_mass.host().unwrap();
            for w in 0..self.num_robots {
                let m = masses[self.cube_bodies[w]];
                self.cube_mass_tier[w] = if m < 0.28 {
                    0 // light
                } else if m > 0.48 {
                    2 // heavy
                } else {
                    1 // medium
                };
            }
        }
        self.last_dr_ms = t0.elapsed().as_secs_f64() * 1e3;
    }

    fn reset_masked(&mut self, mask: &[bool]) {
        if !mask.iter().any(|&m| m) {
            return;
        }
        self.resetter
            .reset_worlds(&self.model, &mut self.state_a, mask)
            .unwrap();
        let device = self.engine.device().unwrap();
        let queue = self.engine.queue().unwrap();
        self.state_a.joint_q.download(device, queue).unwrap();
        self.state_a.body_q.download(device, queue).unwrap();
        let target_pos = self.control.joint_target_pos.host_mut().unwrap();
        for (w, &m) in mask.iter().enumerate() {
            if m {
                target_pos[w * DOFS_PER_ARM..(w + 1) * DOFS_PER_ARM].copy_from_slice(&HOME_Q);
                self.phase[w] = halton(w as u32 + 1, 5) * std::f64::consts::TAU;
            }
        }
    }

    fn step_frame(&mut self) {
        let t0 = Instant::now();
        let n = self.num_robots;
        let body_q = self.state_a.body_q.host().unwrap();

        // Sweep each Panda's spherical TCP bumper across its table toward the cube.
        self.targets_scratch.clear();
        for w in 0..n {
            self.phase[w] += 0.045;
            let hand = body_q[self.arm_body_offsets[w] + (ARM_BODIES - 1)];
            let tcp = hand.position + hand.rotation * MVec3::new(0.0, 0.0, 0.09);
            let cube_p = body_q[self.cube_bodies[w]].position;

            // Aim slightly past the cube to sweep it across the workbench.
            let sweep_y = 0.24 * self.phase[w].sin();
            let goal = if cube_p.z > 0.22 && (cube_p.x - 0.48).abs() < 0.26 {
                MVec3::new(cube_p.x, cube_p.y + 0.14 * self.phase[w].cos().signum(), 0.305)
            } else {
                MVec3::new(0.48, sweep_y, 0.32)
            };

            let delta = goal - tcp;
            let dist = delta.length();
            let step = if dist > MAX_POS_DELTA {
                delta * (MAX_POS_DELTA / dist)
            } else {
                delta
            };
            let mut t = IkTarget::position(tcp + step);
            t.point_local = MVec3::new(0.0, 0.0, 0.09);
            self.targets_scratch.push(t);
        }

        let _ = self.controller.set_cartesian_targets(
            &self.state_a,
            &self.targets_scratch,
            &mut self.control,
        );

        let device = self.engine.device().unwrap().clone();
        let queue = self.engine.queue().unwrap().clone();
        self.control.joint_target_pos.upload(&queue).unwrap();
        if !self.gravity_comp_on {
            self.control.joint_force.host_mut().unwrap().fill(0.0);
            self.control.joint_force.upload(&queue).unwrap();
        }

        let gc = if self.gravity_comp_on {
            Some(&self.grav_comp)
        } else {
            None
        };
        self.stepper
            .step_substeps(
                &self.engine,
                &self.model,
                &mut self.state_a,
                &mut self.state_b,
                &self.control,
                Some(&mut self.solver),
                gc,
                SIM_DT,
                DECIMATION,
            )
            .unwrap();

        self.state_a.joint_q.download(&device, &queue).unwrap();
        self.state_a.body_q.download(&device, &queue).unwrap();

        // Count cubes displaced off their spawn point and auto-reset cubes that tumbled far away.
        let mut reset_mask = vec![false; n];
        let mut any_reset = false;
        let mut knocked = 0usize;
        {
            let bq = self.state_a.body_q.host().unwrap();
            for w in 0..n {
                let cp = bq[self.cube_bodies[w]].position;
                if cp.z < 0.24 || cp.y.abs() > 0.16 {
                    knocked += 1;
                }
                if cp.z < 0.08 && (cp.x - 0.48).abs() > 0.55 || cp.y.abs() > 0.70 {
                    reset_mask[w] = true;
                    any_reset = true;
                }
            }
        }
        self.cubes_knocked = knocked;
        if any_reset {
            self.reset_masked(&reset_mask);
        }

        let dt_s = t0.elapsed().as_secs_f64();
        self.last_step_ms = dt_s * 1e3;
        let inst_sps = (n * DECIMATION) as f64 / dt_s.max(1e-6);
        self.ema_world_sps = if self.ema_world_sps == 0.0 {
            inst_sps
        } else {
            0.85 * self.ema_world_sps + 0.15 * inst_sps
        };
    }
}

#[derive(Resource)]
struct SwarmRes {
    sim: ContactSwarmSim,
    template_root: Entity,
    spawned: bool,
    link_entities: Vec<(usize, Entity, Vec3)>,
    cube_entities: Vec<(usize, Entity, Vec3)>,
    cube_color_state: Vec<u8>,
    mat_light: Handle<StandardMaterial>,
    mat_med: Handle<StandardMaterial>,
    mat_heavy: Handle<StandardMaterial>,
}

#[derive(Resource, Default)]
struct HudTimer {
    elapsed: f32,
    frames: u32,
}

fn setup(
    mut commands: Commands,
    cfg: Res<SwarmConfig>,
    mut scenes: ResMut<Assets<UsdScene>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let span = (cfg.grid_cols.max(cfg.grid_rows) as f32) * GRID_SPACING;
    common::spawn_studio(
        &mut commands,
        &mut meshes,
        &mut materials,
        common::OrbitCamera {
            target: Vec3::new(0.0, 0.45, 0.0),
            yaw: 0.65,
            pitch: 0.42,
            distance: (span * 0.55).max(12.0),
            min_dist: 1.5,
            max_dist: (span * 2.2).max(60.0),
        },
        (span * 0.85).max(18.0),
    );

    let usd_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/machines/usd/franka_panda.usdz");
    let template_root =
        common::spawn_usd_stage(&mut commands, &mut scenes, &usd_path, Transform::IDENTITY)
            .expect("load franka_panda.usdz");

    let mat_light = materials.add(StandardMaterial {
        base_color: Color::srgb(0.22, 0.80, 1.0),
        metallic: 0.15,
        perceptual_roughness: 0.30,
        ..default()
    });
    let mat_med = materials.add(StandardMaterial {
        base_color: Color::srgb(0.98, 0.68, 0.16),
        metallic: 0.25,
        perceptual_roughness: 0.32,
        ..default()
    });
    let mat_heavy = materials.add(StandardMaterial {
        base_color: Color::srgb(0.95, 0.24, 0.28),
        metallic: 0.45,
        perceptual_roughness: 0.28,
        ..default()
    });

    let sim = ContactSwarmSim::new(cfg.num_robots);
    info!(
        "Contact swarm ready: {} arms + tables + cubes on {}",
        cfg.num_robots, sim.backend_name
    );

    commands.init_resource::<HudTimer>();
    commands.insert_resource(SwarmRes {
        sim,
        template_root,
        spawned: false,
        link_entities: Vec::new(),
        cube_entities: Vec::new(),
        cube_color_state: vec![1; cfg.num_robots],
        mat_light,
        mat_med,
        mat_heavy,
    });
}

fn merge_meshes(mesh_list: &[&Mesh]) -> Option<Mesh> {
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    for m in mesh_list {
        let Some(VertexAttributeValues::Float32x3(pos)) = m.attribute(Mesh::ATTRIBUTE_POSITION) else {
            continue;
        };
        let base = positions.len() as u32;
        positions.extend_from_slice(pos);
        if let Some(VertexAttributeValues::Float32x3(nrm)) = m.attribute(Mesh::ATTRIBUTE_NORMAL)
            && nrm.len() == pos.len()
        {
            normals.extend_from_slice(nrm);
        } else {
            normals.extend(std::iter::repeat_n([0.0, 0.0, 1.0], pos.len()));
        }
        match m.indices() {
            Some(Indices::U32(idx)) => indices.extend(idx.iter().map(|&i| base + i)),
            Some(Indices::U16(idx)) => indices.extend(idx.iter().map(|&i| base + i as u32)),
            None => indices.extend(base..base + pos.len() as u32),
        }
    }
    if positions.is_empty() {
        return None;
    }
    let mut out = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    out.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    out.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    out.insert_indices(Indices::U32(indices));
    Some(out)
}

fn instantiate_swarm(world: &mut World) {
    let cfg = *world.resource::<SwarmConfig>();
    let (template_root, already) = {
        let r = world.resource::<SwarmRes>();
        (r.template_root, r.spawned)
    };
    if already {
        return;
    }
    if !world
        .get::<UsdSceneState>(template_root)
        .is_some_and(|s| *s == UsdSceneState::Ready)
    {
        return;
    }

    let prims: Vec<(String, Entity)> = {
        let Some(instances) = world.get_non_send::<UsdInstances>() else {
            return;
        };
        instances
            .prims(template_root)
            .map(|(p, e)| (p.to_string(), e))
            .collect()
    };

    let mut raw_by_link: Vec<HashMap<AssetId<StandardMaterial>, (Handle<StandardMaterial>, Vec<Handle<Mesh>>)>> =
        (0..ARM_BODIES).map(|_| HashMap::new()).collect();
    for (path, entity) in &prims {
        let Some(mesh3d) = world.get::<Mesh3d>(*entity) else { continue };
        let Some(mat3d) = world.get::<MeshMaterial3d<StandardMaterial>>(*entity) else { continue };
        let mut segments = path.rsplit('/');
        let _ = segments.next();
        let Some(link_seg) = segments.next() else { continue };
        if let Some(link_idx) = PANDA_SPECS.iter().position(|s| s.name == link_seg) {
            let entry = raw_by_link[link_idx]
                .entry(mat3d.0.id())
                .or_insert_with(|| (mat3d.0.clone(), Vec::new()));
            entry.1.push(mesh3d.0.clone());
        }
    }

    let mut merged_per_link: Vec<Vec<(Handle<Mesh>, Handle<StandardMaterial>)>> =
        Vec::with_capacity(ARM_BODIES);
    for link_groups in raw_by_link {
        let mut parts = Vec::new();
        for (_, (mat_h, mesh_handles)) in link_groups {
            let merged_opt = {
                let assets = world.resource::<Assets<Mesh>>();
                let refs: Vec<&Mesh> = mesh_handles.iter().filter_map(|h| assets.get(h)).collect();
                merge_meshes(&refs)
            };
            if let Some(merged) = merged_opt {
                let h = world.resource_mut::<Assets<Mesh>>().add(merged);
                parts.push((h, mat_h));
            }
        }
        merged_per_link.push(parts);
    }

    if let Ok(mut em) = world.get_entity_mut(template_root) {
        em.insert(Visibility::Hidden);
    }
    if cfg.num_robots > 200 {
        let mut q = world.query::<&mut DirectionalLight>();
        for mut light in q.iter_mut(world) {
            light.shadow_maps_enabled = false;
        }
    }

    let table_mesh = world
        .resource_mut::<Assets<Mesh>>()
        .add(Cuboid::new(0.48, 0.08, 0.56));
    let table_mat = world
        .resource_mut::<Assets<StandardMaterial>>()
        .add(StandardMaterial {
            base_color: Color::srgb(0.20, 0.23, 0.28),
            metallic: 0.25,
            perceptual_roughness: 0.55,
            ..default()
        });
    let cube_mesh = world
        .resource_mut::<Assets<Mesh>>()
        .add(Cuboid::new(0.104, 0.104, 0.104));
    let mat_med = world.resource::<SwarmRes>().mat_med.clone();

    let (arm_offsets, table_bodies, cube_bodies, body_q0) = {
        let r = world.resource::<SwarmRes>();
        (
            r.sim.arm_body_offsets.clone(),
            r.sim.table_bodies.clone(),
            r.sim.cube_bodies.clone(),
            r.sim.state_a.body_q.host().unwrap().to_vec(),
        )
    };

    let n = cfg.num_robots;
    let mut link_entities = Vec::with_capacity(n * ARM_BODIES);
    let mut cube_entities = Vec::with_capacity(n);

    for w in 0..n {
        let offset = cfg.grid_offset(w);
        for link_idx in 0..ARM_BODIES {
            let body_idx = arm_offsets[w] + link_idx;
            let parts = &merged_per_link[link_idx];
            if parts.len() == 1 {
                let e = world
                    .spawn((
                        Mesh3d(parts[0].0.clone()),
                        MeshMaterial3d(parts[0].1.clone()),
                        Transform::from_translation(offset),
                    ))
                    .id();
                link_entities.push((body_idx, e, offset));
            } else {
                let root_e = world
                    .spawn((Transform::from_translation(offset), Visibility::Visible))
                    .id();
                for (mesh_h, mat_h) in parts {
                    world.spawn((
                        Mesh3d(mesh_h.clone()),
                        MeshMaterial3d(mat_h.clone()),
                        Transform::IDENTITY,
                        ChildOf(root_e),
                    ));
                }
                link_entities.push((body_idx, root_e, offset));
            }
        }

        let table_tf = common::z_up_to_y_up_transform(body_q0[table_bodies[w]], offset);
        world.spawn((
            Mesh3d(table_mesh.clone()),
            MeshMaterial3d(table_mat.clone()),
            table_tf,
        ));

        let cube_tf = common::z_up_to_y_up_transform(body_q0[cube_bodies[w]], offset);
        let cube_e = world
            .spawn((
                Mesh3d(cube_mesh.clone()),
                MeshMaterial3d(mat_med.clone()),
                cube_tf,
            ))
            .id();
        cube_entities.push((cube_bodies[w], cube_e, offset));
    }

    let mut res = world.resource_mut::<SwarmRes>();
    res.link_entities = link_entities;
    res.cube_entities = cube_entities;
    res.spawned = true;
}

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut res: ResMut<SwarmRes>) {
    let n = res.sim.num_robots;
    if keys.just_pressed(KeyCode::KeyD) {
        res.sim.apply_domain_rand(false);
    }
    if keys.just_pressed(KeyCode::KeyN) {
        res.sim.apply_domain_rand(true);
    }
    if keys.just_pressed(KeyCode::KeyR) {
        let mask: Vec<bool> = (0..n).map(|w| w % 2 == 1).collect();
        res.sim.reset_masked(&mask);
    }
    if keys.just_pressed(KeyCode::KeyT) {
        let mask = vec![true; n];
        res.sim.reset_masked(&mask);
    }
    if keys.just_pressed(KeyCode::KeyG) {
        res.sim.gravity_comp_on = !res.sim.gravity_comp_on;
    }
    if keys.just_pressed(KeyCode::Space) {
        res.sim.paused = !res.sim.paused;
    }
}

fn step_and_sync(
    time: Res<Time>,
    mut res: ResMut<SwarmRes>,
    mut hud: ResMut<HudTimer>,
    mut transforms: Query<&mut Transform>,
    mut mats: Query<&mut MeshMaterial3d<StandardMaterial>>,
    mut windows: Query<&mut Window>,
) {
    if !res.spawned {
        return;
    }
    if !res.sim.paused {
        res.sim.step_frame();
    }

    let body_q = res.sim.state_a.body_q.host().unwrap();
    for &(body_idx, entity, offset) in &res.link_entities {
        if let Ok(mut tf) = transforms.get_mut(entity) {
            *tf = common::z_up_to_y_up_transform(body_q[body_idx], offset);
        }
    }
    for &(body_idx, entity, offset) in &res.cube_entities {
        if let Ok(mut tf) = transforms.get_mut(entity) {
            *tf = common::z_up_to_y_up_transform(body_q[body_idx], offset);
        }
    }

    let mat_light = res.mat_light.clone();
    let mat_med = res.mat_med.clone();
    let mat_heavy = res.mat_heavy.clone();
    for w in 0..res.sim.num_robots {
        let tier = res.sim.cube_mass_tier[w];
        if res.cube_color_state[w] != tier {
            res.cube_color_state[w] = tier;
            let cube_e = res.cube_entities[w].1;
            if let Ok(mut m) = mats.get_mut(cube_e) {
                m.0 = match tier {
                    0 => mat_light.clone(),
                    2 => mat_heavy.clone(),
                    _ => mat_med.clone(),
                };
            }
        }
    }

    hud.elapsed += time.delta_secs();
    hud.frames += 1;
    if hud.elapsed >= 0.25 {
        let fps = hud.frames as f32 / hud.elapsed.max(1e-4);
        hud.elapsed = 0.0;
        hud.frames = 0;
        let n = res.sim.num_robots;
        let dr = if res.sim.domain_rand_active {
            format!("ON ({:.2}ms)", res.sim.last_dr_ms)
        } else {
            "Nominal".into()
        };
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "{n}x Franka+Table+Cube GPU Contacts [{}] | {:.0} FPS | {:.0} world-substeps/s ({:.2}ms) | Knocked {}/{n} | DR:{dr} [D:Rand N:Nom R:Odd T:All G:Grav]",
                res.sim.backend_name,
                fps,
                res.sim.ema_world_sps,
                res.sim.last_step_ms,
                res.sim.cubes_knocked,
            );
        }
    }
}

fn main() {
    let count = std::env::args()
        .nth(1)
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(DEFAULT_NUM_ROBOTS);
    let cfg = SwarmConfig::from_count(count);

    App::new()
        .insert_resource(cfg)
        .add_plugins((
            DefaultPlugins
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: format!(
                            "Molla + usd_bevy | {}x Real-CAD Franka + Table + Dynamic Cube (GPU Contacts)",
                            cfg.num_robots
                        ),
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
                instantiate_swarm,
                handle_input,
                common::orbit_camera_system,
                step_and_sync.after(instantiate_swarm),
            ),
        )
        .run();
}
