//! Scalable Real-CAD Franka Emika Panda 7-DOF Swarm running on GPU in Bevy + `usd_bevy` + Molla.
//!
//! Loads `assets/robots/franka_panda/franka_panda.usda` ONCE via `usd_bevy`,
//! merges per-link sub-meshes by material for GPU instancing across an NxM
//! factory grid (e.g. 500 or 2,000 robots = 3,500..14,000 actuated DOFs), and
//! steps all arms in parallel on GPU via `FeatherstoneExecution::FlatScratch` +
//! `BatchIkSolver` (6-DOF SE(3) pose or 3-DOF position) + `GpuGravityComp` +
//! `WorldResetter`.
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin franka_swarm -- 2000

mod common;

use std::collections::HashMap;
use std::path::PathBuf;
use std::time::Instant;

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::prelude::*;
use molla_compute::Engine;
use molla_core::{BodyId, WorldId};
use molla_math::{Mat3, Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{BodyParams, Contacts, Control, Model, ModelBuilder, State, eval_fk};
use molla_solvers::kernels::{FeatherstoneExecution, FeatherstoneRounding};
use molla_solvers::{
    ArmController, ArmPdConfig, BatchIkConfig, FeatherstoneSolver, IkTarget, Solver,
    WorldResetter, halton,
};
use usd_bevy::instance::UsdInstances;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneState};

const DEFAULT_NUM_ROBOTS: usize = 500;
const GRID_SPACING: f32 = 1.55;
const DOFS_PER_ARM: usize = 7;
const BODIES_PER_ARM: usize = 9; // link0..link7 + hand
const SIM_DT: Real = 1.0 / 240.0;
const DECIMATION: usize = 3;
const MAX_POS_DELTA: Real = 0.055;
const MAX_ROT_DELTA: Real = 0.28;
const HOME_Q: [Real; DOFS_PER_ARM] = [0.0, -0.25, 0.0, -1.75, 0.0, 1.55, 0.78];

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

struct SwarmSim {
    num_robots: usize,
    engine: Option<Engine>,
    backend_name: String,
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    contacts: Contacts,
    solver: FeatherstoneSolver,
    controller: ArmController,
    resetter: WorldResetter,
    goals: Vec<MVec3>,
    goal_rots: Vec<MQuat>,
    episode_steps: Vec<u32>,
    reset_epoch: u32,
    targets_scratch: Vec<IkTarget>,
    ee_err: Vec<f32>,
    rot_err_deg: Vec<f32>,
    reset_flash: Vec<f32>,
    pose_6dof: bool,
    gravity_comp: bool,
    auto_reset: bool,
    paused: bool,
    episodes_done: u64,
    last_step_ms: f64,
    ema_env_sps: f64,
    last_reset_ms: f64,
}

impl SwarmSim {
    fn new(num_robots: usize) -> Self {
        let mut b = ModelBuilder::new();
        for w in 0..num_robots {
            b.set_world_gravity(WorldId(w as u32), MVec3::new(0.0, 0.0, -9.81));
            b.begin_articulation();
            let mut body_ids = [BodyId::NONE; BODIES_PER_ARM];
            for (idx, spec) in PANDA_SPECS.iter().enumerate() {
                let body = b.add_body(
                    BodyParams::new()
                        .with_world(WorldId(w as u32))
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

        let arts: Vec<usize> = (0..num_robots).collect();
        let pd = ArmPdConfig {
            kp: vec![300.0, 300.0, 260.0, 260.0, 180.0, 180.0, 140.0],
            kd: vec![32.0, 32.0, 28.0, 28.0, 20.0, 20.0, 16.0],
            max_force: vec![87.0; DOFS_PER_ARM],
            gravity_compensation: true,
            include_coriolis: false,
        };
        let ik_cfg = BatchIkConfig::realtime_rl();
        let ref_ee = BodyId((BODIES_PER_ARM - 1) as u32);

        let mut control = model.control();
        let home_all: Vec<Real> = (0..num_robots).flat_map(|_| HOME_Q).collect();

        // Try GPU first; fall back to CPU cleanly if unavailable.
        let (engine, backend_name, state_a, state_b, solver, controller, resetter) =
            match Engine::new_gpu() {
                Ok(eng) => {
                    let name = eng
                        .adapter_info()
                        .map(|i| format!("GPU ({})", i.name))
                        .unwrap_or_else(|| "GPU".into());
                    let device = eng.device().unwrap().clone();
                    let queue = eng.queue().unwrap().clone();
                    model.upload_to_device(&device, &queue).unwrap();
                    let mut sa = initial.clone_host().unwrap();
                    let mut sb = initial.clone_host().unwrap();
                    sa.upload_to_device(&device, &queue).unwrap();
                    sb.upload_to_device(&device, &queue).unwrap();
                    let ctrl =
                        ArmController::new_gpu(&eng, &model, arts, ref_ee, ik_cfg, pd).unwrap();
                    ctrl.configure_drives(&mut control).unwrap();
                    ctrl.set_joint_targets(&home_all, &mut control).unwrap();
                    control.upload_to_device(&device, &queue).unwrap();
                    let slv = FeatherstoneSolver::new_gpu_with_options(
                        &eng,
                        &model,
                        FeatherstoneRounding::Storage,
                        FeatherstoneExecution::FlatScratch,
                    )
                    .unwrap();
                    let rst = WorldResetter::new_gpu(&eng, &model, initial).unwrap();
                    (Some(eng), name, sa, sb, slv, ctrl, rst)
                }
                Err(_) => {
                    let sa = initial.clone_host().unwrap();
                    let sb = initial.clone_host().unwrap();
                    let ctrl = ArmController::new_cpu(&model, arts, ref_ee, ik_cfg, pd).unwrap();
                    ctrl.configure_drives(&mut control).unwrap();
                    ctrl.set_joint_targets(&home_all, &mut control).unwrap();
                    let slv = FeatherstoneSolver::new();
                    let rst = WorldResetter::new_cpu(initial);
                    (None, "CPU".into(), sa, sb, slv, ctrl, rst)
                }
            };

        let mut sim = Self {
            num_robots,
            engine,
            backend_name,
            model,
            state_a,
            state_b,
            control,
            contacts: Contacts::with_capacity(0),
            solver,
            controller,
            resetter,
            goals: vec![MVec3::ZERO; num_robots],
            goal_rots: vec![MQuat::IDENTITY; num_robots],
            episode_steps: vec![0; num_robots],
            reset_epoch: 1,
            targets_scratch: Vec::with_capacity(num_robots),
            ee_err: vec![0.4; num_robots],
            rot_err_deg: vec![0.0; num_robots],
            reset_flash: vec![0.0; num_robots],
            pose_6dof: true,
            gravity_comp: true,
            auto_reset: true,
            paused: false,
            episodes_done: 0,
            last_step_ms: 0.0,
            ema_env_sps: 0.0,
            last_reset_ms: 0.0,
        };
        sim.sample_goals(&vec![true; num_robots]);
        sim
    }

    fn sample_goals(&mut self, mask: &[bool]) {
        let primes = [2u32, 3, 5, 7, 11, 13, 17];
        let chain = self.controller.chain();
        for (w, &do_sample) in mask.iter().enumerate() {
            if !do_sample {
                continue;
            }
            let idx = self.reset_epoch.wrapping_mul(self.num_robots as u32 + 1) + w as u32 + 1;
            let mut q = [0.0; DOFS_PER_ARM];
            for d in 0..DOFS_PER_ARM {
                let h = halton(idx, primes[d]);
                let span = if d % 2 == 0 { 0.85 } else { 0.55 };
                let (lo, hi) = chain.limits(d).unwrap_or((-2.5, 2.5));
                q[d] = (HOME_Q[d] + (h - 0.5) * 2.0 * span).clamp(lo + 0.15, hi - 0.15);
            }
            let tf = chain.fk(MTransform::IDENTITY, MVec3::new(0.0, 0.0, 0.10), &q);
            let mut p = tf.position;
            p.z = p.z.clamp(0.24, 0.85);
            self.goals[w] = p;
            self.goal_rots[w] = tf.rotation.normalize();
        }
        self.reset_epoch = self.reset_epoch.wrapping_add(1);
    }

    fn reset_masked(&mut self, mask: &[bool]) {
        if !mask.iter().any(|&m| m) {
            return;
        }
        let t0 = Instant::now();
        self.resetter
            .reset_worlds(&self.model, &mut self.state_a, mask)
            .unwrap();
        if let Some(eng) = &self.engine {
            let device = eng.device().unwrap();
            let queue = eng.queue().unwrap();
            self.state_a.joint_q.download(device, queue).unwrap();
            self.state_a.body_q.download(device, queue).unwrap();
        }
        let target_pos = self.control.joint_target_pos.host_mut().unwrap();
        for (w, &m) in mask.iter().enumerate() {
            if m {
                self.episode_steps[w] = 0;
                self.reset_flash[w] = 1.0;
                target_pos[w * DOFS_PER_ARM..(w + 1) * DOFS_PER_ARM].copy_from_slice(&HOME_Q);
            }
        }
        self.sample_goals(mask);
        self.last_reset_ms = t0.elapsed().as_secs_f64() * 1e3;
    }

    fn step_one_rl(&mut self) {
        let t0 = Instant::now();
        let n = self.num_robots;
        // Build N Cartesian delta-pose targets (6-DOF SE(3) or 3-DOF position).
        {
            let body_q = self.state_a.body_q.host().unwrap();
            self.targets_scratch.clear();
            for w in 0..n {
                let hand = body_q[w * BODIES_PER_ARM + (BODIES_PER_ARM - 1)];
                let tcp = hand.position + hand.rotation * MVec3::new(0.0, 0.0, 0.10);
                let delta = self.goals[w] - tcp;
                let dist = delta.length();
                let step = if dist > MAX_POS_DELTA {
                    delta * (MAX_POS_DELTA / dist)
                } else {
                    delta
                };
                let mut t = if self.pose_6dof {
                    let cur_r = hand.rotation.normalize();
                    let goal_r = self.goal_rots[w];
                    let ang = cur_r.angle_between(goal_r);
                    let frac = if ang > MAX_ROT_DELTA {
                        MAX_ROT_DELTA / ang
                    } else {
                        1.0
                    };
                    let step_r = cur_r.slerp(goal_r, frac).normalize();
                    IkTarget::pose(tcp + step, step_r).with_weights(1.0, 0.45)
                } else {
                    IkTarget::position(tcp + step)
                };
                t.point_local = MVec3::new(0.0, 0.0, 0.10);
                self.targets_scratch.push(t);
            }
        }

        // Single batched GPU IK solve across all Franka Pandas.
        let _ = self.controller.set_cartesian_targets(
            &self.state_a,
            &self.targets_scratch,
            &mut self.control,
        );

        if let Some(eng) = &self.engine {
            let device = eng.device().unwrap();
            let queue = eng.queue().unwrap();
            self.control.joint_target_pos.upload(queue).unwrap();
            if !self.gravity_comp {
                self.control.joint_force.host_mut().unwrap().fill(0.0);
                self.control.joint_force.upload(queue).unwrap();
            }
            for _ in 0..DECIMATION {
                if self.gravity_comp {
                    let _ = self.controller.apply_feedforward_gpu(
                        eng,
                        &self.model,
                        &self.state_a,
                        &self.control,
                    );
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
            }
            self.state_a.joint_q.download(device, queue).unwrap();
            self.state_a.body_q.download(device, queue).unwrap();
        } else {
            for _ in 0..DECIMATION {
                self.controller.pd_config_mut().gravity_compensation = self.gravity_comp;
                let _ = self
                    .controller
                    .apply_feedforward_cpu(&self.model, &self.state_a, &mut self.control);
                let _ = self.solver.step(
                    &self.model,
                    &self.state_a,
                    &self.control,
                    &self.contacts,
                    SIM_DT,
                    &mut self.state_b,
                );
                std::mem::swap(&mut self.state_a, &mut self.state_b);
            }
        }

        // Evaluate errors and asynchronous episode completion.
        let mut done_mask = vec![false; n];
        let mut any_done = false;
        {
            let body_q = self.state_a.body_q.host().unwrap();
            for w in 0..n {
                self.episode_steps[w] += 1;
                let hand = body_q[w * BODIES_PER_ARM + (BODIES_PER_ARM - 1)];
                let tcp = hand.position + hand.rotation * MVec3::new(0.0, 0.0, 0.10);
                let dist = (self.goals[w] - tcp).length();
                let ang_deg = hand.rotation.normalize().angle_between(self.goal_rots[w]).to_degrees();
                self.ee_err[w] = dist as f32;
                self.rot_err_deg[w] = ang_deg as f32;
                let reached = if self.pose_6dof {
                    dist < 0.036 && ang_deg < 10.0
                } else {
                    dist < 0.032
                };
                if self.auto_reset && (reached || self.episode_steps[w] >= 180) {
                    done_mask[w] = true;
                    any_done = true;
                    self.episodes_done += 1;
                }
            }
        }
        if any_done {
            self.reset_masked(&done_mask);
        }

        let dt_s = t0.elapsed().as_secs_f64();
        self.last_step_ms = dt_s * 1e3;
        let inst_sps = n as f64 / dt_s.max(1e-6);
        self.ema_env_sps = if self.ema_env_sps == 0.0 {
            inst_sps
        } else {
            0.85 * self.ema_env_sps + 0.15 * inst_sps
        };
        for f in &mut self.reset_flash {
            *f = (*f - 0.05).max(0.0);
        }
    }
}

#[derive(Resource)]
struct SwarmResource {
    sim: SwarmSim,
    template_root: Entity,
    spawned: bool,
    /// Flat list of `(body_index, entity, world_offset)` for all N * 9 link roots.
    link_entities: Vec<(usize, Entity, Vec3)>,
    orb_entities: Vec<Entity>,
    orb_state: Vec<u8>,
    mat_orb_cyan: Handle<StandardMaterial>,
    mat_orb_green: Handle<StandardMaterial>,
    mat_orb_orange: Handle<StandardMaterial>,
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
    let cam_dist = (span * 0.72).max(16.0);
    let floor_radius = (span * 0.85).max(20.0);

    common::spawn_studio(
        &mut commands,
        &mut meshes,
        &mut materials,
        common::OrbitCamera {
            target: Vec3::new(0.0, 0.6, 0.0),
            yaw: 0.68,
            pitch: 0.44,
            distance: cam_dist,
            min_dist: 2.5,
            max_dist: (span * 2.4).max(75.0),
        },
        floor_radius,
    );

    // Load franka_panda.usdz ONCE as a hidden template stage to harvest real CAD meshes/materials.
    let usd_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/machines/usd/franka_panda.usdz");
    let template_root =
        common::spawn_usd_stage(&mut commands, &mut scenes, &usd_path, Transform::IDENTITY)
            .expect("load franka_panda.usdz");

    let mat_orb_cyan = materials.add(StandardMaterial {
        base_color: Color::srgb(0.18, 0.85, 1.0),
        emissive: LinearRgba::new(0.20, 0.90, 1.20, 1.0),
        perceptual_roughness: 0.25,
        ..default()
    });
    let mat_orb_green = materials.add(StandardMaterial {
        base_color: Color::srgb(0.20, 0.98, 0.55),
        emissive: LinearRgba::new(0.20, 1.20, 0.55, 1.0),
        perceptual_roughness: 0.25,
        ..default()
    });
    let mat_orb_orange = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.55, 0.12),
        emissive: LinearRgba::new(1.50, 0.65, 0.10, 1.0),
        perceptual_roughness: 0.25,
        ..default()
    });

    let n = cfg.num_robots;
    info!(
        "Initializing {n}-robot Franka Panda ({} DOFs) GPU simulation...",
        n * DOFS_PER_ARM
    );
    let sim = SwarmSim::new(n);
    info!("{n}-robot Franka Panda ready on {}", sim.backend_name);

    commands.init_resource::<HudTimer>();
    commands.insert_resource(SwarmResource {
        sim,
        template_root,
        spawned: false,
        link_entities: Vec::new(),
        orb_entities: Vec::new(),
        orb_state: vec![0; n],
        mat_orb_cyan,
        mat_orb_green,
        mat_orb_orange,
    });
}

/// Merge multiple Bevy `Mesh` assets sharing one material into a single GPU vertex buffer.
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

/// Harvest merged CAD meshes per link from the single loaded `franka_panda.usda`
/// stage, then instantiate N shared-GPU-mesh Franka Pandas across the factory floor.
fn instantiate_robots(world: &mut World) {
    let cfg = *world.resource::<SwarmConfig>();
    let (template_root, already) = {
        let r = world.resource::<SwarmResource>();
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

    // Group visual child Mesh3d handles by (link_idx, material_id).
    let mut raw_by_link: Vec<HashMap<AssetId<StandardMaterial>, (Handle<StandardMaterial>, Vec<Handle<Mesh>>)>> =
        (0..BODIES_PER_ARM).map(|_| HashMap::new()).collect();

    for (path, entity) in &prims {
        let Some(mesh3d) = world.get::<Mesh3d>(*entity) else {
            continue;
        };
        let Some(mat3d) = world.get::<MeshMaterial3d<StandardMaterial>>(*entity) else {
            continue;
        };
        // Identify owning link by parent segment in USD path (e.g. `.../link3/link3_0_0`).
        let mut segments = path.rsplit('/');
        let _mesh_seg = segments.next();
        let Some(link_seg) = segments.next() else {
            continue;
        };
        if let Some(link_idx) = PANDA_SPECS.iter().position(|s| s.name == link_seg) {
            let entry = raw_by_link[link_idx]
                .entry(mat3d.0.id())
                .or_insert_with(|| (mat3d.0.clone(), Vec::new()));
            entry.1.push(mesh3d.0.clone());
        }
    }

    // Merge meshes per (link, material) so each arm uses only ~13 GPU-instanced draw items!
    let mut merged_per_link: Vec<Vec<(Handle<Mesh>, Handle<StandardMaterial>)>> =
        Vec::with_capacity(BODIES_PER_ARM);
    let mut total_parts = 0usize;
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
                total_parts += 1;
            }
        }
        merged_per_link.push(parts);
    }

    // Hide the template USD hierarchy now that all CAD meshes are harvested.
    if let Ok(mut em) = world.get_entity_mut(template_root) {
        em.insert(Visibility::Hidden);
    }

    // Disable shadow maps for very large swarms (>600 robots) to keep frame rate silky.
    if cfg.num_robots > 600 {
        let mut q = world.query::<&mut DirectionalLight>();
        for mut light in q.iter_mut(world) {
            light.shadow_maps_enabled = false;
        }
    }

    let orb_mesh = world.resource_mut::<Assets<Mesh>>().add(Sphere::new(0.036));
    let mat_orb_cyan = world.resource::<SwarmResource>().mat_orb_cyan.clone();
    let initial_goals = world.resource::<SwarmResource>().sim.goals.clone();

    let n = cfg.num_robots;
    let mut link_entities = Vec::with_capacity(n * BODIES_PER_ARM);
    let mut orb_entities = Vec::with_capacity(n);

    for w in 0..n {
        let offset = cfg.grid_offset(w);
        for link_idx in 0..BODIES_PER_ARM {
            let body_idx = w * BODIES_PER_ARM + link_idx;
            let parts = &merged_per_link[link_idx];
            if parts.len() == 1 {
                let (ref mesh_h, ref mat_h) = parts[0];
                let e = world
                    .spawn((
                        Mesh3d(mesh_h.clone()),
                        MeshMaterial3d(mat_h.clone()),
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
        let goal_pos = offset + common::z_up_to_y_up_vec(initial_goals[w]);
        let orb_e = world
            .spawn((
                Mesh3d(orb_mesh.clone()),
                MeshMaterial3d(mat_orb_cyan.clone()),
                Transform::from_translation(goal_pos),
            ))
            .id();
        orb_entities.push(orb_e);
    }

    info!(
        "Spawned {n} real-CAD 7-DOF Franka Pandas ({total_parts} shared GPU meshes/arm = {} instanced draw items)",
        n * total_parts
    );
    let mut res = world.resource_mut::<SwarmResource>();
    res.link_entities = link_entities;
    res.orb_entities = orb_entities;
    res.spawned = true;
}

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut res: ResMut<SwarmResource>) {
    let n = res.sim.num_robots;
    if keys.just_pressed(KeyCode::KeyR) {
        let mask: Vec<bool> = (0..n).map(|w| w % 2 == 1).collect();
        res.sim.reset_masked(&mask);
    }
    if keys.just_pressed(KeyCode::KeyT) {
        let mask = vec![true; n];
        res.sim.reset_masked(&mask);
    }
    if keys.just_pressed(KeyCode::KeyO) {
        res.sim.pose_6dof = !res.sim.pose_6dof;
    }
    if keys.just_pressed(KeyCode::KeyG) {
        res.sim.gravity_comp = !res.sim.gravity_comp;
    }
    if keys.just_pressed(KeyCode::KeyU) {
        res.sim.auto_reset = !res.sim.auto_reset;
    }
    if keys.just_pressed(KeyCode::Space) {
        res.sim.paused = !res.sim.paused;
    }
}

fn step_and_sync(
    time: Res<Time>,
    cfg: Res<SwarmConfig>,
    mut res: ResMut<SwarmResource>,
    mut hud_timer: ResMut<HudTimer>,
    mut transforms: Query<&mut Transform>,
    mut orb_mats: Query<&mut MeshMaterial3d<StandardMaterial>>,
    mut windows: Query<&mut Window>,
) {
    if !res.spawned {
        return;
    }
    if !res.sim.paused {
        res.sim.step_one_rl();
    }

    let body_q = res.sim.state_a.body_q.host().unwrap();
    for &(body_idx, entity, offset) in &res.link_entities {
        if let Ok(mut tf) = transforms.get_mut(entity) {
            *tf = common::z_up_to_y_up_transform(body_q[body_idx], offset);
        }
    }

    let mat_cyan = res.mat_orb_cyan.clone();
    let mat_green = res.mat_orb_green.clone();
    let mat_orange = res.mat_orb_orange.clone();
    let n = cfg.num_robots;
    for w in 0..n {
        let orb_e = res.orb_entities[w];
        let next_pos = cfg.grid_offset(w) + common::z_up_to_y_up_vec(res.sim.goals[w]);
        if let Ok(mut tf) = transforms.get_mut(orb_e)
            && tf.translation != next_pos
        {
            tf.translation = next_pos;
        }
        let next_state = if res.sim.reset_flash[w] > 0.15 {
            2u8
        } else if res.sim.ee_err[w] < 0.045 {
            1u8
        } else {
            0u8
        };
        if res.orb_state[w] != next_state {
            res.orb_state[w] = next_state;
            if let Ok(mut m) = orb_mats.get_mut(orb_e) {
                m.0 = match next_state {
                    2 => mat_orange.clone(),
                    1 => mat_green.clone(),
                    _ => mat_cyan.clone(),
                };
            }
        }
    }

    hud_timer.elapsed += time.delta_secs();
    hud_timer.frames += 1;
    if hud_timer.elapsed >= 0.25 {
        let fps = hud_timer.frames as f32 / hud_timer.elapsed.max(1e-4);
        hud_timer.elapsed = 0.0;
        hud_timer.frames = 0;
        let mean_mm = res.sim.ee_err.iter().map(|&e| e as f64).sum::<f64>() * 1e3 / n as f64;
        let mean_deg = res.sim.rot_err_deg.iter().map(|&e| e as f64).sum::<f64>() / n as f64;
        let reached = res.sim.ee_err.iter().filter(|&&e| e < 0.045).count();
        let ik_label = if res.sim.pose_6dof { "6-DOF Pose" } else { "3-DOF Pos" };
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "{n}x 7-DOF Pandas ({} DOFs) [{}] | {:.0} FPS | {:.0} env/s ({:.2}ms) | IK:{ik_label} | Err {:.0}mm {:.1}° | Reach {reached}/{n} [O:IK R:Odd T:All G:Grav]",
                n * DOFS_PER_ARM,
                res.sim.backend_name,
                fps,
                res.sim.ema_env_sps,
                res.sim.last_step_ms,
                mean_mm,
                mean_deg,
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
                            "Molla + usd_bevy | {}x 7-DOF Real-CAD Franka Pandas ({} DOFs)",
                            cfg.num_robots,
                            cfg.num_robots * DOFS_PER_ARM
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
                instantiate_robots,
                handle_input,
                common::orbit_camera_system,
                step_and_sync.after(instantiate_robots),
            ),
        )
        .run();
}
