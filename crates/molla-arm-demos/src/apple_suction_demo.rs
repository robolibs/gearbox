//! Interactive Rubber Suction-Cup Apple Harvesting Demo: Tier A vs Tier B Comparison.
//!
//! Real-CAD Franka Emika Panda (`franka_panda.usdz`) harvesting a glossy spheroid apple
//! hanging from a breakable stem (`StemAbscissionJoint`). Press `[M]` live to compare:
//! - **Tier B (Full Hyperelastic FEM)**: 3D Neo-Hookean tetrahedral silicone cup (`FemSuctionCup`)
//!   with live deformed-mesh rendering, inner-cavity negative pressure traction, and rim-gap ODE.
//! - **Tier A (Fast Compliant Rim-Seal)**: 24-node perimeter lip model (`CompliantSuctionCup`)
//!   with live green/red per-node seal & leak indicators.
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin apple_suction_demo

mod common;

use std::collections::HashMap;
use std::path::PathBuf;

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use molla_core::{BodyId, WorldId};
use molla_math::{Mat3, Quat as MQuat, Real, SpatialVector, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{
    BodyParams, Contacts, Control, JointTargetMode, Model, ModelBuilder, State, eval_body_velocities,
    eval_fk,
};
use molla_solvers::{
    BatchIkConfig, BatchIkSolver, CompliantSuctionConfig, CompliantSuctionCup, FeatherstoneSolver,
    FemSuctionConfig, FemSuctionCup, IkTarget, RimNodeStatus, Solver, StemAbscissionConfig,
    StemAbscissionJoint, SuctionTargetSurface, VacuumReading, apply_gravity_compensation,
    ellipsoid_inertia,
};
use usd_bevy::instance::UsdInstances;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneState};

const DOFS: usize = 7;
const SIM_DT: Real = 1.0 / 240.0;
const HOME_Q: [Real; DOFS] = [0.0, -0.25, 0.0, -1.85, 0.0, 1.65, 0.78];
const APPLE_SEMI: [Real; 3] = [0.042, 0.042, 0.038];
const APPLE_MASS: Real = 0.18;
const APPLE_SPAWN: [Real; 3] = [0.58, 0.0, 0.50];
const BRANCH_ANCHOR: [Real; 3] = [0.58, 0.0, 0.538];
const CRATE_CENTER: [Real; 3] = [0.44, -0.34, 0.06];
const COLLAR_OFFSET_Z: Real = 0.095;
const CUP_HEIGHT: Real = 0.026;
const TCP_OFFSET_Z: Real = COLLAR_OFFSET_Z + CUP_HEIGHT;
const MAX_RIM_MARKERS: usize = 24;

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

#[derive(Copy, Clone, Eq, PartialEq)]
enum CupTier {
    TierAFastRim,
    TierBFemRubber,
}

#[derive(Copy, Clone, Eq, PartialEq)]
enum HarvestStrategy {
    TwistBendPull,
    StraightPull,
}

struct AppleHarvestSim {
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    contacts: Contacts,
    solver: FeatherstoneSolver,
    ik: BatchIkSolver,
    hand_body: usize,
    // Dynamic apple rigid state (integrated cleanly with stem + suction + floor/crate contact).
    apple_pose: MTransform,
    apple_qd: SpatialVector,
    apple_inv_inertia_local: Mat3,
    stem: StemAbscissionJoint,
    tier_a: CompliantSuctionCup,
    tier_b: FemSuctionCup,
    active_tier: CupTier,
    strategy: HarvestStrategy,
    pump_override: bool,
    paused: bool,
    phase_t: f64,
    accumulator: f64,
    last_vacuum: VacuumReading,
    last_suction_n: Real,
    last_bruise_kpa: Real,
    last_rim_nodes: Vec<RimNodeStatus>,
    harvested_count: u32,
}

impl AppleHarvestSim {
    fn new() -> Self {
        let mut b = ModelBuilder::new();
        b.set_world_gravity(WorldId(0), MVec3::new(0.0, 0.0, -9.81));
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

        let model = b.build().unwrap();
        let mut state_a = model.state().unwrap();
        state_a.joint_q.host_mut().unwrap().copy_from_slice(&HOME_Q);
        eval_fk(&model, &mut state_a).unwrap();
        eval_body_velocities(&model, &mut state_a).unwrap();
        let state_b = state_a.clone_host().unwrap();

        let mut control = model.control();
        {
            let mode = control.joint_target_mode.host_mut().unwrap();
            let tpos = control.joint_target_pos.host_mut().unwrap();
            let kp = control.joint_target_kp.host_mut().unwrap();
            let kd = control.joint_target_kd.host_mut().unwrap();
            for d in 0..DOFS {
                mode[d] = JointTargetMode::Position as u32;
                tpos[d] = HOME_Q[d];
                kp[d] = if d < 4 { 320.0 } else { 180.0 };
                kd[d] = if d < 4 { 32.0 } else { 18.0 };
            }
        }

        let hand_body = body_ids[8].index();
        let ik = BatchIkSolver::new(&model, 0, hand_body)
            .unwrap()
            .with_config(BatchIkConfig::realtime_rl());

        let hand_tf = state_a.body_q.host().unwrap()[hand_body];
        let collar_tf = MTransform::new(
            hand_tf.position + hand_tf.rotation * MVec3::new(0.0, 0.0, COLLAR_OFFSET_Z),
            hand_tf.rotation,
        );

        let tier_a = CompliantSuctionCup::new(CompliantSuctionConfig {
            lip_radius_m: 0.020,
            rim_samples: MAX_RIM_MARKERS,
            ..Default::default()
        });
        let tier_b = FemSuctionCup::new(
            FemSuctionConfig {
                height_m: CUP_HEIGHT,
                lip_radius_m: 0.020,
                vbd_iterations: 10,
                ..Default::default()
            },
            collar_tf,
        )
        .unwrap();

        let semi = MVec3::from_array(APPLE_SEMI);
        let inertia = ellipsoid_inertia(APPLE_MASS, semi);
        let stem = StemAbscissionJoint::new(
            StemAbscissionConfig::apple(),
            MVec3::from_array(BRANCH_ANCHOR),
            MVec3::new(0.0, 0.0, APPLE_SEMI[2]),
            MQuat::IDENTITY,
        );

        Self {
            model,
            state_a,
            state_b,
            control,
            contacts: Contacts::with_capacity(0),
            solver: FeatherstoneSolver::new(),
            ik,
            hand_body,
            apple_pose: MTransform::from_translation(MVec3::from_array(APPLE_SPAWN)),
            apple_qd: SpatialVector::ZERO,
            apple_inv_inertia_local: inertia.inverse(),
            stem,
            tier_a,
            tier_b,
            active_tier: CupTier::TierBFemRubber,
            strategy: HarvestStrategy::TwistBendPull,
            pump_override: true,
            paused: false,
            phase_t: 0.0,
            accumulator: 0.0,
            last_vacuum: VacuumReading::default(),
            last_suction_n: 0.0,
            last_bruise_kpa: 0.0,
            last_rim_nodes: Vec::new(),
            harvested_count: 0,
        }
    }

    fn spawn_fresh_apple(&mut self) {
        self.phase_t = 0.0;
        self.apple_pose = MTransform::from_translation(MVec3::from_array(APPLE_SPAWN));
        self.apple_qd = SpatialVector::ZERO;
        self.stem.reattach();
        self.tier_a.reset();
        let collar_tf = self.collar_pose();
        let _ = self.tier_b.reset_to_pose(collar_tf);
    }

    fn collar_pose(&self) -> MTransform {
        let h = self.state_a.body_q.host().unwrap()[self.hand_body];
        MTransform::new(
            h.position + h.rotation * MVec3::new(0.0, 0.0, COLLAR_OFFSET_Z),
            h.rotation,
        )
    }

    fn lip_pose(&self) -> MTransform {
        let h = self.state_a.body_q.host().unwrap()[self.hand_body];
        MTransform::new(
            h.position + h.rotation * MVec3::new(0.0, 0.0, TCP_OFFSET_Z),
            h.rotation,
        )
    }

    fn step_physics(&mut self, dt: Real) {
        self.phase_t += dt;
        if self.phase_t > 12.5 {
            if !self.stem.attached && self.apple_pose.position.y < -0.18 {
                self.harvested_count += 1;
            }
            self.spawn_fresh_apple();
        }

        // Base horizontal cheek-approach orientation: tool +Z points along +X world.
        let horiz_rot = MQuat::from_axis_angle(MVec3::Y, std::f64::consts::FRAC_PI_2);
        let ap = self.apple_pose.position;
        let cheek_x = APPLE_SPAWN[0] - APPLE_SEMI[0]; // 0.538 m

        // 5-stage orchard harvesting state machine.
        let (target_p, target_r, want_pump) = if self.phase_t < 2.2 {
            // 1. Approach apple cheek smoothly (accounting for 5.1 mm curved-cheek sagitta).
            let s = (self.phase_t / 2.2).clamp(0.0, 1.0);
            let sm = s * s * (3.0 - 2.0 * s);
            let x = 0.42 + (cheek_x + 0.0055 - 0.42) * sm;
            (MVec3::new(x, APPLE_SPAWN[1], APPLE_SPAWN[2]), horiz_rot, s > 0.85)
        } else if self.phase_t < 3.4 {
            // 2. Hold sealed rim flush on cheek & evacuate vacuum cavity to -68 kPa.
            (MVec3::new(cheek_x + 0.006, ap.y, ap.z), horiz_rot, true)
        } else if self.phase_t < 6.2 {
            // 3. Detach stem (Twist+Bend+Pull vs Straight Pull).
            let s = ((self.phase_t - 3.4) / 2.8).clamp(0.0, 1.0);
            match self.strategy {
                HarvestStrategy::TwistBendPull => {
                    let twist = MQuat::from_axis_angle(MVec3::X, 0.85 * s);
                    let bend = MQuat::from_axis_angle(MVec3::Y, -0.32 * s);
                    let yaw = MQuat::from_axis_angle(MVec3::Z, 0.30 * s);
                    let r = (yaw * twist * bend * horiz_rot).normalize();
                    let p = MVec3::new(cheek_x - 0.065 * s, APPLE_SPAWN[1], APPLE_SPAWN[2] - 0.045 * s);
                    (p, r, true)
                }
                HarvestStrategy::StraightPull => {
                    let p = MVec3::new(cheek_x - 0.14 * s, APPLE_SPAWN[1], APPLE_SPAWN[2]);
                    (p, horiz_rot, true)
                }
            }
        } else if self.phase_t < 9.5 {
            // 4. Carry detached apple smoothly over to the wooden crate.
            let s = ((self.phase_t - 6.2) / 3.3).clamp(0.0, 1.0);
            let sm = s * s * (3.0 - 2.0 * s);
            let (p_start, r_start) = match self.strategy {
                HarvestStrategy::TwistBendPull => {
                    let r = (MQuat::from_axis_angle(MVec3::Z, 0.30)
                        * MQuat::from_axis_angle(MVec3::X, 0.85)
                        * MQuat::from_axis_angle(MVec3::Y, -0.32)
                        * horiz_rot)
                        .normalize();
                    (MVec3::new(cheek_x - 0.065, APPLE_SPAWN[1], APPLE_SPAWN[2] - 0.045), r)
                }
                HarvestStrategy::StraightPull => {
                    (MVec3::new(cheek_x - 0.14, APPLE_SPAWN[1], APPLE_SPAWN[2]), horiz_rot)
                }
            };
            let p_drop = MVec3::new(CRATE_CENTER[0], CRATE_CENTER[1], 0.28);
            let p = p_start.lerp(p_drop, sm);
            let r_drop = MQuat::from_axis_angle(MVec3::X, std::f64::consts::PI);
            let r = r_start.slerp(r_drop, sm).normalize();
            (p, r, true)
        } else {
            // 5. Vent vacuum to release apple into the crate, then retract.
            let p_drop = MVec3::new(CRATE_CENTER[0], CRATE_CENTER[1], 0.34);
            let r_drop = MQuat::from_axis_angle(MVec3::X, std::f64::consts::PI);
            (p_drop, r_drop, false)
        };

        let mut target = IkTarget::pose(target_p, target_r).with_weights(1.0, 0.50);
        target.point_local = MVec3::new(0.0, 0.0, TCP_OFFSET_Z);
        let q_seed = self.state_a.joint_q.host().unwrap().to_vec();
        if let Ok(sols) = self.ik.solve_batch(&[target], &[q_seed]) {
            self.control
                .joint_target_pos
                .host_mut()
                .unwrap()
                .copy_from_slice(&sols[0].q);
        }

        // Step active suction cup tier against the curved apple spheroid.
        let hand_qd = self.state_a.body_qd.host().unwrap()[self.hand_body];
        let apple_surf = SuctionTargetSurface::Ellipsoid {
            pose: self.apple_pose,
            semi_axes: MVec3::from_array(APPLE_SEMI),
        };
        let pump_cmd = if self.pump_override && want_pump { 1.0 } else { 0.0 };

        let cup_res = match self.active_tier {
            CupTier::TierAFastRim => {
                let lip_tf = self.lip_pose();
                // Keep Tier B collar synced so switching [M] mid-run is seamless.
                let _ = self.tier_b.reset_to_pose(self.collar_pose());
                self.tier_a.step(
                    lip_tf,
                    hand_qd,
                    &apple_surf,
                    self.apple_pose.position,
                    self.apple_qd,
                    pump_cmd,
                    dt,
                )
            }
            CupTier::TierBFemRubber => {
                let collar_tf = self.collar_pose();
                self.tier_b
                    .step(
                        collar_tf,
                        hand_qd,
                        &apple_surf,
                        self.apple_pose.position,
                        self.apple_qd,
                        pump_cmd,
                        dt,
                    )
                    .unwrap()
            }
        };

        self.last_vacuum = cup_res.vacuum;
        self.last_suction_n = cup_res.total_suction_force_n;
        self.last_bruise_kpa = cup_res.bruise_kpa;
        self.last_rim_nodes = cup_res.rim_nodes;

        // Evaluate breakable apple stem + gravity + crate/floor contact, then integrate apple.
        let stem_w = self.stem.evaluate(self.apple_pose, self.apple_qd, MVec3::ZERO);
        let mut f_apple = cup_res.target_wrench.linear + stem_w.linear + MVec3::new(0.0, 0.0, -9.81 * APPLE_MASS);
        let mut tau_apple = cup_res.target_wrench.angular + stem_w.angular;

        // Floor / crate bottom contact (crate bed at z = 0.08 inside crate footprint, else floor z = 0).
        let in_crate = (self.apple_pose.position.x - CRATE_CENTER[0]).abs() < 0.14
            && (self.apple_pose.position.y - CRATE_CENTER[1]).abs() < 0.14;
        let bed_z = if in_crate { 0.075 } else { 0.0 };
        let bottom_z = self.apple_pose.position.z - APPLE_SEMI[2];
        if bottom_z < bed_z {
            let pen = bed_z - bottom_z;
            let fn_z = (1_400.0 * pen - 28.0 * self.apple_qd.linear.z).max(0.0);
            f_apple.z += fn_z;
            f_apple.x -= 18.0 * self.apple_qd.linear.x;
            f_apple.y -= 18.0 * self.apple_qd.linear.y;
            tau_apple -= self.apple_qd.angular * 0.08;
        }
        // Crate walls keep dropped apples neatly inside the harvest crate.
        if in_crate && self.apple_pose.position.z < 0.17 {
            let dx = self.apple_pose.position.x - CRATE_CENTER[0];
            let dy = self.apple_pose.position.y - CRATE_CENTER[1];
            let lim = 0.105;
            if dx.abs() > lim {
                f_apple.x -= dx.signum() * (dx.abs() - lim) * 900.0;
            }
            if dy.abs() > lim {
                f_apple.y -= dy.signum() * (dy.abs() - lim) * 900.0;
            }
        }

        // Integrate apple 6-DOF rigid motion with gentle air damping.
        let v_new = (self.apple_qd.linear + (f_apple / APPLE_MASS) * dt) * (-2.5 * dt).exp();
        let tau_loc = self.apple_pose.rotation.inverse() * tau_apple;
        let alpha_w = self.apple_pose.rotation * (self.apple_inv_inertia_local * tau_loc);
        let w_raw = (self.apple_qd.angular + alpha_w * dt) * (-4.0 * dt).exp();
        let w_new = if w_raw.length() > 25.0 { w_raw.normalize() * 25.0 } else { w_raw };
        let dq = MQuat::from_scaled_axis(w_new * dt);
        self.apple_pose.position += v_new * dt;
        self.apple_pose.rotation = (dq * self.apple_pose.rotation).normalize();
        self.apple_qd = SpatialVector::new(v_new, w_new);

        // Apply clamped reaction wrench to Panda wrist + RNEA gravity comp, then step Franka Panda.
        let mut wf = cup_res.cup_wrench.linear;
        let mut wt = cup_res.cup_wrench.angular;
        if !wf.is_finite() {
            wf = MVec3::ZERO;
        } else if wf.length() > 120.0 {
            wf = wf.normalize() * 120.0;
        }
        if !wt.is_finite() {
            wt = MVec3::ZERO;
        } else if wt.length() > 20.0 {
            wt = wt.normalize() * 20.0;
        }
        self.state_a.body_f.host_mut().unwrap().fill(SpatialVector::ZERO);
        self.state_a.body_f.host_mut().unwrap()[self.hand_body] = SpatialVector::new(wf, wt);
        self.control.joint_force.host_mut().unwrap().fill(0.0);
        apply_gravity_compensation(&self.model, &self.state_a, &mut self.control, false).unwrap();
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
struct AppleDemoRes {
    sim: AppleHarvestSim,
    usd_root: Entity,
    bound: bool,
    link_map: Vec<(usize, Entity)>,
    apple_e: Entity,
    fem_cup_e: Entity,
    fem_cup_mesh: Handle<Mesh>,
    tier_a_cup_e: Entity,
    rim_markers: Vec<Entity>,
    mat_sealed: Handle<StandardMaterial>,
    mat_leak: Handle<StandardMaterial>,
}

#[derive(Resource, Default)]
struct HudTimer(f32);

/// Build a dynamic Bevy `Mesh` from the live deformed Neo-Hookean FEM silicone cup vertices.
fn build_fem_bevy_mesh(verts: &[MVec3], tris: &[[u32; 3]]) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(verts.len());
    let mut normals: Vec<Vec3> = vec![Vec3::ZERO; verts.len()];
    let mut indices: Vec<u32> = Vec::with_capacity(tris.len() * 3);

    for &v in verts {
        let p = common::z_up_to_y_up_vec(v);
        positions.push([p.x, p.y, p.z]);
    }
    for &[a, b, c] in tris {
        indices.push(a);
        indices.push(b);
        indices.push(c);
        let pa = Vec3::from_array(positions[a as usize]);
        let pb = Vec3::from_array(positions[b as usize]);
        let pc = Vec3::from_array(positions[c as usize]);
        let n = (pb - pa).cross(pc - pa);
        normals[a as usize] += n;
        normals[b as usize] += n;
        normals[c as usize] += n;
    }
    let norm_arr: Vec<[f32; 3]> = normals
        .into_iter()
        .map(|n| {
            let u = n.normalize_or_zero();
            [u.x, u.y, u.z]
        })
        .collect();

    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, norm_arr);
    mesh.insert_indices(Indices::U32(indices));
    mesh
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
            target: Vec3::new(0.42, 0.45, 0.08),
            yaw: 0.72,
            pitch: 0.22,
            distance: 1.15,
            min_dist: 0.25,
            max_dist: 4.5,
        },
        2.0,
    );

    let usd_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/machines/usd/franka_panda.usdz");
    let usd_root = common::spawn_usd_stage(&mut commands, &mut scenes, &usd_path, Transform::IDENTITY)
        .expect("load franka_panda.usdz");

    let sim = AppleHarvestSim::new();

    // Overhead orchard tree branch.
    let wood_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.32, 0.20, 0.12),
        perceptual_roughness: 0.85,
        ..default()
    });
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.018, 0.65))),
        MeshMaterial3d(wood_mat.clone()),
        Transform::from_translation(common::z_up_to_y_up_vec(MVec3::new(0.66, 0.0, 0.56)))
            .with_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.028, 0.75))),
        MeshMaterial3d(wood_mat.clone()),
        Transform::from_translation(common::z_up_to_y_up_vec(MVec3::new(0.95, 0.0, 0.375))),
    ));

    // Wooden harvest collection crate.
    let crate_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.55, 0.38, 0.20),
        perceptual_roughness: 0.75,
        ..default()
    });
    let cc = common::z_up_to_y_up_vec(MVec3::from_array(CRATE_CENTER));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.28, 0.03, 0.28))),
        MeshMaterial3d(crate_mat.clone()),
        Transform::from_translation(cc),
    ));
    for (dx, dz, sx, sz) in [
        (0.135, 0.0, 0.015, 0.28),
        (-0.135, 0.0, 0.015, 0.28),
        (0.0, 0.135, 0.28, 0.015),
        (0.0, -0.135, 0.28, 0.015),
    ] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(sx, 0.12, sz))),
            MeshMaterial3d(crate_mat.clone()),
            Transform::from_translation(cc + Vec3::new(dx, 0.06, dz)),
        ));
    }

    // Glossy red spheroid apple + stem nub + green leaf.
    let apple_e = commands
        .spawn((
            Mesh3d(meshes.add(Sphere::new(1.0))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgb(0.86, 0.11, 0.12),
                metallic: 0.05,
                perceptual_roughness: 0.22,
                ..default()
            })),
            Transform::IDENTITY,
        ))
        .id();
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0035, 0.022))),
        MeshMaterial3d(wood_mat),
        Transform::from_xyz(0.0, 0.044, 0.0),
        ChildOf(apple_e),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.022, 0.003, 0.012))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.18, 0.65, 0.20),
            perceptual_roughness: 0.45,
            ..default()
        })),
        Transform::from_xyz(0.012, 0.048, 0.0).with_rotation(Quat::from_rotation_z(0.35)),
        ChildOf(apple_e),
    ));

    // Tier B live deforming 3D silicone FEM mesh.
    let fem_mesh_handle = meshes.add(build_fem_bevy_mesh(
        sim.tier_b.vertex_positions().unwrap(),
        sim.tier_b.render_triangles(),
    ));
    let fem_cup_e = commands
        .spawn((
            Mesh3d(fem_mesh_handle.clone()),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgba(0.22, 0.72, 0.98, 0.88),
                alpha_mode: AlphaMode::Blend,
                metallic: 0.05,
                perceptual_roughness: 0.28,
                double_sided: true,
                cull_mode: None,
                ..default()
            })),
            Transform::IDENTITY,
        ))
        .id();

    // Tier A visual silicone cone cup (visible when Tier A is active).
    let tier_a_cup_e = commands
        .spawn((
            Mesh3d(meshes.add(ConicalFrustum {
                radius_top: 0.010,
                radius_bottom: 0.021,
                height: CUP_HEIGHT as f32,
            })),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgb(0.18, 0.55, 0.92),
                perceptual_roughness: 0.35,
                ..default()
            })),
            Transform::IDENTITY,
            Visibility::Hidden,
        ))
        .id();

    let mat_sealed = materials.add(StandardMaterial {
        base_color: Color::srgb(0.15, 0.98, 0.45),
        emissive: LinearRgba::new(0.25, 1.8, 0.65, 1.0),
        ..default()
    });
    let mat_leak = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.22, 0.18),
        emissive: LinearRgba::new(1.8, 0.25, 0.15, 1.0),
        ..default()
    });
    let dot_mesh = meshes.add(Sphere::new(0.0024));
    let mut rim_markers = Vec::with_capacity(MAX_RIM_MARKERS);
    for _ in 0..MAX_RIM_MARKERS {
        let e = commands
            .spawn((
                Mesh3d(dot_mesh.clone()),
                MeshMaterial3d(mat_leak.clone()),
                Transform::IDENTITY,
                Visibility::Hidden,
            ))
            .id();
        rim_markers.push(e);
    }

    commands.init_resource::<HudTimer>();
    commands.insert_resource(AppleDemoRes {
        sim,
        usd_root,
        bound: false,
        link_map: Vec::new(),
        apple_e,
        fem_cup_e,
        fem_cup_mesh: fem_mesh_handle,
        tier_a_cup_e,
        rim_markers,
        mat_sealed,
        mat_leak,
    });
}

fn bind_panda(
    mut res: ResMut<AppleDemoRes>,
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

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut res: ResMut<AppleDemoRes>) {
    if keys.just_pressed(KeyCode::KeyM) {
        res.sim.active_tier = match res.sim.active_tier {
            CupTier::TierAFastRim => CupTier::TierBFemRubber,
            CupTier::TierBFemRubber => CupTier::TierAFastRim,
        };
    }
    if keys.just_pressed(KeyCode::KeyT) {
        res.sim.strategy = match res.sim.strategy {
            HarvestStrategy::TwistBendPull => HarvestStrategy::StraightPull,
            HarvestStrategy::StraightPull => HarvestStrategy::TwistBendPull,
        };
    }
    if keys.just_pressed(KeyCode::KeyV) {
        res.sim.pump_override = !res.sim.pump_override;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        res.sim.spawn_fresh_apple();
    }
    if keys.just_pressed(KeyCode::Space) {
        res.sim.paused = !res.sim.paused;
    }
}

#[allow(clippy::too_many_arguments)]
fn step_and_sync(
    time: Res<Time>,
    mut res: ResMut<AppleDemoRes>,
    mut hud: ResMut<HudTimer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut gizmos: Gizmos,
    parents: Query<&ChildOf>,
    mut transforms: Query<&mut Transform>,
    mut vis_q: Query<&mut Visibility>,
    mut mats: Query<&mut MeshMaterial3d<StandardMaterial>>,
    mut windows: Query<&mut Window>,
) {
    if !res.bound {
        return;
    }
    if !res.sim.paused {
        res.sim.accumulator = (res.sim.accumulator + time.delta_secs() as f64).min(0.03);
        while res.sim.accumulator >= SIM_DT {
            res.sim.step_physics(SIM_DT);
            res.sim.accumulator -= SIM_DT;
        }
    }

    let body_q = res.sim.state_a.body_q.host().unwrap();
    common::sync_molla_bodies_to_entities(body_q, &res.link_map, Vec3::ZERO, &parents, &mut transforms);

    // Sync spheroid apple with exact semi-axis scale.
    if let Ok(mut tf) = transforms.get_mut(res.apple_e) {
        let mut t = common::z_up_to_y_up_transform(res.sim.apple_pose, Vec3::ZERO);
        t.scale = Vec3::new(APPLE_SEMI[0] as f32, APPLE_SEMI[2] as f32, APPLE_SEMI[1] as f32);
        *tf = t;
    }

    // Draw live apple stem tension line from branch to apple top when attached.
    if res.sim.stem.attached {
        let top_w = res.sim.apple_pose.position
            + res.sim.apple_pose.rotation * MVec3::new(0.0, 0.0, APPLE_SEMI[2]);
        let col = if res.sim.stem.last_yield_ratio > 0.65 {
            Color::srgb(1.0, 0.35, 0.15)
        } else {
            Color::srgb(0.45, 0.32, 0.18)
        };
        gizmos.line(
            common::z_up_to_y_up_vec(MVec3::from_array(BRANCH_ANCHOR)),
            common::z_up_to_y_up_vec(top_w),
            col,
        );
    }

    // Toggle Tier A vs Tier B visuals & update live deformed FEM mesh.
    let is_fem = res.sim.active_tier == CupTier::TierBFemRubber;
    if let Ok(mut v) = vis_q.get_mut(res.fem_cup_e) {
        *v = if is_fem { Visibility::Visible } else { Visibility::Hidden };
    }
    if let Ok(mut v) = vis_q.get_mut(res.tier_a_cup_e) {
        *v = if is_fem { Visibility::Hidden } else { Visibility::Visible };
    }

    if is_fem {
        if let Some(mut m) = meshes.get_mut(&res.fem_cup_mesh)
            && let Ok(verts) = res.sim.tier_b.vertex_positions()
        {
            *m = build_fem_bevy_mesh(verts, res.sim.tier_b.render_triangles());
        }
    } else if let Ok(mut tf) = transforms.get_mut(res.tier_a_cup_e) {
        let collar = res.sim.collar_pose();
        let mid_z = MTransform::new(
            collar.position + collar.rotation * MVec3::new(0.0, 0.0, 0.5 * CUP_HEIGHT),
            (collar.rotation * MQuat::from_axis_angle(MVec3::X, -std::f64::consts::FRAC_PI_2)).normalize(),
        );
        *tf = common::z_up_to_y_up_transform(mid_z, Vec3::ZERO);
    }

    // Show per-rim-node green (sealed) / red (leaking) indicators for both tiers.
    let mat_s = res.mat_sealed.clone();
    let mat_l = res.mat_leak.clone();
    for (i, &ent) in res.rim_markers.iter().enumerate() {
        if let Some(rn) = res.sim.last_rim_nodes.get(i) {
            if let Ok(mut v) = vis_q.get_mut(ent) {
                *v = Visibility::Visible;
            }
            if let Ok(mut tf) = transforms.get_mut(ent) {
                tf.translation = common::z_up_to_y_up_vec(rn.world_pos);
            }
            if let Ok(mut m) = mats.get_mut(ent) {
                m.0 = if rn.sealed { mat_s.clone() } else { mat_l.clone() };
            }
        } else if let Ok(mut v) = vis_q.get_mut(ent) {
            *v = Visibility::Hidden;
        }
    }

    hud.0 += time.delta_secs();
    if hud.0 >= 0.2 {
        hud.0 = 0.0;
        let tier_s = match res.sim.active_tier {
            CupTier::TierAFastRim => "Tier A (Fast Rim-Seal)",
            CupTier::TierBFemRubber => "Tier B (Neo-Hookean Rubber FEM)",
        };
        let strat_s = match res.sim.strategy {
            HarvestStrategy::TwistBendPull => "Twist+Bend+Pull",
            HarvestStrategy::StraightPull => "StraightPull",
        };
        let stem_s = if res.sim.stem.attached {
            format!("ATTACHED({:.0}%)", res.sim.stem.last_yield_ratio * 100.0)
        } else {
            "SNAPPED!".into()
        };
        let v = res.sim.last_vacuum;
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "{tier_s} | Vac {:.1}kPa | Seal {:.0}% | F={:.1}N | Stem:{stem_s} | Skin {:.0}kPa | {strat_s} | Picked:{} [M:Tier T:Strat V:Pump R:Apple]",
                v.gauge_pressure_kpa,
                v.sealed_fraction * 100.0,
                res.sim.last_suction_n,
                res.sim.last_bruise_kpa,
                res.sim.harvested_count,
            );
        }
    }
}

fn run_headless_check() {
    for (tier, name) in [
        (CupTier::TierBFemRubber, "Tier B (Neo-Hookean Rubber FEM)"),
        (CupTier::TierAFastRim, "Tier A (Fast Rim-Seal)"),
    ] {
        let mut sim = AppleHarvestSim::new();
        sim.active_tier = tier;
        sim.spawn_fresh_apple();
        let mut max_vac = 0.0f64;
        let mut max_force = 0.0f64;
        let mut snapped_at = None;
        for step in 0..3100 {
            sim.step_physics(1.0 / 240.0);
            if sim.last_vacuum.gauge_pressure_kpa < max_vac {
                max_vac = sim.last_vacuum.gauge_pressure_kpa;
            }
            if sim.last_suction_n > max_force {
                max_force = sim.last_suction_n;
            }
            if !sim.stem.attached && snapped_at.is_none() {
                snapped_at = Some(step as f64 / 240.0);
            }
            if matches!(step, 768 | 1440 | 2208 | 2880) {
                let t = step as f64 / 240.0;
                let p = sim.apple_pose.position;
                let lip = sim.lip_pose().position;
                println!(
                    "  [{name}] t={t:4.1}s | vac={:6.1}kPa seal={:3.0}% F={:5.1}N | stem={}({:3.0}%) | lip=({:.3},{:.3},{:.3}) apple=({:.3},{:.3},{:.3})",
                    sim.last_vacuum.gauge_pressure_kpa,
                    sim.last_vacuum.sealed_fraction * 100.0,
                    sim.last_suction_n,
                    if sim.stem.attached { "ATT" } else { "SNP" },
                    sim.stem.last_yield_ratio * 100.0,
                    lip.x, lip.y, lip.z,
                    p.x, p.y, p.z,
                );
            }
        }
        let p = sim.apple_pose.position;
        println!(
            "SUMMARY {name}: peak_vac={max_vac:.1} kPa, peak_F={max_force:.1} N, stem_snapped_at={snapped_at:?}s, apple=({:.3},{:.3},{:.3}), harvested={}, peak_skin={:.1} kPa",
            p.x, p.y, p.z, sim.harvested_count, sim.last_bruise_kpa,
        );
    }
}

fn main() {
    if std::env::args().any(|a| a == "--headless") {
        run_headless_check();
        return;
    }
    App::new()
        .add_plugins((
            DefaultPlugins
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "Molla + usd_bevy | Rubber Suction-Cup Apple Harvesting (Tier A vs Tier B FEM)".into(),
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
