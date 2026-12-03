//! Interactive 22-DOF Sharpa Wave Dexterous Hand demo in Bevy + `usd_bevy` + Molla.
//!
//! Loads Sharpa Robotics' official `right_sharpa_wave.usda` via `usd_bevy`,
//! simulates the full 22-DOF branched articulation tree in Molla's Featherstone
//! solver with per-joint armature and RNEA gravity compensation, and runs 5
//! simultaneous fingertip `BatchIkSolver` chains (Thumb, Index, Middle, Ring, Pinky).
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin sharpa_hand

mod common;

use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::time::Instant;

use bevy::prelude::*;
use molla_core::{BodyId, WorldId};
use molla_geometry::CollisionPipeline;
use molla_math::{Mat3, Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{
    BodyParams, ContactMaterial, Contacts, Control, JointTargetMode, Model, ModelBuilder, State,
    eval_fk,
};
use molla_solvers::{
    BatchIkConfig, BatchIkSolver, FeatherstoneSolver, IkTarget, Solver,
    apply_gravity_compensation,
};
use usd_bevy::instance::UsdInstances;
use usd_bevy::{UsdPlugin, UsdScene, UsdSceneState};

const SIM_DT: Real = 1.0 / 480.0;
const DOFS: usize = 22;
const MAX_CONTACT_MARKERS: usize = 16;

struct LinkSpec {
    name: &'static str,
    parent: Option<&'static str>,
    pos: [Real; 3],
    /// MuJoCo quaternion order `(w, x, y, z)`.
    quat_wxyz: [Real; 4],
    mass: Real,
    com: [Real; 3],
    diag_inertia: [Real; 3],
    limit: Option<[Real; 2]>,
    armature: Real,
    kp: Real,
}

/// Exact 23-body / 22-DOF kinematics, masses, limits, and armature from Sharpa Wave (`right_sharpa_wave.xml`).
const SHARPA_LINKS: &[LinkSpec] = &[
    // Root palm (fixed to world pedestal).
    LinkSpec {
        name: "right_hand_C_MC",
        parent: None,
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.6506,
        com: [-0.00216, 0.00536, 0.04011],
        diag_inertia: [8.15e-4, 6.74e-4, 2.73e-4],
        limit: None,
        armature: 0.0,
        kp: 0.0,
    },
    // ── Thumb (5 DOFs) ───────────────────────────────────────────────────────
    LinkSpec {
        name: "right_thumb_CMC_VL",
        parent: Some("right_hand_C_MC"),
        pos: [0.01, 0.026, 0.0214],
        quat_wxyz: [-2.59734e-6, 0.707105, 0.707108, -2.59735e-6],
        mass: 0.0025,
        com: [-0.00065, 0.0002, 0.0],
        diag_inertia: [2.6e-7, 2.13e-7, 1.34e-7],
        limit: Some([-0.1745, 1.9199]),
        armature: 0.0032,
        kp: 6.95,
    },
    LinkSpec {
        name: "right_thumb_MC",
        parent: Some("right_thumb_CMC_VL"),
        pos: [0.0, -0.005, 0.0],
        quat_wxyz: [0.65328, -0.653282, 0.270598, 0.270599],
        mass: 0.13587,
        com: [0.03643, -0.01024, 0.00517],
        diag_inertia: [4.69e-5, 4.29e-5, 1.92e-5],
        limit: Some([-0.3491, 0.3491]),
        armature: 0.0032,
        kp: 13.2,
    },
    LinkSpec {
        name: "right_thumb_MCP_VL",
        parent: Some("right_thumb_MC"),
        pos: [0.065, -0.006, 0.010392],
        quat_wxyz: [0.965926, 0.25882, 0.0, 0.0],
        mass: 0.0025,
        com: [0.0, 0.0, 0.0],
        diag_inertia: [2.6e-7, 2.13e-7, 1.34e-7],
        limit: Some([-0.5236, 1.3963]),
        armature: 0.00265,
        kp: 4.76,
    },
    LinkSpec {
        name: "right_thumb_PP",
        parent: Some("right_thumb_MCP_VL"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [0.707105, -0.707108, 0.0, 0.0],
        mass: 0.03078,
        com: [0.021256, -0.00095, -0.00092],
        diag_inertia: [6.08e-6, 5.91e-6, 1.22e-6],
        limit: Some([-0.3491, 0.3491]),
        armature: 0.00265,
        kp: 6.62,
    },
    LinkSpec {
        name: "right_thumb_DP",
        parent: Some("right_thumb_PP"),
        pos: [0.039, 0.0, 0.0],
        quat_wxyz: [0.707105, 0.707108, 0.0, 0.0],
        mass: 0.007981,
        com: [0.00822, -0.00178, -0.00100],
        diag_inertia: [1.09e-6, 1.04e-6, 2.95e-7],
        limit: Some([0.0, 1.7453]),
        armature: 0.0006,
        kp: 0.9,
    },
    // ── Index (4 DOFs) ───────────────────────────────────────────────────────
    LinkSpec {
        name: "right_index_MCP_VL",
        parent: Some("right_hand_C_MC"),
        pos: [0.001, 0.0303, 0.0959],
        quat_wxyz: [0.499998, -0.500002, -0.5, -0.5],
        mass: 0.00221,
        com: [-0.0092, 0.0013, 0.0],
        diag_inertia: [2.23e-7, 1.77e-7, 1.10e-7],
        limit: Some([-0.17453, 1.5708]),
        armature: 0.00265,
        kp: 4.76,
    },
    LinkSpec {
        name: "right_index_PP",
        parent: Some("right_index_MCP_VL"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [0.707105, -0.707108, 0.0, 0.0],
        mass: 0.04741,
        com: [0.027, 0.00055, 0.00068],
        diag_inertia: [1.14e-5, 1.10e-5, 2.15e-6],
        limit: Some([-0.3491, 0.3491]),
        armature: 0.00265,
        kp: 6.62,
    },
    LinkSpec {
        name: "right_index_MP",
        parent: Some("right_index_PP"),
        pos: [0.047, 0.0, 0.0],
        quat_wxyz: [0.707105, 0.707108, 0.0, 0.0],
        mass: 0.01824,
        com: [0.01212, -0.00116, 0.00058],
        diag_inertia: [2.01e-6, 1.92e-6, 5.69e-7],
        limit: Some([0.0, 1.7453]),
        armature: 0.0006,
        kp: 0.9,
    },
    LinkSpec {
        name: "right_index_DP",
        parent: Some("right_index_MP"),
        pos: [0.0315, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.004651,
        com: [0.01249, -0.00257, -0.00011],
        diag_inertia: [3.15e-7, 3.10e-7, 1.35e-7],
        limit: Some([0.0, 1.3963]),
        armature: 0.00042,
        kp: 0.9,
    },
    // ── Middle (4 DOFs) ──────────────────────────────────────────────────────
    LinkSpec {
        name: "right_middle_MCP_VL",
        parent: Some("right_hand_C_MC"),
        pos: [0.0, 0.01, 0.0989],
        quat_wxyz: [0.499998, -0.500002, -0.5, -0.5],
        mass: 0.00221,
        com: [-0.0092, 0.0013, 0.0],
        diag_inertia: [2.23e-7, 1.77e-7, 1.10e-7],
        limit: Some([-0.17453, 1.5708]),
        armature: 0.00265,
        kp: 4.76,
    },
    LinkSpec {
        name: "right_middle_PP",
        parent: Some("right_middle_MCP_VL"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [0.707105, -0.707108, 0.0, 0.0],
        mass: 0.04741,
        com: [0.027, 0.00055, 0.00068],
        diag_inertia: [1.14e-5, 1.10e-5, 2.15e-6],
        limit: Some([-0.3491, 0.3491]),
        armature: 0.00265,
        kp: 6.62,
    },
    LinkSpec {
        name: "right_middle_MP",
        parent: Some("right_middle_PP"),
        pos: [0.047, 0.0, 0.0],
        quat_wxyz: [0.707105, 0.707108, 0.0, 0.0],
        mass: 0.01824,
        com: [0.01212, -0.00116, 0.00058],
        diag_inertia: [2.01e-6, 1.92e-6, 5.69e-7],
        limit: Some([0.0, 1.7453]),
        armature: 0.0006,
        kp: 0.9,
    },
    LinkSpec {
        name: "right_middle_DP",
        parent: Some("right_middle_MP"),
        pos: [0.0315, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.004651,
        com: [0.01249, -0.00257, -0.00011],
        diag_inertia: [3.15e-7, 3.10e-7, 1.35e-7],
        limit: Some([0.0, 1.3963]),
        armature: 0.00042,
        kp: 0.9,
    },
    // ── Ring (4 DOFs) ────────────────────────────────────────────────────────
    LinkSpec {
        name: "right_ring_MCP_VL",
        parent: Some("right_hand_C_MC"),
        pos: [0.0015, -0.0103, 0.0929],
        quat_wxyz: [0.499998, -0.500002, -0.5, -0.5],
        mass: 0.00221,
        com: [-0.0092, 0.0013, 0.0],
        diag_inertia: [2.23e-7, 1.77e-7, 1.10e-7],
        limit: Some([-0.17453, 1.5708]),
        armature: 0.00265,
        kp: 4.76,
    },
    LinkSpec {
        name: "right_ring_PP",
        parent: Some("right_ring_MCP_VL"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [0.707105, -0.707108, 0.0, 0.0],
        mass: 0.04741,
        com: [0.027, 0.00055, 0.00068],
        diag_inertia: [1.14e-5, 1.10e-5, 2.15e-6],
        limit: Some([-0.3491, 0.3491]),
        armature: 0.00265,
        kp: 6.62,
    },
    LinkSpec {
        name: "right_ring_MP",
        parent: Some("right_ring_PP"),
        pos: [0.047, 0.0, 0.0],
        quat_wxyz: [0.707105, 0.707108, 0.0, 0.0],
        mass: 0.01824,
        com: [0.01212, -0.00116, 0.00058],
        diag_inertia: [2.01e-6, 1.92e-6, 5.69e-7],
        limit: Some([0.0, 1.7453]),
        armature: 0.0006,
        kp: 0.9,
    },
    LinkSpec {
        name: "right_ring_DP",
        parent: Some("right_ring_MP"),
        pos: [0.0315, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.004651,
        com: [0.01249, -0.00257, -0.00011],
        diag_inertia: [3.15e-7, 3.10e-7, 1.35e-7],
        limit: Some([0.0, 1.3963]),
        armature: 0.00042,
        kp: 0.9,
    },
    // ── Pinky (5 DOFs including opposable CMC) ───────────────────────────────
    LinkSpec {
        name: "right_pinky_MC",
        parent: Some("right_hand_C_MC"),
        pos: [0.01136, -0.0263, 0.0869],
        quat_wxyz: [-3.67321e-6, 0.0, 0.0, 1.0],
        mass: 0.12541,
        com: [0.0108, 0.00599, -0.0335],
        diag_inertia: [4.48e-5, 3.73e-5, 1.70e-5],
        limit: Some([0.0, 0.2618]),
        armature: 0.00012,
        kp: 1.38,
    },
    LinkSpec {
        name: "right_pinky_MCP_VL",
        parent: Some("right_pinky_MC"),
        pos: [0.00836, 0.0048, 0.0],
        quat_wxyz: [0.499998, 0.5, -0.5, 0.500002],
        mass: 0.00221,
        com: [-0.0092, 0.0013, 0.0],
        diag_inertia: [2.23e-7, 1.77e-7, 1.10e-7],
        limit: Some([-0.17453, 1.5708]),
        armature: 0.00265,
        kp: 4.76,
    },
    LinkSpec {
        name: "right_pinky_PP",
        parent: Some("right_pinky_MCP_VL"),
        pos: [0.0, 0.0, 0.0],
        quat_wxyz: [0.707105, -0.707108, 0.0, 0.0],
        mass: 0.04741,
        com: [0.027, 0.00055, 0.00068],
        diag_inertia: [1.14e-5, 1.10e-5, 2.15e-6],
        limit: Some([-0.3491, 0.3491]),
        armature: 0.00265,
        kp: 6.62,
    },
    LinkSpec {
        name: "right_pinky_MP",
        parent: Some("right_pinky_PP"),
        pos: [0.047, 0.0, 0.0],
        quat_wxyz: [0.707105, 0.707108, 0.0, 0.0],
        mass: 0.01824,
        com: [0.01212, -0.00116, 0.00058],
        diag_inertia: [2.01e-6, 1.92e-6, 5.69e-7],
        limit: Some([0.0, 1.7453]),
        armature: 0.0006,
        kp: 0.9,
    },
    LinkSpec {
        name: "right_pinky_DP",
        parent: Some("right_pinky_MP"),
        pos: [0.0315, 0.0, 0.0],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 0.004651,
        com: [0.01249, -0.00257, -0.00011],
        diag_inertia: [3.15e-7, 3.10e-7, 1.35e-7],
        limit: Some([0.0, 1.3963]),
        armature: 0.00042,
        kp: 0.9,
    },
];

const FINGERTIP_NAMES: [&str; 5] = [
    "right_thumb_DP",
    "right_index_DP",
    "right_middle_DP",
    "right_ring_DP",
    "right_pinky_DP",
];

const TIP_LOCAL_OFFSETS: [MVec3; 5] = [
    MVec3::new(0.024, 0.0, 0.0),
    MVec3::new(0.024, 0.0, 0.0),
    MVec3::new(0.024, 0.0, 0.0),
    MVec3::new(0.024, 0.0, 0.0),
    MVec3::new(0.024, 0.0, 0.0),
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum DemoMode {
    AutoShowcase,
    PrecisionPinchIk,
    FiveFingerOrbIk,
    DexterityWave,
    SignCount,
}

impl DemoMode {
    fn label(self) -> &'static str {
        match self {
            Self::AutoShowcase => "1: Auto Dexterity Showcase",
            Self::PrecisionPinchIk => "2: Thumb+Index Precision Pinch IK",
            Self::FiveFingerOrbIk => "3: 5-Finger In-Hand Orb Twirl IK",
            Self::DexterityWave => "4: 22-DOF Finger Wave + Splay",
            Self::SignCount => "5: Finger Count & OK Sign",
        }
    }
}

struct SharpaSim {
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    pipeline: CollisionPipeline,
    contacts: Contacts,
    excluded_pairs: HashSet<(BodyId, BodyId)>,
    solver: FeatherstoneSolver,
    finger_ik: Vec<BatchIkSolver>,
    body_by_name: HashMap<&'static str, usize>,
    mode: DemoMode,
    gravity_comp: bool,
    self_collision: bool,
    paused: bool,
    time_s: Real,
    accumulator: Real,
    last_ik_us: f64,
    last_phys_us: f64,
    last_ik_err_mm: f64,
    active_contacts: usize,
    contact_points_z: Vec<MVec3>,
    orb_pos_z: MVec3,
    orb_visible: bool,
    tip_targets_z: [Option<MVec3>; 5],
}

impl SharpaSim {
    fn new() -> Self {
        let mut b = ModelBuilder::new();
        b.set_world_gravity(WorldId(0), MVec3::new(0.0, 0.0, -9.81));
        b.begin_articulation();

        let mut body_ids: HashMap<&'static str, BodyId> = HashMap::new();
        let mut body_by_name: HashMap<&'static str, usize> = HashMap::new();
        let mut kps = Vec::with_capacity(DOFS);
        let mut armatures = Vec::with_capacity(DOFS);

        for spec in SHARPA_LINKS {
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
            if let Some(parent_name) = spec.parent {
                let parent_id = body_ids[parent_name];
                let j = b
                    .add_joint_revolute(parent_id, body, x_p, MTransform::IDENTITY, MVec3::Z)
                    .unwrap();
                if let Some([lo, hi]) = spec.limit {
                    b.set_joint_limits(j, &[lo], &[hi]).unwrap();
                }
                b.set_joint_armature(j, &[spec.armature]).unwrap();
                kps.push(spec.kp);
                armatures.push(spec.armature);
            } else {
                // Anchor palm slightly above the studio floor.
                let palm_pose = MTransform::from_translation(MVec3::new(0.0, 0.0, 0.04));
                b.add_joint_fixed(BodyId::NONE, body, palm_pose, MTransform::IDENTITY)
                    .unwrap();
            }
            body_ids.insert(spec.name, body);
            body_by_name.insert(spec.name, body.0 as usize);
        }

        // Attach finger-scale collision capsules/boxes for real finger-to-finger and
        // finger-to-palm self-collision (Molla capsules align along +Y, so rotate -90 deg Z to +X).
        let finger_mat = ContactMaterial {
            stiffness: 3_500.0,
            damping: 28.0,
            friction_stiffness: 350.0,
            ..Default::default()
        };
        // Palm collider box.
        let palm_shape = b
            .add_shape_box(
                body_ids["right_hand_C_MC"],
                MVec3::new(0.015, 0.036, 0.044),
                MTransform::from_translation(MVec3::new(-0.002, 0.002, 0.048)),
            )
            .unwrap();
        b.set_shape_contact_material(palm_shape, finger_mat).unwrap();

        let cap_x = MQuat::from_axis_angle(MVec3::Z, -std::f64::consts::FRAC_PI_2);
        let mut add_cap = |name: &str, center_x: Real, half_h: Real, radius: Real| {
            let sid = b
                .add_shape_capsule(
                    body_ids[name],
                    half_h,
                    radius,
                    MTransform::new(MVec3::new(center_x, 0.0, 0.0), cap_x),
                )
                .unwrap();
            b.set_shape_contact_material(sid, finger_mat).unwrap();
        };

        // Thumb phalanges.
        add_cap("right_thumb_MC", 0.033, 0.020, 0.013);
        add_cap("right_thumb_PP", 0.020, 0.012, 0.010);
        add_cap("right_thumb_DP", 0.012, 0.009, 0.0095);

        // Pinky metacarpal + 4 finger chains (PP, MP, DP).
        add_cap("right_pinky_MC", 0.0, 0.018, 0.011);
        for prefix in ["right_index", "right_middle", "right_ring", "right_pinky"] {
            add_cap(&format!("{prefix}_PP"), 0.024, 0.016, 0.0092);
            add_cap(&format!("{prefix}_MP"), 0.016, 0.010, 0.0082);
            add_cap(&format!("{prefix}_DP"), 0.012, 0.008, 0.0080);
        }

        // Adjacent-link exclusions matching `right_sharpa_wave.xml` <contact><exclude .../>.
        let mut excluded_pairs = HashSet::new();
        let exclude_names = [
            ("right_hand_C_MC", "right_thumb_MC"),
            ("right_thumb_MC", "right_thumb_PP"),
            ("right_thumb_PP", "right_thumb_DP"),
            ("right_hand_C_MC", "right_index_PP"),
            ("right_index_PP", "right_index_MP"),
            ("right_index_MP", "right_index_DP"),
            ("right_hand_C_MC", "right_middle_PP"),
            ("right_middle_PP", "right_middle_MP"),
            ("right_middle_MP", "right_middle_DP"),
            ("right_hand_C_MC", "right_ring_PP"),
            ("right_ring_PP", "right_ring_MP"),
            ("right_ring_MP", "right_ring_DP"),
            ("right_hand_C_MC", "right_pinky_MC"),
            ("right_hand_C_MC", "right_pinky_PP"),
            ("right_pinky_MC", "right_pinky_PP"),
            ("right_pinky_PP", "right_pinky_MP"),
            ("right_pinky_MP", "right_pinky_DP"),
        ];
        for (a_name, b_name) in exclude_names {
            let a = body_ids[a_name];
            let b_id = body_ids[b_name];
            excluded_pairs.insert((a, b_id));
            excluded_pairs.insert((b_id, a));
        }

        let model = b.build().unwrap();
        let mut state_a = model.state().unwrap();
        eval_fk(&model, &mut state_a).unwrap();
        let state_b = state_a.clone_host().unwrap();

        let mut control = model.control();
        {
            let mode = control.joint_target_mode.host_mut().unwrap();
            let kp = control.joint_target_kp.host_mut().unwrap();
            let kd = control.joint_target_kd.host_mut().unwrap();
            let max_f = control.joint_motor_max_force.host_mut().unwrap();
            for d in 0..DOFS {
                mode[d] = JointTargetMode::Position as u32;
                kp[d] = kps[d];
                // Critical-ish damping scaled with kp and armature for crisp finger tracking.
                kd[d] = (2.0 * 0.85 * (kps[d] * armatures[d].max(5e-4)).sqrt()).max(0.02);
                max_f[d] = 4.0;
            }
        }

        let mut ik_cfg = BatchIkConfig::realtime_rl();
        ik_cfg.max_iter = 24;
        ik_cfg.hjcd_sweeps = 2;
        ik_cfg.posture_weight = 0.04;

        let mut finger_ik = Vec::with_capacity(5);
        for &name in &FINGERTIP_NAMES {
            let b_idx = body_by_name[name];
            let solver = BatchIkSolver::new(&model, 0, b_idx)
                .unwrap()
                .with_config(ik_cfg.clone());
            finger_ik.push(solver);
        }

        let mut solver = FeatherstoneSolver::new().with_stable_motor_feedback(true);
        solver.regularized_friction = true;

        Self {
            model,
            state_a,
            state_b,
            control,
            pipeline: CollisionPipeline::default(),
            contacts: Contacts::with_capacity(128),
            excluded_pairs,
            solver,
            finger_ik,
            body_by_name,
            mode: DemoMode::AutoShowcase,
            gravity_comp: true,
            self_collision: true,
            paused: false,
            time_s: 0.0,
            accumulator: 0.0,
            last_ik_us: 0.0,
            last_phys_us: 0.0,
            last_ik_err_mm: 0.0,
            active_contacts: 0,
            contact_points_z: Vec::new(),
            orb_pos_z: MVec3::new(0.055, 0.005, 0.145),
            orb_visible: false,
            tip_targets_z: [None; 5],
        }
    }

    fn solve_finger_ik(&mut self, finger: usize, target_pos: MVec3) -> f64 {
        let mut target = IkTarget::position(target_pos);
        target.point_local = TIP_LOCAL_OFFSETS[finger];
        let q_state = self.state_a.joint_q.host().unwrap();
        let q0: Vec<Real> = self.finger_ik[finger]
            .chain
            .dof_indices
            .iter()
            .map(|&d| q_state[d])
            .collect();
        let res = self.finger_ik[finger]
            .solve_batch(&[target], &[q0])
            .unwrap();
        let target_pos_buf = self.control.joint_target_pos.host_mut().unwrap();
        for (&dof, &qv) in self.finger_ik[finger]
            .chain
            .dof_indices
            .iter()
            .zip(res[0].q.iter())
        {
            target_pos_buf[dof] = qv;
        }
        res[0].residual * 1e3
    }

    fn update_targets(&mut self) {
        let t = self.time_s;
        self.orb_visible = false;
        self.tip_targets_z = [None; 5];

        let effective_mode = match self.mode {
            DemoMode::AutoShowcase => {
                let phase = ((t / 4.0) as usize) % 4;
                match phase {
                    0 => DemoMode::PrecisionPinchIk,
                    1 => DemoMode::FiveFingerOrbIk,
                    2 => DemoMode::DexterityWave,
                    _ => DemoMode::SignCount,
                }
            }
            other => other,
        };

        let t_ik = Instant::now();
        let mut err_sum = 0.0;
        let mut err_count = 0usize;

        match effective_mode {
            DemoMode::PrecisionPinchIk => {
                // Moving pearl in front of palm; thumb + index pinch it via live IK while other fingers curl gracefully.
                let orb = MVec3::new(
                    0.055 + 0.012 * (t * 1.6).cos(),
                    0.024 + 0.014 * (t * 1.2).sin(),
                    0.148 + 0.014 * (t * 2.4).sin(),
                );
                self.orb_pos_z = orb;
                self.orb_visible = true;
                let gap = 0.011 + 0.007 * (t * 3.0).sin().abs();
                let thumb_tgt = orb + MVec3::new(0.0, 0.002, -gap);
                let index_tgt = orb + MVec3::new(0.0, -0.002, gap);
                self.tip_targets_z[0] = Some(thumb_tgt);
                self.tip_targets_z[1] = Some(index_tgt);

                // Relaxed curl on middle/ring/pinky.
                let q_t = self.control.joint_target_pos.host_mut().unwrap();
                // Middle (9..13), Ring (13..17), Pinky (17..22)
                for base in [9usize, 13usize] {
                    q_t[base] = 0.55;
                    q_t[base + 1] = 0.0;
                    q_t[base + 2] = 0.75;
                    q_t[base + 3] = 0.45;
                }
                q_t[17] = 0.10;
                q_t[18] = 0.65;
                q_t[19] = 0.0;
                q_t[20] = 0.80;
                q_t[21] = 0.50;

                err_sum += self.solve_finger_ik(0, thumb_tgt);
                err_sum += self.solve_finger_ik(1, index_tgt);
                err_count = 2;
            }
            DemoMode::FiveFingerOrbIk => {
                // All 5 fingertips run simultaneous IK to cradle & rotate an orb right above the palm!
                let orb = MVec3::new(
                    0.062 + 0.006 * (t * 1.4).cos(),
                    0.004 + 0.008 * (t * 1.1).sin(),
                    0.136 + 0.008 * (t * 1.8).sin(),
                );
                self.orb_pos_z = orb;
                self.orb_visible = true;
                let r = 0.026;
                let spin = 0.35 * (t * 2.2).sin();
                let offsets = [
                    MVec3::new(0.006, 0.022, -r * 0.75),                     // Thumb underneath/front
                    MVec3::new(-0.004, 0.024 + 0.006 * spin, r * 0.85),      // Index top-left
                    MVec3::new(-0.006, 0.004 + 0.006 * spin, r * 0.95),      // Middle top-center
                    MVec3::new(-0.004, -0.015 + 0.006 * spin, r * 0.82),     // Ring top-right
                    MVec3::new(0.004, -0.028 + 0.005 * spin, r * 0.55),      // Pinky side-right
                ];
                for f in 0..5 {
                    let tgt = orb + offsets[f];
                    self.tip_targets_z[f] = Some(tgt);
                    err_sum += self.solve_finger_ik(f, tgt);
                    err_count += 1;
                }
            }
            DemoMode::DexterityWave => {
                // Full 22-DOF traveling wave + finger splay + thumb opposition.
                let q_t = self.control.joint_target_pos.host_mut().unwrap();
                // Thumb (0..5)
                let th = 0.5 + 0.5 * (t * 2.4).sin();
                q_t[0] = 0.25 + 1.10 * th;
                q_t[1] = 0.28 * (t * 1.8).cos();
                q_t[2] = 0.15 + 0.75 * th;
                q_t[3] = 0.22 * (t * 2.4).sin();
                q_t[4] = 0.20 + 1.05 * th;

                // Index (5..9), Middle (9..13), Ring (13..17)
                let splay_dir = [1.0_f64, 0.15, -0.55];
                for (i, base) in [5usize, 9, 13].into_iter().enumerate() {
                    let w = 0.5 + 0.5 * (t * 3.0 - i as Real * 0.75).sin();
                    let splay = 0.28 * (t * 1.5).sin() * splay_dir[i];
                    q_t[base] = 1.25 * w;
                    q_t[base + 1] = splay;
                    q_t[base + 2] = 1.45 * w;
                    q_t[base + 3] = 1.15 * w;
                }
                // Pinky (17..22) with opposable CMC!
                let wp = 0.5 + 0.5 * (t * 3.0 - 2.25).sin();
                q_t[17] = 0.24 * wp;
                q_t[18] = 1.25 * wp;
                q_t[19] = -0.30 * (t * 1.5).sin();
                q_t[20] = 1.45 * wp;
                q_t[21] = 1.15 * wp;
            }
            DemoMode::SignCount => {
                // Smoothly cycles gestures: Open(5) -> Peace(2) -> Point(1) -> Fist(0) -> OK Pinch.
                let stage = ((t / 1.8) as usize) % 5;
                let curl = |active: bool| if active { 0.05 } else { 1.35 };
                let q_t = self.control.joint_target_pos.host_mut().unwrap();
                match stage {
                    0 => {
                        // Open hand with wide splay.
                        q_t.fill(0.05);
                        q_t[0] = 0.20;
                        q_t[6] = 0.28;
                        q_t[10] = 0.05;
                        q_t[14] = -0.18;
                        q_t[19] = -0.30;
                    }
                    1 => {
                        // Peace / Victory sign (Index + Middle extended & splayed, others curled).
                        q_t[0] = 1.25; q_t[1] = 0.15; q_t[2] = 0.85; q_t[3] = 0.0; q_t[4] = 1.1;
                        q_t[5] = 0.0;  q_t[6] = 0.28; q_t[7] = 0.05; q_t[8] = 0.05;
                        q_t[9] = 0.0;  q_t[10] = -0.22; q_t[11] = 0.05; q_t[12] = 0.05;
                        q_t[13] = 1.4; q_t[14] = 0.0; q_t[15] = 1.5; q_t[16] = 1.1;
                        q_t[17] = 0.22; q_t[18] = 1.4; q_t[19] = 0.0; q_t[20] = 1.5; q_t[21] = 1.1;
                    }
                    2 => {
                        // Index point.
                        q_t[0] = 1.15; q_t[1] = 0.1; q_t[2] = 0.7; q_t[3] = 0.0; q_t[4] = 0.9;
                        q_t[5] = 0.0; q_t[6] = 0.0; q_t[7] = 0.05; q_t[8] = 0.05;
                        for base in [9usize, 13] {
                            q_t[base] = curl(false); q_t[base + 1] = 0.0;
                            q_t[base + 2] = 1.5; q_t[base + 3] = 1.1;
                        }
                        q_t[17] = 0.2; q_t[18] = 1.4; q_t[19] = 0.0; q_t[20] = 1.5; q_t[21] = 1.1;
                    }
                    3 => {
                        // Tight power fist.
                        q_t[0] = 1.10; q_t[1] = 0.25; q_t[2] = 0.85; q_t[3] = 0.1; q_t[4] = 1.25;
                        for base in [5usize, 9, 13] {
                            q_t[base] = 1.42; q_t[base + 1] = 0.0;
                            q_t[base + 2] = 1.58; q_t[base + 3] = 1.25;
                        }
                        q_t[17] = 0.24; q_t[18] = 1.42; q_t[19] = 0.0; q_t[20] = 1.58; q_t[21] = 1.25;
                    }
                    _ => {
                        // OK sign via live Thumb+Index IK pinch + Middle/Ring/Pinky extended!
                        q_t[9] = 0.05; q_t[10] = 0.05; q_t[11] = 0.08; q_t[12] = 0.05;
                        q_t[13] = 0.08; q_t[14] = -0.12; q_t[15] = 0.12; q_t[16] = 0.08;
                        q_t[17] = 0.0; q_t[18] = 0.10; q_t[19] = -0.24; q_t[20] = 0.15; q_t[21] = 0.10;
                        let pinch = MVec3::new(0.058, 0.026, 0.145);
                        self.tip_targets_z[0] = Some(pinch);
                        self.tip_targets_z[1] = Some(pinch);
                        err_sum += self.solve_finger_ik(0, pinch);
                        err_sum += self.solve_finger_ik(1, pinch);
                        err_count = 2;
                    }
                }
            }
            DemoMode::AutoShowcase => unreachable!(),
        }

        self.last_ik_us = t_ik.elapsed().as_secs_f64() * 1e6;
        self.last_ik_err_mm = if err_count > 0 {
            err_sum / err_count as f64
        } else {
            0.0
        };
    }

    fn step_physics(&mut self, substeps: usize) {
        self.update_targets();
        let t0 = Instant::now();
        for _ in 0..substeps {
            if self.self_collision {
                let excluded = &self.excluded_pairs;
                let _ = self.pipeline.collide_filtered(
                    &self.model,
                    &self.state_a,
                    &mut self.contacts,
                    |a, b| a.zip(b).is_some_and(|pair| excluded.contains(&pair)),
                );
            } else {
                self.contacts.clear();
            }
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
        self.active_contacts = self.contacts.count as usize;
        self.contact_points_z.clear();
        if let Ok(pts) = self.contacts.point.host() {
            for &p in pts.iter().take(self.active_contacts.min(MAX_CONTACT_MARKERS)) {
                self.contact_points_z.push(p);
            }
        }
        self.last_phys_us = t0.elapsed().as_secs_f64() * 1e6 / substeps.max(1) as f64;
    }
}

#[derive(Resource)]
struct HandState {
    sim: SharpaSim,
    usd_root: Entity,
    bound: bool,
    body_map: Vec<(usize, Entity)>,
    /// Tactile elastomer fingertip pads attached to each `right_*_DP` body with captured USD local offset.
    elastomer_map: Vec<(usize, Entity, Transform)>,
}

#[derive(Component)]
struct OrbMarker;

#[derive(Component)]
struct TipTargetMarker(usize);

#[derive(Component)]
struct ContactMarker(usize);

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
            target: Vec3::new(0.02, 0.14, 0.0),
            yaw: 0.78,
            pitch: 0.28,
            distance: 0.42,
            min_dist: 0.14,
            max_dist: 1.5,
        },
        0.55,
    );

    let usd_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/machines/usd/sharpa_wave.usdz");
    info!("Loading Sharpa Wave USD: {}", usd_path.display());

    let usd_root = common::spawn_usd_stage(&mut commands, &mut scenes, &usd_path, Transform::IDENTITY)
        .expect("load sharpa_wave.usdz");

    // Floating manipulation orb.
    commands.spawn((
        OrbMarker,
        Mesh3d(meshes.add(Sphere::new(0.020))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.98, 0.72, 0.18),
            emissive: LinearRgba::new(0.6, 0.36, 0.05, 1.0),
            metallic: 0.75,
            perceptual_roughness: 0.18,
            ..default()
        })),
        Transform::IDENTITY,
        Visibility::Hidden,
    ));

    // 5 fingertip IK target markers.
    let tip_colors = [
        Color::srgb(1.0, 0.35, 0.35),
        Color::srgb(0.25, 0.92, 0.98),
        Color::srgb(0.35, 0.95, 0.48),
        Color::srgb(0.98, 0.78, 0.25),
        Color::srgb(0.85, 0.45, 1.0),
    ];
    for (i, col) in tip_colors.into_iter().enumerate() {
        commands.spawn((
            TipTargetMarker(i),
            Mesh3d(meshes.add(Sphere::new(0.0055))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: col,
                emissive: LinearRgba::from(col) * 1.6,
                ..default()
            })),
            Transform::IDENTITY,
            Visibility::Hidden,
        ));
    }

    // Contact point visualizers (glow red wherever fingers touch each other or palm).
    let contact_mesh = meshes.add(Sphere::new(0.0042));
    let contact_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.2, 0.15),
        emissive: LinearRgba::new(2.2, 0.35, 0.15, 1.0),
        ..default()
    });
    for i in 0..MAX_CONTACT_MARKERS {
        commands.spawn((
            ContactMarker(i),
            Mesh3d(contact_mesh.clone()),
            MeshMaterial3d(contact_mat.clone()),
            Transform::IDENTITY,
            Visibility::Hidden,
        ));
    }

    commands.init_resource::<HudTimer>();
    commands.insert_resource(HandState {
        sim: SharpaSim::new(),
        usd_root,
        bound: false,
        body_map: Vec::new(),
        elastomer_map: Vec::new(),
    });
}

fn bind_usd_links(world: &mut World) {
    let (usd_root, already_bound) = {
        let hs = world.resource::<HandState>();
        (hs.usd_root, hs.bound)
    };
    if already_bound {
        return;
    }
    let ready = world
        .get::<UsdSceneState>(usd_root)
        .is_some_and(|s| *s == UsdSceneState::Ready);
    if !ready {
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

    // Hide collision-only subtrees and bind each Sharpa link name to its Molla body index.
    let mut map = Vec::new();
    let mut dp_entities: HashMap<&'static str, (usize, Entity)> = HashMap::new();
    let mut elastomer_entities: Vec<(&'static str, Entity)> = Vec::new();
    let body_by_name = world.resource::<HandState>().sim.body_by_name.clone();
    let elastomer_parents: [(&str, &str); 5] = [
        ("right_thumb_elastomer", "right_thumb_DP"),
        ("right_index_elastomer", "right_index_DP"),
        ("right_middle_elastomer", "right_middle_DP"),
        ("right_ring_elastomer", "right_ring_DP"),
        ("right_pinky_elastomer", "right_pinky_DP"),
    ];
    for (path, entity) in &prims {
        if path.contains("/collisions") || path.contains("collision") {
            if let Ok(mut em) = world.get_entity_mut(*entity) {
                em.insert(Visibility::Hidden);
            }
            continue;
        }
        if path.contains("/visuals") || path.contains("/joints") {
            continue;
        }
        if let Some(leaf) = path.rsplit('/').next() {
            if let Some(&body_idx) = body_by_name.get(leaf) {
                map.push((body_idx, *entity));
                for &tip in &FINGERTIP_NAMES {
                    if leaf == tip {
                        dp_entities.insert(tip, (body_idx, *entity));
                    }
                }
            } else if let Some(&(_, dp_name)) = elastomer_parents.iter().find(|&&(el, _)| el == leaf) {
                elastomer_entities.push((dp_name, *entity));
            }
        }
    }

    // Capture exact rest-pose transform of each elastomer pad relative to its DP link.
    let mut elastomer_map = Vec::new();
    for (dp_name, el_entity) in elastomer_entities {
        if let Some(&(dp_body_idx, dp_entity)) = dp_entities.get(dp_name) {
            let dp_tf = world.get::<Transform>(dp_entity).copied().unwrap_or_default();
            let el_tf = world.get::<Transform>(el_entity).copied().unwrap_or_default();
            let inv_rot = dp_tf.rotation.inverse();
            let rel = Transform {
                translation: inv_rot * (el_tf.translation - dp_tf.translation),
                rotation: (inv_rot * el_tf.rotation).normalize(),
                scale: el_tf.scale,
            };
            elastomer_map.push((dp_body_idx, el_entity, rel));
        }
    }

    info!(
        "Bound {}/{} Sharpa Wave USD links + {} fingertip elastomer pads to Molla 22-DOF Featherstone",
        map.len(),
        SHARPA_LINKS.len(),
        elastomer_map.len()
    );
    let mut hs = world.resource_mut::<HandState>();
    hs.body_map = map;
    hs.elastomer_map = elastomer_map;
    hs.bound = true;
}

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut hs: ResMut<HandState>) {
    if keys.just_pressed(KeyCode::Digit1) {
        hs.sim.mode = DemoMode::AutoShowcase;
    }
    if keys.just_pressed(KeyCode::Digit2) {
        hs.sim.mode = DemoMode::PrecisionPinchIk;
    }
    if keys.just_pressed(KeyCode::Digit3) {
        hs.sim.mode = DemoMode::FiveFingerOrbIk;
    }
    if keys.just_pressed(KeyCode::Digit4) {
        hs.sim.mode = DemoMode::DexterityWave;
    }
    if keys.just_pressed(KeyCode::Digit5) {
        hs.sim.mode = DemoMode::SignCount;
    }
    if keys.just_pressed(KeyCode::KeyG) {
        hs.sim.gravity_comp = !hs.sim.gravity_comp;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        hs.sim.self_collision = !hs.sim.self_collision;
    }
    if keys.just_pressed(KeyCode::Space) {
        hs.sim.paused = !hs.sim.paused;
    }
}

fn step_and_sync(
    time: Res<Time>,
    mut hs: ResMut<HandState>,
    mut hud_timer: ResMut<HudTimer>,
    parents: Query<&ChildOf>,
    mut transforms: Query<
        &mut Transform,
        (
            Without<OrbMarker>,
            Without<TipTargetMarker>,
            Without<ContactMarker>,
        ),
    >,
    mut orb_q: Query<
        (&mut Transform, &mut Visibility),
        (With<OrbMarker>, Without<TipTargetMarker>, Without<ContactMarker>),
    >,
    mut tip_q: Query<
        (&TipTargetMarker, &mut Transform, &mut Visibility),
        (Without<OrbMarker>, Without<ContactMarker>),
    >,
    mut contact_q: Query<
        (&ContactMarker, &mut Transform, &mut Visibility),
        (Without<OrbMarker>, Without<TipTargetMarker>),
    >,
    mut windows: Query<&mut Window>,
) {
    if !hs.bound {
        return;
    }
    if !hs.sim.paused {
        hs.sim.accumulator += (time.delta_secs_f64()).min(0.05);
        let substeps = ((hs.sim.accumulator / SIM_DT) as usize).min(24);
        if substeps > 0 {
            hs.sim.accumulator -= substeps as Real * SIM_DT;
            hs.sim.step_physics(substeps);
        }
    }

    let body_q = hs.sim.state_a.body_q.host().unwrap();
    common::sync_molla_bodies_to_entities(
        body_q,
        &hs.body_map,
        Vec3::ZERO,
        &parents,
        &mut transforms,
    );
    for &(dp_body_idx, el_entity, rel) in &hs.elastomer_map {
        // Both `dp_entity` and `el_entity` share the same parent (`/right_sharpa_wave`),
        // so `el_local = dp_local * rel` matches the exact same parent frame cleanly.
        if let Some(&(_, dp_entity)) = hs.body_map.iter().find(|&&(b, _)| b == dp_body_idx)
            && let Ok(dp_local) = transforms.get(dp_entity).copied()
            && let Ok(mut el_tf) = transforms.get_mut(el_entity)
        {
            el_tf.translation = dp_local.translation + dp_local.rotation * rel.translation;
            el_tf.rotation = (dp_local.rotation * rel.rotation).normalize();
        }
    }

    // Update orb & fingertip IK markers.
    if let Ok((mut tf, mut vis)) = orb_q.single_mut() {
        if hs.sim.orb_visible {
            tf.translation = common::z_up_to_y_up_vec(hs.sim.orb_pos_z);
            *vis = Visibility::Visible;
        } else {
            *vis = Visibility::Hidden;
        }
    }
    for (marker, mut tf, mut vis) in &mut tip_q {
        if let Some(pos) = hs.sim.tip_targets_z[marker.0] {
            tf.translation = common::z_up_to_y_up_vec(pos);
            *vis = Visibility::Visible;
        } else {
            *vis = Visibility::Hidden;
        }
    }
    for (marker, mut tf, mut vis) in &mut contact_q {
        if let Some(&pos) = hs.sim.contact_points_z.get(marker.0) {
            tf.translation = common::z_up_to_y_up_vec(pos);
            *vis = Visibility::Visible;
        } else {
            *vis = Visibility::Hidden;
        }
    }

    // Update window title with live telemetry every 0.2s.
    hud_timer.0 += time.delta_secs();
    if hud_timer.0 >= 0.2 {
        hud_timer.0 = 0.0;
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "Sharpa Wave 22-DOF | {} | Contacts:{} ({}) | 22-DOF {:.0}us | 5-IK {:.0}us | Grav:{} [1..5 C G WASD/Drag]",
                hs.sim.mode.label(),
                hs.sim.active_contacts,
                if hs.sim.self_collision { "ON" } else { "OFF" },
                hs.sim.last_phys_us,
                hs.sim.last_ik_us,
                if hs.sim.gravity_comp { "ON" } else { "OFF" },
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
                        title: "Molla + usd_bevy | Sharpa Wave 22-DOF Dexterous Hand".into(),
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
