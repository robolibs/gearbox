//! Husky A200 arm rigs and bin transporters work across the orchard.
//! Batch IK runs on Vulkan; the primary Kinova Gen3 uses a lift and an FEM suction cup.
//! Press `[M]` in the interactive demo to switch between the FEM and compliant rim models.

mod arm_motion;
mod fleet_layout;
mod hud_overlay;
mod husky_drive;
mod orchard_contact;
mod orchard_tree;
mod orchard_wind;

use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::sync::mpsc::{SyncSender, sync_channel};
use std::time::Duration;

use arm_motion::{ArmCollision, FieldHusky, IK_PERIOD, JointPose, drive_joints};
use bevy::app::PluginGroupBuilder;
use bevy::asset::RenderAssetUsages;
use bevy::camera::RenderTarget;
use bevy::input::mouse::MouseWheel;
use bevy::light::NotShadowCaster;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::gpu_readback::{Readback, ReadbackComplete};
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
use bevy::render::renderer::{RenderDevice, RenderQueue};
use bevy::render::{GpuResourceAppExt, Render, RenderApp, RenderPlugin, RenderSystems};
use bevy::time::TimeUpdateStrategy;
use bevy_biomes::{AmbientWind, Biomes, BiomesPlugin, Climate, Covers, Land, MoteBudget};
use bevy_weather::{WeatherPlugin, WeatherSettings};
use fleet_layout::{FIELD_HUSKYS, FieldTransport};
use gearbox_fields::{
    CoverBackdrop, CoverHeights, CoverSurfaceMesh, CoverTerrain, CoverWind, FieldsPlugin,
    HeightGrid, HeightSource, WheelContact, WheelContacts,
};
use hud_overlay::{CornerCaption, draw_corner_caption};
use mara::ui::modules::bevy::{BevyViewportRenderer, BevyViewportTexture, ChaseCamera};
use molla_core::{BodyId, WorldId};
use molla_math::{
    Mat3, Quat as MQuat, Real, SpatialVector, Transform as MTransform, Vec3 as MVec3,
};
use molla_sim::{
    BodyParams, Contacts, Control, JointTargetMode, Model, ModelBuilder, State,
    eval_body_velocities, eval_fk,
};
use molla_solvers::{
    BatchIkConfig, BatchIkSolver, CompliantSuctionConfig, CompliantSuctionCup, FeatherstoneSolver,
    FemSuctionConfig, FemSuctionCup, IkSphereObstacle, IkTarget, RimNodeStatus, Solver,
    StemAbscissionConfig, StemAbscissionJoint, SuctionTargetSurface, VacuumPumpConfig,
    VacuumReading, apply_gravity_compensation, ellipsoid_inertia,
};
use orchard_tree::{
    APPLE_STEM_MESH_LENGTH, AppleAssetLibrary, AppleSpecimen, BranchAppleMount, DynamicAppleTree,
    FruitMount, SceneCollider, apple_specimen_params, build_apple_asset_library,
    build_bellows_cup_mesh, build_crate_wood_material, build_curved_hose_mesh,
    build_fiber_bark_mesh, build_orchard_tree_template, load_binary_stl_mesh,
    load_foliage_materials, z_up_to_y_up_mvec, z_up_to_y_up_transform, z_up_to_y_up_vec,
};
use orchard_wind::{OrchardWindPlugin, WindFoliage, wind_material};
use usd_bevy::{UsdPlugin, UsdPrimRef, UsdScene, UsdSceneRoot};

const DOFS: usize = 8; // 1 prismatic vertical Z-lift column + 7 Kinova Gen3 revolute joints
const SIM_DT: Real = 1.0 / 240.0;
const HOME_Q: [Real; DOFS] = [0.22, 0.0, -0.35, 0.0, 1.85, 0.0, 0.07, 0.0];
const MAX_JOINT_VEL: [Real; DOFS] = [0.24, 1.05, 0.90, 0.95, 0.95, 1.15, 1.15, 1.25];
const ARM_BASE_Z: Real = 0.54; // Top of fixed Z-lift outer mast on Husky #1 (stroke +0.00..+0.68 m -> z=0.54..1.22 m)
const LIFT_MAX_STROKE: Real = 0.68;
const TREE_BASE_YUP: [Real; 3] = [1.08, 0.0, 0.0];
const CRATE_CENTER: [Real; 3] = [-0.74, -0.18, 0.388];
const HUSKY_ARM_POS: Vec3 = Vec3::new(0.0, 0.0, -0.10);
const HUSKY_DOCK_X: f32 = -0.75;
const BIN_LOCAL_X: f64 = 0.0;
const HUSKY_DOCK_Z: f32 = 0.18;
const HUSKY_STAGE_Z: f32 = -2.65;
const HUSKY_EXIT_Z: f32 = 5.40;
const HUSKY_WHEEL_RADIUS: f64 = 0.1651;
const HUSKY_WHEEL_INERTIA: f64 = 0.04411;
const HUSKY_TRACK_HALF: f32 = 0.2854;
const HUSKY_WHEELBASE_HALF: f32 = 0.256;
const COLLAR_OFFSET_Z: Real = 0.068;
const CUP_HEIGHT: Real = 0.038;
const CUP_LIP_RADIUS: Real = 0.022;
const TCP_OFFSET_Z: Real = COLLAR_OFFSET_Z + CUP_HEIGHT;
const MAX_RIM_MARKERS: usize = 24;

struct FlatGroundHeight;
impl HeightSource for FlatGroundHeight {
    fn height(&self, _x: f32, _z: f32) -> f32 {
        0.0
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
enum JointKind {
    Fixed,
    PrismaticZ,
    RevoluteZ,
}

struct LinkSpec {
    stl: Option<&'static str>,
    dark_finish: bool,
    parent: Option<usize>,
    pos: [Real; 3],
    quat_wxyz: [Real; 4],
    mass: Real,
    com: [Real; 3],
    diag_inertia: [Real; 3],
    joint: JointKind,
    limit: [Real; 2],
}

const SQRT_HALF: Real = std::f64::consts::FRAC_1_SQRT_2;

// 8-DOF Husky Mobile Manipulator: Prismatic Z-Axis Lift Column + Official Kinova Gen3 7-DOF with Vision Wrist.
const GEN3_SPECS: &[LinkSpec] = &[
    LinkSpec {
        stl: Some("base_link.STL"),
        dark_finish: true,
        parent: None,
        pos: [0.0, 0.0, ARM_BASE_Z],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        mass: 5.5,
        com: [0.0, 0.0, -0.05],
        diag_inertia: [0.045, 0.045, 0.020],
        joint: JointKind::PrismaticZ,
        limit: [0.0, LIFT_MAX_STROKE],
    },
    LinkSpec {
        stl: Some("shoulder_link.STL"),
        dark_finish: false,
        parent: Some(0),
        pos: [0.0, 0.0, 0.15643],
        quat_wxyz: [0.0, 1.0, 0.0, 0.0],
        mass: 1.3773,
        com: [-0.000023, -0.010364, -0.07336],
        diag_inertia: [0.00457, 0.004831, 0.001409],
        joint: JointKind::RevoluteZ,
        limit: [-6.2832, 6.2832],
    },
    LinkSpec {
        stl: Some("half_arm_1_link.STL"),
        dark_finish: false,
        parent: Some(1),
        pos: [0.0, 0.005375, -0.12838],
        quat_wxyz: [SQRT_HALF, SQRT_HALF, 0.0, 0.0],
        mass: 1.1636,
        com: [-0.000044, -0.09958, -0.013278],
        diag_inertia: [0.011088, 0.001072, 0.011255],
        joint: JointKind::RevoluteZ,
        limit: [-2.24, 2.24],
    },
    LinkSpec {
        stl: Some("half_arm_2_link.STL"),
        dark_finish: true,
        parent: Some(2),
        pos: [0.0, -0.21038, -0.006375],
        quat_wxyz: [SQRT_HALF, -SQRT_HALF, 0.0, 0.0],
        mass: 1.1636,
        com: [-0.000044, -0.006641, -0.117892],
        diag_inertia: [0.010932, 0.011127, 0.001043],
        joint: JointKind::RevoluteZ,
        limit: [-6.2832, 6.2832],
    },
    LinkSpec {
        stl: Some("forearm_link.STL"),
        dark_finish: false,
        parent: Some(3),
        pos: [0.0, 0.006375, -0.21038],
        quat_wxyz: [SQRT_HALF, SQRT_HALF, 0.0, 0.0],
        mass: 0.9302,
        com: [-0.000018, -0.075478, -0.015006],
        diag_inertia: [0.008147, 0.000631, 0.008316],
        joint: JointKind::RevoluteZ,
        limit: [-2.57, 2.57],
    },
    LinkSpec {
        stl: Some("spherical_wrist_1_link.STL"),
        dark_finish: true,
        parent: Some(4),
        pos: [0.0, -0.20843, -0.006375],
        quat_wxyz: [SQRT_HALF, -SQRT_HALF, 0.0, 0.0],
        mass: 0.6781,
        com: [0.000001, -0.009432, -0.063883],
        diag_inertia: [0.001596, 0.001607, 0.000399],
        joint: JointKind::RevoluteZ,
        limit: [-6.2832, 6.2832],
    },
    LinkSpec {
        stl: Some("spherical_wrist_2_link.STL"),
        dark_finish: false,
        parent: Some(5),
        pos: [0.0, 0.00017505, -0.10593],
        quat_wxyz: [SQRT_HALF, SQRT_HALF, 0.0, 0.0],
        mass: 0.6781,
        com: [0.000001, -0.045483, -0.00965],
        diag_inertia: [0.001641, 0.00041, 0.001641],
        joint: JointKind::RevoluteZ,
        limit: [-2.09, 2.09],
    },
    LinkSpec {
        stl: Some("bracelet_with_vision_link.STL"),
        dark_finish: true,
        parent: Some(6),
        pos: [0.0, -0.10593, -0.00017505],
        quat_wxyz: [SQRT_HALF, -SQRT_HALF, 0.0, 0.0],
        mass: 0.50,
        com: [0.000281, 0.011402, -0.029798],
        diag_inertia: [0.000587, 0.000369, 0.000609],
        joint: JointKind::RevoluteZ,
        limit: [-6.2832, 6.2832],
    },
    LinkSpec {
        stl: None,
        dark_finish: true,
        parent: Some(7),
        pos: [0.0, 0.0, -0.061525],
        quat_wxyz: [0.0, 1.0, 0.0, 0.0],
        mass: 0.35,
        com: [0.0, 0.0, 0.04],
        diag_inertia: [0.0004, 0.0004, 0.0003],
        joint: JointKind::Fixed,
        limit: [0.0, 0.0],
    },
];

#[derive(Copy, Clone, Eq, PartialEq)]
enum CupTier {
    TierAFastRim,
    TierBFemRubber,
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
enum HarvestStage {
    DriveToApple,
    RepositionForRetry,
    Approach,
    Seal,
    TwistPull,
    Carry,
    Place,
    Release,
    HoldFruit,
    AbortRetract,
    WaitForShuttle,
    FirstTreeBlocked,
    OrchardComplete,
}

const VACUUM_LOCK_KPA: Real = -35.0;
const VACUUM_LOST_KPA: Real = -20.0;
const FINAL_APPROACH: Real = 0.030;
const TOUCHDOWN_LIMIT: Real = 0.004;
const CREEP_DURATION: Real = 1.5 * (FINAL_APPROACH + TOUCHDOWN_LIMIT) / 0.015;
const EXIT_DISTANCE: Real = 0.18;
const EXIT_DURATION: Real = 1.65;
const BIN_FLOOR_TOP: Real = 0.022;
const PLACE_GAP: Real = 0.008;
const MAX_VENT_GAP: Real = 0.016;
const MAX_VENT_SPEED: Real = 0.045;

fn pile_support(x: Real, y: Real, fruit_radius: Real, fruit: MVec3, radius: Real) -> Option<Real> {
    let reach = 0.99 * (fruit_radius + radius);
    let dz2 = reach * reach - (x - fruit.x).powi(2) - (y - fruit.y).powi(2);
    (dz2 > 0.0).then(|| fruit.z + dz2.sqrt())
}

fn smoothstep(t: Real) -> Real {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn silicone_normal_impulse(
    compression: Real,
    separating_speed: Real,
    mass: Real,
    dt: Real,
) -> Real {
    let k = 64_000.0;
    let c = 48.0;
    (dt * (k * compression - (c + dt * k) * separating_speed) / (1.0 + dt * (c + dt * k) / mass))
        .max(0.0)
}

#[derive(Clone, Copy)]
struct StemOrbit {
    pivot: MVec3,
    axis: MVec3,
    tcp: MTransform,
}

impl StemOrbit {
    fn pose(self, anchor: MVec3, angle: Real) -> MTransform {
        let turn = MQuat::from_axis_angle(self.axis, angle);
        MTransform::new(
            anchor + turn * (self.tcp.position - self.pivot),
            turn * self.tcp.rotation,
        )
    }
}

#[cfg(test)]
mod harvest_tests {
    use super::*;

    #[test]
    fn stem_orbit_moves_cup_without_moving_fruit_attachment() {
        let axis = MVec3::new(0.1, -0.07, 1.0).normalize();
        let pivot = MVec3::new(0.5, 0.3, 1.25);
        let stem_top = pivot - 0.012 * axis;
        let orbit = StemOrbit {
            pivot,
            axis,
            tcp: MTransform::new(pivot - MVec3::new(0.035, 0.0, 0.041), MQuat::IDENTITY),
        };
        let fixed_in_cup = stem_top - orbit.tcp.position;
        let pose = orbit.pose(pivot, 0.48);
        assert!(pose.position.distance(orbit.tcp.position) > 0.01);
        assert!(pose.transform_point(fixed_in_cup).distance(stem_top) < 1e-10);
    }

    #[test]
    fn silicone_contact_cannot_pull_the_fruit() {
        assert_eq!(silicone_normal_impulse(-0.002, 0.2, 0.16, SIM_DT), 0.0);
        let compressed = silicone_normal_impulse(0.002, 0.0, 0.16, SIM_DT);
        assert!(compressed > 0.0);
        assert!(silicone_normal_impulse(0.002, -0.2, 0.16, SIM_DT) > compressed);
    }

    #[test]
    fn placement_uses_the_crown_and_ignores_fruit_outside_the_descent_column() {
        let fruit = MVec3::new(0.0, 0.0, 0.14);
        let crest = pile_support(0.0, 0.0, 0.04, fruit, 0.04).unwrap();
        assert!((crest - 0.2192).abs() < 1e-10);
        assert!(pile_support(0.04, 0.03, 0.04, fruit, 0.04).unwrap() < crest);
        assert!(pile_support(0.081, 0.0, 0.04, fruit, 0.04).is_none());
    }
}

use husky_drive::HuskyDrive;

/// Free physics apple resting & rolling inside one of the moving Husky harvest bins.
struct CrateApple {
    pose: MTransform,
    qd: SpatialVector,
    specimen: AppleSpecimen,
    inv_inertia_local: Mat3,
    bin_idx: usize,
}

#[derive(Copy, Clone, Eq, PartialEq)]
enum HarvestStrategy {
    TwistBendPull,
    StraightPull,
}

struct TreeApple {
    mount: BranchAppleMount,
    anchor: MVec3,
    pose: MTransform,
    qd: SpatialVector,
    specimen: AppleSpecimen,
    inv_inertia_local: Mat3,
    stem: StemAbscissionJoint,
    harvested: bool,
}

impl TreeApple {
    fn sync_mount(&mut self, mount: FruitMount, twist_axis: Option<MVec3>) {
        self.anchor = mount.anchor;
        if self.stem.attached {
            self.stem.branch_anchor = mount.socket();
            self.stem.rest_rotation = mount
                .fruit_pose(self.stem.fruit_attach_local.z, self.specimen.yaw as Real)
                .rotation;
            self.stem.stem_axis_world = twist_axis.unwrap_or(mount.stem_axis);
        }
    }

    fn stem_axis(&self) -> MVec3 {
        let top = self.pose.transform_point(self.stem.fruit_attach_local);
        let stem = self.anchor - top;
        if stem.length_squared() > 0.004f64.powi(2) && stem.dot(self.stem.stem_axis_world) > 0.0 {
            stem.normalize()
        } else {
            self.stem.stem_axis_world
        }
    }

    fn render_stem(&self) -> Transform {
        let socket = self.stem.fruit_attach_local;
        let tip = if self.stem.attached {
            self.pose.rotation.conjugate() * (self.anchor - self.pose.position)
        } else {
            socket + MVec3::new(0.002, 0.0, 0.014)
        };
        stem_transform(socket, tip)
    }
}

struct AppleHarvestSim {
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    contacts: Contacts,
    solver: FeatherstoneSolver,
    ik: BatchIkSolver,
    arm_collision: ArmCollision,
    field_huskys: Vec<FieldHusky>,
    field_transports: Vec<FieldTransport>,
    ik_goal: JointPose,
    ik_batches: u64,
    ik_failed: u64,
    command_limited: u64,
    servo_limited: u64,
    min_arm_gap: Real,
    tool_body: usize,
    tree: DynamicAppleTree,
    apples: Vec<TreeApple>,
    canopy_apples: Vec<TreeApple>,
    crate_apples: Vec<CrateApple>,
    shuttles: [HuskyDrive; 2],
    active_shuttle: usize,
    shuttle_swap_started: bool,
    husky1_drive: HuskyDrive,
    demo_high_pick_done: bool,
    first_tree_delivered: u8,
    retry_start_z: Real,
    failed_attempts: Vec<u8>,
    cmd_q: [Real; DOFS],
    cmd_qd: [Real; DOFS],
    active_apple: usize,
    stage: HarvestStage,
    stage_t: f64,
    stage_start_p: MVec3,
    stage_start_r: MQuat,
    stem_orbit: Option<StemOrbit>,
    exit_dir: MVec3,
    placement_target: MVec3,
    placement_ready_s: Real,
    largest_vent_gap: Real,
    cup_macro: Option<(f32, f32)>,
    rim_flex_mm: Real,
    wood_caps_zup: Vec<(u64, MVec3, MVec3, Real)>,
    stem_reaction: MVec3,
    tier_a: CompliantSuctionCup,
    tier_b: FemSuctionCup,
    active_tier: CupTier,
    strategy: HarvestStrategy,
    pump_override: bool,
    leak_test_mode: bool,
    demo_leak_done: bool,
    demo_record: bool,
    demo_t: f64,
    video_t: f64,
    pause_inspect_state: u8, // 0 = pending, 1 = paused macro inspection active, 2 = completed
    pause_inspect_t: f64,
    macro_clear_yaw: f32,
    macro_clear_pitch: f32,
    macro_occluders: usize,
    inspection_occluders: Option<usize>,
    show_rim_dots: bool,
    paused: bool,
    step_count: u64,
    accumulator: f64,
    last_vacuum: VacuumReading,
    last_suction_n: Real,
    last_bruise_kpa: Real,
    last_rim_nodes: Vec<RimNodeStatus>,
    pressure_lost_s: f64,
    pressure_confirmed_carry: bool,
    harvested_count: u32,
    harvested_trees: u64,
}

impl AppleHarvestSim {
    fn new(tree: DynamicAppleTree) -> Self {
        let mut b = ModelBuilder::new();
        b.set_world_gravity(WorldId(0), MVec3::new(0.0, 0.0, -9.81));
        b.begin_articulation();
        let mut body_ids = [BodyId::NONE; 9];
        for (idx, spec) in GEN3_SPECS.iter().enumerate() {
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
            match spec.joint {
                JointKind::PrismaticZ => {
                    let j = b
                        .add_joint_prismatic(parent, body, x_p, MTransform::IDENTITY, MVec3::Z)
                        .unwrap();
                    b.set_joint_limits(j, &[spec.limit[0]], &[spec.limit[1]])
                        .unwrap();
                    b.set_joint_armature(j, &[2.5]).unwrap();
                }
                JointKind::RevoluteZ => {
                    let j = b
                        .add_joint_revolute(parent, body, x_p, MTransform::IDENTITY, MVec3::Z)
                        .unwrap();
                    b.set_joint_limits(j, &[spec.limit[0]], &[spec.limit[1]])
                        .unwrap();
                    b.set_joint_armature(j, &[0.10]).unwrap();
                }
                JointKind::Fixed => {
                    b.add_joint_fixed(parent, body, x_p, MTransform::IDENTITY)
                        .unwrap();
                }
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
                if d == 0 {
                    kp[d] = 2600.0;
                    kd[d] = 240.0;
                } else {
                    kp[d] = if d < 5 { 420.0 } else { 260.0 };
                    kd[d] = if d < 5 { 38.0 } else { 22.0 };
                }
            }
        }

        let tool_body = body_ids[8].index();
        let ik = BatchIkSolver::new_gpu(tree.engine(), &model, 0, tool_body)
            .expect("initialize Molla GPU batch IK")
            .with_config(BatchIkConfig {
                sphere_weight: 6.0,
                ..BatchIkConfig::realtime_rl()
            });
        let arm_collision = ArmCollision::from_cad(&gen3_dir());
        let field_huskys = FieldHusky::stations(tree.front_row_x());
        let field_transports = FieldTransport::routes(tree.front_row_x());
        let home_gap = arm_collision.clearance(&arm_motion::fk(&HOME_Q), 0.05);
        println!(
            "FLEET_IK backend=Vulkan batched_arms={} total_huskys={} transporters={} cadence_hz={} home_clearance_mm={:.1}",
            field_huskys.len() + 1,
            field_huskys.len() + field_transports.len() + 3,
            field_transports.len() + 2,
            240 / IK_PERIOD,
            home_gap * 1000.0
        );

        let tool_tf = state_a.body_q.host().unwrap()[tool_body];
        let collar_tf = MTransform::new(
            tool_tf.position + tool_tf.rotation * MVec3::new(0.0, 0.0, COLLAR_OFFSET_Z),
            tool_tf.rotation,
        );

        let strong_pump = VacuumPumpConfig {
            min_pressure_pa: 13_325.0, // -88 kPa industrial Venturi vacuum
            pump_flow_m3_s: 8.5e-4,    // 51 L/min fast evacuation
            ..Default::default()
        };
        let tier_a = CompliantSuctionCup::new(CompliantSuctionConfig {
            lip_radius_m: CUP_LIP_RADIUS,
            rim_samples: MAX_RIM_MARKERS,
            lip_friction: 1.35,
            pump: strong_pump,
            ..Default::default()
        });
        let tier_b = FemSuctionCup::new(
            FemSuctionConfig {
                collar_radius_m: 0.0095,
                lip_radius_m: CUP_LIP_RADIUS,
                height_m: CUP_HEIGHT,
                collar_thickness_m: 0.0046,
                lip_thickness_m: 0.0032,
                rings: 7,
                segments: 20,
                youngs_modulus_pa: 11.0e6,
                poisson_ratio: 0.43,
                viscosity_pa_s: 85.0,
                vbd_iterations: 24,
                friction: 1.35,
                rim_seal_gap_m: 0.0045,
                pump: strong_pump,
                ..Default::default()
            },
            collar_tf,
        )
        .unwrap();

        let apples: Vec<TreeApple> = tree
            .harvest_mounts
            .iter()
            .enumerate()
            .map(|(idx, &mount)| {
                let grown = tree.fruit_mount(mount);
                let anchor = grown.anchor;
                let seed = idx + 1 + if tree.tree_index(mount) == 1 { 5 } else { 0 };
                let mut specimen = apple_specimen_params(seed, anchor.z);
                // Keep harvestable fruit within comfortable suction-cup grip diameter (6.6..8.4 cm).
                specimen.semi_axes[0] = specimen.semi_axes[0].clamp(0.033, 0.042);
                specimen.semi_axes[1] = specimen.semi_axes[1].clamp(0.033, 0.042);
                specimen.semi_axes[2] = specimen.semi_axes[2].clamp(0.035, 0.045);
                let semi_v = MVec3::from_array(specimen.semi_axes);
                let inv_inertia_local = ellipsoid_inertia(specimen.mass, semi_v).inverse();
                let socket_z = 0.86 * specimen.semi_axes[2];
                let pose = grown.fruit_pose(socket_z, specimen.yaw as Real);
                let mut stem_cfg = StemAbscissionConfig::apple();
                // Ripe orchard abscission layer: strong against pulling, detaches cleanly on gentle twist-roll.
                stem_cfg.axial_stiffness = 420.0;
                stem_cfg.axial_damping = 10.0;
                stem_cfg.max_axial_force_n = 26.0;
                stem_cfg.max_bend_torque_nm = 0.33;
                stem_cfg.max_twist_torque_nm = 0.11;
                let mut stem = StemAbscissionJoint::new(
                    stem_cfg,
                    grown.socket(),
                    MVec3::Z * socket_z,
                    pose.rotation,
                );
                stem.stem_axis_world = grown.stem_axis;
                TreeApple {
                    mount,
                    anchor,
                    pose,
                    qd: SpatialVector::ZERO,
                    specimen,
                    inv_inertia_local,
                    stem,
                    harvested: false,
                }
            })
            .collect();

        // Dynamic physics canopy apples hanging on live breakable stems across the orchard trees.
        let canopy_apples: Vec<TreeApple> = tree
            .canopy_mounts
            .iter()
            .enumerate()
            .map(|(idx, &mount)| {
                let grown = tree.fruit_mount(mount);
                let anchor = grown.anchor;
                let specimen = apple_specimen_params(100 + idx, anchor.z);
                let semi_v = MVec3::from_array(specimen.semi_axes);
                let inv_inertia_local = ellipsoid_inertia(specimen.mass, semi_v).inverse();
                let socket_z = 0.86 * specimen.semi_axes[2];
                let pose = grown.fruit_pose(socket_z, specimen.yaw as Real);
                let mut canopy_stem = StemAbscissionConfig::apple();
                canopy_stem.axial_stiffness = 220.0;
                canopy_stem.axial_damping = 14.0;
                canopy_stem.bend_stiffness = 0.25;
                canopy_stem.bend_damping = 0.03;
                canopy_stem.twist_stiffness = 0.25;
                canopy_stem.twist_damping = 0.03;
                canopy_stem.max_axial_force_n = 80.0;
                canopy_stem.max_bend_torque_nm = 2.0;
                canopy_stem.max_twist_torque_nm = 2.0;
                let mut stem = StemAbscissionJoint::new(
                    canopy_stem,
                    grown.socket(),
                    MVec3::Z * socket_z,
                    pose.rotation,
                );
                stem.stem_axis_world = grown.stem_axis;
                TreeApple {
                    mount,
                    anchor,
                    pose,
                    qd: SpatialVector::ZERO,
                    specimen,
                    inv_inertia_local,
                    stem,
                    harvested: false,
                }
            })
            .collect();

        // Three real 4-wheel torque-driven Clearpath Husky A200 UGVs:
        // Husky #1 (8-DOF harvester), Shuttle #0 (docked almost-full bin), Shuttle #1 (staged empty bin).
        let husky1_drive = HuskyDrive::new(0.0, 0.0, 0.46, 24.0);
        let shuttles = [
            HuskyDrive::new(HUSKY_DOCK_X as f64, HUSKY_DOCK_Z as f64, 0.72, 16.0),
            HuskyDrive::new(HUSKY_DOCK_X as f64, HUSKY_STAGE_Z as f64, 0.68, 9.0),
        ];

        let bin0 = shuttles[0].bin_center_zup();
        let mut initial_slots = Vec::new();
        for (layer, (nx, ny, height)) in [(5, 5, 0.060), (4, 5, 0.130), (3, 4, 0.195)]
            .into_iter()
            .enumerate()
        {
            for iy in 0..ny {
                for ix in 0..nx {
                    if layer == 2 && (ix, iy) == (2, 2) {
                        continue;
                    }
                    let k = initial_slots.len();
                    let x = (ix as Real - (nx - 1) as Real * 0.5) * 0.080
                        + 0.002 * (k as Real * 4.7).sin();
                    let y = (iy as Real - (ny - 1) as Real * 0.5) * 0.086
                        + 0.002 * (k as Real * 2.1).cos();
                    initial_slots.push((x, y, height, (ix + 3 * iy + layer) % 6));
                }
            }
        }
        let mut crate_apples = Vec::with_capacity(initial_slots.len());
        for (k, &(dx, dy, dz, cultivar)) in initial_slots.iter().enumerate() {
            let mut spec = apple_specimen_params(900 + k * 7, 1.3);
            spec.variant = cultivar;
            spec.semi_axes[0] = spec.semi_axes[0].clamp(0.033, 0.040);
            spec.semi_axes[1] = spec.semi_axes[1].clamp(0.033, 0.040);
            spec.semi_axes[2] = spec.semi_axes[2].clamp(0.035, 0.042);
            let semi_v = MVec3::from_array(spec.semi_axes);
            let inv_inertia_local = ellipsoid_inertia(spec.mass, semi_v).inverse();
            let rot = (MQuat::from_axis_angle(MVec3::Z, spec.yaw as f64)
                * MQuat::from_axis_angle(MVec3::X, spec.tilt_x as f64)
                * MQuat::from_axis_angle(MVec3::Y, spec.tilt_y as f64))
            .normalize();
            crate_apples.push(CrateApple {
                pose: MTransform::new(bin0 + MVec3::new(dx, dy, dz), rot),
                qd: SpatialVector::ZERO,
                specimen: spec,
                inv_inertia_local,
                bin_idx: 0,
            });
        }

        let n_harvest_apples = apples.len();
        let first_tree_stock = apples
            .iter()
            .chain(&canopy_apples)
            .filter(|a| tree.tree_index(a.mount) == 0)
            .count();
        assert_eq!(
            first_tree_stock, 2,
            "first tree must contain exactly two apples"
        );
        println!("FIRST_TREE_STOCK apples={first_tree_stock}");
        Self {
            model,
            state_a,
            state_b,
            control,
            contacts: Contacts::with_capacity(0),
            solver: FeatherstoneSolver::new(),
            ik,
            arm_collision,
            field_huskys,
            field_transports,
            ik_goal: HOME_Q,
            ik_batches: 0,
            ik_failed: 0,
            command_limited: 0,
            servo_limited: 0,
            min_arm_gap: home_gap,
            tool_body,
            tree,
            apples,
            canopy_apples,
            crate_apples,
            shuttles,
            active_shuttle: 0,
            shuttle_swap_started: false,
            husky1_drive,
            demo_high_pick_done: false,
            first_tree_delivered: 0,
            retry_start_z: 0.0,
            failed_attempts: vec![0; n_harvest_apples],
            cmd_q: HOME_Q,
            cmd_qd: [0.0; DOFS],
            active_apple: 0,
            stage: HarvestStage::Approach,
            stage_t: 0.0,
            stage_start_p: tool_tf.position + tool_tf.rotation * MVec3::new(0.0, 0.0, TCP_OFFSET_Z),
            stage_start_r: tool_tf.rotation,
            tier_a,
            tier_b,
            active_tier: CupTier::TierBFemRubber,
            strategy: HarvestStrategy::TwistBendPull,
            pump_override: true,
            leak_test_mode: false,
            demo_leak_done: false,
            demo_record: false,
            demo_t: 0.0,
            video_t: 0.0,
            pause_inspect_state: 0,
            pause_inspect_t: 0.0,
            macro_clear_yaw: 2.15,
            macro_clear_pitch: 0.14,
            macro_occluders: 0,
            inspection_occluders: None,
            show_rim_dots: false,
            paused: false,
            step_count: 0,
            accumulator: 0.0,
            last_vacuum: VacuumReading::default(),
            last_suction_n: 0.0,
            last_bruise_kpa: 0.0,
            last_rim_nodes: Vec::new(),
            pressure_lost_s: 0.0,
            pressure_confirmed_carry: false,
            stem_orbit: None,
            exit_dir: MVec3::X,
            placement_target: MVec3::ZERO,
            placement_ready_s: 0.0,
            largest_vent_gap: 0.0,
            cup_macro: None,
            rim_flex_mm: 0.0,
            wood_caps_zup: Vec::new(),
            stem_reaction: MVec3::ZERO,
            harvested_count: 0,
            harvested_trees: 0,
        }
    }

    fn regrow_all_apples(&mut self) {
        self.active_apple = 0;
        self.first_tree_delivered = 0;
        self.failed_attempts.fill(0);
        self.stage = HarvestStage::Approach;
        self.stage_t = 0.0;
        let tcp = self.lip_pose();
        self.stage_start_p = tcp.position;
        self.stage_start_r = tcp.rotation;
        self.stem_orbit = None;
        for a in &mut self.apples {
            a.stem.reattach();
            let mount = self.tree.fruit_mount(a.mount);
            a.sync_mount(mount, None);
            a.pose = mount.fruit_pose(a.stem.fruit_attach_local.z, a.specimen.yaw as Real);
            a.qd = SpatialVector::ZERO;
            a.harvested = false;
        }
        self.tier_a.reset();
        let collar_tf = self.collar_pose();
        let _ = self.tier_b.reset_to_pose(collar_tf);
    }

    fn husky1_offset_zup(&self) -> MVec3 {
        self.husky1_drive.position_zup()
    }

    fn arm_frame(&self) -> MTransform {
        MTransform::new(self.husky1_offset_zup(), self.husky1_drive.attitude())
    }

    fn arm_body_pose_world(&self, idx: usize) -> MTransform {
        self.arm_frame()
            .compose(&self.state_a.body_q.host().unwrap()[idx])
    }

    fn tool_pose(&self) -> MTransform {
        self.arm_body_pose_world(self.tool_body)
    }

    fn tool_vel_world(&self) -> SpatialVector {
        let qd = self.state_a.body_qd.host().unwrap()[self.tool_body];
        let base_omega = self.husky1_drive.angular_velocity_zup();
        let r = self.tool_pose().position - self.husky1_offset_zup();
        let rot = self.arm_frame().rotation;
        SpatialVector::new(
            rot * qd.linear + self.husky1_drive.velocity_zup() + base_omega.cross(r),
            rot * qd.angular + base_omega,
        )
    }

    fn collar_pose(&self) -> MTransform {
        let h = self.tool_pose();
        MTransform::new(
            h.position + h.rotation * MVec3::new(0.0, 0.0, COLLAR_OFFSET_Z),
            h.rotation,
        )
    }

    fn lip_pose(&self) -> MTransform {
        let h = self.tool_pose();
        MTransform::new(
            h.position + h.rotation * MVec3::new(0.0, 0.0, TCP_OFFSET_Z),
            h.rotation,
        )
    }

    fn camera_arm_points(&self) -> [Vec3; 8] {
        std::array::from_fn(|i| z_up_to_y_up_vec(self.arm_body_pose_world(i + 1).position))
    }

    fn approach_obstacles(&self, frame: MTransform, intended: MVec3) -> Vec<IkSphereObstacle> {
        let inv = frame.rotation.conjugate();
        let mut nearest = Vec::new();
        for (i, radius) in [(3, 0.045), (4, 0.040), (5, 0.037), (6, 0.035), (7, 0.026)] {
            let link = self.arm_body_pose_world(i);
            let next = self.arm_body_pose_world(i + 1);
            let point = link.position.lerp(next.position, 0.55);
            if point.x < 0.12 {
                continue;
            }
            let constraint_frame = if i == DOFS - 1 {
                self.tool_pose()
            } else {
                link
            };
            let local = constraint_frame.rotation.conjugate() * (point - constraint_frame.position);
            let mut add = |center: MVec3, obstacle_radius: Real| {
                let gap = center.distance(point) - radius - obstacle_radius;
                if gap < 0.025 {
                    nearest.push((
                        gap,
                        IkSphereObstacle {
                            link_index: i,
                            point_local: local,
                            center: inv * (center - frame.position),
                            radius: radius + obstacle_radius,
                            margin: 0.008,
                        },
                    ));
                }
            };
            for &(_, a, b, r) in &self.wood_caps_zup {
                let col = SceneCollider::capsule(a, b, r, MVec3::ZERO);
                add(col.closest_point(point), r);
            }
            for apple in self.canopy_apples.iter().chain(self.apples.iter()) {
                if apple.pose.position.distance_squared(intended) > 0.018f64.powi(2) {
                    add(
                        apple.pose.position,
                        0.5 * (apple.specimen.semi_axes[0] + apple.specimen.semi_axes[1]),
                    );
                }
            }
        }
        nearest.sort_by(|a, b| a.0.total_cmp(&b.0));
        nearest
            .into_iter()
            .take(8)
            .map(|(_, sphere)| sphere)
            .collect()
    }

    fn placement_support(&self, x: Real, y: Real) -> Real {
        let shuttle = self.shuttles[self.active_shuttle];
        let origin = shuttle.bin_center_zup();
        let inv = shuttle.attitude().conjugate();
        let semi = self.apples[self.active_apple].specimen.semi_axes;
        let r = (semi[0] + semi[1]) * 0.5;
        let mut support = BIN_FLOOR_TOP + (semi[0] + semi[1] + semi[2]) / 3.0;
        let mut consider = |p: MVec3, semi: [Real; 3]| {
            let p = inv * (p - origin);
            if p.x.abs() < 0.214
                && p.y.abs() < 0.234
                && (0.0..0.30).contains(&p.z)
                && let Some(h) = pile_support(x, y, r, p, 0.5 * (semi[0] + semi[1]))
            {
                support = support.max(h);
            }
        };
        for apple in self
            .crate_apples
            .iter()
            .filter(|a| a.bin_idx == self.active_shuttle)
        {
            consider(apple.pose.position, apple.specimen.semi_axes);
        }
        for (i, apple) in self.apples.iter().enumerate().filter(|(_, a)| a.harvested) {
            if i != self.active_apple {
                consider(apple.pose.position, apple.specimen.semi_axes);
            }
        }
        support
    }

    fn showing_cup_flex(&self) -> bool {
        self.cup_macro.is_some()
            && self.harvested_count == 0
            && !self.leak_test_mode
            && matches!(
                self.stage,
                HarvestStage::Approach | HarvestStage::Seal | HarvestStage::TwistPull
            )
    }

    fn step_physics(&mut self, dt: Real, wind_yup: MVec3) {
        self.stage_t += dt;
        self.demo_t += dt;

        self.husky1_drive.step(dt);
        for transport in &mut self.field_transports {
            transport.step(dt);
        }

        let swap_lane_clear = self.shuttle_swap_started && self.shuttles[0].z_yup > 1.35;
        if self.shuttle_swap_started {
            self.shuttles[0].target_x_yup = HUSKY_DOCK_X as f64 - 0.20;
            self.shuttles[0].target_z_yup = HUSKY_EXIT_Z as f64;
            if swap_lane_clear {
                self.shuttles[1].target_z_yup =
                    HUSKY_DOCK_Z as f64 + self.husky1_drive.target_z_yup;
                self.shuttles[1].target_x_yup =
                    HUSKY_DOCK_X as f64 + self.husky1_drive.target_x_yup;
            }
        }
        self.shuttles[0].step(dt);
        self.shuttles[1].step(dt);
        if swap_lane_clear && self.shuttles[1].arrived() {
            self.active_shuttle = 1;
        }

        // Sync every attached apple's stem anchor live from the flexing StrandModel wooden branch.
        for (i, a) in self.apples.iter_mut().enumerate() {
            let orbit = if i == self.active_apple && self.stage == HarvestStage::TwistPull {
                self.stem_orbit.map(|orbit| orbit.axis)
            } else {
                None
            };
            a.sync_mount(self.tree.fruit_mount(a.mount), orbit);
        }

        let h1_off = self.husky1_offset_zup();
        let active_idx = self.active_apple;
        let anchor = self.apples[active_idx].anchor;
        let ap = self.apples[active_idx].pose.position;
        let stem_attached = self.apples[active_idx].stem.attached;

        let active_bin = self.shuttles[self.active_shuttle].bin_center_zup();
        let shuttle = self.shuttles[self.active_shuttle];
        let slot = (self.harvested_count.saturating_sub(1) as usize) % 6;
        let drop_offset = if self.active_shuttle == 0 {
            MVec3::new(0.055, 0.065, 0.0)
        } else {
            MVec3::new(
                0.026 + (slot / 3) as Real * 0.085,
                ((slot % 3) as Real - 1.0) * 0.127,
                0.0,
            )
        };
        let staged_place = active_bin + shuttle.attitude() * (drop_offset + MVec3::Z * 0.285);
        // Slight +17 deg wrist tilt outward (-X) reaches effortlessly over Husky's centered bin.
        let r_drop = (MQuat::from_axis_angle(MVec3::Y, 0.30)
            * MQuat::from_axis_angle(MVec3::X, std::f64::consts::PI))
        .normalize();

        // Real-time Kinova Gen3 cobot harvesting state machine driven by barometric pressure sensing.
        let tcp_now = self.lip_pose();
        let pressure_locked = self.last_vacuum.gauge_pressure_kpa <= VACUUM_LOCK_KPA;
        let pressure_holding = self.last_vacuum.gauge_pressure_kpa <= VACUUM_LOST_KPA;
        let first_seal = self.demo_record && !self.leak_test_mode && self.harvested_count == 0;
        if first_seal
            && self.stage == HarvestStage::Approach
            && self.stage_t >= 1.75
            && self.cup_macro.is_none()
        {
            let estimated_lip = ap + (h1_off - ap).with_z(0.0).normalize_or(-MVec3::X) * 0.039;
            let target = z_up_to_y_up_vec(ap.lerp(estimated_lip, 0.76));
            let (yaw, pitch, _) = self.tree.best_clear_macro_pose(
                target,
                0.30,
                4.52,
                0.16,
                3.72,
                4.95,
                &self.camera_arm_points(),
            );
            self.cup_macro = Some((yaw, pitch));
        }

        let transit_dur = 2.8;
        let approach_dur = transit_dur + CREEP_DURATION;
        let seal_dwell_min = if first_seal { 1.20 } else { 0.35 };
        let seal_timeout = if self.leak_test_mode { 2.00 } else { 2.80 };
        let pull_dur = 2.60;
        let carry_dur = EXIT_DURATION + 3.50;
        let release_dur = 1.45;
        let abort_dur = 2.00;

        match self.stage {
            HarvestStage::DriveToApple | HarvestStage::RepositionForRetry => {
                self.pressure_lost_s = 0.0;
                self.pressure_confirmed_carry = false;
                if self.husky1_drive.arrived() && self.shuttles[self.active_shuttle].arrived() {
                    if self.demo_record && self.stage == HarvestStage::RepositionForRetry {
                        println!(
                            "FIRST_TREE_RETRY vt={:.2} fruit={} base_shift_m={:.3}",
                            self.video_t,
                            active_idx,
                            (self.husky1_drive.z_yup - self.retry_start_z).abs()
                        );
                    }
                    self.stage = HarvestStage::Approach;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                }
            }
            HarvestStage::Approach => {
                self.pressure_lost_s = 0.0;
                self.pressure_confirmed_carry = false;
                let rim_load: Real = self.last_rim_nodes.iter().map(|n| n.normal_force_n).sum();
                if self.stage_t >= approach_dur
                    || self.last_vacuum.sealed_fraction >= 0.90
                    || (self.stage_t >= transit_dur && rim_load >= 2.2 && !self.leak_test_mode)
                {
                    self.stage = HarvestStage::Seal;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                    let arm_pts = self.camera_arm_points();
                    let contact_yup =
                        z_up_to_y_up_vec(self.apples[self.active_apple].pose.position)
                            .lerp(z_up_to_y_up_vec(tcp_now.position), 0.45);
                    let (cy, cp, occ) = self.tree.best_clear_macro_pose(
                        contact_yup,
                        0.46,
                        4.42,
                        0.14,
                        1.35,
                        4.85,
                        &arm_pts,
                    );
                    self.macro_clear_yaw = cy;
                    self.macro_clear_pitch = cp;
                    self.macro_occluders = occ;
                }
            }
            HarvestStage::Seal => {
                // In LinkedIn demo mode, trigger the freeze-frame macro inspection pause once the
                // tilted cup is seated against the apple with an open air-leaking rim!
                if self.demo_record
                    && self.leak_test_mode
                    && self.pause_inspect_state == 0
                    && self.stage_t >= 0.95
                    && self.last_vacuum.gauge_pressure_kpa.abs() < 0.05
                    && (0.01..0.85).contains(&self.last_vacuum.sealed_fraction)
                {
                    let arm_pts = self.camera_arm_points();
                    let contact_yup =
                        z_up_to_y_up_vec(self.apples[self.active_apple].pose.position)
                            .lerp(z_up_to_y_up_vec(tcp_now.position), 0.45);
                    let (cy, cp, occ) = self.tree.best_clear_macro_pose(
                        contact_yup,
                        0.84,
                        4.50,
                        0.14,
                        1.35,
                        4.85,
                        &arm_pts,
                    );
                    self.macro_clear_yaw = cy;
                    self.macro_clear_pitch = cp;
                    self.macro_occluders = occ;
                    self.pause_inspect_state = 1;
                    self.pause_inspect_t = 0.0;
                    self.inspection_occluders = Some(occ);
                    self.paused = true;
                    println!(
                        "LEAK_INSPECT vt={:.2} occluders={occ} pressure={:+.3}kPa rim={:.0}% flow={:.1}L/min fruit={active_idx}",
                        self.video_t,
                        self.last_vacuum.gauge_pressure_kpa,
                        self.last_vacuum.sealed_fraction * 100.0,
                        self.last_vacuum.leak_flow_lpm,
                    );
                }
                if pressure_locked && stem_attached && self.stage_t >= seal_dwell_min {
                    self.pressure_confirmed_carry = true;
                    self.pressure_lost_s = 0.0;
                    let axis = self.apples[active_idx].stem_axis();
                    self.apples[active_idx].stem.stem_axis_world = axis;
                    self.stem_orbit = Some(StemOrbit {
                        pivot: anchor,
                        axis,
                        tcp: tcp_now,
                    });
                    self.stage = HarvestStage::TwistPull;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                } else if self.stage_t >= seal_timeout {
                    // Pressure never reached vacuum threshold -> air leak detected -> ABORT!
                    self.pressure_confirmed_carry = false;
                    self.stage = HarvestStage::AbortRetract;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                }
            }
            HarvestStage::TwistPull => {
                if pressure_holding {
                    self.pressure_lost_s = 0.0;
                } else {
                    self.pressure_lost_s += dt;
                }
                if self.pressure_lost_s >= 0.22
                    || (stem_attached && self.stage_t >= pull_dur + 0.45)
                {
                    self.pressure_confirmed_carry = false;
                    self.stage = HarvestStage::AbortRetract;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                } else if !stem_attached && pressure_holding {
                    self.stage = HarvestStage::Carry;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                    let alley = h1_off - ap;
                    self.exit_dir = MVec3::new(alley.x, alley.y, 0.0).normalize_or(-MVec3::X);
                }
            }
            HarvestStage::Carry => {
                if pressure_holding {
                    self.pressure_lost_s = 0.0;
                    self.pressure_confirmed_carry = true;
                } else {
                    self.pressure_lost_s += dt;
                }
                if self.pressure_lost_s >= 0.22 {
                    self.pressure_confirmed_carry = false;
                    self.stage = HarvestStage::AbortRetract;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                } else if self.stage_t >= carry_dur
                    && (tcp_now.position - staged_place).length() < 0.045
                    && pressure_holding
                {
                    self.stage = HarvestStage::Place;
                    self.stage_t = 0.0;
                    self.placement_ready_s = 0.0;
                    self.placement_target = tcp_now.position;
                } else if self.stage_t >= carry_dur + 3.0 {
                    self.stage = HarvestStage::HoldFruit;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                }
            }
            HarvestStage::Place => {
                if pressure_holding {
                    self.pressure_lost_s = 0.0;
                } else {
                    self.pressure_lost_s += dt;
                }
                let inv = shuttle.attitude().conjugate();
                let local_ap = inv * (ap - active_bin);
                let surface = self.placement_support(local_ap.x, local_ap.y);
                let gap = local_ap.z - surface;
                let velocity = (self.apples[active_idx].qd.linear - shuttle.bin_vel_zup()).length();
                let aligned = (local_ap - drop_offset).with_z(0.0).length() < 0.021;
                if (-0.007..=MAX_VENT_GAP).contains(&gap)
                    && velocity <= MAX_VENT_SPEED
                    && aligned
                    && pressure_holding
                {
                    self.placement_ready_s += dt;
                } else {
                    self.placement_ready_s = 0.0;
                }
                if self.placement_ready_s >= 0.10 {
                    self.largest_vent_gap = self.largest_vent_gap.max(gap.max(0.0));
                    self.stage = HarvestStage::Release;
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                    if self.demo_record {
                        println!(
                            "PLACE_VENT vt={:.2} bin={} fruit={active_idx} gap_mm={:.1} speed_cm_s={:.1}",
                            self.video_t,
                            self.active_shuttle + 1,
                            gap * 1000.0,
                            velocity * 100.0
                        );
                    }
                } else if self.pressure_lost_s >= 0.22 || self.stage_t >= 6.0 {
                    self.stage = if self.pressure_lost_s >= 0.22 {
                        HarvestStage::AbortRetract
                    } else {
                        HarvestStage::HoldFruit
                    };
                    self.stage_t = 0.0;
                    self.stage_start_p = tcp_now.position;
                    self.stage_start_r = tcp_now.rotation;
                    if self.demo_record {
                        println!(
                            "PLACE_STOP vt={:.2} stage={:?} gap_mm={:.1} speed_cm_s={:.1} xy_error_mm={:.1}",
                            self.video_t,
                            self.stage,
                            gap * 1000.0,
                            velocity * 100.0,
                            (local_ap - drop_offset).with_z(0.0).length() * 1000.0
                        );
                    }
                } else {
                    let target_z = self.placement_support(drop_offset.x, drop_offset.y) + PLACE_GAP;
                    let err = drop_offset.with_z(target_z) - local_ap;
                    let drift = (err.with_z(0.0) * (4.0 * dt)).clamp_length_max(0.055 * dt);
                    let max_down = if gap > 0.034 { 0.155 } else { 0.040 };
                    let dz = (4.0 * err.z * dt).clamp(-max_down * dt, 0.048 * dt);
                    self.placement_target += shuttle.attitude() * drift.with_z(dz);
                }
            }
            HarvestStage::Release => {
                self.pressure_confirmed_carry = false;
                if self.stage_t >= release_dur {
                    let cur = &mut self.apples[self.active_apple];
                    if !cur.stem.attached
                        && (cur.pose.position.x - active_bin.x).abs() < 0.214
                        && (cur.pose.position.y - active_bin.y).abs() < 0.234
                        && (active_bin.z..active_bin.z + 0.31).contains(&cur.pose.position.z)
                    {
                        cur.harvested = true;
                        self.harvested_count += 1;
                        let tree = self.tree.tree_index(cur.mount);
                        self.harvested_trees |= 1 << tree;
                        if tree == 0 {
                            self.first_tree_delivered += 1;
                            if self.demo_record {
                                println!(
                                    "FIRST_TREE_DELIVERY vt={:.2} fruit={} delivered={} remaining={}",
                                    self.video_t,
                                    self.active_apple,
                                    self.first_tree_delivered,
                                    2 - self.first_tree_delivered
                                );
                            }
                        }
                    } else if !cur.stem.attached {
                        cur.harvested = true;
                    }
                    // After filling Shuttle 0's almost-full bin with 1 apple, dispatch Shuttle 0
                    // and wait cleanly while empty Shuttle 1 docks!
                    if !self.shuttle_swap_started && self.harvested_count >= 1 {
                        self.shuttle_swap_started = true;
                        self.stage = HarvestStage::WaitForShuttle;
                        self.stage_t = 0.0;
                        self.stage_start_p = tcp_now.position;
                        self.stage_start_r = tcp_now.rotation;
                    } else {
                        self.advance_to_next_apple(tcp_now);
                    }
                }
            }
            HarvestStage::HoldFruit => {
                if pressure_holding {
                    self.pressure_lost_s = 0.0;
                } else {
                    self.pressure_lost_s += dt;
                    if self.pressure_lost_s >= 0.22 {
                        self.stage = HarvestStage::AbortRetract;
                        self.stage_t = 0.0;
                        self.stage_start_p = tcp_now.position;
                        self.stage_start_r = tcp_now.rotation;
                    }
                }
            }
            HarvestStage::WaitForShuttle => {
                self.pressure_confirmed_carry = false;
                if self.active_shuttle == 1 {
                    self.active_shuttle = 1;
                    if self.demo_record && !self.demo_leak_done {
                        self.leak_test_mode = true;
                    }
                    self.advance_to_next_apple(tcp_now);
                }
            }
            HarvestStage::AbortRetract => {
                self.pressure_confirmed_carry = false;
                if self.stage_t >= abort_dur {
                    if self.demo_record && self.leak_test_mode {
                        self.leak_test_mode = false;
                        self.demo_leak_done = true;
                        self.retry_first_tree_apple(tcp_now, -0.24);
                    } else if self.tree.tree_index(self.apples[active_idx].mount) == 0 {
                        self.failed_attempts[active_idx] =
                            self.failed_attempts[active_idx].saturating_add(1);
                        if stem_attached && self.failed_attempts[active_idx] < 3 {
                            let shift = if self.failed_attempts[active_idx] == 1 {
                                0.44
                            } else {
                                -0.24
                            };
                            self.retry_first_tree_apple(tcp_now, shift);
                        } else {
                            self.block_first_tree(tcp_now);
                        }
                    } else if self.active_apple < self.failed_attempts.len() {
                        self.failed_attempts[self.active_apple] =
                            self.failed_attempts[self.active_apple].saturating_add(1);
                        self.advance_to_next_apple(tcp_now);
                    }
                }
            }
            HarvestStage::OrchardComplete | HarvestStage::FirstTreeBlocked => {}
        }

        let active_idx = self.active_apple;
        let active_semi = self.apples[active_idx].specimen.semi_axes;
        let active_apple = &self.apples[active_idx];
        let anchor = self.apples[active_idx].anchor;
        let aim = if active_apple.stem.attached {
            active_apple.pose.position
        } else {
            anchor
        };
        let phi = (aim.y - h1_off.y).atan2(aim.x - h1_off.x);
        let dir_xy = MVec3::new(phi.cos(), phi.sin(), 0.0);
        let side_xy = MVec3::new(-phi.sin(), phi.cos(), 0.0);
        let base_approach_rot = (MQuat::from_axis_angle(MVec3::Z, phi)
            * MQuat::from_axis_angle(MVec3::Y, std::f64::consts::FRAC_PI_2))
        .normalize();
        let (approach_rot, leak_offset) = if self.leak_test_mode {
            let tilt = MQuat::from_axis_angle(side_xy, 0.68);
            (
                (tilt * base_approach_rot).normalize(),
                side_xy * 0.026 + MVec3::Z * 0.012 - dir_xy * 0.004,
            )
        } else {
            (base_approach_rot, MVec3::ZERO)
        };
        let local_dir = active_apple.pose.rotation.inverse() * dir_xy;
        let active_radius = (local_dir / MVec3::from_array(active_semi))
            .length()
            .recip();
        let rest_cheek = active_apple.pose.position - dir_xy * active_radius + leak_offset;

        let (target_p, target_r, want_pump) = match self.stage {
            HarvestStage::DriveToApple | HarvestStage::RepositionForRetry => {
                // Keep arm cleanly tucked while Husky #1 and Husky #3 roll in formation along the alley.
                let s = (self.stage_t / 1.2).clamp(0.0, 1.0);
                let sm = s * s * (3.0 - 2.0 * s);
                let tuck_p = self
                    .arm_frame()
                    .transform_point(MVec3::new(0.28, 0.0, 1.08));
                (
                    self.stage_start_p.lerp(tuck_p, sm),
                    self.stage_start_r.slerp(base_approach_rot, sm).normalize(),
                    false,
                )
            }
            HarvestStage::Approach => {
                let pre = rest_cheek - dir_xy * FINAL_APPROACH;
                let r_s = smoothstep(self.stage_t / (transit_dur * 0.8));
                let p = if self.stage_t < transit_dur {
                    self.stage_start_p
                        .lerp(pre, smoothstep(self.stage_t / transit_dur))
                } else {
                    let u = smoothstep((self.stage_t - transit_dur) / CREEP_DURATION);
                    pre + dir_xy * ((FINAL_APPROACH + TOUCHDOWN_LIMIT) * u)
                };
                let r = self.stage_start_r.slerp(approach_rot, r_s).normalize();
                (p, r, self.stage_t >= transit_dur)
            }
            HarvestStage::Seal => (self.stage_start_p, self.stage_start_r, true),
            HarvestStage::TwistPull => {
                let sm = smoothstep(self.stage_t / pull_dur);
                match self.strategy {
                    HarvestStrategy::TwistBendPull => {
                        let pose = self.stem_orbit.unwrap().pose(anchor, 0.56 * sm);
                        (pose.position, pose.rotation, true)
                    }
                    HarvestStrategy::StraightPull => {
                        let p = self.stage_start_p - dir_xy * (0.10 * sm);
                        (p, self.stage_start_r, true)
                    }
                }
            }
            HarvestStage::Carry => {
                // Two-phase solid-bin clearance trajectory:
                // Phase 1 (0..0.72): sweep high (z >= 1.00 m) until centered over the bin interior.
                // Phase 2 (0.72..1.0): descend vertically above the open bin before releasing.
                let exit = self.stage_start_p + self.exit_dir * EXIT_DISTANCE;
                let s =
                    ((self.stage_t - EXIT_DURATION) / (carry_dur - EXIT_DURATION)).clamp(0.0, 1.0);
                let above_bin = staged_place.with_z(1.02);
                let (p, r_s) = if self.stage_t < EXIT_DURATION {
                    (
                        self.stage_start_p
                            .lerp(exit, smoothstep(self.stage_t / EXIT_DURATION)),
                        0.0,
                    )
                } else if s < 0.72 {
                    let u = s / 0.72;
                    let um = u * u * (3.0 - 2.0 * u);
                    let arc = MVec3::Z * (0.20 * (std::f64::consts::PI * u).sin());
                    (exit.lerp(above_bin, um) + arc, um)
                } else {
                    let u = (s - 0.72) / 0.28;
                    let um = u * u * (3.0 - 2.0 * u);
                    (above_bin.lerp(staged_place, um), 1.0)
                };
                let r = self.stage_start_r.slerp(r_drop, r_s).normalize();
                (p, r, true)
            }
            HarvestStage::Place => (self.placement_target, r_drop, true),
            HarvestStage::HoldFruit => (self.stage_start_p, self.stage_start_r, true),
            HarvestStage::Release => {
                let clear = smoothstep((self.stage_t - 0.23) / (release_dur - 0.23));
                (
                    self.stage_start_p + MVec3::Z * (0.12 * clear),
                    self.stage_start_r,
                    false,
                )
            }
            HarvestStage::AbortRetract => {
                let s = (self.stage_t / abort_dur).clamp(0.0, 1.0);
                let sm = s * s * (3.0 - 2.0 * s);
                (
                    self.stage_start_p - dir_xy * (0.16 * sm),
                    self.stage_start_r,
                    false,
                )
            }
            HarvestStage::WaitForShuttle => {
                // Safe raised park pose clear of the swapping Husky shuttles.
                let s = (self.stage_t / 1.8).clamp(0.0, 1.0);
                let sm = s * s * (3.0 - 2.0 * s);
                let park_p = h1_off + MVec3::new(0.28, 0.0, 1.15);
                let park_r = base_approach_rot;
                (
                    self.stage_start_p.lerp(park_p, sm),
                    self.stage_start_r.slerp(park_r, sm).normalize(),
                    false,
                )
            }
            HarvestStage::OrchardComplete | HarvestStage::FirstTreeBlocked => {
                (self.stage_start_p, self.stage_start_r, false)
            }
        };

        let frame = self.arm_frame();
        let to_local = frame.rotation.conjugate();
        if self.step_count % IK_PERIOD == 0 {
            let mut spheres = self.arm_collision.obstacles(&self.cmd_q);
            if matches!(
                self.stage,
                HarvestStage::Approach
                    | HarvestStage::Carry
                    | HarvestStage::DriveToApple
                    | HarvestStage::RepositionForRetry
            ) {
                let slots = 8 - spheres.len();
                spheres.extend(
                    self.approach_obstacles(frame, active_apple.pose.position)
                        .into_iter()
                        .take(slots),
                );
            }
            let target =
                IkTarget::pose(to_local * (target_p - frame.position), to_local * target_r)
                    .with_point_local(MVec3::Z * TCP_OFFSET_Z)
                    .with_weights(1.0, 0.50)
                    .with_spheres(spheres);
            let mut q_seed = self.cmd_q;
            let desired_lift = (target_p.z - 0.92).clamp(0.0, LIFT_MAX_STROKE);
            q_seed[0] = q_seed[0] * 0.94 + desired_lift * 0.06;
            let mut queries = Vec::with_capacity(FIELD_HUSKYS + 1);
            let mut seeds = Vec::with_capacity(FIELD_HUSKYS + 1);
            queries.push(target);
            seeds.push(q_seed);
            for (i, husky) in self.field_huskys.iter_mut().enumerate() {
                queries.push(husky.target(i, self.demo_t, &self.arm_collision));
                seeds.push(husky.q);
                husky.sample(&self.arm_collision);
            }
            match self.ik.solve_batch_gpu(&queries, &seeds) {
                Ok(solutions) if solutions.len() == queries.len() => {
                    self.ik_batches += 1;
                    for (result, goal) in solutions.into_iter().zip(
                        std::iter::once(&mut self.ik_goal)
                            .chain(self.field_huskys.iter_mut().map(|h| &mut h.goal)),
                    ) {
                        if let Ok(q) = JointPose::try_from(result.q)
                            && q.iter().all(|v| v.is_finite())
                        {
                            *goal = q;
                        } else {
                            self.ik_failed += 1;
                        }
                    }
                }
                Ok(_) => self.ik_failed += 1,
                Err(e) => {
                    if self.ik_failed == 0 {
                        eprintln!("FLEET_IK batch failed: {e}");
                    }
                    self.ik_failed += 1;
                }
            }
        }
        self.command_limited += u64::from(!drive_joints(
            &mut self.cmd_q,
            &mut self.cmd_qd,
            &self.ik_goal,
            dt,
            &self.arm_collision,
        ));
        self.control
            .joint_target_pos
            .host_mut()
            .unwrap()
            .copy_from_slice(&self.cmd_q);
        for husky in &mut self.field_huskys {
            husky.advance(dt, &self.arm_collision);
        }

        let tool_qd = self.tool_vel_world();
        let active_pose = self.apples[active_idx].pose;
        let active_qd = self.apples[active_idx].qd;
        let apple_surf = SuctionTargetSurface::Ellipsoid {
            pose: active_pose,
            semi_axes: MVec3::from_array(active_semi),
        };
        let pump_cmd = if self.pump_override && want_pump {
            1.0
        } else {
            0.0
        };

        let cup_res = match self.active_tier {
            CupTier::TierAFastRim => {
                let lip_tf = self.lip_pose();
                let _ = self.tier_b.reset_to_pose(self.collar_pose());
                self.tier_a.step(
                    lip_tf,
                    tool_qd,
                    &apple_surf,
                    active_pose.position,
                    active_qd,
                    pump_cmd,
                    dt,
                )
            }
            CupTier::TierBFemRubber => {
                let collar_tf = self.collar_pose();
                self.tier_b
                    .step(
                        collar_tf,
                        tool_qd,
                        &apple_surf,
                        active_pose.position,
                        active_qd,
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
        if first_seal && self.cup_macro.is_some() && self.active_tier == CupTier::TierBFemRubber {
            self.rim_flex_mm = self.tier_b.max_rim_deflection_m().unwrap() * 1000.0;
            if self.demo_record
                && self.step_count % 48 == 0
                && matches!(
                    self.stage,
                    HarvestStage::Approach | HarvestStage::Seal | HarvestStage::TwistPull
                )
            {
                println!(
                    "CUP_FLEX vt={:.2} displacement_mm={:.2} sealed={:.0}% vacuum={:.1}kPa",
                    self.video_t,
                    self.rim_flex_mm,
                    self.last_vacuum.sealed_fraction * 100.0,
                    self.last_vacuum.gauge_pressure_kpa
                );
            }
        }

        let collar_tf = self.collar_pose();
        let tool_origin = self.tool_pose().position;
        let cup_z_world = collar_tf.rotation * MVec3::Z;
        let n_apples = self.apples.len();
        let n_crate = self.crate_apples.len();
        let mut positions_snap: Vec<(MVec3, MVec3, Real)> =
            Vec::with_capacity(n_apples + n_crate + self.canopy_apples.len());
        for a in &self.apples {
            positions_snap.push((
                a.pose.position,
                a.qd.linear,
                0.5 * (a.specimen.semi_axes[0] + a.specimen.semi_axes[1]),
            ));
        }
        for ca in &self.crate_apples {
            positions_snap.push((
                ca.pose.position,
                ca.qd.linear,
                0.5 * (ca.specimen.semi_axes[0] + ca.specimen.semi_axes[1]),
            ));
        }
        for ca in &self.canopy_apples {
            positions_snap.push((
                ca.pose.position,
                ca.qd.linear,
                0.5 * (ca.specimen.semi_axes[0] + ca.specimen.semi_axes[1]),
            ));
        }
        let shuttles_snap = self.shuttles;
        let h1_vel = self.husky1_drive.velocity_zup();
        let bqd_arm = self.state_a.body_qd.host().unwrap();
        let mut arm_caps_zup: Vec<(MVec3, MVec3, Real, MVec3)> = Vec::with_capacity(6);
        for &(ia, ib, rad) in &[
            (2usize, 3usize, 0.052f64),
            (3, 4, 0.048),
            (4, 5, 0.044),
            (5, 6, 0.040),
            (6, 7, 0.038),
        ] {
            arm_caps_zup.push((
                self.arm_body_pose_world(ia).position,
                self.arm_body_pose_world(ib).position,
                rad,
                frame.rotation * ((bqd_arm[ia].linear + bqd_arm[ib].linear) * 0.5) + h1_vel,
            ));
        }

        let mut cup_contact_reaction = SpatialVector::ZERO;
        for i in 0..n_apples {
            let a = &mut self.apples[i];
            let a_semi = a.specimen.semi_axes;
            let a_mass = a.specimen.mass;
            let a_r = 0.5 * (a_semi[0] + a_semi[1]);
            let attached_before = a.stem.attached;
            let stem_w = a.stem.evaluate(a.pose, a.qd, MVec3::ZERO);
            if self.demo_record && attached_before && !a.stem.attached {
                println!(
                    "STEM_SNAP vt={:.2} tree={} fruit={i} stage={:?} vacuum={:.1}kPa axial={:.2}N bend={:.3}Nm twist={:.3}Nm inclination_deg={:.1}",
                    self.video_t,
                    self.tree.tree_index(a.mount),
                    self.stage,
                    self.last_vacuum.gauge_pressure_kpa,
                    a.stem.last_axial_force_n,
                    a.stem.last_bend_torque_nm,
                    a.stem.last_twist_torque_nm,
                    a.stem
                        .stem_axis_world
                        .dot(MVec3::Z)
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees(),
                );
            }

            let mut f_apple = stem_w.linear + MVec3::new(0.0, 0.0, -9.81 * a_mass);
            let mut tau_apple = stem_w.angular;
            if i == active_idx {
                f_apple += cup_res.target_wrench.linear;
                tau_apple += cup_res.target_wrench.angular;
                if a.stem.attached && self.stage == HarvestStage::TwistPull {
                    let incremental_load = MVec3::Z * (9.81 * a_mass) - stem_w.linear;
                    self.stem_reaction +=
                        z_up_to_y_up_mvec(incremental_load.clamp_length_max(2.0)) * dt;
                }
            }

            let mut pos_work = a.pose.position;
            let mut vel_work = a.qd.linear;
            let mut ang_work = a.qd.angular;

            // Solid 6-box moving-bin + Husky deck + ground collider (inside & outside!).
            resolve_apple_world_colliders(
                &mut pos_work,
                &mut vel_work,
                &mut ang_work,
                a_semi,
                &shuttles_snap,
                h1_off,
                h1_vel,
                &mut f_apple,
                &mut tau_apple,
            );

            // Robot arm capsule collider against non-held apples.
            if i != active_idx {
                for &(ca, cb, rad, cvel) in &arm_caps_zup {
                    let ab = cb - ca;
                    let len2 = ab.length_squared();
                    let cp = if len2 < 1e-12 {
                        ca
                    } else {
                        ca + ab * (((pos_work - ca).dot(ab) / len2).clamp(0.0, 1.0))
                    };
                    let diff = pos_work - cp;
                    let dist = diff.length();
                    let min_d = rad + a_r;
                    if dist > 1e-5 && dist < min_d {
                        let n = diff / dist;
                        let pen = min_d - dist;
                        let vn = (vel_work - cvel).dot(n);
                        f_apple += n * ((pen * 320.0 - 12.0 * vn).max(0.0));
                        pos_work += n * (pen * 0.65);
                    }
                }
            }

            let vac_held =
                i == active_idx && self.last_vacuum.is_sealed && self.last_suction_n > 20.0;
            {
                for &(fid, ba, bb, brad) in &self.wood_caps_zup {
                    if a.stem.attached && fid == a.mount.fiber_id {
                        continue;
                    }
                    let ab = bb - ba;
                    let len2 = ab.length_squared();
                    let cp = if len2 < 1e-12 {
                        ba
                    } else {
                        ba + ab * (((pos_work - ba).dot(ab) / len2).clamp(0.0, 1.0))
                    };
                    let diff = pos_work - cp;
                    let dist = diff.length();
                    let min_d = brad + a_r;
                    if dist > 1e-5 && dist < min_d {
                        let n = diff / dist;
                        let pen = min_d - dist;
                        let vn = vel_work.dot(n);
                        f_apple += n * ((pen * 260.0 - 12.0 * vn).max(0.0));
                        if !vac_held {
                            pos_work += n * (pen * 0.75);
                            if vn < 0.0 {
                                vel_work -= n * (vn * 0.65);
                            }
                        }
                    }
                }
            }

            // Solid apple-vs-apple collider for all apples (attached, carried, or resting in bins).
            for (j, &(pj, vj, rj)) in positions_snap.iter().enumerate() {
                if j == i {
                    continue;
                }
                let d = pos_work - pj;
                let dist = d.length();
                let min_d = (a_r + rj) * 0.99;
                if dist > 1e-5 && dist < min_d {
                    let n = d / dist;
                    let pen = min_d - dist;
                    let vn = (vel_work - vj).dot(n);
                    let fn_c = (pen * 920.0 - 16.0 * vn).max(0.0);
                    f_apple += n * fn_c;
                    if !vac_held {
                        pos_work += n * (pen * 0.62);
                        if vn < 0.0 {
                            vel_work -= n * (vn * 0.55);
                        }
                    }
                }
            }

            let mut v_new = (vel_work + (f_apple / a_mass) * dt) * (-2.5 * dt).exp();
            let tau_loc = a.pose.rotation.inverse() * tau_apple;
            let alpha_w = a.pose.rotation * (a.inv_inertia_local * tau_loc);
            let w_raw = (ang_work + alpha_w * dt) * (-4.0 * dt).exp();
            let mut w_new = if w_raw.length() > 25.0 {
                w_raw.normalize() * 25.0
            } else {
                w_raw
            };
            if i == active_idx && self.last_vacuum.is_sealed && self.last_suction_n > 0.0 {
                let inv_rot = a.pose.rotation.inverse();
                let max_angular_impulse = 1.35 * self.last_suction_n * CUP_LIP_RADIUS * dt;
                let desired_impulse =
                    a.inv_inertia_local.inverse() * (inv_rot * (tool_qd.angular - w_new));
                let angular_impulse = desired_impulse.clamp_length_max(max_angular_impulse);
                w_new += a.pose.rotation * (a.inv_inertia_local * angular_impulse);
                cup_contact_reaction.angular -= a.pose.rotation * angular_impulse / dt;

                let delta = pos_work - collar_tf.position;
                let axial = delta.dot(cup_z_world);
                let radial = delta - cup_z_world * axial;
                if axial > 0.0 && radial.length_squared() < (CUP_LIP_RADIUS + a_r * 0.85).powi(2) {
                    let local_axis = inv_rot * cup_z_world;
                    let radius = (local_axis / MVec3::from_array(a_semi)).length().recip();
                    let nominal = CUP_HEIGHT - 0.0045 + radius;
                    let point_velocity =
                        tool_qd.linear + tool_qd.angular.cross(pos_work - tool_origin);
                    let speed = (v_new - point_velocity).dot(cup_z_world);
                    let impulse =
                        cup_z_world * silicone_normal_impulse(nominal - axial, speed, a_mass, dt);
                    v_new += impulse / a_mass;
                    cup_contact_reaction.linear -= impulse / dt;
                }
            }
            let dq = MQuat::from_scaled_axis(w_new * dt);
            pos_work += v_new * dt;
            // Final post-integration hard projection against solid bin walls & floor.
            let mut dummy_f = MVec3::ZERO;
            let mut dummy_t = MVec3::ZERO;
            let mut w_mut = w_new;
            resolve_apple_world_colliders(
                &mut pos_work,
                &mut v_new,
                &mut w_mut,
                a_semi,
                &shuttles_snap,
                h1_off,
                h1_vel,
                &mut dummy_f,
                &mut dummy_t,
            );
            a.pose.position = pos_work;
            a.pose.rotation = (dq * a.pose.rotation).normalize();

            a.qd = SpatialVector::new(v_new, w_mut);
        }

        // Step free physics apples riding inside the moving Husky shuttle harvest bins (solid 6-box colliders!).
        for k in 0..n_crate {
            let ca = &mut self.crate_apples[k];
            let c_semi = ca.specimen.semi_axes;
            let c_mass = ca.specimen.mass;
            let c_r = 0.5 * (c_semi[0] + c_semi[1]);
            let mut f = MVec3::new(0.0, 0.0, -9.81 * c_mass);
            let mut tau = MVec3::ZERO;
            let bin = shuttles_snap[ca.bin_idx];
            let mut pos_work = ca.pose.position;
            let mut vel_work = ca.qd.linear;
            let mut ang_work = ca.qd.angular;
            resolve_single_bin_boxes(
                &mut pos_work,
                &mut vel_work,
                &mut ang_work,
                c_semi,
                bin,
                &mut f,
                &mut tau,
            );
            let snap_self = n_apples + k;
            for (j, &(pj, vj, rj)) in positions_snap.iter().enumerate() {
                if j == snap_self {
                    continue;
                }
                let d = pos_work - pj;
                let dist = d.length();
                let min_d = (c_r + rj) * 0.98;
                if dist > 1e-5 && dist < min_d {
                    let n = d / dist;
                    let pen = min_d - dist;
                    let vn = (vel_work - vj).dot(n);
                    let fn_c = (pen * 920.0 - 16.0 * vn).max(0.0);
                    f += n * fn_c;
                    pos_work += n * (pen * 0.42);
                }
            }
            let bv = bin.bin_vel_zup();
            let v_rel = (vel_work - bv + (f / c_mass) * dt) * (-2.2 * dt).exp();
            let mut v_new = bv + v_rel;
            let tau_loc = ca.pose.rotation.inverse() * tau;
            let alpha_w = ca.pose.rotation * (ca.inv_inertia_local * tau_loc);
            let w_raw = (ang_work + alpha_w * dt) * (-5.0 * dt).exp();
            let mut w_new = if w_raw.length() > 18.0 {
                w_raw.normalize() * 18.0
            } else {
                w_raw
            };
            let dq = MQuat::from_scaled_axis(w_new * dt);
            pos_work += v_new * dt;
            let mut dummy_f = MVec3::ZERO;
            let mut dummy_t = MVec3::ZERO;
            resolve_single_bin_boxes(
                &mut pos_work,
                &mut v_new,
                &mut w_new,
                c_semi,
                bin,
                &mut dummy_f,
                &mut dummy_t,
            );
            ca.pose.position = pos_work;
            ca.pose.rotation = (dq * ca.pose.rotation).normalize();
            ca.qd = SpatialVector::new(v_new, w_new);
        }

        // Step Molla elastic wood StrandModel + 6-DOF LeafBody/Petiole canopy + canopy apples at 60 Hz,
        // passing live robot arm, suction cup, and apple colliders so leaves & branches physically deflect!
        self.step_count += 1;
        if self.step_count % 4 == 0 {
            let tree_dt = dt * 4.0;
            let bqd_now = self.state_a.body_qd.host().unwrap();
            let mut arm_colliders = Vec::with_capacity(7);
            let link_pairs: [(usize, usize, Real); 6] = [
                (1, 2, 0.056),
                (2, 3, 0.052),
                (3, 4, 0.048),
                (4, 5, 0.044),
                (5, 6, 0.040),
                (6, 7, 0.038),
            ];
            for (ia, ib, rad) in link_pairs {
                let pa = z_up_to_y_up_mvec(self.arm_body_pose_world(ia).position);
                let pb = z_up_to_y_up_mvec(self.arm_body_pose_world(ib).position);
                let vel = z_up_to_y_up_mvec(
                    frame.rotation * ((bqd_now[ia].linear + bqd_now[ib].linear) * 0.5) + h1_vel,
                );
                arm_colliders.push(SceneCollider::capsule(pa, pb, rad, vel));
            }
            let tool_p_y = z_up_to_y_up_mvec(tool_origin);
            let lip_p_y = z_up_to_y_up_mvec(self.lip_pose().position);
            let tool_v_y = z_up_to_y_up_mvec(tool_qd.linear);
            arm_colliders.push(SceneCollider::capsule(tool_p_y, lip_p_y, 0.034, tool_v_y));

            let mut leaf_colliders =
                Vec::with_capacity(arm_colliders.len() + self.apples.len() + 24);
            leaf_colliders.extend_from_slice(&arm_colliders);
            for a in &self.apples {
                let r = 0.5 * (a.specimen.semi_axes[0] + a.specimen.semi_axes[1]) + 0.010;
                leaf_colliders.push(SceneCollider::sphere(
                    z_up_to_y_up_mvec(a.pose.position),
                    r,
                    z_up_to_y_up_mvec(a.qd.linear),
                ));
            }
            for ca in &self.canopy_apples {
                if ca.pose.position.x > 0.20 && ca.pose.position.x < 1.80 {
                    let r = 0.5 * (ca.specimen.semi_axes[0] + ca.specimen.semi_axes[1]) + 0.006;
                    leaf_colliders.push(SceneCollider::sphere(
                        z_up_to_y_up_mvec(ca.pose.position),
                        r,
                        z_up_to_y_up_mvec(ca.qd.linear),
                    ));
                }
            }

            let mut branch_colliders = Vec::with_capacity(arm_colliders.len() + 2);
            branch_colliders.extend_from_slice(&arm_colliders);
            let a = &self.apples[active_idx];
            if !a.stem.attached {
                let r = 0.5 * (a.specimen.semi_axes[0] + a.specimen.semi_axes[1]);
                branch_colliders.push(SceneCollider::sphere(
                    z_up_to_y_up_mvec(a.pose.position),
                    r,
                    z_up_to_y_up_mvec(a.qd.linear),
                ));
            }

            let mount = self.apples[active_idx].mount;
            let reaction = (
                mount.fiber_id,
                z_up_to_y_up_mvec(self.apples[active_idx].anchor),
                self.stem_reaction,
            );
            self.stem_reaction = MVec3::ZERO;
            self.tree.step(
                tree_dt,
                wind_yup,
                reaction,
                &leaf_colliders,
                &branch_colliders,
            );
            self.wood_caps_zup = self.tree.hero_branch_capsules_zup();

            // Step dynamic stem-pendulum physics for all canopy apples in 4 substeps (`SIM_DT`)
            // with solid hard-projected arm, hero-apple, and neighbor-apple colliders.
            let wind_zup = MVec3::new(wind_yup.x, -wind_yup.z, wind_yup.y);
            let hero_spheres_zup: Vec<(MVec3, MVec3, Real)> = self
                .apples
                .iter()
                .map(|a| {
                    (
                        a.pose.position,
                        a.qd.linear,
                        0.5 * (a.specimen.semi_axes[0] + a.specimen.semi_axes[1]),
                    )
                })
                .collect();
            let canopy_contacts = &positions_snap[n_apples + n_crate..];
            for (idx, ca) in self.canopy_apples.iter_mut().enumerate() {
                ca.sync_mount(self.tree.fruit_mount(ca.mount), None);
                let a_semi = ca.specimen.semi_axes;
                let a_mass = ca.specimen.mass;
                let a_r = 0.5 * (a_semi[0] + a_semi[1]);
                for _ in 0..4 {
                    let stem_w = ca.stem.evaluate(ca.pose, ca.qd, MVec3::ZERO);
                    let mut f = stem_w.linear
                        + MVec3::new(0.0, 0.0, -9.81 * a_mass)
                        + (wind_zup - ca.qd.linear) * 0.035;
                    let tau = stem_w.angular;
                    let mut c_pos = ca.pose.position;
                    let mut c_vel = ca.qd.linear;

                    let pos_yup = z_up_to_y_up_mvec(c_pos);
                    for col in &arm_colliders {
                        let cp = col.closest_point(pos_yup);
                        let diff_y = pos_yup - cp;
                        let dist = diff_y.length();
                        let min_d = col.radius + a_r;
                        if dist > 1e-5 && dist < min_d {
                            let n_y = diff_y / dist;
                            let n_z = MVec3::new(n_y.x, -n_y.z, n_y.y);
                            let pen = min_d - dist;
                            let col_vz = MVec3::new(col.vel.x, -col.vel.z, col.vel.y);
                            let vn = (c_vel - col_vz).dot(n_z);
                            f += n_z * ((pen * 260.0 - 12.0 * vn).clamp(0.0, 24.0));
                            c_pos += n_z * (pen * 0.92);
                            if vn < 0.0 {
                                c_vel -= n_z * (vn * 0.85);
                            }
                        }
                    }
                    for &(hp, hv, hr) in hero_spheres_zup.iter().chain(
                        canopy_contacts
                            .iter()
                            .enumerate()
                            .filter(|(other, _)| idx != *other)
                            .map(|(_, contact)| contact),
                    ) {
                        let d = c_pos - hp;
                        let dist = d.length();
                        let min_d = a_r + hr;
                        if dist > 1e-5 && dist < min_d {
                            let n = d / dist;
                            let pen = min_d - dist;
                            let vn = (c_vel - hv).dot(n);
                            f += n * ((pen * 280.0 - 12.0 * vn).clamp(0.0, 22.0));
                            c_pos += n * (pen * 0.88);
                            if vn < 0.0 {
                                c_vel -= n * (vn * 0.75);
                            }
                        }
                    }
                    let v_new = (c_vel + (f / a_mass) * dt) * (-4.0 * dt).exp();
                    let tau_loc = ca.pose.rotation.inverse() * tau;
                    let alpha_w = ca.pose.rotation * (ca.inv_inertia_local * tau_loc);
                    let w_raw = (ca.qd.angular + alpha_w * dt) * (-6.0 * dt).exp();
                    let w_new = if w_raw.length() > 12.0 {
                        w_raw.normalize() * 12.0
                    } else {
                        w_raw
                    };
                    ca.pose.position = c_pos + v_new * dt;
                    ca.pose.rotation =
                        (MQuat::from_scaled_axis(w_new * dt) * ca.pose.rotation).normalize();
                    ca.qd = SpatialVector::new(v_new, w_new);
                }
            }
        }

        let mut wf = cup_res.cup_wrench.linear + cup_contact_reaction.linear;
        let mut wt = cup_res.cup_wrench.angular + cup_contact_reaction.angular;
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
        self.state_a
            .body_f
            .host_mut()
            .unwrap()
            .fill(SpatialVector::ZERO);
        self.state_a.body_f.host_mut().unwrap()[self.tool_body] =
            SpatialVector::new(to_local * wf, to_local * wt);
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
        let from: JointPose = self.state_a.joint_q.host().unwrap().try_into().unwrap();
        let next: JointPose = self.state_b.joint_q.host().unwrap().try_into().unwrap();
        if self.arm_collision.accepts_step(&from, &next) {
            self.min_arm_gap = self
                .min_arm_gap
                .min(self.arm_collision.clearance(&arm_motion::fk(&next), 0.05));
            std::mem::swap(&mut self.state_a, &mut self.state_b);
        } else {
            self.servo_limited += 1;
            self.state_a.joint_qd.host_mut().unwrap().fill(0.0);
            eval_body_velocities(&self.model, &mut self.state_a).unwrap();
        }
    }

    fn retry_first_tree_apple(&mut self, tcp_now: MTransform, shift: Real) {
        self.retry_start_z = self.husky1_drive.z_yup;
        self.husky1_drive.target_z_yup = (self.retry_start_z + shift).clamp(-0.49, 0.49);
        self.stage = HarvestStage::RepositionForRetry;
        self.stage_t = 0.0;
        self.stage_start_p = tcp_now.position;
        self.stage_start_r = tcp_now.rotation;
        self.stem_orbit = None;
        self.tier_a.reset();
        let _ = self.tier_b.reset_to_pose(self.collar_pose());
    }

    fn block_first_tree(&mut self, tcp_now: MTransform) {
        self.stage = HarvestStage::FirstTreeBlocked;
        self.stage_t = 0.0;
        self.stage_start_p = tcp_now.position;
        self.stage_start_r = tcp_now.rotation;
        if self.demo_record {
            println!(
                "FIRST_TREE_BLOCKED vt={:.2} fruit={} delivered={}",
                self.video_t, self.active_apple, self.first_tree_delivered
            );
        }
    }

    fn advance_to_next_apple(&mut self, tcp_now: MTransform) {
        let current_tree = self.tree.tree_index(self.apples[self.active_apple].mount);
        let must_finish_first = current_tree == 0 && self.first_tree_delivered < 2;
        let available = |(idx, a): &(usize, &TreeApple)| {
            *idx != self.active_apple
                && !a.harvested
                && a.stem.attached
                && self.failed_attempts[*idx] < 2
        };
        let high_pick = if !must_finish_first
            && self.demo_record
            && self.demo_leak_done
            && !self.demo_high_pick_done
        {
            self.demo_high_pick_done = true;
            self.apples
                .iter()
                .enumerate()
                .filter(available)
                .filter(|(_, a)| self.tree.tree_index(a.mount) == 1 && a.anchor.z <= 1.64)
                .max_by(|(_, a), (_, b)| a.anchor.z.total_cmp(&b.anchor.z))
                .map(|(idx, _)| idx)
        } else {
            None
        };
        let next_idx = high_pick.or_else(|| {
            self.apples
                .iter()
                .enumerate()
                .filter(available)
                .filter(|(_, a)| !must_finish_first || self.tree.tree_index(a.mount) == 0)
                .min_by_key(|(i, a)| {
                    (
                        self.failed_attempts[*i],
                        self.tree.tree_index(a.mount) != current_tree,
                        *i,
                    )
                })
                .map(|(i, _)| i)
        });
        if let Some(next_idx) = next_idx {
            self.active_apple = next_idx;
            self.stem_orbit = None;
            self.pressure_lost_s = 0.0;
            self.pressure_confirmed_carry = false;
            let a = &self.apples[next_idx];
            let station = self.tree.tree_index(a.mount);
            if self.demo_record && station != current_tree {
                println!(
                    "TREE_TRANSITION vt={:.2} from={current_tree} to={station} first_tree_delivered={}",
                    self.video_t, self.first_tree_delivered
                );
            }
            let z = -a.anchor.y;
            let x = 0.10 * station as Real;
            let need_drive = self.demo_leak_done
                && self.active_shuttle == 1
                && (self.husky1_drive.z_yup - z).hypot(self.husky1_drive.x_yup - x) > 0.095;
            if need_drive {
                self.husky1_drive.target_z_yup = z;
                self.husky1_drive.target_x_yup = x;
            }
            self.stage = if need_drive {
                HarvestStage::DriveToApple
            } else {
                HarvestStage::Approach
            };
            self.stage_t = 0.0;
            self.stage_start_p = tcp_now.position;
            self.stage_start_r = tcp_now.rotation;
            self.tier_a.reset();
            let _ = self.tier_b.reset_to_pose(self.collar_pose());
        } else if must_finish_first {
            self.block_first_tree(tcp_now);
        } else {
            self.stage = HarvestStage::OrchardComplete;
            self.stage_start_p = tcp_now.position;
            self.stage_start_r = tcp_now.rotation;
        }
    }

    fn report_demo(&self) {
        println!(
            "FLEET_IK_SUMMARY backend=Vulkan arms={} vehicles={} batches={} failed={} active_field_arms={} tracking_samples={} min_primary_clearance_mm={:.2} min_field_clearance_mm={:.2} command_limited={} servo_limited={}",
            self.field_huskys.len() + 1,
            self.field_huskys.len() + self.field_transports.len() + 3,
            self.ik_batches,
            self.ik_failed,
            self.field_huskys
                .iter()
                .filter(|h| h.span > 0.12 && h.tracking_samples > 0)
                .count(),
            self.field_huskys
                .iter()
                .map(|h| h.tracking_samples)
                .sum::<u32>(),
            self.min_arm_gap * 1000.0,
            self.field_huskys
                .iter()
                .map(|h| h.min_gap)
                .fold(0.05, Real::min)
                * 1000.0,
            self.command_limited,
            self.servo_limited,
        );
        println!(
            "FLEET_TRANSPORT count={} patrolling={} min_distance_m={:.2} max_distance_m={:.2}",
            self.field_transports.len() + 2,
            self.field_transports
                .iter()
                .filter(|v| v.drive.travelled_m > 1.0)
                .count(),
            self.field_transports
                .iter()
                .map(|v| v.drive.travelled_m)
                .fold(Real::INFINITY, Real::min),
            self.field_transports
                .iter()
                .map(|v| v.drive.travelled_m)
                .fold(0.0, Real::max),
        );
        let packed = self
            .crate_apples
            .iter()
            .filter(|a| {
                let bin = self.shuttles[a.bin_idx];
                let local = bin.attitude().conjugate() * (a.pose.position - bin.bin_center_zup());
                local.x.abs() < 0.214 && local.y.abs() < 0.234 && (0.0..0.32).contains(&local.z)
            })
            .count();
        println!(
            "ORCHARD_SUMMARY video={:.3}s physics={:.3}s substeps={} trees={} delivered={} picked_trees={} original_bin_fruit_inside={packed}/{} pause={} inspection_occluders={:?} max_vent_gap_mm={:.1} fallen_leaves={}/{} branch_contact_steps={}",
            self.video_t,
            self.demo_t,
            self.step_count,
            self.tree.static_bg_sites.len() + 3,
            self.harvested_count,
            self.harvested_trees.count_ones(),
            self.crate_apples.len(),
            self.pause_inspect_state,
            self.inspection_occluders,
            self.largest_vent_gap * 1000.0,
            self.tree.particles.iter().filter(|p| !p.attached).count(),
            self.tree.particles.len(),
            self.tree.branch_contact_steps,
        );
    }
}

fn gen3_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/machines/kinova_gen3")
}

/// Exact sphere-vs-AABB rigid collider with spring-damper, relative-velocity friction, and hard projection.
#[allow(clippy::too_many_arguments)]
fn resolve_sphere_aabb(
    pos: &mut MVec3,
    vel: &mut MVec3,
    ang_vel: &mut MVec3,
    radius: Real,
    min: MVec3,
    max: MVec3,
    box_vel: MVec3,
    f: &mut MVec3,
    _tau: &mut MVec3,
    mu_drag: Real,
) -> bool {
    let cp = MVec3::new(
        pos.x.clamp(min.x, max.x),
        pos.y.clamp(min.y, max.y),
        pos.z.clamp(min.z, max.z),
    );
    let diff = *pos - cp;
    let dist = diff.length();
    if dist >= radius {
        return false;
    }
    let (n, pen) = if dist > 1e-6 {
        (diff / dist, radius - dist)
    } else {
        // Inside AABB: push out along the shallowest face normal.
        let dx0 = (pos.x - min.x).abs();
        let dx1 = (max.x - pos.x).abs();
        let dy0 = (pos.y - min.y).abs();
        let dy1 = (max.y - pos.y).abs();
        let dz0 = (pos.z - min.z).abs();
        let dz1 = (max.z - pos.z).abs();
        let m = dx0.min(dx1).min(dy0).min(dy1).min(dz0).min(dz1);
        if m == dz1 {
            (MVec3::Z, dz1 + radius)
        } else if m == dz0 {
            (-MVec3::Z, dz0 + radius)
        } else if m == dx1 {
            (MVec3::X, dx1 + radius)
        } else if m == dx0 {
            (-MVec3::X, dx0 + radius)
        } else if m == dy1 {
            (MVec3::Y, dy1 + radius)
        } else {
            (-MVec3::Y, dy0 + radius)
        }
    };
    let rel_v = *vel - box_vel;
    let vn = rel_v.dot(n);
    let fn_mag = (1_800.0 * pen - 32.0 * vn).max(0.0);
    *f += n * fn_mag;
    let v_tang = rel_v - n * vn;
    *f -= v_tang * mu_drag;
    *ang_vel *= 0.90;
    *pos += n * (pen * 0.94);
    if vn < 0.0 {
        *vel -= n * (vn * 0.82);
    }
    true
}

/// Solid 6-box collider for one moving Husky shuttle harvest bin (floor + 4 wooden walls + Husky deck).
fn resolve_single_bin_boxes(
    pos: &mut MVec3,
    vel: &mut MVec3,
    ang_vel: &mut MVec3,
    semi: [Real; 3],
    shuttle: HuskyDrive,
    f: &mut MVec3,
    tau: &mut MVec3,
) {
    let r = (semi[0] + semi[1] + semi[2]) / 3.0;
    let attitude = shuttle.attitude();
    let inv = attitude.conjugate();
    let origin = shuttle.position_zup();
    let mut local_p = inv * (*pos - origin);
    let bc = MVec3::new(BIN_LOCAL_X, 0.0, CRATE_CENTER[2]);
    if local_p.x.abs() > 0.45 || local_p.y.abs() > 0.58 || local_p.z > bc.z + 0.30 {
        return;
    }
    let surface_velocity =
        shuttle.velocity_zup() + shuttle.angular_velocity_zup().cross(*pos - origin);
    let mut local_v = inv * (*vel - surface_velocity);
    let mut local_w = inv * *ang_vel;
    let mut local_f = MVec3::ZERO;
    let mut local_tau = MVec3::ZERO;
    let boxes: [(MVec3, MVec3); 6] = [
        // 1. Solid bin floor + rubber liner
        (
            MVec3::new(bc.x - 0.23, bc.y - 0.25, bc.z - 0.015),
            MVec3::new(bc.x + 0.23, bc.y + 0.25, bc.z + BIN_FLOOR_TOP),
        ),
        // 2. +X slatted wooden wall
        (
            MVec3::new(bc.x + 0.214, bc.y - 0.25, bc.z),
            MVec3::new(bc.x + 0.236, bc.y + 0.25, bc.z + 0.195),
        ),
        // 3. -X slatted wooden wall
        (
            MVec3::new(bc.x - 0.236, bc.y - 0.25, bc.z),
            MVec3::new(bc.x - 0.214, bc.y + 0.25, bc.z + 0.195),
        ),
        // 4. +Y slatted wooden wall
        (
            MVec3::new(bc.x - 0.23, bc.y + 0.234, bc.z),
            MVec3::new(bc.x + 0.23, bc.y + 0.256, bc.z + 0.195),
        ),
        // 5. -Y slatted wooden wall
        (
            MVec3::new(bc.x - 0.23, bc.y - 0.256, bc.z),
            MVec3::new(bc.x + 0.23, bc.y - 0.234, bc.z + 0.195),
        ),
        // 6. Husky shuttle chassis deck underneath bin
        (MVec3::new(-0.34, -0.48, 0.0), MVec3::new(0.34, 0.48, bc.z)),
    ];
    for (bmin, bmax) in boxes {
        resolve_sphere_aabb(
            &mut local_p,
            &mut local_v,
            &mut local_w,
            r,
            bmin,
            bmax,
            MVec3::ZERO,
            &mut local_f,
            &mut local_tau,
            26.0,
        );
    }
    *pos = origin + attitude * local_p;
    *vel = surface_velocity + attitude * local_v;
    *ang_vel = attitude * local_w;
    *f += attitude * local_f;
    *tau += attitude * local_tau;
}

/// Resolve solid collisions against both moving shuttle bins, Husky #1's chassis deck, and the ground.
#[allow(clippy::too_many_arguments)]
fn resolve_apple_world_colliders(
    pos: &mut MVec3,
    vel: &mut MVec3,
    ang_vel: &mut MVec3,
    semi: [Real; 3],
    shuttles: &[HuskyDrive; 2],
    husky1_off: MVec3,
    husky1_vel: MVec3,
    f: &mut MVec3,
    tau: &mut MVec3,
) {
    let r = (semi[0] + semi[1] + semi[2]) / 3.0;
    for &s in shuttles {
        resolve_single_bin_boxes(pos, vel, ang_vel, semi, s, f, tau);
    }
    // Husky #1 chassis deck collider.
    let h1_min = MVec3::new(husky1_off.x - 0.34, husky1_off.y - 0.38, 0.0);
    let h1_max = MVec3::new(husky1_off.x + 0.34, husky1_off.y + 0.56, 0.41);
    resolve_sphere_aabb(
        pos, vel, ang_vel, r, h1_min, h1_max, husky1_vel, f, tau, 22.0,
    );
    // Ground plane collider.
    let bottom_z = pos.z - semi[2];
    if bottom_z < 0.0 {
        let pen = -bottom_z;
        let fn_z = (1_600.0 * pen - 30.0 * vel.z).max(0.0);
        f.z += fn_z;
        f.x -= 20.0 * vel.x;
        f.y -= 20.0 * vel.y;
        *ang_vel *= 0.92;
        pos.z = semi[2];
        if vel.z < 0.0 {
            vel.z = 0.0;
        }
    }
}

#[derive(Resource)]
struct SuctionDemoMode(bool);

#[derive(Resource)]
struct FleetPreview(bool);

// Gearbox headless offscreen GPU recorder (1920x1080 @ 30 fps exact 1:1 real-time -> ~/Videos/gearbox/).
const REC_FPS: u32 = 30;

#[derive(Resource, Default)]
struct HeadlessGpuFrames {
    pending: [Option<wgpu::SubmissionIndex>; 2],
    next: usize,
}

fn headless_gpu_complete(
    mut frames: ResMut<HeadlessGpuFrames>,
    device: Res<RenderDevice>,
    queue: Res<RenderQueue>,
) {
    let submitted = queue.submit([]);
    let slot = frames.next;
    let oldest = frames.pending[slot].replace(submitted);
    frames.next = (slot + 1) % frames.pending.len();
    if let Some(oldest) = oldest {
        let _ = device.poll(wgpu::PollType::Wait {
            submission_index: Some(oldest),
            timeout: Some(Duration::from_secs(10)),
        });
    }
}

#[derive(Resource)]
struct HeadlessVideoRecorder {
    size: UVec2,
    tx: Option<SyncSender<Vec<u8>>>,
    frames_written: u64,
    source_frames: u64,
    target_frames: u64,
    warmup_frames: u32,
    started: bool,
    done: bool,
    render_target: Option<Handle<Image>>,
    reader_entity: Option<Entity>,
    worker: Option<std::thread::JoinHandle<std::io::Result<()>>>,
    caption: CornerCaption,
}

impl HeadlessVideoRecorder {
    fn spawn(out_path: PathBuf, size: UVec2, seconds: f64) -> Self {
        if let Some(dir) = out_path.parent() {
            std::fs::create_dir_all(dir).expect("create video output directory");
        }
        let target_frames = (seconds * f64::from(REC_FPS)).round() as u64;
        let size_s = format!("{}x{}", size.x, size.y);
        let fps_s = REC_FPS.to_string();
        let spawn_ffmpeg = |codec_args: &[&str]| {
            Command::new("ffmpeg")
                .args([
                    "-hide_banner",
                    "-loglevel",
                    "error",
                    "-y",
                    "-f",
                    "rawvideo",
                    "-pix_fmt",
                    "rgba",
                    "-s",
                    &size_s,
                    "-framerate",
                    &fps_s,
                    "-i",
                    "-",
                    "-pix_fmt",
                    "yuv420p",
                ])
                .args(codec_args)
                .args(["-movflags", "+faststart"])
                .arg(&out_path)
                .stdin(Stdio::piped())
                .spawn()
        };
        let mut child = spawn_ffmpeg(&[
            "-c:v",
            "h264_nvenc",
            "-profile:v",
            "high",
            "-preset",
            "p5",
            "-rc",
            "vbr",
            "-cq",
            "17",
            "-b:v",
            "0",
        ])
        .or_else(|_| {
            spawn_ffmpeg(&[
                "-c:v",
                "libx264",
                "-profile:v",
                "high",
                "-preset",
                "medium",
                "-crf",
                "17",
            ])
        })
        .expect("spawn ffmpeg encoder");
        let mut stdin = child.stdin.take().expect("ffmpeg stdin");
        let (tx, rx) = sync_channel::<Vec<u8>>(8);
        let worker = std::thread::spawn(move || {
            let mut result = Ok(());
            for frame in rx {
                if let Err(error) = stdin.write_all(&frame) {
                    result = Err(error);
                    break;
                }
            }
            drop(stdin);
            let status = child.wait()?;
            if !status.success() {
                return Err(std::io::Error::other(format!("ffmpeg exited {status}")));
            }
            result
        });
        Self {
            size,
            tx: Some(tx),
            frames_written: 0,
            source_frames: 0,
            target_frames,
            warmup_frames: 6,
            started: false,
            done: false,
            render_target: None,
            reader_entity: None,
            worker: Some(worker),
            caption: CornerCaption::default(),
        }
    }

    fn finish(&mut self) {
        self.tx.take();
        if let Some(w) = self.worker.take() {
            w.join()
                .expect("encoder worker panicked")
                .expect("encode orchard video");
        }
        self.done = true;
    }
}

fn unpad_readback_rgba8(data: &[u8], size: UVec2) -> Vec<u8> {
    let row = size.x as usize * 4;
    let stride = row.div_ceil(256) * 256;
    let mut packed = Vec::with_capacity(row * size.y as usize);
    for line in data.chunks(stride).take(size.y as usize) {
        packed.extend_from_slice(&line[..row]);
    }
    packed
}

fn on_headless_frame(frame: On<ReadbackComplete>, mut rec: ResMut<HeadlessVideoRecorder>) {
    if rec.done || rec.frames_written >= rec.target_frames {
        return;
    }
    let mut packed = unpad_readback_rgba8(&frame.data, rec.size);
    draw_corner_caption(&mut packed, rec.size.x, rec.size.y, &rec.caption);
    if let Some(tx) = &rec.tx {
        tx.send(packed).expect("send frame to encoder");
        rec.frames_written += 1;
    }
}

fn drive_headless_recorder(mut commands: Commands, mut rec: ResMut<HeadlessVideoRecorder>) {
    if !rec.started {
        if rec.warmup_frames > 0 {
            rec.warmup_frames -= 1;
            return;
        }
        let Some(handle) = rec.render_target.clone() else {
            return;
        };
        let reader = commands
            .spawn(Readback::texture(handle))
            .observe(on_headless_frame)
            .id();
        rec.reader_entity = Some(reader);
        rec.started = true;
    } else if rec.frames_written >= rec.target_frames && !rec.done {
        if let Some(reader) = rec.reader_entity.take() {
            commands.entity(reader).remove::<Readback>();
        }
        rec.finish();
    }
}

#[derive(Component)]
struct OrbitCamera {
    target: Vec3,
    yaw: f32,
    pitch: f32,
    distance: f32,
}

fn fleet_reveal(u: f32, origin: Vec3) -> (Vec3, f32, f32, f32, f32) {
    let u = u.clamp(0.0, 1.0);
    let s = u * u * (3.0 - 2.0 * u);
    (
        origin.lerp(Vec3::new(3.0, 0.6, -15.5), s),
        1.42 - 1.23 * s,
        0.23 + 0.94 * s,
        3.0 + 63.0 * s.powf(1.34),
        3.0,
    )
}

fn orbit_camera_system(
    time: Res<Time>,
    windows: Query<&Window>,
    keys: Res<ButtonInput<KeyCode>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut motion: MessageReader<bevy::input::mouse::MouseMotion>,
    mut wheel: MessageReader<MouseWheel>,
    mut last_cursor: Local<Option<Vec2>>,
    res: Res<AppleDemoRes>,
    preview: Option<Res<FleetPreview>>,
    mut q: Query<(&mut OrbitCamera, &mut Transform)>,
) {
    if res.sim.demo_record {
        // Follow the primary harvester, then reveal the full fleet.
        let dt = time.delta_secs();
        let vt = res.sim.video_t as f32;
        let active_ap = z_up_to_y_up_vec(res.sim.apples[res.sim.active_apple].pose.position);
        let lip_w = z_up_to_y_up_vec(res.sim.lip_pose().position);
        let base_w = z_up_to_y_up_vec(res.sim.arm_body_pose_world(0).position);
        let active_bin_yup =
            z_up_to_y_up_vec(res.sim.shuttles[res.sim.active_shuttle].bin_center_zup());
        let contact_mid = active_ap.lerp(lip_w, 0.45);

        let orbit_origin = Vec3::new(
            res.sim.husky1_drive.x_yup as f32 - 0.15,
            1.02,
            res.sim.husky1_drive.z_yup as f32 + 0.10,
        );
        let (want_target, want_yaw, want_pitch, want_dist, cam_rate) =
            if preview.as_ref().is_some_and(|p| p.0) {
                fleet_reveal(0.40 + 0.60 * vt / 5.0, orbit_origin)
            } else if res.sim.pause_inspect_state == 1 {
                // Simulator PAUSED (8.0s): glide to the zero-occlusion macro sightline, inspect slowly, then pull back.
                let pt = res.sim.pause_inspect_t as f32;
                let cy = res.sim.macro_clear_yaw;
                let cp = res.sim.macro_clear_pitch;
                if pt < 2.2 {
                    (contact_mid, cy, cp, 0.29, 2.9)
                } else if pt < 6.0 {
                    (contact_mid, cy, cp, 0.28, 2.4)
                } else {
                    let u = ((pt - 6.0) / 2.0).clamp(0.0, 1.0);
                    (contact_mid, cy, cp, 0.28 + 0.56 * u, 2.4)
                }
            } else if res.sim.showing_cup_flex() {
                let (yaw, pitch) = res.sim.cup_macro.unwrap();
                let along = (lip_w - active_ap).clamp_length_max(0.063);
                (active_ap + along * 0.80, yaw, pitch, 0.255, 3.45)
            } else if vt < 4.0 {
                // Act 1: Wide establishing sweep showing all 3 Huskies, Z-lift column, and matte apple canopy.
                let u = (vt / 4.0).clamp(0.0, 1.0);
                (
                    Vec3::new(-0.12 + 0.28 * u, 0.92 + 0.12 * u, -0.18 + 0.24 * u),
                    1.15 + 0.35 * u,
                    0.17 - 0.02 * u,
                    3.60 - 1.10 * u,
                    1.9,
                )
            } else if res.sim.stage == HarvestStage::WaitForShuttle {
                // Act 3: Track full Husky #2 departing down the alley while empty Husky #3 drives in and docks.
                let s = (res.sim.stage_t as f32 / 7.5).clamp(0.0, 1.0);
                (
                    Vec3::new(-0.68, 0.70, 0.40 - 0.28 * s),
                    1.25 + 0.62 * s,
                    0.20,
                    3.25 - 0.35 * s,
                    1.8,
                )
            } else if vt >= 112.8 {
                fleet_reveal((vt - 112.8) / 6.6, orbit_origin)
            } else {
                match res.sim.stage {
                    HarvestStage::DriveToApple | HarvestStage::RepositionForRetry => (
                        Vec3::new(
                            res.sim.husky1_drive.x_yup as f32 - 0.35,
                            0.85,
                            res.sim.husky1_drive.z_yup as f32 + 0.05,
                        ),
                        1.42 + 0.25 * (vt * 0.25).sin(),
                        0.20,
                        2.75,
                        1.8,
                    ),
                    HarvestStage::Approach => {
                        let yaw = 1.65 + 0.22 * (vt * 0.20).sin();
                        (contact_mid.lerp(base_w, 0.35), yaw, 0.14, 1.55, 1.9)
                    }
                    HarvestStage::Seal | HarvestStage::TwistPull => {
                        let cy = res.sim.macro_clear_yaw;
                        let cp = res.sim.macro_clear_pitch;
                        let spin = ((res.sim.stage_t as f32) * 0.08).min(0.18);
                        if res.sim.demo_leak_done && res.sim.harvested_count == 1 {
                            // High-canopy reach: medium-wide framing so the extended 8th-DOF Z-lift mast stands out.
                            (contact_mid.lerp(base_w, 0.38), 1.42 + spin, 0.14, 1.62, 1.9)
                        } else {
                            (contact_mid, cy + spin, cp, 0.46, 2.2)
                        }
                    }
                    HarvestStage::Carry => {
                        let s = (res.sim.stage_t as f32 / 3.8).clamp(0.0, 1.0);
                        (
                            lip_w.lerp(active_bin_yup + Vec3::new(0.18, 0.36, 0.0), 0.45),
                            1.92 - 0.58 * s,
                            0.22,
                            1.85 - 0.40 * s,
                            1.9,
                        )
                    }
                    HarvestStage::Place | HarvestStage::Release | HarvestStage::HoldFruit => (
                        active_ap.lerp(active_bin_yup + Vec3::Y * 0.15, 0.42),
                        1.40,
                        0.40,
                        0.99,
                        2.6,
                    ),
                    HarvestStage::AbortRetract => {
                        let spin = (res.sim.stage_t as f32) * 0.14;
                        (
                            contact_mid,
                            res.sim.macro_clear_yaw - 0.10 + spin,
                            res.sim.macro_clear_pitch,
                            0.86,
                            2.0,
                        )
                    }
                    HarvestStage::WaitForShuttle => {
                        (Vec3::new(-0.68, 0.70, 0.18), 1.45, 0.20, 3.0, 1.8)
                    }
                    HarvestStage::OrchardComplete | HarvestStage::FirstTreeBlocked => {
                        (base_w.lerp(active_bin_yup, 0.30), 1.35, 0.18, 2.9, 1.6)
                    }
                }
            };
        let k = (1.0 - (-cam_rate * dt).exp()).clamp(0.0, 1.0);
        for (mut cam, mut tf) in &mut q {
            cam.target = cam.target.lerp(want_target, k);
            let mut dyaw = (want_yaw - cam.yaw) % std::f32::consts::TAU;
            if dyaw > std::f32::consts::PI {
                dyaw -= std::f32::consts::TAU;
            } else if dyaw < -std::f32::consts::PI {
                dyaw += std::f32::consts::TAU;
            }
            cam.yaw += dyaw * k;
            cam.pitch += (want_pitch - cam.pitch) * k;
            cam.distance += (want_dist - cam.distance) * k;
            let cp = cam.pitch.cos();
            let off = Vec3::new(
                cam.distance * cp * cam.yaw.cos(),
                cam.distance * cam.pitch.sin(),
                cam.distance * cp * cam.yaw.sin(),
            );
            tf.translation = cam.target + off;
            tf.look_at(cam.target, Vec3::Y);
        }
        return;
    }
    // Wayland-safe cursor delta (Hyprland does not emit unlocked MouseMotion events).
    let cur = windows.single().ok().and_then(|w| w.cursor_position());
    let cursor_delta = match (cur, *last_cursor) {
        (Some(c), Some(prev)) => c - prev,
        _ => Vec2::ZERO,
    };
    *last_cursor = cur;

    let mut raw_motion = Vec2::ZERO;
    for ev in motion.read() {
        raw_motion += ev.delta;
    }
    let delta = if cursor_delta.length_squared() > 0.0 {
        cursor_delta
    } else {
        raw_motion
    };

    let mut scroll = 0.0f32;
    for ev in wheel.read() {
        scroll += ev.y;
    }

    let dt = time.delta_secs();
    let shift = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
    let left_btn = mouse_buttons.pressed(MouseButton::Left);
    let right_btn = mouse_buttons.pressed(MouseButton::Right);
    let middle_btn = mouse_buttons.pressed(MouseButton::Middle);

    for (mut cam, mut tf) in &mut q {
        // Horizontal look/right basis on the ground plane (matching Gearbox `viewer/camera.rs`).
        let forward_xz = Vec3::new(-cam.yaw.cos(), 0.0, -cam.yaw.sin()).normalize_or_zero();
        let right_xz = Vec3::new(cam.yaw.sin(), 0.0, -cam.yaw.cos()).normalize_or_zero();

        // Mouse navigation (exact Gearbox default):
        // - Left or Right drag: orbit / rotate
        // - Middle drag: drag across ground (Shift + Middle lifts focus vertically)
        if delta != Vec2::ZERO {
            if middle_btn {
                let pace = (cam.distance * 0.0018).max(0.0005);
                if shift {
                    cam.target.y = (cam.target.y + delta.y * pace).max(0.0);
                } else {
                    cam.target -= right_xz * (delta.x * pace);
                    cam.target += forward_xz * (delta.y * pace);
                }
            } else if left_btn || right_btn {
                cam.yaw += delta.x * 0.0055;
                cam.pitch = (cam.pitch + delta.y * 0.0055).clamp(-0.18, 1.42);
            }
        }

        if scroll.abs() > 1e-4 {
            cam.distance = (cam.distance * (-scroll * 0.12).exp()).clamp(0.28, 12.0);
        }

        // Keyboard navigation (Gearbox WASD + Q/E + Arrow keys, Shift boost).
        let axis =
            |neg: KeyCode, pos: KeyCode| (keys.pressed(pos) as i8 - keys.pressed(neg) as i8) as f32;
        let ahead = axis(KeyCode::KeyS, KeyCode::KeyW) + axis(KeyCode::ArrowDown, KeyCode::ArrowUp);
        let aside =
            axis(KeyCode::KeyA, KeyCode::KeyD) + axis(KeyCode::ArrowLeft, KeyCode::ArrowRight);
        let lift = axis(KeyCode::KeyQ, KeyCode::KeyE);
        if ahead != 0.0 || aside != 0.0 || lift != 0.0 {
            let speed = (cam.distance * 0.85).max(1.2) * if shift { 3.0 } else { 1.0 } * dt;
            cam.target += forward_xz * (ahead.clamp(-1.0, 1.0) * speed);
            cam.target += right_xz * (aside.clamp(-1.0, 1.0) * speed);
            cam.target.y = (cam.target.y + lift.clamp(-1.0, 1.0) * speed).max(0.0);
        }

        let cp = cam.pitch.cos();
        let off = Vec3::new(
            cam.distance * cp * cam.yaw.cos(),
            cam.distance * cam.pitch.sin(),
            cam.distance * cp * cam.yaw.sin(),
        );
        tf.translation = cam.target + off;
        tf.look_at(cam.target, Vec3::Y);
    }
}

#[derive(Resource)]
struct AppleDemoRes {
    sim: AppleHarvestSim,
    husky1_root: Entity,
    husky_scene_roots: Vec<Entity>,
    husky_wheels: Vec<Vec<(Entity, Quat, usize)>>,
    arm_link_entities: Vec<(usize, Entity)>,
    field_rigs: Vec<FieldRig>,
    lift_column_root: Entity,
    lift_shaft_e: Entity,
    shuttle_entities: [Entity; 2],
    transport_entities: Vec<Entity>,
    crate_apple_entities: Vec<Entity>,
    fiber_entities: Vec<(u64, Entity)>,
    dynamic_leaf_mesh: Handle<Mesh>,
    wind_foliage: Handle<WindFoliage>,
    canopy_apple_entities: Vec<AppleVisual>,
    vacuum_tool_root: Entity,
    led_ring_e: Entity,
    apple_entities: Vec<AppleVisual>,
    fem_cup_e: Entity,
    fem_cup_mesh: Handle<Mesh>,
    tier_a_cup_e: Entity,
    rim_markers: Vec<Entity>,
    mat_sealed: Handle<StandardMaterial>,
    mat_leak: Handle<StandardMaterial>,
    mat_led_idle: Handle<StandardMaterial>,
    mat_led_sealed: Handle<StandardMaterial>,
    mat_led_vent: Handle<StandardMaterial>,
}

struct FieldRig {
    links: Vec<Entity>,
    lift_shaft: Entity,
}

#[derive(Resource, Default)]
struct HudTimer(f32);

/// Build a smooth-normal Bevy `Mesh` from live deformed 3D Neo-Hookean FEM silicone cup vertices.
fn build_fem_bevy_mesh(verts: &[MVec3], tris: &[[u32; 3]]) -> Mesh {
    let positions: Vec<[f32; 3]> = verts
        .iter()
        .map(|&v| z_up_to_y_up_vec(v).to_array())
        .collect();
    let mut acc = vec![Vec3::ZERO; positions.len()];
    let mut indices = Vec::with_capacity(tris.len() * 3);
    for &[a, b, c] in tris {
        let p0 = Vec3::from_array(positions[a as usize]);
        let p1 = Vec3::from_array(positions[b as usize]);
        let p2 = Vec3::from_array(positions[c as usize]);
        let n = (p1 - p0).cross(p2 - p0);
        acc[a as usize] += n;
        acc[b as usize] += n;
        acc[c as usize] += n;
        indices.extend_from_slice(&[a, b, c]);
    }
    let normals: Vec<[f32; 3]> = acc
        .iter()
        .map(|a| a.normalize_or_zero().to_array())
        .collect();

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

/// Build a flat subdivided terrain tile mesh for Gearbox's `FieldsPlugin` & `BiomesPlugin`.
fn build_field_tile_mesh(min_x: f32, min_z: f32, size: f32, segs: usize) -> Mesh {
    let count = (segs + 1) * (segs + 1);
    let mut positions = Vec::with_capacity(count);
    let mut normals = Vec::with_capacity(count);
    let mut uvs = Vec::with_capacity(count);
    for i in 0..=segs {
        for j in 0..=segs {
            let u = j as f32 / segs as f32;
            let v = i as f32 / segs as f32;
            positions.push([min_x + u * size, 0.0, min_z + v * size]);
            normals.push([0.0, 1.0, 0.0]);
            uvs.push([u, v]);
        }
    }
    let mut indices = Vec::with_capacity(segs * segs * 6);
    let at = |i: usize, j: usize| (i * (segs + 1) + j) as u32;
    for i in 0..segs {
        for j in 0..segs {
            let (v00, v10, v01, v11) = (at(i, j), at(i, j + 1), at(i + 1, j), at(i + 1, j + 1));
            indices.extend_from_slice(&[v00, v01, v10, v10, v01, v11]);
        }
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

#[derive(Clone, Copy)]
struct AppleVisual {
    body: Entity,
    stem: Entity,
}

fn stem_transform(socket: MVec3, tip: MVec3) -> Transform {
    let delta = tip - socket;
    let direction = delta.normalize_or(MVec3::Z);
    Transform::from_translation(Vec3::from_array(socket.to_array().map(|v| v as f32)))
        .with_rotation(Quat::from_rotation_arc(
            Vec3::Z,
            Vec3::from_array(direction.to_array().map(|v| v as f32)),
        ))
        .with_scale(Vec3::new(
            1.0,
            1.0,
            delta.length() as f32 / APPLE_STEM_MESH_LENGTH,
        ))
}

fn spawn_apple_visual(
    commands: &mut Commands,
    lib: &AppleAssetLibrary,
    specimen: AppleSpecimen,
    tf: Transform,
    stem_tf: Option<Transform>,
) -> AppleVisual {
    let [rx, ry, rz] = [
        specimen.semi_axes[0] as f32,
        specimen.semi_axes[1] as f32,
        specimen.semi_axes[2] as f32,
    ];
    let v = specimen.variant % lib.unit_meshes.len();
    let root = commands.spawn((tf, Visibility::default())).id();
    commands.spawn((
        Mesh3d(lib.unit_meshes[v].clone()),
        MeshMaterial3d(lib.skin_mats[v].clone()),
        Transform::from_scale(Vec3::new(rx, ry, rz)),
        ChildOf(root),
    ));
    let stem = commands
        .spawn((
            Mesh3d(lib.stem_mesh.clone()),
            MeshMaterial3d(lib.stem_mat.clone()),
            stem_tf.unwrap_or_else(|| {
                Transform::from_xyz(0.0, 0.0, rz * 0.86).with_scale(Vec3::new(1.0, 1.0, 0.60))
            }),
            ChildOf(root),
        ))
        .id();
    commands.spawn((
        Mesh3d(lib.calyx_mesh.clone()),
        MeshMaterial3d(lib.calyx_mat.clone()),
        Transform::from_xyz(0.0, 0.0, -rz * 0.84),
        ChildOf(root),
    ));
    AppleVisual { body: root, stem }
}

/// Hand Gearbox's live weather wind to the grass fields, ambient motes, and our dynamic apple tree.
fn sync_world_wind(
    settings: Res<WeatherSettings>,
    mut cover_wind: ResMut<CoverWind>,
    mut ambient: ResMut<AmbientWind>,
    mut budget: ResMut<MoteBudget>,
    mut images: ResMut<Assets<Image>>,
) {
    cover_wind.heading_deg = settings.wind_heading_deg;
    cover_wind.speed_mps = settings.wind_speed_mps;
    cover_wind.gustiness = settings.wind_gustiness;

    if ambient.gust_map.is_none() {
        let size = gearbox_fields::wind_map::SIZE;
        let mut img = Image::new(
            Extent3d {
                width: size,
                height: size,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            gearbox_fields::wind_map::bake(),
            TextureFormat::Rgba8Unorm,
            RenderAssetUsages::RENDER_WORLD,
        );
        img.sampler = bevy::image::ImageSampler::linear();
        ambient.gust_map = Some(images.add(img));
    }
    ambient.heading_deg = settings.wind_heading_deg;
    ambient.speed_mps = settings.wind_speed_mps;
    ambient.gustiness = settings.wind_gustiness;
    budget.ground_m = 0.0;
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut wind_materials: ResMut<Assets<WindFoliage>>,
    mut images: ResMut<Assets<Image>>,
    mut scenes: ResMut<Assets<UsdScene>>,
    demo_mode: Res<SuctionDemoMode>,
    preview: Option<Res<FleetPreview>>,
    mut headless_rec: Option<ResMut<HeadlessVideoRecorder>>,
    mut existing_chase: Query<&mut Camera, With<ChaseCamera>>,
) {
    // Camera: `WeatherPlugin` automatically attaches CloudsCamera, sky IBL EnvironmentMapLight,
    // Hdr, Exposure, Tonemapping::AgX, 4x MSAA, Bloom, and atmospheric DistanceFog!
    // In headless recording mode, render directly into an offscreen RGBA8 sRGB image target.
    let cam = OrbitCamera {
        target: Vec3::new(0.28, 0.96, 0.08),
        yaw: 1.48,
        pitch: 0.14,
        distance: 3.15,
    };
    let cp = cam.pitch.cos();
    let cam_pos = cam.target
        + Vec3::new(
            cam.distance * cp * cam.yaw.cos(),
            cam.distance * cam.pitch.sin(),
            cam.distance * cp * cam.yaw.sin(),
        );
    let cam_tf = Transform::from_translation(cam_pos).looking_at(cam.target, Vec3::Y);
    if let Some(rec) = headless_rec.as_mut() {
        for mut c in &mut existing_chase {
            c.is_active = false;
        }
        let mut rt_img = Image::new_uninit(
            Extent3d {
                width: rec.size.x,
                height: rec.size.y,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            TextureFormat::Rgba8UnormSrgb,
            RenderAssetUsages::RENDER_WORLD,
        );
        rt_img.texture_descriptor.usage = TextureUsages::TEXTURE_BINDING
            | TextureUsages::COPY_SRC
            | TextureUsages::RENDER_ATTACHMENT;
        let rt_handle = images.add(rt_img);
        rec.render_target = Some(rt_handle.clone());
        commands.spawn((
            Camera3d::default(),
            RenderTarget::Image(rt_handle.into()),
            cam_tf,
            cam,
        ));
    } else {
        commands.spawn((Camera3d::default(), cam_tf, cam));
    }

    // Real Gearbox tractor/machine terrain dressed automatically by `FieldsPlugin` + `BiomesPlugin`!
    let terrain_root = commands
        .spawn((Transform::IDENTITY, Visibility::default()))
        .id();
    let tile_size = 50.0f32;
    for tx in -2..2 {
        for tz in -2..2 {
            commands.spawn((
                Mesh3d(meshes.add(build_field_tile_mesh(
                    tx as f32 * tile_size,
                    tz as f32 * tile_size,
                    tile_size,
                    16,
                ))),
                CoverSurfaceMesh,
                NotShadowCaster,
                Transform::IDENTITY,
                ChildOf(terrain_root),
            ));
        }
    }
    // Distant meadow backdrop stretching cleanly into the weather horizon haze.
    commands.spawn((
        Mesh3d(meshes.add(build_field_tile_mesh(-2500.0, -2500.0, 5000.0, 4))),
        CoverBackdrop,
        CoverSurfaceMesh,
        NotShadowCaster,
        Transform::from_xyz(0.0, -0.02, 0.0),
        ChildOf(terrain_root),
    ));

    let grid = Arc::new(HeightGrid::sample(200.0, 2.0, |_, _| 0.0));
    commands.insert_resource(CoverHeights(Arc::new(FlatGroundHeight)));
    commands.insert_resource(CoverTerrain {
        entity: terrain_root,
        grid,
        space: 1,
        heightmap: None,
    });

    // Load real 3-tier PBR bark (trunk, limb, twig) + photographed 33-leaf alpha-masked atlas.
    let (bark_mats, foliage_leaf_mat) = load_foliage_materials(&mut images, &mut materials);
    let wind_foliage = wind_materials.add(wind_material(
        materials.get(&foliage_leaf_mat).unwrap().clone(),
    ));

    // Live Molla trees in the work zone and shared-mesh trees in the surrounding rows.
    let tree = DynamicAppleTree::build(MVec3::from_array(TREE_BASE_YUP), 1.0);
    let mut fiber_entities = Vec::with_capacity(tree.fiber_specs.len());
    for &spec in &tree.fiber_specs {
        let f = tree.model.fiber(spec.fiber_id).unwrap();
        let tf = Transform {
            translation: Vec3::new(
                f.motion.pose.position.x as f32,
                f.motion.pose.position.y as f32,
                f.motion.pose.position.z as f32,
            ),
            rotation: Quat::from_xyzw(
                f.motion.pose.rotation.x as f32,
                f.motion.pose.rotation.y as f32,
                f.motion.pose.rotation.z as f32,
                f.motion.pose.rotation.w as f32,
            ),
            scale: Vec3::ONE,
        };
        let e = commands
            .spawn((
                Mesh3d(meshes.add(build_fiber_bark_mesh(spec))),
                MeshMaterial3d(bark_mats[spec.bark_layer as usize].clone()),
                tf,
            ))
            .id();
        fiber_entities.push((spec.fiber_id, e));
    }

    let dynamic_leaf_mesh = meshes.add(tree.build_leaf_mesh());
    commands.spawn((
        Mesh3d(dynamic_leaf_mesh.clone()),
        MeshMaterial3d(foliage_leaf_mat.clone()),
        Transform::IDENTITY,
    ));

    // Multi-cultivar PBR orchard apple library (6 realistic skins with lenticels, stripes & russeting).
    let apple_lib = build_apple_asset_library(&mut meshes, &mut images, &mut materials);

    let (tmpl_wood_raw, tmpl_foliage, tmpl_apples) = build_orchard_tree_template();
    let tmpl_wood = meshes.add(tmpl_wood_raw);
    let tmpl_leaf = tmpl_foliage.map(|mesh| meshes.add(mesh));
    for (t_idx, &(site, yaw_f64)) in tree.static_bg_sites.iter().enumerate() {
        let pos = Vec3::new(site.x as f32, site.y as f32, site.z as f32);
        let dist = pos.x.hypot(pos.z);
        let yaw = yaw_f64 as f32;
        let scale_var = 0.90 + 0.22 * (((t_idx * 37) % 19) as f32 / 18.0);
        let root_e = commands
            .spawn((
                Transform::from_translation(pos)
                    .with_rotation(Quat::from_rotation_y(yaw))
                    .with_scale(Vec3::splat(scale_var)),
                Visibility::default(),
            ))
            .id();
        let mut wood_entity = commands.spawn((
            Mesh3d(tmpl_wood.clone()),
            MeshMaterial3d(bark_mats[1].clone()),
            Transform::IDENTITY,
            ChildOf(root_e),
        ));
        if dist > 28.0 {
            wood_entity.insert(NotShadowCaster);
        }
        let lod = if dist <= 18.0 {
            0
        } else if dist <= 34.0 {
            1
        } else {
            2
        };
        let mut leaf_entity = commands.spawn((
            Mesh3d(tmpl_leaf[lod].clone()),
            Transform::IDENTITY,
            ChildOf(root_e),
        ));
        if dist <= 21.0 {
            leaf_entity.insert(MeshMaterial3d(wind_foliage.clone()));
        } else {
            leaf_entity.insert(MeshMaterial3d(foliage_leaf_mat.clone()));
        }
        if dist > 28.0 {
            leaf_entity.insert(NotShadowCaster);
        }
        let apple_limit = if dist <= 16.0 {
            14
        } else if dist <= 28.0 {
            6
        } else {
            0
        };
        for (ai, &mount) in tmpl_apples.iter().take(apple_limit).enumerate() {
            let spec = apple_specimen_params(500 + t_idx * 23 + ai, mount.anchor.z);
            let socket = MVec3::Z * (0.86 * spec.semi_axes[2]);
            let fruit = mount.fruit_pose(socket.z, spec.yaw as Real);
            let tip = fruit.rotation.conjugate() * (mount.anchor - fruit.position);
            let stem = stem_transform(socket, tip);
            let tf = z_up_to_y_up_transform(fruit, Vec3::ZERO);
            let ae = spawn_apple_visual(&mut commands, &apple_lib, spec, tf, Some(stem));
            commands.entity(ae.body).insert(ChildOf(root_e));
        }
    }

    // Three articulated Clearpath Husky A200 UGVs (`bin/gearbox/assets/husky.usd`, with 4 real
    // independent spinning wheels each): Husky #1 carries the 8-DOF arm; Shuttles #2 and #3 carry moving bins.
    let husky_path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("assets/husky.usd");
    let husky_bytes = std::fs::read(&husky_path).expect("read bin/gearbox/assets/husky.usd");
    let husky_source = usd_bevy::UsdSource::new(&husky_path, husky_bytes)
        .expect("open bin/gearbox/assets/husky.usd");
    let husky_handle = scenes.add(UsdScene {
        source: husky_source,
        textures: default(),
    });
    let husky1_root = commands
        .spawn((Transform::IDENTITY, Visibility::default()))
        .id();
    let husky1_scene_root = commands
        .spawn((
            Transform::from_translation(HUSKY_ARM_POS),
            Visibility::default(),
            UsdSceneRoot(husky_handle.clone()),
            ChildOf(husky1_root),
        ))
        .id();

    // Dark-titanium riser plate bolted flush onto Husky #1's top deck under the Kinova Gen3 base.
    let mat_dark_alu = materials.add(StandardMaterial {
        base_color: Color::srgb(0.11, 0.13, 0.16),
        metallic: 0.85,
        perceptual_roughness: 0.30,
        ..default()
    });
    let mat_silver_alu = materials.add(StandardMaterial {
        base_color: Color::srgb(0.72, 0.75, 0.79),
        metallic: 0.92,
        perceptual_roughness: 0.22,
        ..default()
    });
    let mat_kinova_shell = materials.add(StandardMaterial {
        base_color: Color::srgb(0.74, 0.76, 0.79),
        metallic: 0.45,
        perceptual_roughness: 0.34,
        ..default()
    });
    let mat_kinova_dark = materials.add(StandardMaterial {
        base_color: Color::srgb(0.13, 0.14, 0.16),
        metallic: 0.65,
        perceptual_roughness: 0.32,
        ..default()
    });
    let mat_brass = materials.add(StandardMaterial {
        base_color: Color::srgb(0.82, 0.64, 0.22),
        metallic: 0.92,
        perceptual_roughness: 0.22,
        ..default()
    });
    let mat_air_hose = materials.add(StandardMaterial {
        base_color: Color::srgb(0.06, 0.34, 0.72),
        perceptual_roughness: 0.38,
        ..default()
    });
    let mat_husky_yellow = materials.add(StandardMaterial {
        base_color: Color::srgb(0.92, 0.72, 0.08),
        metallic: 0.18,
        perceptual_roughness: 0.36,
        ..default()
    });
    // Industrial Z-axis telescoping linear elevator mast bolted onto Husky #1's top deck (y = 0.390..0.54 m).
    let deck_y = 0.390f32;
    let mast_top_y = ARM_BASE_Z as f32;
    let mast_h = mast_top_y - deck_y;
    // Heavy bolted base flange on Husky #1's deck.
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.24, 0.018, 0.24))),
        MeshMaterial3d(mat_dark_alu.clone()),
        Transform::from_xyz(0.0, deck_y + 0.009, 0.0),
        ChildOf(husky1_root),
    ));
    let base_bolt = meshes.add(Cylinder::new(0.005, 0.008));
    for &(bx, bz) in &[
        (-0.098f32, -0.098f32),
        (0.098, -0.098),
        (-0.098, 0.098),
        (0.098, 0.098),
        (0.0, -0.104),
        (0.0, 0.104),
        (-0.104, 0.0),
        (0.104, 0.0),
    ] {
        commands.spawn((
            Mesh3d(base_bolt.clone()),
            MeshMaterial3d(mat_silver_alu.clone()),
            Transform::from_xyz(bx, deck_y + 0.020, bz),
            ChildOf(husky1_root),
        ));
    }
    // Outer extruded dark-anodized elevator housing + Husky safety-yellow top collar ring.
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.155, mast_h, 0.155))),
        MeshMaterial3d(mat_dark_alu.clone()),
        Transform::from_xyz(0.0, deck_y + mast_h * 0.5, 0.0),
        ChildOf(husky1_root),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.166, 0.022, 0.166))),
        MeshMaterial3d(mat_husky_yellow.clone()),
        Transform::from_xyz(0.0, mast_top_y - 0.012, 0.0),
        ChildOf(husky1_root),
    ));
    // Twin vertical chrome guide rail collars on the outer mast sides.
    for sx in [-0.082f32, 0.082] {
        commands.spawn((
            Mesh3d(meshes.add(Cylinder::new(0.011, mast_h + 0.01))),
            MeshMaterial3d(mat_silver_alu.clone()),
            Transform::from_xyz(sx, deck_y + mast_h * 0.5, 0.0),
            ChildOf(husky1_root),
        ));
    }

    let mut sim = AppleHarvestSim::new(tree);
    if demo_mode.0 {
        sim.demo_record = true;
        sim.show_rim_dots = true;
    }
    if preview.as_ref().is_some_and(|p| p.0) {
        for _ in 0..(104.0 / SIM_DT) as u32 {
            for shuttle in &mut sim.field_transports {
                shuttle.step(SIM_DT);
            }
        }
    }

    // Moving inner telescoping Z-axis carriage column synced live to Body 0 (`bq[0]`, prismatic Z-lift).
    let bq_init = sim.state_a.body_q.host().unwrap();
    let lift_column_root = commands
        .spawn((
            z_up_to_y_up_transform(bq_init[0], Vec3::ZERO),
            Visibility::default(),
        ))
        .id();
    let rot_z_cyl = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    // Top mounting adapter plate directly beneath Kinova Gen3's `base_link` (`z_local = -0.018..0.0`).
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.105, 0.018))),
        MeshMaterial3d(mat_dark_alu.clone()),
        Transform::from_xyz(0.0, 0.0, -0.009).with_rotation(rot_z_cyl),
        ChildOf(lift_column_root),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.108, 0.007))),
        MeshMaterial3d(mat_husky_yellow.clone()),
        Transform::from_xyz(0.0, 0.0, -0.021).with_rotation(rot_z_cyl),
        ChildOf(lift_column_root),
    ));
    // Inner telescoping brushed-titanium column shaft scaled dynamically between Husky deck & lift plate
    // so it glides smoothly from q[0]=0..0.68 m without ever protruding below Husky's chassis.
    let init_top = bq_init[0].position.z as f32 - 0.020;
    let init_h = (init_top - (deck_y + 0.04)).max(0.05);
    let lift_shaft_mesh = meshes.add(Cylinder::new(0.056, 1.0));
    let lift_shaft_e = commands
        .spawn((
            Mesh3d(lift_shaft_mesh.clone()),
            MeshMaterial3d(mat_silver_alu.clone()),
            Transform::from_xyz(0.0, deck_y + 0.04 + init_h * 0.5, 0.0)
                .with_scale(Vec3::new(1.0, init_h, 1.0)),
        ))
        .id();

    // Load official Kinova Gen3 7-DOF CAD link meshes (with integrated wrist vision bracelet).
    let gen3_dir = gen3_dir();
    let mut arm_link_entities = Vec::with_capacity(8);
    let mut arm_link_assets = Vec::with_capacity(8);
    for (idx, spec) in GEN3_SPECS.iter().enumerate() {
        let Some(stl_name) = spec.stl else { continue };
        let mesh = meshes.add(load_binary_stl_mesh(&gen3_dir.join(stl_name)));
        let mat = if spec.dark_finish {
            mat_kinova_dark.clone()
        } else {
            mat_kinova_shell.clone()
        };
        let e = commands
            .spawn((
                Mesh3d(mesh.clone()),
                MeshMaterial3d(mat.clone()),
                z_up_to_y_up_transform(bq_init[idx], Vec3::ZERO),
            ))
            .id();
        arm_link_entities.push((idx, e));
        arm_link_assets.push((mesh, mat));
    }
    let field_mast = meshes.add(Cuboid::new(0.155, mast_h, 0.155));
    let field_collar = meshes.add(Cuboid::new(0.166, 0.022, 0.166));
    let field_tool = meshes.add(Cylinder::new(0.028, 0.068));
    let field_cup = meshes.add(build_bellows_cup_mesh(
        0.013,
        CUP_LIP_RADIUS as f32,
        CUP_HEIGHT as f32,
    ));
    let field_cup_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.04, 0.22, 0.50),
        ..default()
    });
    let field_rigs = sim
        .field_huskys
        .iter()
        .map(|husky| {
            let mut chassis = z_up_to_y_up_transform(husky.base, Vec3::ZERO);
            chassis.rotation *= Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
            let root = commands.spawn((chassis, Visibility::default())).id();
            commands.spawn((
                Transform::from_translation(HUSKY_ARM_POS),
                UsdSceneRoot(husky_handle.clone()),
                Visibility::default(),
                ChildOf(root),
            ));
            commands.spawn((
                Mesh3d(field_mast.clone()),
                MeshMaterial3d(mat_dark_alu.clone()),
                Transform::from_xyz(0.0, deck_y + mast_h * 0.5, 0.0),
                ChildOf(root),
            ));
            commands.spawn((
                Mesh3d(field_collar.clone()),
                MeshMaterial3d(mat_husky_yellow.clone()),
                Transform::from_xyz(0.0, mast_top_y - 0.012, 0.0),
                ChildOf(root),
            ));
            let lift_shaft = commands
                .spawn((
                    Mesh3d(lift_shaft_mesh.clone()),
                    MeshMaterial3d(mat_silver_alu.clone()),
                    Transform::from_xyz(0.0, deck_y + 0.04 + init_h * 0.5, 0.0)
                        .with_scale(Vec3::new(1.0, init_h, 1.0)),
                    ChildOf(root),
                ))
                .id();
            let poses = arm_motion::fk(&husky.q);
            let mut links = Vec::with_capacity(poses.len());
            for (i, (mesh, mat)) in arm_link_assets.iter().enumerate() {
                links.push(
                    commands
                        .spawn((
                            Mesh3d(mesh.clone()),
                            MeshMaterial3d(mat.clone()),
                            z_up_to_y_up_transform(husky.base.compose(&poses[i]), Vec3::ZERO),
                        ))
                        .id(),
                );
            }
            let tcp = commands
                .spawn((
                    z_up_to_y_up_transform(husky.base.compose(&poses[8]), Vec3::ZERO),
                    Visibility::default(),
                ))
                .id();
            links.push(tcp);
            commands.spawn((
                Mesh3d(field_tool.clone()),
                MeshMaterial3d(mat_dark_alu.clone()),
                Transform::from_xyz(0.0, 0.0, COLLAR_OFFSET_Z as f32 * 0.5)
                    .with_rotation(rot_z_cyl),
                ChildOf(tcp),
            ));
            commands.spawn((
                Mesh3d(field_cup.clone()),
                MeshMaterial3d(field_cup_mat.clone()),
                Transform::from_xyz(0.0, 0.0, COLLAR_OFFSET_Z as f32),
                ChildOf(tcp),
            ));
            FieldRig { links, lift_shaft }
        })
        .collect();

    // Shared pine bin meshes for both foreground shuttles and field transporters.
    let crate_mat = build_crate_wood_material(&mut images, &mut materials);
    let crate_corner_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.42, 0.30, 0.16),
        perceptual_roughness: 0.86,
        ..default()
    });
    let liner_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.16, 0.18, 0.15),
        perceptual_roughness: 0.95,
        ..default()
    });
    let bin_w = 0.46f32;
    let bin_l = 0.50f32;
    let post_w = 0.026f32;
    let bin_floor_mesh = meshes.add(Cuboid::new(bin_w - 0.008, 0.016, bin_l - 0.008));
    let bin_liner_mesh = meshes.add(Cuboid::new(bin_w - 0.036, 0.006, bin_l - 0.036));
    // Inset horizontal slats strictly between corner posts so no panels share coplanar faces at corners.
    let slat_x_mesh = meshes.add(Cuboid::new(bin_w - post_w * 2.0 - 0.004, 0.042, 0.011));
    let slat_z_mesh = meshes.add(Cuboid::new(0.011, 0.042, bin_l - post_w * 2.0 - 0.004));
    let post_mesh = meshes.add(Cuboid::new(post_w, 0.184, post_w));
    let local_bin_x = BIN_LOCAL_X as f32;
    let local_cy0 = CRATE_CENTER[2] as f32;
    let hx = bin_w * 0.5 - post_w * 0.5;
    let hz = bin_l * 0.5 - post_w * 0.5;

    let mut spawn_shuttle = |drive: HuskyDrive, loaded: bool| -> Entity {
        let root = commands
            .spawn((
                Transform::from_xyz(drive.x_yup as f32, 0.0, drive.z_yup as f32),
                Visibility::default(),
                UsdSceneRoot(husky_handle.clone()),
            ))
            .id();
        commands.spawn((
            Mesh3d(bin_floor_mesh.clone()),
            MeshMaterial3d(crate_mat.clone()),
            Transform::from_xyz(local_bin_x, local_cy0 + 0.008, 0.0),
            ChildOf(root),
        ));
        commands.spawn((
            Mesh3d(bin_liner_mesh.clone()),
            MeshMaterial3d(liner_mat.clone()),
            Transform::from_xyz(local_bin_x, local_cy0 + 0.019, 0.0),
            ChildOf(root),
        ));
        for dz in [bin_l * 0.5 - 0.011, -(bin_l * 0.5 - 0.011)] {
            for h in [0.052, 0.112, 0.168] {
                commands.spawn((
                    Mesh3d(slat_x_mesh.clone()),
                    MeshMaterial3d(crate_mat.clone()),
                    Transform::from_xyz(local_bin_x, local_cy0 + h, dz),
                    ChildOf(root),
                ));
            }
        }
        for dx in [bin_w * 0.5 - 0.011, -(bin_w * 0.5 - 0.011)] {
            for h in [0.052, 0.112, 0.168] {
                commands.spawn((
                    Mesh3d(slat_z_mesh.clone()),
                    MeshMaterial3d(crate_mat.clone()),
                    Transform::from_xyz(local_bin_x + dx, local_cy0 + h, 0.0),
                    ChildOf(root),
                ));
            }
        }
        for (cx, cz) in [(-hx, -hz), (hx, -hz), (-hx, hz), (hx, hz)] {
            commands.spawn((
                Mesh3d(post_mesh.clone()),
                MeshMaterial3d(crate_corner_mat.clone()),
                Transform::from_xyz(local_bin_x + cx, local_cy0 + 0.109, cz),
                ChildOf(root),
            ));
        }
        if loaded {
            for (layer, across, height) in [(0, 5, 0.060), (1, 4, 0.127), (2, 3, 0.189)] {
                for k in 0..across * across {
                    let x = 0.081 * ((k % across) as Real - (across - 1) as Real * 0.5);
                    let y = 0.086 * ((k / across) as Real - (across - 1) as Real * 0.5);
                    let z = Real::from(local_cy0) + height + 0.006 * (k as Real * 2.67).sin();
                    let pose = MTransform::new(
                        MVec3::new(x, y, z),
                        MQuat::from_rotation_z(1.57 * k as Real),
                    );
                    let spec = apple_specimen_params(780 + 25 * layer + k, 1.0);
                    let apple = spawn_apple_visual(
                        &mut commands,
                        &apple_lib,
                        spec,
                        z_up_to_y_up_transform(pose, Vec3::ZERO),
                        None,
                    );
                    commands.entity(apple.body).insert(ChildOf(root));
                }
            }
        }
        root
    };
    let shuttle_entities = [
        spawn_shuttle(sim.shuttles[0], false),
        spawn_shuttle(sim.shuttles[1], false),
    ];
    let transport_entities: Vec<_> = sim
        .field_transports
        .iter()
        .map(|v| spawn_shuttle(v.drive, v.loaded))
        .collect();

    // Dynamic physics canopy apples hanging on live breakable stems across all foreground trees.
    let mut canopy_apple_entities = Vec::with_capacity(sim.canopy_apples.len());
    for ca in &sim.canopy_apples {
        let tf = z_up_to_y_up_transform(ca.pose, Vec3::ZERO);
        let e = spawn_apple_visual(
            &mut commands,
            &apple_lib,
            ca.specimen,
            tf,
            Some(ca.render_stem()),
        );
        canopy_apple_entities.push(e);
    }

    // Live physics apples pre-loaded inside Shuttle #1's almost-full harvest bin.
    let mut crate_apple_entities = Vec::with_capacity(sim.crate_apples.len());
    for ca in &sim.crate_apples {
        let tf = z_up_to_y_up_transform(ca.pose, Vec3::ZERO);
        let e = spawn_apple_visual(&mut commands, &apple_lib, ca.specimen, tf, None);
        crate_apple_entities.push(e.body);
    }

    let mut apple_entities = Vec::with_capacity(sim.apples.len());
    for a in &sim.apples {
        let tf = z_up_to_y_up_transform(a.pose, Vec3::ZERO);
        let e = spawn_apple_visual(
            &mut commands,
            &apple_lib,
            a.specimen,
            tf,
            Some(a.render_stem()),
        );
        apple_entities.push(e);
    }

    // Sleek turned-cylinder CNC pneumatic vacuum end-effector mounted flush on link7 flange.
    let vacuum_tool_root = commands
        .spawn((
            z_up_to_y_up_transform(sim.tool_pose(), Vec3::ZERO),
            Visibility::default(),
        ))
        .id();

    let mat_led_idle = materials.add(StandardMaterial {
        base_color: Color::srgb(0.10, 0.45, 0.92),
        emissive: LinearRgba::new(0.10, 0.40, 1.1, 1.0),
        ..default()
    });
    let mat_led_sealed = materials.add(StandardMaterial {
        base_color: Color::srgb(0.10, 0.92, 0.38),
        emissive: LinearRgba::new(0.15, 1.8, 0.45, 1.0),
        ..default()
    });
    let mat_led_vent = materials.add(StandardMaterial {
        base_color: Color::srgb(0.98, 0.56, 0.08),
        emissive: LinearRgba::new(1.5, 0.70, 0.10, 1.0),
        ..default()
    });

    let rot_z_cyl = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    // 1. ISO-9409 anodized titanium flange + 8 stainless socket bolts (`z = 0.000..0.012`).
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0315, 0.012))),
        MeshMaterial3d(mat_dark_alu.clone()),
        Transform::from_xyz(0.0, 0.0, 0.006).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));
    let bolt_mesh = meshes.add(Cylinder::new(0.0022, 0.004));
    for k in 0..8 {
        let a = std::f32::consts::TAU * (k as f32) / 8.0;
        commands.spawn((
            Mesh3d(bolt_mesh.clone()),
            MeshMaterial3d(mat_silver_alu.clone()),
            Transform::from_xyz(0.025 * a.cos(), 0.025 * a.sin(), 0.013).with_rotation(rot_z_cyl),
            ChildOf(vacuum_tool_root),
        ));
    }
    // 2. Turned cylindrical brushed-aluminum Venturi vacuum generator housing (`z = 0.012..0.042`).
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0235, 0.030))),
        MeshMaterial3d(mat_silver_alu.clone()),
        Transform::from_xyz(0.0, 0.0, 0.027).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0245, 0.005))),
        MeshMaterial3d(mat_dark_alu.clone()),
        Transform::from_xyz(0.0, 0.0, 0.020).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0245, 0.005))),
        MeshMaterial3d(mat_dark_alu.clone()),
        Transform::from_xyz(0.0, 0.0, 0.034).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));
    // 3. Brass push-to-connect port + smooth curved blue polyurethane vacuum hose.
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0052, 0.012))),
        MeshMaterial3d(mat_brass.clone()),
        Transform::from_xyz(0.026, 0.0, 0.028)
            .with_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)),
        ChildOf(vacuum_tool_root),
    ));
    commands.spawn((
        Mesh3d(meshes.add(build_curved_hose_mesh())),
        MeshMaterial3d(mat_air_hose),
        Transform::IDENTITY,
        ChildOf(vacuum_tool_root),
    ));
    // 4. Vacuum status LED ring (`z = 0.042..0.046`).
    let led_ring_e = commands
        .spawn((
            Mesh3d(meshes.add(Cylinder::new(0.016, 0.004))),
            MeshMaterial3d(mat_led_idle.clone()),
            Transform::from_xyz(0.0, 0.0, 0.044).with_rotation(rot_z_cyl),
            ChildOf(vacuum_tool_root),
        ))
        .id();
    // 5. Turned stainless compliance rod + spring coils + brass hex collar + cup mount (`z = 0.046..0.068`).
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0068, 0.018))),
        MeshMaterial3d(mat_silver_alu.clone()),
        Transform::from_xyz(0.0, 0.0, 0.055).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));
    let coil_mesh = meshes.add(Torus::new(0.0088, 0.0106));
    for cz in [0.049, 0.053, 0.057] {
        commands.spawn((
            Mesh3d(coil_mesh.clone()),
            MeshMaterial3d(mat_silver_alu.clone()),
            Transform::from_xyz(0.0, 0.0, cz).with_rotation(rot_z_cyl),
            ChildOf(vacuum_tool_root),
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0115, 0.006))),
        MeshMaterial3d(mat_brass),
        Transform::from_xyz(0.0, 0.0, 0.0605).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.0138, 0.008))),
        MeshMaterial3d(mat_dark_alu),
        Transform::from_xyz(0.0, 0.0, 0.0655).with_rotation(rot_z_cyl),
        ChildOf(vacuum_tool_root),
    ));

    // Opaque deep industrial cobalt-silicone bellows material (clearly readable in daylight!).
    let silicone_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.04, 0.22, 0.50),
        metallic: 0.02,
        perceptual_roughness: 0.38,
        clearcoat: 0.25,
        clearcoat_perceptual_roughness: 0.28,
        double_sided: true,
        cull_mode: None,
        ..default()
    });

    let fem_mesh_handle = meshes.add(build_fem_bevy_mesh(
        sim.tier_b.vertex_positions().unwrap(),
        sim.tier_b.render_triangles(),
    ));
    let fem_cup_e = commands
        .spawn((
            Mesh3d(fem_mesh_handle.clone()),
            MeshMaterial3d(silicone_mat.clone()),
            Transform::IDENTITY,
        ))
        .id();

    let tier_a_cup_e = commands
        .spawn((
            Mesh3d(meshes.add(build_bellows_cup_mesh(
                0.0095,
                CUP_LIP_RADIUS as f32,
                CUP_HEIGHT as f32,
            ))),
            MeshMaterial3d(silicone_mat),
            Transform::from_xyz(0.0, 0.0, COLLAR_OFFSET_Z as f32),
            Visibility::Hidden,
            ChildOf(vacuum_tool_root),
        ))
        .id();

    let mat_sealed = materials.add(StandardMaterial {
        base_color: Color::srgb(0.12, 0.98, 0.45),
        emissive: LinearRgba::new(0.18, 1.6, 0.50, 1.0),
        ..default()
    });
    let mat_leak = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.25, 0.18),
        emissive: LinearRgba::new(1.5, 0.22, 0.15, 1.0),
        ..default()
    });
    let dot_mesh = meshes.add(Sphere::new(0.0015));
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
    let husky_scene_roots: Vec<_> = [husky1_scene_root, shuttle_entities[0], shuttle_entities[1]]
        .into_iter()
        .chain(transport_entities.iter().copied())
        .collect();
    let husky_wheels = vec![Vec::new(); husky_scene_roots.len()];
    commands.insert_resource(AppleDemoRes {
        sim,
        husky1_root,
        husky_scene_roots,
        husky_wheels,
        arm_link_entities,
        field_rigs,
        lift_column_root,
        lift_shaft_e,
        shuttle_entities,
        transport_entities,
        crate_apple_entities,
        fiber_entities,
        dynamic_leaf_mesh,
        wind_foliage,
        canopy_apple_entities,
        vacuum_tool_root,
        led_ring_e,
        apple_entities,
        fem_cup_e,
        fem_cup_mesh: fem_mesh_handle,
        tier_a_cup_e,
        rim_markers,
        mat_sealed,
        mat_leak,
        mat_led_idle,
        mat_led_sealed,
        mat_led_vent,
    });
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
    if keys.just_pressed(KeyCode::KeyC) {
        res.sim.show_rim_dots = !res.sim.show_rim_dots;
    }
    if keys.just_pressed(KeyCode::KeyL) {
        res.sim.leak_test_mode = !res.sim.leak_test_mode;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        res.sim.regrow_all_apples();
    }
    if keys.just_pressed(KeyCode::Space) {
        res.sim.paused = !res.sim.paused;
    }
}

#[allow(clippy::too_many_arguments)]
fn step_and_sync(
    time: Res<Time>,
    weather: Res<WeatherSettings>,
    mut res: ResMut<AppleDemoRes>,
    mut hud: ResMut<HudTimer>,
    mut headless_rec: Option<ResMut<HeadlessVideoRecorder>>,
    preview: Option<Res<FleetPreview>>,
    mut wheel_contacts: Option<ResMut<WheelContacts>>,
    usd_prims: Query<(Entity, &UsdPrimRef)>,
    parents: Query<&ChildOf>,
    mut transforms: Query<&mut Transform>,
    mut vis_q: Query<&mut Visibility>,
    mut mats: Query<&mut MeshMaterial3d<StandardMaterial>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut gizmos: Gizmos,
    mut windows: Query<&mut Window>,
) {
    let frame_dt = match headless_rec.as_deref_mut() {
        Some(rec) if rec.started && rec.source_frames < rec.target_frames => {
            rec.source_frames += 1;
            1.0 / f64::from(REC_FPS)
        }
        Some(_) => 0.0,
        None => time.delta_secs_f64(),
    };
    res.sim.video_t += frame_dt;

    // Manage timed simulator freeze-frame macro inspection of the open air-leaking suction rim.
    if res.sim.pause_inspect_state == 1 {
        res.sim.pause_inspect_t += frame_dt;
        if res.sim.pause_inspect_t >= 8.0 {
            res.sim.pause_inspect_state = 2;
            res.sim.paused = false;
        }
    }

    let (ws, wc) = (weather.wind_heading_deg as f64).to_radians().sin_cos();
    let wind_yup = MVec3::new(wc, 0.0, ws) * (weather.wind_speed_mps as f64);

    if !res.sim.paused && frame_dt > 0.0 && headless_rec.is_some() {
        for _ in 0..8 {
            res.sim.step_physics(SIM_DT, wind_yup);
            if res.sim.paused {
                break;
            }
        }
    } else if !res.sim.paused {
        res.sim.accumulator = (res.sim.accumulator + frame_dt).min(0.05);
        while res.sim.accumulator >= SIM_DT {
            res.sim.step_physics(SIM_DT, wind_yup);
            res.sim.accumulator -= SIM_DT;
            if res.sim.paused {
                res.sim.accumulator = 0.0;
                break;
            }
        }
    }

    if res.husky_wheels.iter().any(|w| w.len() < 4) {
        for (ent, prim) in &usd_prims {
            let p = prim.path.as_str();
            let Some(wheel) = [
                "wheel_front_left",
                "wheel_front_right",
                "wheel_back_left",
                "wheel_back_right",
            ]
            .iter()
            .position(|name| p.rsplit('/').next() == Some(*name)) else {
                continue;
            };
            let mut cur = ent;
            let mut owner_idx = None;
            for _ in 0..8 {
                if let Some(idx) = res.husky_scene_roots.iter().position(|&r| r == cur) {
                    owner_idx = Some(idx);
                    break;
                }
                if let Ok(ch) = parents.get(cur) {
                    cur = ch.parent();
                } else {
                    break;
                }
            }
            if let Some(idx) = owner_idx
                && !res.husky_wheels[idx].iter().any(|&(e, _, _)| e == ent)
            {
                let base_rot = transforms.get(ent).map_or(Quat::IDENTITY, |t| t.rotation);
                res.husky_wheels[idx].push((ent, base_rot, wheel));
                let bound: usize = res.husky_wheels.iter().map(Vec::len).sum();
                if bound == res.husky_scene_roots.len() * 4 {
                    println!(
                        "HUSKY_WHEELS: bound {bound} articulated USD wheel prims across {} driven Huskys",
                        res.husky_scene_roots.len()
                    );
                }
            }
        }
    }

    for (ent, s) in res
        .shuttle_entities
        .into_iter()
        .zip(res.sim.shuttles)
        .chain(
            res.transport_entities
                .iter()
                .copied()
                .zip(res.sim.field_transports.iter().map(|v| v.drive)),
        )
    {
        if let Ok(mut tf) = transforms.get_mut(ent) {
            tf.translation = Vec3::new(s.x_yup as f32, 0.0, s.z_yup as f32);
            tf.rotation =
                Quat::from_rotation_y(s.yaw as f32) * Quat::from_rotation_x(s.pitch_rad as f32);
        }
    }
    let drives = [
        res.sim.husky1_drive,
        res.sim.shuttles[0],
        res.sim.shuttles[1],
    ];
    for (hi, drive) in drives
        .iter()
        .copied()
        .chain(res.sim.field_transports.iter().map(|v| v.drive))
        .enumerate()
    {
        for &(wheel_e, base_rot, wheel) in &res.husky_wheels[hi] {
            if let Ok(mut tf) = transforms.get_mut(wheel_e) {
                tf.rotation = base_rot * Quat::from_rotation_x(drive.spin[wheel] as f32);
            }
        }
    }
    // Stamp real rolling wheel tracks into Gearbox's meadow grass (`WheelContacts`).
    if let Some(wc) = wheel_contacts.as_mut() {
        let wheel_offsets: [(f32, f32); 4] = [
            (HUSKY_TRACK_HALF, HUSKY_WHEELBASE_HALF),
            (-HUSKY_TRACK_HALF, HUSKY_WHEELBASE_HALF),
            (HUSKY_TRACK_HALF, -HUSKY_WHEELBASE_HALF),
            (-HUSKY_TRACK_HALF, -HUSKY_WHEELBASE_HALF),
        ];
        for (hi, drive) in drives.iter().enumerate() {
            let rot = Quat::from_rotation_y(drive.yaw as f32);
            let centre = Vec3::new(drive.x_yup as f32, 0.0, drive.z_yup as f32)
                + if hi == 0 {
                    rot * HUSKY_ARM_POS
                } else {
                    Vec3::ZERO
                };
            let anchor = centre.xz();
            let forward = (rot * Vec3::Z).xz();
            let dir = if Vec2::new(drive.vx_yup as f32, drive.vz_yup as f32).dot(forward) < -0.01 {
                -forward
            } else {
                forward
            };
            for (wi, &(ox, oz)) in wheel_offsets.iter().enumerate() {
                let point = centre + rot * Vec3::new(ox, 0.0, oz);
                wc.contacts.push(WheelContact {
                    position: point,
                    direction: dir,
                    width: 0.1143,
                    scrub: (0.12 + 0.75 * drive.wheel_slip[wi] as f32).clamp(0.08, 1.0),
                    travelled: drive.travelled_m as f32,
                    anchor,
                    centreline: point.xz(),
                    length: Some(0.14),
                    ground_kpa: if hi == 0 { 82.0 } else { 68.0 },
                    wheel: (hi as u64) * 10 + (wi as u64) + 1,
                });
            }
        }
    }
    for (k, &ent) in res.crate_apple_entities.iter().enumerate() {
        if let Ok(mut tf) = transforms.get_mut(ent) {
            *tf = z_up_to_y_up_transform(res.sim.crate_apples[k].pose, Vec3::ZERO);
        }
    }

    // Update subtle corner caption pill for headless video recording.
    if let Some(rec) = headless_rec.as_mut() {
        let v = res.sim.last_vacuum;
        let sealed_n = res.sim.last_rim_nodes.iter().filter(|n| n.sealed).count();
        let total_n = res.sim.last_rim_nodes.len().max(1);
        let lift_m = res.sim.state_a.joint_q.host().unwrap()[0];
        let bin_num = res.sim.active_shuttle + 1;

        let transporters = res.sim.field_transports.len() + res.sim.shuttles.len();
        let harvesters = res.sim.field_huskys.len() + 1;
        rec.caption = if res.sim.video_t >= 115.0 || preview.as_ref().is_some_and(|p| p.0) {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: format!(
                    "ORCHARD FLEET  |  {harvesters} HARVESTERS + {transporters} TRANSPORTERS"
                ),
                subtitle: format!("490 TREES  |  {harvesters} KINOVA ARMS IN ONE GPU IK BATCH"),
            }
        } else if res.sim.pause_inspect_state == 1 {
            CornerCaption {
                dot_rgb: [255, 86, 62],
                title: "SIM PAUSED - OPEN GAP LETS AIR IN -> NO PRESSURE (0.0 KPA)".into(),
                subtitle: format!(
                    "SEAL {sealed_n}/{total_n} NODES  |  AIR LEAK {:.0} L/MIN  |  CANNOT GRAB",
                    v.leak_flow_lpm
                ),
            }
        } else if res.sim.showing_cup_flex() {
            CornerCaption {
                dot_rgb: [103, 200, 255],
                title: "FLEXIBLE SILICONE RIM CONFORMS TO THE APPLE".into(),
                subtitle: format!(
                    "LIP DEFLECTION {:.1} MM  |  SEAL {sealed_n}/{total_n}  |  VAC {:.1} KPA",
                    res.sim.rim_flex_mm, v.gauge_pressure_kpa
                ),
            }
        } else if res.sim.video_t < 3.4 {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: "8-DOF HUSKY + KINOVA AUTONOMOUS ORCHARD HARVEST".into(),
                subtitle: format!(
                    "GEARBOX + MOLLA  |  {} HUSKYS  |  GPU IK + FEM SUCTION",
                    harvesters + transporters
                ),
            }
        } else if res.sim.stage == HarvestStage::RepositionForRetry {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: "HUSKY REPOSITIONS FOR A BETTER ANGLE".into(),
                subtitle: "SAME APPLE  |  ALIGN THE RIM BEFORE RETRYING".into(),
            }
        } else if res.sim.stage == HarvestStage::Approach
            && res.sim.first_tree_delivered == 1
            && res.sim.demo_leak_done
        {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: "RETRYING THE SAME APPLE WITH THE RIM ALIGNED".into(),
                subtitle: "FIRST TREE  |  1 OF 2 APPLES IN BIN".into(),
            }
        } else if res.sim.stage == HarvestStage::FirstTreeBlocked {
            CornerCaption {
                dot_rgb: [255, 168, 56],
                title: "FIRST TREE NOT FINISHED".into(),
                subtitle: "HUSKY HOLDS POSITION".into(),
            }
        } else if res.sim.stage == HarvestStage::DriveToApple {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: "REPOSITIONING MOBILE HUSKY FLEET TO NEXT CANOPY ZONE".into(),
                subtitle: if res.sim.first_tree_delivered == 2 && res.sim.harvested_count == 2 {
                    "FIRST TREE COMPLETE  |  BOTH APPLES IN BINS".into()
                } else {
                    format!(
                        "HUSKY #1 + HUSKY #3 CONVOY  |  HARVESTED: {} APPLES",
                        res.sim.harvested_count
                    )
                },
            }
        } else if res.sim.stage == HarvestStage::WaitForShuttle {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: "BIN #1 FULL - HUSKY #2 DEPARTING, EMPTY HUSKY #3 DOCKING".into(),
                subtitle: "LIVE MOVING-BIN RIGID-BODY APPLE PHYSICS".into(),
            }
        } else if (res.sim.stage == HarvestStage::AbortRetract && res.sim.leak_test_mode)
            || (res.sim.pause_inspect_state == 2 && res.sim.leak_test_mode)
        {
            CornerCaption {
                dot_rgb: [255, 168, 56],
                title: "SIM RESUMED - NO PRESSURE DETECTED -> ABORTED".into(),
                subtitle: "NO SUCTION GRIP  |  RETRACTING TO RETRY THIS APPLE".into(),
            }
        } else if res.sim.stage == HarvestStage::AbortRetract {
            CornerCaption {
                dot_rgb: [255, 168, 56],
                title: "NO VACUUM LOCK - REPOSITIONING TO NEXT APPLE".into(),
                subtitle: format!(
                    "VAC {:.1} KPA  |  SEAL {sealed_n}/{total_n}  |  Z-LIFT +{lift_m:.2}M",
                    v.gauge_pressure_kpa
                ),
            }
        } else if res.sim.leak_test_mode {
            CornerCaption {
                dot_rgb: [255, 168, 56],
                title: "SUCTION CUP NOT FULLY TOUCHING APPLE".into(),
                subtitle: format!(
                    "VAC {:.1} KPA  |  SEAL {sealed_n}/{total_n}  |  AIR LEAK {:.0} L/MIN",
                    v.gauge_pressure_kpa, v.leak_flow_lpm
                ),
            }
        } else if res.sim.stage == HarvestStage::HoldFruit {
            CornerCaption {
                dot_rgb: [255, 168, 56],
                title: "PLACEMENT STOPPED - VACUUM STILL ON".into(),
                subtitle: "APPLE HELD CLEAR UNTIL THE BIN CAN BE REACHED".into(),
            }
        } else if res.sim.stage == HarvestStage::Place {
            CornerCaption {
                dot_rgb: [52, 232, 128],
                title: format!("LOWERING APPLE GENTLY INTO BIN #{bin_num}"),
                subtitle: "VACUUM HOLDS UNTIL THE APPLE IS JUST ABOVE ITS SUPPORT".into(),
            }
        } else if res.sim.stage == HarvestStage::Release {
            CornerCaption {
                dot_rgb: [52, 232, 128],
                title: format!("RELEASING APPLE GENTLY INTO BIN #{bin_num}"),
                subtitle: format!(
                    "VENTING AT PLACEMENT HEIGHT  |  VAC {:.1} KPA",
                    v.gauge_pressure_kpa
                ),
            }
        } else if res.sim.demo_leak_done {
            let status = if res.sim.pressure_confirmed_carry {
                "VACUUM LOCKED - DELIVERING TO BIN #2"
            } else {
                "TRYING NEXT HIGH-CANOPY APPLE (8TH-DOF Z-LIFT)"
            };
            CornerCaption {
                dot_rgb: [52, 232, 128],
                title: status.into(),
                subtitle: format!(
                    "VAC {:.1} KPA  |  SEAL {:.0}%  |  Z-LIFT +{lift_m:.2}M  |  BIN #{bin_num}",
                    v.gauge_pressure_kpa,
                    v.sealed_fraction * 100.0
                ),
            }
        } else if res.sim.pressure_confirmed_carry {
            CornerCaption {
                dot_rgb: [52, 232, 128],
                title: "FULL RIM SEAL - VACUUM LOCKED -> GENTLE HARVEST".into(),
                subtitle: format!(
                    "VAC {:.1} KPA  |  SEAL {:.0}%  |  DELIVERING TO BIN #{bin_num}",
                    v.gauge_pressure_kpa,
                    v.sealed_fraction * 100.0
                ),
            }
        } else {
            CornerCaption {
                dot_rgb: [88, 188, 255],
                title: format!("APPROACHING APPLE -> BIN #{bin_num}"),
                subtitle: format!(
                    "VAC {:.1} KPA  |  Z-LIFT +{lift_m:.2}M  |  1:1 REAL-TIME",
                    v.gauge_pressure_kpa
                ),
            }
        };
    }

    // Sync mobile Harvester Husky #1 + telescoping Z-axis lift column + Kinova Gen3 7-DOF rigid links.
    if let Ok(mut tf) = transforms.get_mut(res.husky1_root) {
        *tf = z_up_to_y_up_transform(res.sim.arm_frame(), Vec3::ZERO);
        tf.rotation *= Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    }
    let b0_world = res.sim.arm_body_pose_world(0);
    if let Ok(mut tf) = transforms.get_mut(res.lift_column_root) {
        *tf = z_up_to_y_up_transform(b0_world, Vec3::ZERO);
    }
    if let Ok(mut tf) = transforms.get_mut(res.lift_shaft_e) {
        let base_y = 0.430f32;
        let top_y = (b0_world.position.z as f32 - 0.020).max(base_y + 0.04);
        let h = top_y - base_y;
        tf.translation = Vec3::new(
            res.sim.husky1_drive.x_yup as f32,
            base_y + h * 0.5,
            res.sim.husky1_drive.z_yup as f32,
        );
        tf.scale = Vec3::new(1.0, h, 1.0);
    }
    for &(idx, ent) in &res.arm_link_entities {
        if let Ok(mut tf) = transforms.get_mut(ent) {
            *tf = z_up_to_y_up_transform(res.sim.arm_body_pose_world(idx), Vec3::ZERO);
        }
    }
    for (rig, husky) in res.field_rigs.iter().zip(&res.sim.field_huskys) {
        let poses = arm_motion::fk(&husky.q);
        for (&entity, pose) in rig.links.iter().zip(&poses) {
            if let Ok(mut tf) = transforms.get_mut(entity) {
                *tf = z_up_to_y_up_transform(husky.base.compose(pose), Vec3::ZERO);
            }
        }
        if let Ok(mut tf) = transforms.get_mut(rig.lift_shaft) {
            let h = (poses[0].position.z as f32 - 0.45).max(0.05);
            tf.translation.y = 0.43 + h * 0.5;
            tf.scale.y = h;
        }
    }

    // Sync live Molla StrandModel wooden branch fibers!
    for &(fid, ent) in &res.fiber_entities {
        if let Some(f) = res.sim.tree.model.fiber(fid)
            && let Ok(mut tf) = transforms.get_mut(ent)
        {
            tf.translation = Vec3::new(
                f.motion.pose.position.x as f32,
                f.motion.pose.position.y as f32,
                f.motion.pose.position.z as f32,
            );
            tf.rotation = Quat::from_xyzw(
                f.motion.pose.rotation.x as f32,
                f.motion.pose.rotation.y as f32,
                f.motion.pose.rotation.z as f32,
                f.motion.pose.rotation.w as f32,
            );
        }
    }

    // Sync live 6-DOF aerodynamic LeafBody/Petiole canopy leaves!
    if let Some(mut leaf_mesh) = meshes.get_mut(&res.dynamic_leaf_mesh) {
        res.sim.tree.sync_leaf_mesh(&mut leaf_mesh);
    }

    // Sync live dynamic stem-pendulum canopy apples (gravity + wind + arm contact physics).
    for (entity, apple) in res
        .canopy_apple_entities
        .iter()
        .zip(&res.sim.canopy_apples)
        .chain(res.apple_entities.iter().zip(&res.sim.apples))
    {
        if let Ok(mut tf) = transforms.get_mut(entity.body) {
            *tf = z_up_to_y_up_transform(apple.pose, Vec3::ZERO);
        }
        if let Ok(mut stem) = transforms.get_mut(entity.stem) {
            *stem = apple.render_stem();
        }
    }

    // Sync CNC pneumatic vacuum end-effector onto `link7`'s flange (in world frame with mobile Husky #1).
    if let Ok(mut tf) = transforms.get_mut(res.vacuum_tool_root) {
        *tf = z_up_to_y_up_transform(res.sim.tool_pose(), Vec3::ZERO);
    }
    if let Ok(mut m) = mats.get_mut(res.led_ring_e) {
        let p_kpa = res.sim.last_vacuum.gauge_pressure_kpa;
        m.0 = if res.sim.last_vacuum.is_sealed && p_kpa <= VACUUM_LOCK_KPA {
            res.mat_led_sealed.clone()
        } else if matches!(
            res.sim.stage,
            HarvestStage::AbortRetract | HarvestStage::Release
        ) || (res.sim.stage == HarvestStage::Seal
            && p_kpa > VACUUM_LOST_KPA
            && res.sim.last_vacuum.leak_flow_lpm > 5.0)
        {
            res.mat_led_vent.clone()
        } else {
            res.mat_led_idle.clone()
        };
    }

    let is_fem = res.sim.active_tier == CupTier::TierBFemRubber;
    if let Ok(mut v) = vis_q.get_mut(res.fem_cup_e) {
        *v = if is_fem {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if let Ok(mut v) = vis_q.get_mut(res.tier_a_cup_e) {
        *v = if is_fem {
            Visibility::Hidden
        } else {
            Visibility::Visible
        };
    }

    if is_fem {
        if let Some(mut m) = meshes.get_mut(&res.fem_cup_mesh)
            && let Ok(verts) = res.sim.tier_b.vertex_positions()
        {
            *m = build_fem_bevy_mesh(verts, res.sim.tier_b.render_triangles());
        }
    } else if let Ok(mut tf) = transforms.get_mut(res.tier_a_cup_e) {
        let squish =
            1.0 - 0.14 * (res.sim.last_vacuum.pressure_diff_pa / 70_000.0).clamp(0.0, 1.0) as f32;
        tf.scale = Vec3::new(
            1.0 + (1.0 - squish) * 0.35,
            1.0 + (1.0 - squish) * 0.35,
            squish,
        );
    }

    let show_dots = res.sim.show_rim_dots && !res.sim.showing_cup_flex();
    let mat_s = res.mat_sealed.clone();
    let mat_l = res.mat_leak.clone();
    let lip_center_y = z_up_to_y_up_vec(res.sim.lip_pose().position);
    let draw_leak_arrows = show_dots
        && res.sim.pump_override
        && res.sim.last_vacuum.leak_flow_lpm > 4.0
        && !res.sim.last_vacuum.is_sealed;
    for (i, &ent) in res.rim_markers.iter().enumerate() {
        if show_dots && let Some(rn) = res.sim.last_rim_nodes.get(i) {
            if let Ok(mut v) = vis_q.get_mut(ent) {
                *v = Visibility::Visible;
            }
            let pos_y = z_up_to_y_up_vec(rn.world_pos);
            if let Ok(mut tf) = transforms.get_mut(ent) {
                tf.translation = pos_y;
            }
            if let Ok(mut m) = mats.get_mut(ent) {
                m.0 = if rn.sealed {
                    mat_s.clone()
                } else {
                    mat_l.clone()
                };
            }
            if draw_leak_arrows && !rn.sealed && i % 2 == 0 {
                let radial = (pos_y - lip_center_y).normalize_or_zero();
                let start = pos_y + radial * 0.024;
                let end = pos_y - radial * 0.004;
                gizmos.arrow(start, end, Color::srgb(1.0, 0.36, 0.16));
            }
        } else if let Ok(mut v) = vis_q.get_mut(ent) {
            *v = Visibility::Hidden;
        }
    }

    hud.0 += time.delta_secs();
    if hud.0 >= 0.10 {
        hud.0 = 0.0;
        let tier_s = match res.sim.active_tier {
            CupTier::TierAFastRim => "Tier A (Fast Rim-Seal)",
            CupTier::TierBFemRubber => "Tier B (Neo-Hookean Rubber FEM)",
        };
        let strat_s = match res.sim.strategy {
            HarvestStrategy::TwistBendPull => "Twist+Bend+Pull",
            HarvestStrategy::StraightPull => "StraightPull",
        };
        let active = &res.sim.apples[res.sim.active_apple];
        let stem_s = if active.stem.attached {
            format!("ATT({:.0}%)", active.stem.last_yield_ratio * 100.0)
        } else {
            "SNAPPED!".into()
        };
        let attached_leaves = res.sim.tree.attached_leaf_count();
        let v = res.sim.last_vacuum;
        if res.sim.demo_record {
            let sealed_n = res.sim.last_rim_nodes.iter().filter(|n| n.sealed).count();
            let total_n = res.sim.last_rim_nodes.len().max(1);
            let mode = if res.sim.pause_inspect_state == 1 {
                "PAUSED"
            } else if res.sim.leak_test_mode {
                "LEAK"
            } else {
                "SEAL"
            };
            let lift_m = res.sim.state_a.joint_q.host().unwrap()[0];
            let w_rel = (res.sim.apples[res.sim.active_apple].qd.angular
                - res.sim.tool_vel_world().angular)
                .length();
            println!(
                "DEMO_TELEM vt={:.2} sim_t={:.2} stage={:?} mode={mode} lift={lift_m:.2}m vac={:.1}kPa w_rel={w_rel:.3} seal={:.0}% nodes={sealed_n}/{total_n} leak={:.1}L/m force={:.1}N p_carry={} bin={} s0_z={:.2}({:.0}d) s1_z={:.2}({:.0}d) crate={}",
                res.sim.video_t,
                res.sim.demo_t,
                res.sim.stage,
                v.gauge_pressure_kpa,
                v.sealed_fraction * 100.0,
                v.leak_flow_lpm,
                res.sim.last_suction_n,
                res.sim.pressure_confirmed_carry,
                res.sim.active_shuttle + 1,
                res.sim.shuttles[0].z_yup,
                res.sim.shuttles[0].wheel_angle().to_degrees(),
                res.sim.shuttles[1].z_yup,
                res.sim.shuttles[1].wheel_angle().to_degrees(),
                res.sim.harvested_count,
            );
        }
        if let Ok(mut win) = windows.single_mut() {
            let p_state = if res.sim.pressure_confirmed_carry {
                "HOLDING"
            } else {
                "EMPTY"
            };
            win.title = format!(
                "Gearbox Orchard | {tier_s} | Stage:{:?} | Vac {:.1}kPa ({p_state}) | Seal {:.0}% | Leak {:.1}L/m | F={:.1}N | Stem:{stem_s} | Leaves:{attached_leaves}/{} | {strat_s} | Crate:{} [L:LeakTest M:Tier T:Strat V:Pump C:Dots R:Regrow]",
                res.sim.stage,
                v.gauge_pressure_kpa,
                v.sealed_fraction * 100.0,
                v.leak_flow_lpm,
                res.sim.last_suction_n,
                res.sim.tree.leaves.len(),
                res.sim.harvested_count,
            );
        }
    }
}

fn update_leaf_wind(
    res: Res<AppleDemoRes>,
    ambient: Res<AmbientWind>,
    mut mats: ResMut<Assets<WindFoliage>>,
) {
    if !res.sim.paused
        && let Some(mut mat) = mats.get_mut(&res.wind_foliage)
    {
        let (s, c) = ambient.heading_deg.to_radians().sin_cos();
        mat.extension.air = Vec4::new(
            c,
            s,
            ambient.speed_mps.clamp(0.0, 5.0),
            res.sim.demo_t as f32,
        );
        mat.extension.center = Vec2::new(
            res.sim.husky1_drive.x_yup as f32,
            res.sim.husky1_drive.z_yup as f32,
        );
    }
}

fn run_headless_check() {
    for (tier, name) in [
        (CupTier::TierBFemRubber, "Tier B (Neo-Hookean Rubber FEM)"),
        (CupTier::TierAFastRim, "Tier A (Fast Rim-Seal)"),
    ] {
        let tree = DynamicAppleTree::build(MVec3::from_array(TREE_BASE_YUP), 0.88);
        let rest_anchor = tree.mount_world_zup(tree.harvest_mounts[0]);
        let n_fibers = tree.model.fibers().len();
        let n_leaves = tree.leaves.len();
        let n_harvest = tree.harvest_mounts.len();
        let n_canopy = tree.canopy_mounts.len();
        let mut sim = AppleHarvestSim::new(tree);
        sim.active_tier = tier;
        let mut max_vac = 0.0f64;
        let mut max_f = 0.0f64;
        let mut max_branch_mm = 0.0f64;
        let mut snapped_at = None;
        let wind = MVec3::new(2.2, 0.0, 0.8);
        for step in 0..4200 {
            sim.step_physics(SIM_DT, wind);
            max_vac = max_vac.min(sim.last_vacuum.gauge_pressure_kpa);
            max_f = max_f.max(sim.last_suction_n);
            let cur_a = sim.tree.mount_world_zup(sim.apples[0].mount);
            max_branch_mm = max_branch_mm.max(cur_a.distance(rest_anchor) * 1000.0);
            if !sim.apples[0].stem.attached && snapped_at.is_none() {
                snapped_at = Some(step as f64 * SIM_DT);
            }
        }
        println!(
            "SUMMARY {name} ({n_fibers} wood fibers, {n_leaves} 6-DOF leaves, {n_harvest} harvest + {n_canopy} canopy apples): peak_vac={max_vac:.1} kPa, peak_F={max_f:.1} N, branch_flex={max_branch_mm:.1} mm, first_snap={snapped_at:?}s, crate_count={}",
            sim.harvested_count,
        );
    }

    // Verify real pneumatic air-leak physics: tilted/offset rim leaks air and CANNOT grab apple.
    let tree = DynamicAppleTree::build(MVec3::from_array(TREE_BASE_YUP), 0.88);
    let mut sim = AppleHarvestSim::new(tree);
    sim.active_tier = CupTier::TierBFemRubber;
    sim.leak_test_mode = true;
    let mut min_vac = 0.0f64;
    let mut max_f = 0.0f64;
    let mut max_seal = 0.0f64;
    let mut max_leak_lpm = 0.0f64;
    let wind = MVec3::new(1.5, 0.0, 0.4);
    for _ in 0..1000 {
        sim.step_physics(SIM_DT, wind);
        min_vac = min_vac.min(sim.last_vacuum.gauge_pressure_kpa);
        max_f = max_f.max(sim.last_suction_n);
        max_seal = max_seal.max(sim.last_vacuum.sealed_fraction);
        max_leak_lpm = max_leak_lpm.max(sim.last_vacuum.leak_flow_lpm);
    }
    println!(
        "SUMMARY Air-Leak Test (Tier B tilted/offset): peak_vac={min_vac:.1} kPa, max_seal={:.0}%, max_leak={max_leak_lpm:.1} L/min, peak_F={max_f:.1} N, still_attached={}, crate_count={}",
        max_seal * 100.0,
        sim.apples[0].stem.attached,
        sim.harvested_count,
    );
}

fn run_headless_leak_check() {
    let tree = DynamicAppleTree::build(MVec3::from_array(TREE_BASE_YUP), 0.88);
    let mut sim = AppleHarvestSim::new(tree);
    sim.active_tier = CupTier::TierBFemRubber;
    sim.leak_test_mode = true;
    let mut min_vac = 0.0f64;
    let mut max_f = 0.0f64;
    let mut max_seal = 0.0f64;
    let mut max_leak_lpm = 0.0f64;
    let mut entered_carry = false;
    let mut triggered_pressure_abort = false;
    let wind = MVec3::new(1.5, 0.0, 0.4);
    for _ in 0..1600 {
        sim.step_physics(SIM_DT, wind);
        min_vac = min_vac.min(sim.last_vacuum.gauge_pressure_kpa);
        max_f = max_f.max(sim.last_suction_n);
        max_seal = max_seal.max(sim.last_vacuum.sealed_fraction);
        max_leak_lpm = max_leak_lpm.max(sim.last_vacuum.leak_flow_lpm);
        if sim.stage == HarvestStage::Carry {
            entered_carry = true;
        }
        if sim.stage == HarvestStage::AbortRetract {
            triggered_pressure_abort = true;
        }
    }
    println!(
        "SUMMARY Air-Leak Pressure-Detection Test: peak_vac={min_vac:.1} kPa, max_seal={:.0}%, max_leak={max_leak_lpm:.1} L/min, peak_F={max_f:.1} N, pressure_abort={triggered_pressure_abort}, entered_carry={entered_carry}, still_attached={}, crate_count={}",
        max_seal * 100.0,
        sim.apples[0].stem.attached,
        sim.harvested_count,
    );
}

fn run_headless_demo_check(seconds: f64) {
    let tree = DynamicAppleTree::build(MVec3::from_array(TREE_BASE_YUP), 1.0);
    for (idx, &m) in tree.harvest_mounts.iter().take(5).enumerate() {
        let p = z_up_to_y_up_vec(tree.mount_world_zup(m));
        let (cy, cp, occ) = tree.best_clear_macro_pose(p, 0.30, 2.25, 0.14, 1.35, 4.85, &[]);
        println!(
            "MOUNT[{idx}] pos_yup=({:.2},{:.2},{:.2}) best_clear=({:.2},{:.2},occ={occ})",
            p.x, p.y, p.z, cy, cp
        );
    }
    let mut sim = AppleHarvestSim::new(tree);
    sim.demo_record = true;
    sim.show_rim_dots = true;
    let wind = MVec3::new(2.2, 0.0, 0.8);
    let dt = 1.0 / 30.0;
    let mut last_stage = sim.stage;
    let mut last_pause = sim.pause_inspect_state;
    for frame in 0..(seconds * 30.0).round() as u32 {
        sim.video_t += dt;
        if sim.pause_inspect_state == 1 {
            sim.pause_inspect_t += dt;
            if sim.pause_inspect_t >= 8.0 {
                sim.pause_inspect_state = 2;
                sim.paused = false;
            }
        }
        if !sim.paused {
            for _ in 0..8 {
                sim.step_physics(SIM_DT, wind);
                if sim.paused {
                    break;
                }
            }
        }
        if sim.stage != last_stage || sim.pause_inspect_state != last_pause || frame % 300 == 0 {
            last_stage = sim.stage;
            last_pause = sim.pause_inspect_state;
            let deflected = sim
                .tree
                .leaf_deflect
                .iter()
                .filter(|d| d.length() > 0.004)
                .count();
            let w_rel =
                (sim.apples[sim.active_apple].qd.angular - sim.tool_vel_world().angular).length();
            println!(
                "EVENT vt={:.2}s stage={:?} pause={} leak={} vac={:.1}kPa w_rel={:.3} lift={:.2}m h1_z={:.2}({:.0}deg) s0_z={:.2}({:.0}deg) s1_z={:.2}({:.0}deg) bin={} crate={} clear=({:.2},{:.2},occ={}) leaf_hits={deflected}",
                sim.video_t,
                sim.stage,
                sim.pause_inspect_state,
                sim.leak_test_mode,
                sim.last_vacuum.gauge_pressure_kpa,
                w_rel,
                sim.state_a.joint_q.host().unwrap()[0],
                sim.husky1_drive.z_yup,
                sim.husky1_drive.wheel_angle().to_degrees(),
                sim.shuttles[0].z_yup,
                sim.shuttles[0].wheel_angle().to_degrees(),
                sim.shuttles[1].z_yup,
                sim.shuttles[1].wheel_angle().to_degrees(),
                sim.active_shuttle + 1,
                sim.harvested_count,
                sim.macro_clear_yaw,
                sim.macro_clear_pitch,
                sim.macro_occluders,
            );
        }
    }
    sim.report_demo();
}

fn default_video_path() -> PathBuf {
    let home = std::env::var_os("HOME").map_or_else(|| PathBuf::from("/tmp"), PathBuf::from);
    home.join("Videos")
        .join("gearbox")
        .join("apple_suction_demo.mp4")
}

fn run_headless_record(out_path: PathBuf, duration_s: f64, fleet_preview: bool) {
    let width = 1920u32;
    let height = 1080u32;
    let out_for_app = out_path.clone();
    println!(
        "gearbox-recorder: headless {width}x{height}@{REC_FPS}fps ({duration_s:.1}s, 1:1 real-time) -> {}",
        out_path.display()
    );

    let configure_plugins = |group: PluginGroupBuilder| {
        group
            .set(bevy::asset::AssetPlugin {
                file_path: "/".to_string(),
                unapproved_path_mode: bevy::asset::UnapprovedPathMode::Allow,
                ..default()
            })
            .set(RenderPlugin {
                synchronous_pipeline_compilation: true,
                ..default()
            })
            .disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>()
    };

    let mut renderer = BevyViewportRenderer::new(
        BevyViewportTexture::new(width, height),
        None,
        Some(Arc::new(configure_plugins)),
        Some(Arc::new(move |app: &mut App| {
            let mut weather = WeatherSettings::default();
            weather.wind_speed_mps = 2.6;
            weather.wind_gustiness = 0.65;

            app.add_plugins((
                UsdPlugin,
                usd_bevy::asset::UsdAssetPlugin,
                WeatherPlugin,
                FieldsPlugin {
                    layout: serde_json::from_str(r#"{"default":"grassland","fields":[]}"#)
                        .expect("grassland layout"),
                    ..default()
                },
                BiomesPlugin,
                OrchardWindPlugin,
            ))
            .insert_resource(SuctionDemoMode(true))
            .insert_resource(FleetPreview(fleet_preview))
            .insert_resource(weather)
            .insert_resource(Covers::built_in())
            .insert_resource(Biomes::new(Land::Grassland).under(Climate::default()))
            .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
                1.0 / f64::from(REC_FPS),
            )))
            .insert_resource(HeadlessVideoRecorder::spawn(
                out_for_app.clone(),
                UVec2::new(width, height),
                duration_s,
            ))
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                (
                    sync_world_wind,
                    orbit_camera_system,
                    step_and_sync,
                    update_leaf_wind,
                    drive_headless_recorder,
                )
                    .chain(),
            );

            if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
                render_app
                    .init_gpu_resource::<HeadlessGpuFrames>()
                    .add_systems(Render, headless_gpu_complete.in_set(RenderSystems::Cleanup));
            }
        })),
    );

    let mut last_log_frame = 0u64;
    loop {
        renderer.render_next_texture();
        let (frames, target, done) = renderer
            .world_mut()
            .get_resource::<HeadlessVideoRecorder>()
            .map_or((0, 0, true), |r| {
                (r.frames_written, r.target_frames, r.done)
            });
        if frames >= last_log_frame + 300 || done {
            last_log_frame = frames;
            let vt = renderer
                .world_mut()
                .get_resource::<AppleDemoRes>()
                .map_or(0.0, |r| r.sim.video_t);
            println!("gearbox-recorder: frame {frames}/{target} (video_t={vt:.2}s)");
        }
        if done {
            if let Some(res) = renderer.world_mut().get_resource::<AppleDemoRes>() {
                res.sim.report_demo();
                res.sim.tree.wait_idle();
            }
            break;
        }
    }
    renderer
        .world_mut()
        .resource::<RenderDevice>()
        .poll(wgpu::PollType::wait_indefinitely())
        .expect("drain orchard render queue");
    drop(renderer);
    println!("gearbox-recorder: saved {}", out_path.display());
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--record-headless") {
        let out = args
            .get(pos + 1)
            .filter(|s| !s.starts_with("--"))
            .map(PathBuf::from)
            .unwrap_or_else(default_video_path);
        let duration_s = args
            .iter()
            .position(|a| a == "--seconds")
            .and_then(|i| args.get(i + 1))
            .and_then(|s| s.parse::<f64>().ok())
            .unwrap_or(120.0);
        run_headless_record(out, duration_s, args.iter().any(|a| a == "--fleet-preview"));
        return;
    }
    if args.iter().any(|a| a == "--headless-demo-check") {
        let seconds = args
            .iter()
            .position(|a| a == "--seconds")
            .and_then(|i| args.get(i + 1))
            .and_then(|s| s.parse().ok())
            .unwrap_or(120.0);
        run_headless_demo_check(seconds);
        return;
    }
    if args.iter().any(|a| a == "--headless-leak") {
        run_headless_leak_check();
        return;
    }
    if args.iter().any(|a| a == "--headless") {
        run_headless_check();
        return;
    }
    let suction_demo = args.iter().any(|a| a == "--suction-demo");
    let mut weather = WeatherSettings::default();
    weather.wind_speed_mps = 2.6;
    weather.wind_gustiness = 0.65;

    App::new()
        .add_plugins((
            DefaultPlugins
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "Gearbox Orchard | Kinova Gen3 + Three Huskies + FEM Vacuum".into(),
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
            WeatherPlugin,
            FieldsPlugin {
                layout: serde_json::from_str(r#"{"default":"grassland","fields":[]}"#)
                    .expect("grassland layout"),
                ..default()
            },
            BiomesPlugin,
            OrchardWindPlugin,
        ))
        .insert_resource(SuctionDemoMode(suction_demo))
        .insert_resource(weather)
        .insert_resource(Covers::built_in())
        .insert_resource(Biomes::new(Land::Grassland).under(Climate::default()))
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                sync_world_wind,
                handle_input,
                orbit_camera_system,
                step_and_sync,
                update_leaf_wind,
            ),
        )
        .run();
}
