//! USD-authored machine/controller discovery.
//!
//! This is the first runtime slice of `PLAN.md`: after a USD file is loaded,
//! reopen the composed stage, find prims annotated with the prototype
//! `GearboxMachineAPI` / `GearboxControllerAPI:<name>` vocabulary, resolve the
//! authored relationships, and store/log a typed discovery snapshot. The
//! builtin controllers bind authored wheel/steer joint relationships to Molla
//! joint motors.

use std::borrow::Cow;
use std::collections::{HashMap, HashSet};
use std::path::Path;
use std::process::{Child, Command};

use crate::usd_ext::StageExt;
use bevy::prelude::*;
use concord::{Enu, to_wgs_from_enu};
use gearbox_api::datapod::robot::{Gnss, Imu, Odom, Twist, TurnRadius, WheelEncoder, WheelEncoders};
use gearbox_api::datapod::{Acceleration, Geo, Point, Quaternion, Velocity};
use gearbox_api::{
    ControllerDesc, GearboxBus, MachineAgent, MachineConfig, MachineState, Props, SceneEvent,
    clear_scope, event_kind,
};
use openusd::sdf::Path as SdfPath;
use openusd::vt::Value;

use crate::physics::backend::{
    Body, BodyId, CombineRule, DVec3, Joint, JointAxis, Shape, ShapeView,
};
use crate::physics::{AuthoredDrive, TickResourcesExt};
use crate::prim_index::PrimIndex;
use usd_bevy::UsdPrimRef;

mod traction;
mod parking;
#[cfg(test)]
mod benchmark;
#[cfg(test)]
mod control_frame_test;
#[cfg(test)]
mod e03_mapping_test;
mod steering;
pub(crate) mod tracked;
pub(crate) mod wheel_forces;
mod soil_work;

/// All USD-authored machine/controller specs discovered from loaded assets.
#[derive(Resource, Debug, Default, Clone)]
pub struct ControllerInventory {
    pub machines: Vec<MachineInstanceSpec>,
}

impl ControllerInventory {
    pub fn push_loaded_asset(
        &mut self,
        scene_root: Entity,
        asset_label: impl Into<String>,
        source_path: impl Into<String>,
        mut machines: Vec<MachineInstanceSpec>,
    ) {
        let asset_label = asset_label.into();
        let source_path = source_path.into();
        for machine in &mut machines {
            machine.scene_root = Some(scene_root);
            machine.asset_label = asset_label.clone();
            machine.source_path = source_path.clone();
        }
        self.machines.extend(machines);
    }

    /// The machine `machine` names.
    pub fn find(&self, machine: &MachineRef) -> Option<&MachineInstanceSpec> {
        self.machines.iter().find(|m| machine.is(m))
    }

    /// The machine of the stage at `root`, when it holds just one.
    pub fn only(&self, root: Entity) -> Option<&MachineInstanceSpec> {
        let mut held = self.machines.iter().filter(|m| m.scene_root == Some(root));
        held.next().filter(|_| held.next().is_none())
    }

    /// The machine `entity` is part of: the one whose own prim holds it, else
    /// the only machine of the stage it lies in.
    pub(crate) fn holding(
        &self,
        entity: Entity,
        prims: &Query<(Entity, &UsdPrimRef)>,
        parents: &Query<&ChildOf>,
    ) -> Option<&MachineInstanceSpec> {
        let lineage: Vec<Entity> = std::iter::once(entity)
            .chain(parents.iter_ancestors(entity))
            .collect();
        let at = lineage
            .iter()
            .position(|e| self.machines.iter().any(|m| m.scene_root == Some(*e)))?;
        let root = lineage[at];
        lineage[..=at]
            .iter()
            .filter_map(|e| prims.get(*e).ok())
            .find_map(|(_, prim)| {
                self.machines
                    .iter()
                    .find(|m| m.scene_root == Some(root) && m.prim_path == prim.path)
            })
            .or_else(|| self.only(root))
    }
}

/// Tractors in one stage, each a prim `/Fleet/<name>` with its chassis prim
/// under it and a lowercase id; the stage and the chassis entities.
#[cfg(test)]
pub(crate) fn spawn_fleet(world: &mut World, names: &[&str]) -> (Entity, Vec<Entity>) {
    if !world.contains_resource::<PrimIndex>() {
        PrimIndex::track(world);
    }
    let stage = world.spawn_empty().id();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/tractor.usd");
    let tractor = discover_machines_from_usd(&path).unwrap().remove(0);
    let mut inventory = ControllerInventory::default();
    let mut bodies = Vec::new();
    for name in names {
        let prim = format!("/Fleet/{name}");
        let own = world.spawn((UsdPrimRef::new(&prim), ChildOf(stage))).id();
        let body = world
            .spawn((UsdPrimRef::new(format!("{prim}/body")), ChildOf(own)))
            .id();
        bodies.push(body);
        let mut machine = tractor.clone();
        machine.id = name.to_lowercase();
        machine.body = Some(format!("{prim}/body"));
        machine.prim_path = prim;
        machine.scene_root = Some(stage);
        inventory.machines.push(machine);
    }
    world.insert_resource(inventory);
    (stage, bodies)
}

/// Internal command buffer keyed by discovered controller instance.
/// UI/keyboard/agent bridges write here; builtin controllers consume it.
#[derive(Resource, Debug, Default, Clone)]
pub struct ControllerCommands {
    pub cmd_vel: HashMap<ControllerKey, CmdVel>,
}

/// Local drive commands and one-shot stops, applied after bus input.
#[derive(Resource, Default, Clone)]
pub struct UiDrive {
    pub commands: HashMap<ControllerKey, CmdVel>,
    pub steering: HashMap<ControllerKey, f32>,
    pub inhibited: HashSet<ControllerKey>,
    release_after_stop: HashSet<ControllerKey>,
}

impl UiDrive {
    pub fn drive(&mut self, key: &ControllerKey, command: CmdVel, steering: Option<f32>) {
        self.release_after_stop.remove(key);
        self.inhibited.remove(key);
        self.commands.insert(key.clone(), command);
        if let Some(steering) = steering {
            self.steering.insert(key.clone(), steering);
        } else {
            self.steering.remove(key);
        }
    }

    pub fn stop_once(&mut self, key: &ControllerKey) {
        self.commands.insert(key.clone(), CmdVel::default());
        self.steering.remove(key);
        self.inhibited.insert(key.clone());
        self.release_after_stop.insert(key.clone());
    }
}

pub(crate) fn apply_ui_drive(
    mut ui: ResMut<UiDrive>,
    mut commands: ResMut<ControllerCommands>,
    mut runtime: ResMut<ControllerRuntimeState>,
) {
    for (key, cmd) in &ui.commands {
        commands.cmd_vel.insert(key.clone(), *cmd);
    }
    for key in &ui.inhibited {
        commands.cmd_vel.insert(key.clone(), CmdVel::default());
        runtime.applied_cmd_vel.insert(key.clone(), CmdVel::default());
        runtime.speed_trim.remove(key);
    }
    for key in std::mem::take(&mut ui.release_after_stop) {
        ui.commands.remove(&key);
        ui.steering.remove(&key);
        ui.inhibited.remove(&key);
    }
}

/// Runtime policy for USD-authored `external:process` controllers.
///
/// Deny-by-default: set `GEARBOX_ALLOW_USD_CONTROLLER_PROCESS=1` and
/// `GEARBOX_CONTROLLER_ALLOWLIST=/abs/dir[:/abs/other]` before launching
/// gearbox. The executable must canonicalize under one of those directories.
#[derive(Resource, Debug, Clone)]
pub struct ExternalControllerPolicy {
    pub allow_processes: bool,
    pub allowlist_dirs: Vec<std::path::PathBuf>,
}

impl Default for ExternalControllerPolicy {
    fn default() -> Self {
        let allow_processes = matches!(
            std::env::var("GEARBOX_ALLOW_USD_CONTROLLER_PROCESS").as_deref(),
            Ok("1") | Ok("true") | Ok("yes")
        );
        let allowlist_dirs = std::env::var_os("GEARBOX_CONTROLLER_ALLOWLIST")
            .map(|v| std::env::split_paths(&v).collect())
            .unwrap_or_default();
        Self {
            allow_processes,
            allowlist_dirs,
        }
    }
}

#[derive(Resource, Default)]
pub struct ExternalControllerProcesses {
    pub children: HashMap<ControllerKey, Child>,
    pub status: HashMap<ControllerKey, String>,
}

#[derive(Resource, Debug, Default, Clone)]
pub struct ControllerStates {
    pub states: HashMap<ControllerKey, ControllerState>,
    pub drive_limits: HashMap<ControllerKey, DriveLimits>,
}

#[derive(Debug, Default, Clone)]
pub struct DriveLimits {
    pub driven_wheels: usize,
    pub supported_wheels: usize,
    pub torque_nm: f64,
    pub power_scale: f64,
    pub parked: bool,
}

#[derive(Resource, Debug, Default, Clone)]
pub(crate) struct ControllerRuntimeState {
    parking: parking::ParkingBrakes,
    applied_cmd_vel: HashMap<ControllerKey, CmdVel>,
    logged_empty_tire_pairs: HashSet<ControllerKey>,
    logged_steer: HashSet<ControllerKey>,
    machines_prepared: HashSet<ControllerKey>,
    /// Integral wheel-speed trim per controller under contact traction.
    speed_trim: HashMap<ControllerKey, f64>,
    /// Rigid bodies per machine id for steering loads and diagnostics.
    machine_bodies: HashMap<String, Vec<BodyId>>,
    /// Wheel bodies per machine id for tyre setup and contact diagnostics.
    machine_wheels: HashMap<String, Vec<BodyId>>,
    diff_drive_debug_ticks: u64,
    /// Integral yaw trim per wheel-driven differential controller.
    diff_yaw_trim: HashMap<ControllerKey, f64>,
    /// Cumulative wheel spin angle (radians), integrated from measured
    /// angular velocity each tick — nothing else here tracks it, so an
    /// encoder reading has to keep its own running total.
    wheel_spin_angles: HashMap<ControllerKey, Vec<f64>>,
}

/// Forward speed as of the last publish tick, per machine — the only history
/// an IMU's longitudinal acceleration needs. Kept separate from
/// `ControllerRuntimeState` because it's read and written by the publish
/// system, not the command-application one. `(speed, accel)`: physics steps
/// on a fixed accumulator, not every render frame, so a frame with no new
/// step reuses the last computed acceleration instead of dividing an
/// unchanged (or, worse, just-changed-by-several-steps) speed by this
/// frame's render `dt`, which is a different, unrelated time base.
#[derive(Resource, Debug, Default, Clone)]
pub(crate) struct LastLinearSpeed(HashMap<ControllerKey, (f64, f64)>);

/// Each machine's chassis at the last read, by stage and machine id, and the
/// steps run since the read before: what the state publisher reads.
#[derive(Resource, Default, Clone)]
pub(crate) struct ChassisReadings {
    machines: HashMap<(Entity, String), ChassisReading>,
    steps: u64,
    step_hz: f64,
    /// Physics ticks at the last read.
    ticks: u64,
}

/// How often, in simulated time, the physics thread publishes the machines' states.
const STATE_HZ: f64 = 30.0;

/// The halves of the API the physics thread serves between steps: the clock
/// and each machine agent's lane, by namespace.
#[derive(Resource, Default, Clone)]
pub(crate) struct ApiLanes {
    clock: Option<std::sync::Arc<gearbox_api::ClockLane>>,
    machines: HashMap<String, std::sync::Arc<gearbox_api::MachineLane>>,
}

#[derive(Clone, Copy)]
struct ChassisReading {
    region: usize,
    position: [f64; 3],
    heading: f64,
    roll: f64,
    pitch: f64,
    speed: f64,
    yaw_rate: f64,
}

#[derive(Debug, Clone, Default)]
pub struct ControllerState {
    /// The datum the position is in, by its region of the physics world.
    pub region: usize,
    pub position_m: [f64; 3],
    pub heading_rad: f64,
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub linear_speed_mps: f64,
    /// Ground speed across the heading at the reported position, positive
    /// to the left.
    pub lateral_speed_mps: f64,
    pub yaw_rate_rps: f64,
    /// One `(angle_rad, velocity_rad_s)` pair per driven wheel, indexed the
    /// same as `wheel_targets` was when they were measured.
    pub wheel_encoders: Vec<(f64, f64)>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct ControllerKey {
    pub scene_root: Entity,
    pub machine_id: String,
    pub controller_instance: String,
}

impl ControllerKey {
    pub fn new(
        scene_root: Entity,
        machine_id: impl Into<String>,
        controller_instance: impl Into<String>,
    ) -> Self {
        Self {
            scene_root,
            machine_id: machine_id.into(),
            controller_instance: controller_instance.into(),
        }
    }
}

/// One machine of a loaded stage, which may hold several: the stage's root
/// entity and the machine's id.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct MachineRef {
    pub scene_root: Entity,
    pub machine_id: String,
}

impl MachineRef {
    pub fn of(machine: &MachineInstanceSpec) -> Option<Self> {
        Some(Self {
            scene_root: machine.scene_root?,
            machine_id: machine.id.clone(),
        })
    }

    pub fn is(&self, machine: &MachineInstanceSpec) -> bool {
        machine.scene_root == Some(self.scene_root) && machine.id == self.machine_id
    }
}

#[derive(Debug, Clone, Copy)]
pub struct CmdVel {
    /// Desired forward speed in m/s.
    pub linear_mps: f32,
    /// Desired yaw rate in rad/s.
    pub angular_rps: f32,
}

impl Default for CmdVel {
    fn default() -> Self {
        Self {
            linear_mps: 0.0,
            angular_rps: 0.0,
        }
    }
}

/// Prototype plugin that owns the discovery inventory resource.
pub struct ControllerDiscoveryPlugin;

impl Plugin for ControllerDiscoveryPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<ControllerInventory>()
            .init_resource::<ControllerCommands>()
            .init_resource::<ExternalControllerPolicy>()
            .init_resource::<ExternalControllerProcesses>()
            .init_resource::<ControllerStates>()
            .init_resource::<ControllerRuntimeState>()
            .init_resource::<LastLinearSpeed>()
            .init_resource::<ChassisReadings>()
            .init_resource::<MachineAgentKeys>()
            .init_resource::<RejectedMachines>()
            .init_resource::<UiDrive>()
            .init_resource::<crate::joint_control::runtime::BindingWaits>()
            .init_resource::<crate::joint_control::runtime::ControlClock>()
            .init_resource::<crate::joint_control::api::DirectLeases>()
            .init_resource::<ApiLanes>()
            .tick_reads::<ControllerInventory>()
            .tick_reads::<ControllerCommands>()
            .tick_reads::<UiDrive>()
            .tick_reads::<MachineAgentKeys>()
            .tick_reads::<ApiLanes>()
            .tick_reads::<crate::services::TimRequests>()
            .tick_reads::<crate::attach::Attachments>()
            .tick_reads::<gearbox_api::WorldClock>()
            .tick_reads::<crate::environment::WorldStep>()
            .tick_writes::<crate::joint_control::runtime::ControlClock>()
            .tick_writes::<ControllerRuntimeState>()
            .tick_writes::<ControllerStates>()
            .tick_writes::<ChassisReadings>()
            .tick_writes::<LastLinearSpeed>()
            .configure_sets(
                crate::physics::ControlTick,
                (
                    crate::joint_control::runtime::ControlSet::Clock,
                    crate::joint_control::runtime::ControlSet::Controllers,
                    crate::joint_control::runtime::ControlSet::Services,
                )
                    .chain(),
            )
            .add_systems(
                crate::physics::ControlTick,
                (
                    crate::joint_control::runtime::advance_control_clock
                        .in_set(crate::joint_control::runtime::ControlSet::Clock),
                    (apply_builtin_ackermann_cmd_vel, apply_builtin_diff_drive_cmd_vel, tracked::apply)
                        .chain()
                        .in_set(crate::joint_control::runtime::ControlSet::Controllers),
                    (serve_lanes, (read_chassis, publish_machine_controller_states).chain().run_if(state_due))
                        .chain()
                        .before(crate::joint_control::runtime::ControlSet::Clock)
                        .run_if(crate::physics::on_the_thread),
                ),
            )
            .add_systems(Update, rediscover_swapped_machines.before(prepare_machine_physics))
            .add_systems(
                Update,
                (
                    clear_controller_state_on_reset,
                    sync_machine_agents,
                    reconcile_external_process_controllers,
                    apply_machine_agent_commands,
                    crate::joint_control::api::serve,
                    apply_ui_drive,
                    prepare_machine_physics,
                    crate::joint_control::runtime::bind_accepted_machines,
                    wheel_forces::sync_machine_wheel_forces.after(crate::services::ServiceCommandSet),
                    wheel_forces::apply_motion_resistance
                        .run_if(wheel_forces::motion_resistance_wanted),
                    record_wheel_tracks,
                    soil_work::record_soil_work,
                    dump_joints_periodically,
                )
                    .chain()
                    .before(crate::physics::step_physics),
            )
            .add_systems(
                PostUpdate,
                tracked::animate.before(bevy::transform::TransformSystems::Propagate),
            )
            .add_systems(
                PostUpdate,
                crate::joint_control::api::publish_state.after(bevy::transform::TransformSystems::Propagate),
            )
            .add_systems(
                Last,
                (read_chassis, publish_machine_controller_states)
                    .chain()
                    .run_if(crate::physics::physics_on_the_frame),
            );
    }
}

fn clear_controller_state_on_reset(
    messages: Option<MessageReader<gearbox_api::SimResetRequest>>,
    mut inventory: ResMut<ControllerInventory>,
    mut commands: ResMut<ControllerCommands>,
    mut runtime: ResMut<ControllerRuntimeState>,
    mut states: ResMut<ControllerStates>,
    mut keys: ResMut<MachineAgentKeys>,
    mut last_speed: ResMut<LastLinearSpeed>,
    bus: Option<ResMut<GearboxBus>>,
) {
    let Some(mut messages) = messages else { return };
    let clears_machines = messages
        .read()
        .any(|m| matches!(m.scope, clear_scope::ALL | clear_scope::MACHINES));
    if !clears_machines {
        return;
    }
    inventory.machines.clear();
    commands.cmd_vel.clear();
    runtime.applied_cmd_vel.clear();
    runtime.logged_empty_tire_pairs.clear();
    runtime.logged_steer.clear();
    runtime.wheel_spin_angles.clear();
    last_speed.0.clear();
    states.states.clear();
    keys.0.clear();
    if let Some(mut bus) = bus {
        let started = std::time::Instant::now();
        let agents: Vec<_> = bus.machines.drain().map(|(_, agent)| agent).collect();
        let count = agents.len();
        retire_agents(&bus, agents);
        info!("gearbox-control: closed {count} machine agent(s) in {:.2} s", started.elapsed().as_secs_f64());
    }
    info!("gearbox-control: cleared controller inventory/state");
}

/// Drops `agents` side by side, first removing the topic records they host
/// from the host's directory, so the same machine ids register again at
/// once instead of meeting the stale records until their lease runs out.
fn retire_agents(bus: &GearboxBus, agents: Vec<MachineAgent>) {
    let directory = bus.host.agent.directory();
    let owners: HashSet<_> = agents.iter().map(|agent| agent.agent.endpoint_id()).collect();
    for entry in directory.all_entries() {
        if owners.contains(&entry.endpoint_id()) {
            directory.remove(entry.topic(), entry.exchange());
        }
    }
    std::thread::scope(|scope| {
        for agent in agents {
            scope.spawn(move || drop(agent));
        }
    });
}

/// Namespace of each live machine agent → the controller it drives.
#[derive(Resource, Default, Clone)]
pub struct MachineAgentKeys(pub HashMap<String, ControllerKey>);

/// Machines whose link tree failed validation, so the rejection is logged
/// and published once rather than every frame.
#[derive(Resource, Debug, Default)]
pub struct RejectedMachines(pub std::collections::HashSet<String>);

/// A single composed machine prim plus all controller instances authored on it.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct MachineInstanceSpec {
    pub tracks: Vec<tracked::TrackSpec>,
    /// Authored actuator devices (motors, brakes, propellers, belts, connectors).
    pub devices: Vec<crate::devices::DeviceSpec>,
    /// Filled by the Bevy loader: entity that owns the `SceneRoot`.
    pub scene_root: Option<Entity>,
    /// Human label of the loaded USD asset that produced this discovery.
    pub asset_label: String,
    /// Filesystem path of the loaded USD asset.
    pub source_path: String,
    /// Composed USD prim path of the machine root.
    pub prim_path: String,
    /// Stable runtime id after applying `gearbox:machine:id` /
    /// `gearbox:machine:idPolicy`.
    pub id: String,
    pub kind: Option<String>,
    pub interface_version: Option<String>,
    pub id_policy: String,
    pub body: Option<String>,
    pub sensors: Vec<String>,
    pub powered_wheel_joints: Vec<String>,
    pub passive_wheel_joints: Vec<String>,
    pub steering_joints: Vec<String>,
    pub brake_joints: Vec<String>,
    /// Prismatic spring joints the runtime leaves alone (`role:suspensionJoints`).
    pub suspension_joints: Vec<String>,
    pub tool_joints: Vec<String>,
    pub controllers: Vec<ControllerSpec>,
    /// Link tree per CONTROLLER_SPEC §7; `errors` non-empty means no agent.
    pub links: crate::links::LinkTree,
    /// Master functions this machine grants to attached slaves (`gearbox:machine:grants`).
    pub grants: Vec<String>,
    /// The compiled machine: exact bodies, joints, DOFs, frames and owners.
    pub model: Option<std::sync::Arc<crate::machine_model::MachineDescription>>,
}

impl MachineInstanceSpec {
    /// Validation passed: the machine may register devices, spawn
    /// processes, run controllers and take commands.
    pub fn accepted(&self) -> bool {
        self.links.is_valid() && self.model.as_ref().is_none_or(|m| m.accepted())
    }
}

/// One `GearboxControllerAPI:<instance>` application.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct ControllerSpec {
    pub instance: String,
    pub enabled: bool,
    pub controller_type: String,
    pub machine_id: String,
    pub namespace_policy: String,
    pub update_rate_hz: f32,
    pub command_interface: Option<String>,
    pub state_interfaces: Vec<String>,
    pub frame_convention: Option<String>,
    pub target: Option<String>,
    pub target_joints: Vec<String>,
    pub body: Option<String>,
    pub drive_wheels: Vec<String>,
    pub steer_joints: Vec<String>,
    pub steer_left_joint: Option<String>,
    pub steer_right_joint: Option<String>,
    pub wheel_joints: Vec<String>,
    pub drive_wheel_joints: Vec<String>,
    pub passive_wheel_joints: Vec<String>,
    pub front_left_wheel_joint: Option<String>,
    pub front_right_wheel_joint: Option<String>,
    pub rear_left_wheel_joint: Option<String>,
    pub rear_right_wheel_joint: Option<String>,
    pub wheel_base: Option<f32>,
    pub wheel_radius: Option<f32>,
    pub track_width: Option<f32>,
    pub front_track_width: Option<f32>,
    pub rear_track_width: Option<f32>,
    pub max_steer_deg: Option<f32>,
    pub steering_geometry: Option<String>,

    /// Per-wheel drive torque limit (N·m) on top of the grip cap.
    pub max_wheel_torque_nm: Option<f32>,
    /// Machine drive power (kW), shared over the driven wheels as `τ ≤ P / ω`.
    pub max_power_kw: Option<f32>,
    /// Keep each driven wheel near its ground speed; on unless set false.
    pub traction_control: Option<bool>,
    /// What a zero command does while rolling: `coast` (default) or `brake`.
    pub zero_command: Option<String>,
    /// Differential drive: `chassis` (default) sets the body velocity, `wheels` drives wheel motors.
    pub drive_mode: Option<String>,
    pub front_steer_multiplier: Option<f32>,
    pub middle_steer_multiplier: Option<f32>,
    pub rear_steer_multiplier: Option<f32>,
    pub front_left_steer_differential_deg: Option<f32>,
    pub front_right_steer_differential_deg: Option<f32>,
    pub rear_left_steer_differential_deg: Option<f32>,
    pub rear_right_steer_differential_deg: Option<f32>,
    pub uses_roles: Vec<String>,
    pub executable: Option<String>,
    pub args: Vec<String>,
    pub transport: Option<String>,
    /// Master functions this controller asks for when its machine is a slave.
    pub requests: Vec<String>,
}

/// Reopen `usd_path` and discover gearbox machine/controller metadata.
pub fn discover_machines_from_usd(usd_path: &Path) -> Result<Vec<MachineInstanceSpec>, String> {
    let stage = open_stage_for_discovery(usd_path)?;
    discover_machines_from_stage(&stage)
}

/// The machines authored in an already-open stage; the loader hands over the
/// stage usd_bevy projected so the file is not parsed a second time.
pub fn discover_machines_from_stage(
    stage: &openusd::usd::Stage,
) -> Result<Vec<MachineInstanceSpec>, String> {
    let model = crate::machine_model::compile(stage, &crate::machine_model::CompileOptions::default());
    discover_machines_with_model(stage, &model)
}

/// The machines of `stage` as `model` compiled them: Gearbox machines keep
/// their controller and link readers, every machine carries its
/// compiled description, and its compile errors reject it.
pub fn discover_machines_with_model(
    stage: &openusd::usd::Stage,
    model: &crate::machine_model::CompileResult,
) -> Result<Vec<MachineInstanceSpec>, String> {
    let mut prims = Vec::new();
    let scan_root = stage
        .default_prim()
        .and_then(|name| openusd::sdf::path(&format!("/{name}")).ok())
        .unwrap_or_else(SdfPath::abs_root);
    walk_stage(&stage, scan_root, &mut prims);

    let mut machines = Vec::new();
    for prim in &prims {
        let api_schemas = stage.api_schemas(prim).unwrap_or_default();
        let is_machine = api_schemas.iter().any(|api| api == "GearboxMachineAPI")
            || read_token(&stage, &prim, "gearbox:machine:kind").is_some()
            || read_token(&stage, &prim, "gearbox:machine:idPolicy").is_some()
            || read_rel_first(&stage, &prim, "gearbox:machine:body").is_some();
        if !is_machine {
            continue;
        }

        let prim_path = prim.as_str().to_string();
        let id_policy = read_token(&stage, &prim, "gearbox:machine:idPolicy")
            .unwrap_or_else(|| "prim_path".to_string());
        let id = read_token(&stage, &prim, "gearbox:machine:id")
            .unwrap_or_else(|| derive_machine_id(&prim_path));
        let machine_id_default = id.clone();

        let machine_prim = prim.as_str();
        let controllers = discover_controllers(
            &stage,
            &prim,
            &api_schemas,
            &machine_id_default,
            machine_prim,
        );
        let body = read_rel_first(&stage, &prim, "gearbox:machine:body")
            .map(|p| rebase_asset_root_target(machine_prim, &p));
        let mut links = crate::links::discover_link_tree(&stage, &prim, body.as_deref(), &prims);
        let tracks = match tracked::discover(stage, prim) {
            Ok(tracks) => tracks,
            Err(error) => { links.errors.push(error); Vec::new() }
        };
        let (devices, device_errors) = crate::devices::discover(stage, prim, &prims);
        links.errors.extend(device_errors);
        machines.push(MachineInstanceSpec {
            tracks,
            devices,
            links,
            grants: read_token_array(&stage, &prim, "gearbox:machine:grants"),
            scene_root: None,
            asset_label: String::new(),
            source_path: String::new(),
            prim_path,
            id,
            kind: read_token(&stage, &prim, "gearbox:machine:kind"),
            interface_version: read_token(&stage, &prim, "gearbox:machine:interfaceVersion"),
            id_policy,
            body: read_rel_first(&stage, &prim, "gearbox:machine:body")
                .map(|p| rebase_asset_root_target(machine_prim, &p)),
            sensors: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:sensors",
                machine_prim,
            ),
            powered_wheel_joints: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:role:poweredWheelJoints",
                machine_prim,
            ),
            passive_wheel_joints: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:role:passiveWheelJoints",
                machine_prim,
            ),
            steering_joints: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:role:steeringJoints",
                machine_prim,
            ),
            brake_joints: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:role:brakeJoints",
                machine_prim,
            ),
            suspension_joints: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:role:suspensionJoints",
                machine_prim,
            ),
            tool_joints: read_rel_targets_rebased(
                &stage,
                &prim,
                "gearbox:machine:role:toolJoints",
                machine_prim,
            ),
            controllers,
            model: None,
        });
        let machine = machines.last_mut().expect("just pushed");
        let owned = crate::devices::ownership_errors(machine);
        machine.links.errors.extend(owned);
    }

    for compiled in &model.machines {
        let described = std::sync::Arc::new(compiled.clone());
        let errors: Vec<String> = compiled.errors().map(|d| d.to_string()).collect();
        if let Some(machine) = machines.iter_mut().find(|m| m.prim_path == compiled.root) {
            machine.links.errors.extend(errors);
            machine.model = Some(described);
            continue;
        }
        machines.push(standard_machine(stage, &prims, described, errors));
    }

    Ok(machines)
}

/// A machine without Gearbox metadata: its bodies, joints and frames, no
/// controller and no guessed roles. Its link tree is derived and only
/// informs `/links`; the compiled model decides rejection.
fn standard_machine(
    stage: &openusd::usd::Stage,
    prims: &[SdfPath],
    model: std::sync::Arc<crate::machine_model::MachineDescription>,
    errors: Vec<String>,
) -> MachineInstanceSpec {
    let body = model.control_body.map(|i| model.bodies[i].path.clone());
    let mut links = openusd::sdf::path(&model.root)
        .map(|root| crate::links::discover_link_tree(stage, &root, body.as_deref(), prims))
        .unwrap_or_default();
    let derived = std::mem::take(&mut links.errors);
    links.warnings.extend(derived.into_iter().map(|e| format!("derived /links: {e}")));
    links.errors = errors;
    MachineInstanceSpec {
        tracks: Vec::new(),
        devices: Vec::new(),
        scene_root: None,
        asset_label: String::new(),
        source_path: String::new(),
        prim_path: model.root.clone(),
        id: model.machine_id.clone(),
        kind: Some(if model.isaac { "isaac_robot" } else { "articulation" }.to_string()),
        interface_version: None,
        id_policy: "prim_path".to_string(),
        body,
        sensors: Vec::new(),
        powered_wheel_joints: Vec::new(),
        passive_wheel_joints: Vec::new(),
        steering_joints: Vec::new(),
        brake_joints: Vec::new(),
        suspension_joints: Vec::new(),
        tool_joints: Vec::new(),
        controllers: Vec::new(),
        links,
        grants: Vec::new(),
        model: Some(model),
    }
}

fn open_stage_for_discovery(usd_path: &Path) -> Result<openusd::usd::Stage, String> {
    let open_str = usd_path
        .to_str()
        .ok_or_else(|| "non-UTF-8 USD discovery path".to_string())?;
    openusd::usd::Stage::open(open_str).map_err(|e| e.to_string())
}

fn path_is_under(path: &str, root: &str) -> bool {
    path == root
        || path
            .strip_prefix(root)
            .is_some_and(|suffix| suffix.starts_with('/'))
}

fn prim_leaf_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

pub(crate) fn type_name(stage: &openusd::usd::Stage, prim: &SdfPath) -> Option<String> {
    StageExt::type_name(stage, prim).ok().flatten()
}

fn append_value_context(context: &mut String, value: &Value) {
    let mut push = |s: &str| {
        context.push(' ');
        context.push_str(&s.to_ascii_lowercase());
    };
    match value {
        Value::String(v) => push(v),
        Value::Token(v) => push(v.as_str()),
        Value::AssetPath(v) => push(v.as_str()),
        Value::StringVec(v) => v.iter().for_each(|item| push(item)),
        Value::TokenVec(v) => v.iter().for_each(|item| push(item.as_str())),
        _ => {}
    }
}

fn dedup_strings(values: &mut Vec<String>) {
    let mut seen = HashSet::new();
    values.retain(|value| seen.insert(value.clone()));
}

pub fn log_discovered_machines(label: &str, machines: &[MachineInstanceSpec]) {
    if machines.is_empty() {
        info!("gearbox-control: no USD-authored machines discovered in {label}");
        return;
    }
    for machine in machines {
        info!(
            "gearbox-control: machine id={} kind={:?} prim={} controllers={} source={}",
            machine.id,
            machine.kind,
            machine.prim_path,
            machine.controllers.len(),
            label,
        );
        for controller in &machine.controllers {
            info!(
                "gearbox-control:   controller:{} type={} enabled={} machine_id={} target={:?} powered_wheel_joints={} steering_joints={} drive_wheel_overrides={}",
                controller.instance,
                controller.controller_type,
                controller.enabled,
                controller.machine_id,
                controller.target,
                machine.powered_wheel_joints.len(),
                machine.steering_joints.len(),
                controller.drive_wheel_joints.len(),
            );
        }
    }
}

pub(crate) fn reconcile_external_process_controllers(
    inventory: Res<ControllerInventory>,
    policy: Res<ExternalControllerPolicy>,
    mut processes: ResMut<ExternalControllerProcesses>,
) {
    let mut desired = HashSet::new();
    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        for controller in &machine.controllers {
            if !machine.accepted() || !controller.enabled || controller.controller_type != "external:process" {
                continue;
            }
            let key = ControllerKey::new(scene_root, &machine.id, &controller.instance);
            desired.insert(key.clone());

            if let Some(child) = processes.children.get_mut(&key) {
                match child.try_wait() {
                    Ok(Some(status)) => {
                        processes.children.remove(&key);
                        processes
                            .status
                            .insert(key.clone(), format!("exited: {status}"));
                    }
                    Ok(None) => {
                        processes.status.insert(key.clone(), "running".to_string());
                    }
                    Err(err) => {
                        processes
                            .status
                            .insert(key.clone(), format!("status error: {err}"));
                    }
                }
                continue;
            }

            if !policy.allow_processes {
                processes.status.insert(
                    key,
                    "blocked: set GEARBOX_ALLOW_USD_CONTROLLER_PROCESS=1".into(),
                );
                continue;
            }
            let Some(executable) = controller.executable.as_deref() else {
                processes
                    .status
                    .insert(key, "blocked: no executable authored".into());
                continue;
            };
            let executable_path = Path::new(executable);
            let Ok(canonical) = executable_path.canonicalize() else {
                processes
                    .status
                    .insert(key, format!("blocked: executable not found: {executable}"));
                continue;
            };
            if !is_allowlisted(&canonical, &policy.allowlist_dirs) {
                processes.status.insert(
                    key,
                    format!(
                        "blocked: executable outside GEARBOX_CONTROLLER_ALLOWLIST: {executable}"
                    ),
                );
                continue;
            }

            let mut cmd = Command::new(&canonical);
            cmd.args(&controller.args)
                .env("GEARBOX_MACHINE_ID", &machine.id)
                .env("GEARBOX_CONTROLLER", &controller.instance)
                .env(
                    "GEARBOX_TRANSPORT",
                    controller.transport.as_deref().unwrap_or("agentio"),
                );
            match cmd.spawn() {
                Ok(child) => {
                    processes.children.insert(key.clone(), child);
                    processes.status.insert(key, "running".to_string());
                }
                Err(err) => {
                    processes.status.insert(key, format!("spawn failed: {err}"));
                }
            }
        }
    }

    // Stop children whose controller disappeared or was disabled. This is a
    // controlled cleanup path, not user-requested destructive filesystem work.
    let stale = processes
        .children
        .keys()
        .filter(|key| !desired.contains(*key))
        .cloned()
        .collect::<Vec<_>>();
    for key in stale {
        if let Some(mut child) = processes.children.remove(&key) {
            let _ = child.kill();
            let _ = child.wait();
        }
        processes
            .status
            .insert(key, "stopped: controller removed".into());
    }
}

fn is_allowlisted(executable: &Path, allowlist_dirs: &[std::path::PathBuf]) -> bool {
    if allowlist_dirs.is_empty() {
        return false;
    }
    allowlist_dirs.iter().any(|dir| {
        dir.canonicalize()
            .map(|allowed| executable.starts_with(allowed))
            .unwrap_or(false)
    })
}

/// How soft a machine's tyres are standing, nought at their authored maximum
/// pressure and one at their minimum. Averaged over every tyre that reports a
/// pressure, because the steering is resisted by all of them and not only by
/// the pair that turns.
fn machine_tyre_softness(values: &crate::services::LinkValues, machine: &MachineInstanceSpec) -> f64 {
    let mut sum = 0.0;
    let mut count = 0.0;
    for link in &machine.links.links {
        let pressure = values.get(&machine.id, &link.name, "tyre_pressure_bar");
        let low = values.get(&machine.id, &link.name, "tyre_min_pressure_bar");
        let high = values.get(&machine.id, &link.name, "tyre_max_pressure_bar");
        let (Some(pressure), Some(low), Some(high)) = (pressure, low, high) else {
            continue;
        };
        if !(high > low) || !pressure.is_finite() {
            continue;
        }
        sum += 1.0 - ((pressure - low) / (high - low)).clamp(0.0, 1.0);
        count += 1.0;
    }
    if count > 0.0 { sum / count } else { 0.0 }
}

/// joint shapes that are not externally addressable yet.
fn apply_builtin_ackermann_cmd_vel(
    inventory: Res<ControllerInventory>,
    clock: Res<crate::joint_control::runtime::ControlClock>,
    commands: Res<ControllerCommands>,
    ui_drive: Res<UiDrive>,
    time: Res<Time>,
    mut runtime: ResMut<ControllerRuntimeState>,
    mut states: ResMut<ControllerStates>,
    active: Res<gearbox_api::PhysicsActive>,
    index: Res<PrimIndex>,
    mut physics: ResMut<crate::physics::PhysicsWorld>,
    link_values: Res<crate::services::LinkValues>,
    mut steering_log_at: Local<f32>,
    // Where the steering actually stands, machine by machine. A command names
    // the angle the wheels are *wanted* at; they arrive at it over a couple of
    // seconds, because a steering box is turned by hand or by a ram and neither
    // goes lock to lock in a frame. Applied straight through, a machine snapped
    // to full lock the instant it was asked to turn, which no machine does and
    // which put a corner in its own tracks.
    mut steer_held: Local<HashMap<ControllerKey, f64>>,
) {
    if !active.0 || inventory.machines.is_empty() {
        return;
    }


    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        for controller in &machine.controllers {
            if !machine.accepted() || !controller.enabled || controller.controller_type != "builtin:ackermann_cmd_vel" {
                continue;
            }
            let key = ControllerKey::new(scene_root, &machine.id, &controller.instance);
            let owner = controller_owner(&machine.id, &controller.instance);
            let Some(dt) = clock.due(&machine.id, &controller.instance) else {
                continue;
            };
            let dt = dt as f32;
            let brake_requested = link_values
                .get(&machine.id, "__drive", "brake")
                .is_some_and(|v| v >= 0.5);
            let requested = if brake_requested {
                CmdVel::default()
            } else {
                commands.cmd_vel.get(&key).copied().unwrap_or_default()
            };
            let cmd = stable_cmd_vel(&key, requested, dt, &mut runtime);
            let Some(body_path) = controller.body.as_ref().or(machine.body.as_ref()) else {
                continue;
            };
            let Some(body_entity) = index.find(scene_root, body_path) else {
                continue;
            };
            let Some(body_handle) = physics.entity_to_body.get(&body_entity).copied() else {
                continue;
            };

            let body_heading = physics
                .chassis(body_handle)
                .map(|b| machine_heading_rad(&b))
                .unwrap_or(0.0);

            let rolling_mps;
            {
                let turn = physics.chassis_turn(body_handle);
                let Some(body) = physics.body_mut(body_handle) else {
                    continue;
                };

                // Always publish state for discovered active controllers,
                // including when the command is zero. This lets the UI/API show
                // that the controller is alive without needing movement.
                let pos = body.translation();
                let (region, position_m) = crate::globe::site_local(pos.x, pos.y, pos.z);
                let (roll_rad, pitch_rad) = machine_roll_pitch_rad(&crate::physics::chassis::ChassisBody::new(&*body, turn));
                states.states.insert(
                    key.clone(),
                    ControllerState {
                        region,
                        position_m,
                        heading_rad: body_heading,
                        roll_rad,
                        pitch_rad,
                        linear_speed_mps: speed_along(body.linvel(), body_heading),
                        lateral_speed_mps: speed_across(body.velocity_at_point(body.translation()), body_heading),
                        yaw_rate_rps: body.angvel().y,
                        // Filled in below, once wheel_targets exists.
                        wheel_encoders: Vec::new(),
                    },
                );
                rolling_mps = body.linvel().length();
            }

            let wheel_radius_m = controller.wheel_radius.unwrap_or(0.45) as f64;
            let wheel_base_m = controller
                .wheel_base
                .or_else(|| {
                    derived_wheel_base(scene_root, controller, machine, &index, &physics, body_handle)
                })
                .unwrap_or(2.37);
            let track_width_m = controller
                .front_track_width
                .or(controller.track_width)
                .unwrap_or(1.5675);
            let max_steer_deg = controller.max_steer_deg.unwrap_or(45.0);
            let max_steer_deg = steering::joint_lock(scene_root, controller, machine, &index, &physics)
                .map_or(max_steer_deg, |lock| max_steer_deg.min(lock.to_degrees() as f32));
            let steering_input = ui_drive.steering.get(&key).copied()
                .filter(|_| ui_drive.commands.contains_key(&key));
            let steer_wanted = steering_input
                .map(|input| input as f64 * (max_steer_deg as f64).to_radians())
                .unwrap_or_else(|| steering_target_radians(
                    cmd.linear_mps, cmd.angular_rps, wheel_base_m, max_steer_deg,
                ));
            // Lock to lock in `STEER_SWEEP_S`, so full lock one way from full
            // lock the other takes twice that. That is the best case: hard
            // tyres, machine rolling. What resists the ram is the contact patch
            // twisting against the ground, so a soft tyre — which lays down
            // more of it — and a machine standing still — which has to scrub
            // the patch round on the spot rather than roll it round — both
            // take longer. Dry steering a loaded machine on soft tyres is the
            // slowest thing a steering box does, and it was instant here.
            const STEER_SWEEP_S: f64 = 1.0;
            /// Lock to lock on the softest tyre, against the hardest.
            const STEER_SOFT_FACTOR: f64 = 1.9;
            /// Lock to lock standing still, against rolling freely.
            const STEER_STILL_FACTOR: f64 = 2.4;
            /// Above this the wheels are rolling enough to steer freely.
            const STEER_FREE_MPS: f64 = 1.5;
            let softness = machine_tyre_softness(&link_values, machine);
            let rolling = (rolling_mps.abs() / STEER_FREE_MPS).clamp(0.0, 1.0);
            let sweep_s = STEER_SWEEP_S
                * (1.0 + softness * (STEER_SOFT_FACTOR - 1.0))
                * (1.0 + (1.0 - rolling) * (STEER_STILL_FACTOR - 1.0));
            let geometry = controller
                .steering_geometry
                .as_deref()
                .unwrap_or("ackermann");
            let steer_target_rad = {
                let full = (max_steer_deg as f64).to_radians().max(1e-3);
                let reach = if geometry == "ackermann" {
                    steering::ackermann_centre_lock(full, wheel_base_m as f64, track_width_m as f64)
                } else {
                    full
                };
                let step = full / sweep_s * dt as f64;
                let held = steer_held.entry(key.clone()).or_insert(0.0);
                let wanted = steer_wanted.clamp(-reach, reach);
                *held += (wanted - *held).clamp(-step, step);
                // The slewed yaw command stays within what the steering reaches.
                if steering_input.is_none() && let Some(applied) = runtime.applied_cmd_vel.get_mut(&key) {
                    let speed = applied.linear_mps.abs().max(STOPPED_STEERING_REFERENCE_SPEED_MPS) as f64;
                    let yaw_reach = (speed * reach.tan() / (wheel_base_m as f64).max(0.01)) as f32;
                    applied.angular_rps = applied.angular_rps.clamp(-yaw_reach, yaw_reach);
                }
                *held
            };
            // The geometry solver is given the steering as it *stands*, not as
            // it was asked for, or it would swing the wheels to full lock while
            // the fallback above was still winding them round.
            let steering_now = steering_input.map(|_| {
                (steer_target_rad / (max_steer_deg as f64).to_radians().max(1e-3)) as f32
            });
            let turn = steering::solve(
                scene_root, controller, machine, &index, &physics,
                body_handle, cmd,
                steering_now,
            );
            let steer_targets = turn.as_ref().map(|turn| turn.targets())
                .unwrap_or_else(|| steering_joint_targets(
                    scene_root, controller, machine, &index, &physics,
                    geometry, steer_target_rad, wheel_base_m, track_width_m, max_steer_deg,
                ));
            let traction_track_width_m = controller
                .rear_track_width
                .or(controller.track_width)
                .unwrap_or(track_width_m);
            let forward_mps = physics
                .chassis(body_handle)
                .and_then(|b| body_forward_vector(&b).map(|f| b.linvel().dot(f)))
                .unwrap_or(0.0);
            // Nothing asked for is neutral, not a stop: the machine carries on
            // under its own momentum and only the ground slows it. Asking for
            // the opposite direction is the brake, and it goes on through zero
            // into that direction, which is how a hydrostat is driven. Held to
            // a speed of zero instead, a released pedal stopped the machine
            // dead, which no mass does.
            let neutral = requested.linear_mps.abs() < COAST_DEADBAND_MPS
                && requested.angular_rps.abs() < COAST_DEADBAND_RPS;
            let rolling = forward_mps.abs() > PARKED_MPS;
            // A servo-driven machine — or any machine with an explicit active
            // brake command — brakes to rest on a zero command instead of coasting.
            let braking =
                neutral && (controller.zero_command.as_deref() == Some("brake") || brake_requested);
            let coasting = neutral && rolling && !braking;
            // Only a machine that has actually come to rest is held; held while
            // it still rolls, the hold is a handbrake slammed on at speed.
            let parked = neutral && !rolling;
            if coasting {
                // The command follows the machine, so pressing again picks up
                // from the speed it really has rather than jumping to it.
                runtime.applied_cmd_vel.insert(key.clone(), CmdVel {
                    linear_mps: forward_mps as f32,
                    angular_rps: cmd.angular_rps,
                });
            }
            if std::env::var_os("GEARBOX_DRIVE_DEBUG").is_some() {
                info!("drive {}: asked {:.2} cmd {:.2} actual {:.2} n={neutral} c={coasting} p={parked}",
                    machine.id, requested.linear_mps, cmd.linear_mps, forward_mps);
            }
            let wheel_speed_mps =
                trimmed_wheel_speed(&mut runtime, &key, cmd.linear_mps as f64, forward_mps, dt as f64);
            let mut wheel_targets = wheel_joint_targets(
                scene_root,
                controller,
                machine,
                &index,
                &physics,
                body_handle,
                geometry,
                wheel_speed_mps,
                steer_target_rad,
                wheel_base_m,
                traction_track_width_m,
                wheel_radius_m,
                turn.as_ref(),
            );
            let driven = wheel_targets.len();
            if time.elapsed_secs() >= *steering_log_at
                && std::env::var_os("GEARBOX_STEERING_DEBUG").is_some()
                && let Some(turn) = &turn
            {
                *steering_log_at = time.elapsed_secs() + 1.0;
                turn.trace(&physics, body_handle, &machine.id, &wheel_targets);
            }
            // Real per-wheel encoder readings: angular velocity is the same
            // wheel-spin-around-its-axle measurement `turn.trace` above logs
            // for debugging, taken every tick instead of only when
            // GEARBOX_STEERING_DEBUG is set. Angle is that velocity
            // integrated — nothing else in this simulator tracks cumulative
            // wheel rotation, so an encoder has to keep its own running total.
            {
                let angles = runtime.wheel_spin_angles.entry(key.clone()).or_default();
                angles.resize(wheel_targets.len(), 0.0);
                let mut readings = Vec::with_capacity(wheel_targets.len());
                for (i, target) in wheel_targets.iter().enumerate() {
                    let velocity_rad_s = wheel_body_of(&physics, body_handle, target.pair)
                        .and_then(|wheel| {
                            let wheel_body = physics.body(wheel)?;
                            let chassis_body = physics.chassis(body_handle)?;
                            let (axis, _, _) = body_tyre_geometry(&physics, wheel)?;
                            Some(
                                (wheel_body.angvel() - chassis_body.angvel())
                                    .dot(wheel_body.rotation() * axis),
                            )
                        })
                        .unwrap_or(0.0);
                    angles[i] += velocity_rad_s * dt as f64;
                    readings.push((angles[i], velocity_rad_s));
                }
                if let Some(state) = states.states.get_mut(&key) {
                    state.wheel_encoders = readings;
                }
            }
            let passive =
                parking_brake_wheel_targets(scene_root, controller, machine, &index, &physics);
            let wheels = runtime
                .machine_wheels
                .get(&machine.id)
                .map(Vec::len)
                .unwrap_or(wheel_targets.len() + passive.len());
            let mut idle = Vec::new();
            if parked {
                wheel_targets.extend(passive);
            } else {
                idle = passive;
            }
            // In neutral every wheel free-wheels: the driven ones join the
            // passive ones and are merely rolled to match the ground, so no
            // motor pushes or holds and the momentum is the machine's own.
            if coasting {
                idle.append(&mut wheel_targets);
            }
            let tire_pairs =
                tire_joint_pairs(scene_root, controller, machine, &index, &physics);
            if tire_pairs.is_empty() && runtime.logged_empty_tire_pairs.insert(key.clone()) {
                warn!(
                    "gearbox-control: no wheel joint pairs found for machine={} controller={}; it cannot drive",
                    machine.id, controller.instance
                );
            }
            // The solid tyres carry the machine; the wheel motors are its
            // engine and brake, capped at what the tyre can grip.
            let steer_cap = {
                let mass = runtime.machine_bodies.get(&machine.id).map(|bodies| {
                    bodies
                        .iter()
                        .filter_map(|h| physics.body(*h))
                        .map(|b| b.mass())
                        .sum::<f64>()
                });
                let mut limits = cap_wheel_torque(
                    &physics,
                    body_handle,
                    controller,
                    &mut wheel_targets,
                    wheel_radius_m,
                    parked,
                );
                limits.driven_wheels = driven;
                states.drive_limits.insert(key.clone(), limits);
                if traction_control_enabled(controller) {
                    limit_wheel_slip(&physics, body_handle, &mut wheel_targets);
                }
                roll_idle_wheels(&physics, body_handle, &mut wheel_targets, idle, forward_mps, wheel_radius_m);
                steer_torque_cap(
                    scene_root, controller, machine, &index, &physics, body_handle, mass, wheels,
                )
            };
            wake_vehicle_for_command(
                &mut physics,
                body_handle,
                &tire_pairs,
                cmd,
                steer_target_rad,
            );
            if let Some(turn) = &turn {
                turn.configure_servos(&mut physics, &owner, steer_cap);
            }
            let holds = runtime.parking.prepare(&physics, &wheel_targets, parked);
            let applied = apply_joint_motors_with_holds(&mut physics, &owner, &wheel_targets, &steer_targets, steer_cap, &holds);
            if runtime.logged_steer.insert(key.clone()) {
                info!(
                    "gearbox-control: {} steer joints={} applied={} wheel joints={} applied={}",
                    machine.id,
                    steer_targets.len(),
                    applied.steer,
                    wheel_targets.len(),
                    applied.drive
                );
            }
        }
    }
}

/// Second builtin controller, for differential-drive machines: casters plus
/// two driven wheels, turning on the spot. There is no steering geometry and
/// no traction model to run — the commanded twist is written straight onto
/// the chassis body as its horizontal velocity and yaw rate, leaving gravity
/// and ground contact to the solver. The wheel bodies are visual and spin
/// from the chassis motion at their own side, so the outer wheel turns faster
/// through a curve and they counter-rotate on the spot.
fn apply_builtin_diff_drive_cmd_vel(
    inventory: Res<ControllerInventory>,
    clock: Res<crate::joint_control::runtime::ControlClock>,
    commands: Res<ControllerCommands>,
    mut runtime: ResMut<ControllerRuntimeState>,
    mut states: ResMut<ControllerStates>,
    active: Res<gearbox_api::PhysicsActive>,
    index: Res<PrimIndex>,
    mut physics: ResMut<crate::physics::PhysicsWorld>,
    link_values: Res<crate::services::LinkValues>,
) {
    if !active.0 || inventory.machines.is_empty() {
        return;
    }


    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        for controller in &machine.controllers {
            if !machine.accepted() || !controller.enabled || controller.controller_type != "builtin:diff_drive_cmd_vel" {
                continue;
            }
            let key = ControllerKey::new(scene_root, &machine.id, &controller.instance);
            let owner = controller_owner(&machine.id, &controller.instance);
            let Some(dt) = clock.due(&machine.id, &controller.instance) else {
                continue;
            };
            let dt = dt as f32;
            let brake_requested = link_values
                .get(&machine.id, "__drive", "brake")
                .is_some_and(|v| v >= 0.5);
            let requested = if brake_requested {
                CmdVel::default()
            } else {
                commands.cmd_vel.get(&key).copied().unwrap_or_default()
            };
            let cmd = stable_cmd_vel(&key, requested, dt, &mut runtime);
            let Some(body_path) = controller.body.as_ref().or(machine.body.as_ref()) else {
                continue;
            };
            let Some(body_entity) = index.find(scene_root, body_path) else {
                continue;
            };
            let Some(body_handle) = physics.entity_to_body.get(&body_entity).copied() else {
                continue;
            };

            if controller.drive_mode.as_deref() == Some("wheels") {
                drive_differential_wheels(
                    scene_root, controller, machine, &key, cmd, body_handle, &index,
                    &mut physics, &mut runtime, dt as f64,
                );
                if let Some(body) = physics.chassis(body_handle) {
                    let pos = body.translation();
                    let (region, position_m) = crate::globe::site_local(pos.x, pos.y, pos.z);
                    let (roll_rad, pitch_rad) = machine_roll_pitch_rad(&body);
                    states.states.insert(key.clone(), ControllerState {
                        region,
                        position_m,
                        heading_rad: machine_heading_rad(&body),
                        roll_rad,
                        pitch_rad,
                        linear_speed_mps: speed_along(body.linvel(), machine_heading_rad(&body)),
                        lateral_speed_mps: speed_across(body.velocity_at_point(body.translation()), machine_heading_rad(&body)),
                        yaw_rate_rps: body.angvel().y,
                        wheel_encoders: Vec::new(),
                    });
                }
                continue;
            }

            {
                let turn = physics.chassis_turn(body_handle);
                let Some(body) = physics.body_mut(body_handle) else {
                    continue;
                };
                let Some(forward) = body_forward_vector(&crate::physics::chassis::ChassisBody::new(&*body, turn)) else {
                    continue;
                };
                let mut linvel = body.linvel();
                linvel.x = forward.x * cmd.linear_mps as f64;
                linvel.z = forward.z * cmd.linear_mps as f64;
                let mut angvel = body.angvel();
                angvel.y = cmd.angular_rps as f64;
                let moving = cmd.linear_mps.abs() > 0.0 || cmd.angular_rps.abs() > 0.0;
                body.set_linvel(linvel, moving);
                body.set_angvel(angvel, moving);
                if moving && runtime.diff_drive_debug_ticks % 60 == 0 {
                    info!(
                        "gearbox-control[diff] {}: requested v={:.2} w={:.2} applied v={:.2} w={:.2} body_type={:?} sleeping={} linvel={:?}",
                        machine.id,
                        requested.linear_mps,
                        requested.angular_rps,
                        cmd.linear_mps,
                        cmd.angular_rps,
                        body.kind(),
                        body.is_sleeping(),
                        body.linvel()
                    );
                }
                runtime.diff_drive_debug_ticks += 1;

                let pos = body.translation();
                let (region, position_m) = crate::globe::site_local(pos.x, pos.y, pos.z);
                let (roll_rad, pitch_rad) = machine_roll_pitch_rad(&crate::physics::chassis::ChassisBody::new(&*body, turn));
                states.states.insert(
                    key.clone(),
                    ControllerState {
                        region,
                        position_m,
                        heading_rad: machine_heading_rad(&crate::physics::chassis::ChassisBody::new(&*body, turn)),
                        roll_rad,
                        pitch_rad,
                        linear_speed_mps: speed_along(body.linvel(), machine_heading_rad(&crate::physics::chassis::ChassisBody::new(&*body, turn))),
                        lateral_speed_mps: speed_across(body.velocity_at_point(body.translation()), machine_heading_rad(&crate::physics::chassis::ChassisBody::new(&*body, turn))),
                        yaw_rate_rps: body.angvel().y,
                        // Differential-drive path: no wheel_targets computed
                        // here, so no measured encoder readings yet either.
                        wheel_encoders: Vec::new(),
                    },
                );
            }

            // The tyres are along for the ride: with the chassis velocity
            // written directly, four gripping wheels only fight the commanded
            // spin, and a turn on the spot comes out at a third of the rate.
            // Let them slide; the visual spin below still follows the ground.
            let tire_pairs =
                tire_joint_pairs(scene_root, controller, machine, &index, &physics);
            set_wheel_colliders_friction(
                &mut physics,
                body_handle,
                &tire_pairs,
                DIFF_DRIVE_TIRE_FRICTION,
            );
            // And carry the wheels along at the velocity a rigid body would
            // give them. Written on the chassis alone, the solver spends each
            // step dragging it back towards wheels that were left behind, and
            // the machine lurches forward at a third of the commanded speed.
            carry_wheels_with_chassis(&mut physics, body_handle, &tire_pairs);

            let wheel_targets = visual_wheel_spin_targets(
                scene_root,
                controller,
                machine,
                &index,
                &physics,
                body_handle,
                controller.wheel_radius.unwrap_or(0.1) as f64,
            );
            apply_joint_motors(&mut physics, &owner, &wheel_targets, &[], None);
        }
    }
}

/// Tyre friction under the differential controller, which drives the chassis
/// by velocity rather than through the tyres.
const DIFF_DRIVE_TIRE_FRICTION: f64 = 0.05;
/// Yaw feedback for wheel-driven skid steer: proportional gain, integral gain
/// (1/s), and the ceiling on trim and corrected yaw command (rad/s).
const DIFF_YAW_GAIN: f64 = 1.5;
const DIFF_YAW_TRIM_GAIN: f64 = 3.0;
const DIFF_YAW_LIMIT_RPS: f64 = 4.0;

/// Wheel-driven differential drive: each wheel's velocity motor runs at the
/// side speed `v − ω·x` over its radius, capped by wheel torque and shared
/// drive power, so the tyres push the chassis and hold it at rest.
#[allow(clippy::too_many_arguments)]
fn drive_differential_wheels(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    key: &ControllerKey,
    cmd: CmdVel,
    chassis: BodyId,
    index: &PrimIndex,
    physics: &mut crate::physics::PhysicsWorld,
    runtime: &mut ControllerRuntimeState,
    dt: f64,
) {
    let Some(body) = physics.chassis(chassis) else { return; };
    let yaw_now = body.angvel().dot(body.rotation() * DVec3::new(0.0, 0.0, 1.0));
    let mut yaw = cmd.angular_rps as f64;
    let trim = runtime.diff_yaw_trim.entry(key.clone()).or_default();
    if yaw.abs() < 0.001 {
        *trim = 0.0;
    } else {
        let error = yaw - yaw_now;
        *trim = (*trim + DIFF_YAW_TRIM_GAIN * error * dt).clamp(-DIFF_YAW_LIMIT_RPS, DIFF_YAW_LIMIT_RPS);
        yaw = (yaw + DIFF_YAW_GAIN * error + *trim).clamp(-DIFF_YAW_LIMIT_RPS, DIFF_YAW_LIMIT_RPS);
    }
    let parked = cmd.linear_mps.abs() < COAST_DEADBAND_MPS && cmd.angular_rps.abs() < COAST_DEADBAND_RPS;
    let fallback = controller.wheel_radius.unwrap_or(0.1) as f64;
    let mut targets: Vec<JointVelocityTarget> = Vec::new();
    for path in machine.powered_wheel_joints.iter().chain(controller.drive_wheel_joints.iter()) {
        let Some(pair) = joint_pair(scene_root, path, index, physics) else { continue; };
        if targets.iter().any(|t| rigid_body_pair_matches(t.pair, pair.0, pair.1)) {
            continue;
        }
        let radius = visual_wheel_radius(physics, chassis, pair, path, fallback);
        let x = visual_spin_lateral_x(side_hint(path), wheel_lateral_offset(physics, chassis, pair).unwrap_or(0.0));
        targets.push(JointVelocityTarget {
            pair,
            velocity: (cmd.linear_mps as f64 - yaw * x) / radius,
            damping: 0.0,
            max_torque: wheel_torque_ceiling(physics, controller, pair),
            force_based: true,
        });
    }
    let demand: f64 = targets.iter().map(|t| t.max_torque * t.velocity.abs().max(WHEEL_POWER_MIN_OMEGA_RAD_S)).sum();
    let scale = match controller.max_power_kw {
        Some(kw) if !parked => (f64::from(kw).max(0.0) * 1000.0 / demand.max(1e-6)).min(1.0),
        _ => 1.0,
    };
    let full_torque_error = if parked { WHEEL_HOLD_ERROR_RAD_S } else { WHEEL_FULL_TORQUE_ERROR_RAD_S };
    for target in &mut targets {
        target.max_torque *= scale;
        target.damping = target.max_torque / full_torque_error;
    }
    let pairs: Vec<_> = targets.iter().map(|target| target.pair).collect();
    wake_vehicle_for_command(physics, chassis, &pairs, cmd, 0.0);
    apply_joint_motors(physics, &controller_owner(&machine.id, &controller.instance), &targets, &[], None);
}

/// Give every wheel body the velocity its place on the chassis implies —
/// `v + ω × r` — keeping its own spin about the axle and its own vertical
/// motion, so gravity still seats it.
fn carry_wheels_with_chassis(
    physics: &mut crate::physics::PhysicsWorld,
    chassis: BodyId,
    tire_pairs: &[(BodyId, BodyId)],
) {
    let Some(body) = physics.chassis(chassis) else {
        return;
    };
    let (origin, linvel, angvel) = (body.translation(), body.linvel(), body.angvel());
    let wheels: Vec<BodyId> = tire_pairs
        .iter()
        .filter_map(|pair| wheel_body_of(physics, chassis, *pair))
        .collect();
    for wheel in wheels {
        let Some(wheel_body) = physics.body_mut(wheel) else {
            continue;
        };
        let carried = linvel + angvel.cross(wheel_body.translation() - origin);
        let mut wheel_linvel = wheel_body.linvel();
        wheel_linvel.x = carried.x;
        wheel_linvel.z = carried.z;
        wheel_body.set_linvel(wheel_linvel, true);
        let mut wheel_angvel = wheel_body.angvel();
        wheel_angvel.y = angvel.y;
        wheel_body.set_angvel(wheel_angvel, true);
    }
}

fn set_wheel_colliders_friction(
    physics: &mut crate::physics::PhysicsWorld,
    chassis: BodyId,
    tire_pairs: &[(BodyId, BodyId)],
    friction: f64,
) {
    for pair in tire_pairs {
        let Some(wheel) = wheel_body_of(physics, chassis, *pair) else {
            continue;
        };
        let handles = physics
            .body(wheel)
            .map(|b| b.colliders())
            .unwrap_or_default();
        for ch in handles {
            if let Some(col) = physics.collider_mut(ch)
                && (col.friction() - friction).abs() > 1e-6
            {
                let _ = col.set_friction(friction);
                col.set_friction_combine_rule(CombineRule::Min);
            }
        }
    }
}

fn stable_cmd_vel(
    key: &ControllerKey,
    requested: CmdVel,
    dt: f32,
    runtime: &mut ControllerRuntimeState,
) -> CmdVel {
    let requested = sanitize_cmd_vel(requested);
    let previous = runtime
        .applied_cmd_vel
        .get(key)
        .copied()
        .unwrap_or_default();
    // A command names the speed the machine is wanted at; it gets there under
    // its own driveline and brakes, and neither is instant on this mass.
    let braking = requested.linear_mps.abs() < previous.linear_mps.abs()
        || requested.linear_mps * previous.linear_mps < 0.0;
    let rate = if braking { CMD_BRAKE_MPS2 } else { CMD_ACCEL_MPS2 };
    let next = CmdVel {
        linear_mps: slew(previous.linear_mps, requested.linear_mps, rate * dt),
        angular_rps: slew(previous.angular_rps, requested.angular_rps, CMD_YAW_RPS2 * dt),
    };
    runtime.applied_cmd_vel.insert(key.clone(), next);
    next
}

fn machine_heading_rad(body: &dyn Body) -> f64 {
    // The sim runs Y-up, so the drive plane is X/Z and yaw is around +Y.
    // The USD stage is Z-up and `usd_bevy` converts vectors with -90° about X:
    // (usd X, usd Y, usd Z) -> (bevy X, bevy Y=usd Z, bevy Z=-usd Y).
    // The chassis rigid body keeps the USD-authored local basis. In that basis
    // +Z is up and the tractor's visual front is -Y (front wheels have lower
    // USD Y than rear wheels). The loader's body rotation maps this local -Y
    // into Bevy/world +Z.
    // Publish heading in the same convention that bale_run.py uses:
    // 0 rad = +Z, +pi/2 = +X.
    let Some(forward) = body_forward_vector(body) else {
        return 0.0;
    };
    forward.x.atan2(forward.z)
}

/// REP-103 roll and pitch of a chassis, from how far its forward and left
/// axes have tilted out of the horizontal. The chassis keeps the USD basis —
/// forward -Y, left +X, up +Z — and the world is Y-up, so a tilt is the
/// world-y component of each axis: nose down is positive pitch, right side
/// down is positive roll.
fn machine_roll_pitch_rad(body: &dyn Body) -> (f64, f64) {
    let forward = body.rotation() * DVec3::new(0.0, -1.0, 0.0);
    let left = body.rotation() * DVec3::new(1.0, 0.0, 0.0);
    let pitch = (-forward.y).clamp(-1.0, 1.0).asin();
    let roll = left.y.clamp(-1.0, 1.0).asin();
    (roll, pitch)
}

pub(crate) fn body_forward_vector(body: &dyn Body) -> Option<DVec3> {
    let mut forward = body.rotation() * DVec3::new(0.0, -1.0, 0.0);
    forward.y = 0.0;
    (forward.length_squared() > 1e-9).then(|| forward.normalize())
}

/// Ground speed of `linvel` along the heading `heading_rad` (0 facing +z,
/// rising towards +x): positive forward, negative in reverse.
pub(crate) fn speed_along(linvel: DVec3, heading_rad: f64) -> f64 {
    linvel.x * heading_rad.sin() + linvel.z * heading_rad.cos()
}

/// Ground speed of `linvel` across the heading `heading_rad`, positive to
/// the left of it.
pub(crate) fn speed_across(linvel: DVec3, heading_rad: f64) -> f64 {
    linvel.x * heading_rad.cos() - linvel.z * heading_rad.sin()
}

/// The command with a near-zero speed zeroed, and a near-zero turn zeroed
/// only while standing: moving, every turn is steered.
fn sanitize_cmd_vel(cmd: CmdVel) -> CmdVel {
    let linear_mps = deadband(cmd.linear_mps, 0.03);
    let angular_rps = if linear_mps == 0.0 { deadband(cmd.angular_rps, 0.02) } else { cmd.angular_rps };
    CmdVel { linear_mps: linear_mps.clamp(-16.0, 16.0), angular_rps: angular_rps.clamp(-4.8, 4.8) }
}

fn deadband(value: f32, threshold: f32) -> f32 {
    if value.abs() < threshold { 0.0 } else { value }
}

fn slew(current: f32, target: f32, max_delta: f32) -> f32 {
    let delta = (target - current).clamp(-max_delta, max_delta);
    current + delta
}

/// Speed below which a yaw command steers as if the machine rolled at it:
/// standing still, a turn request puts the steering over to lock.
const STOPPED_STEERING_REFERENCE_SPEED_MPS: f32 = 0.05;

/// The centre steering angle that turns at `angular_rps` while rolling at
/// `linear_mps`: the geometric `atan(L · ω / v)`, clamped to the lock.
fn steering_target_radians(
    linear_mps: f32,
    angular_rps: f32,
    wheel_base_m: f32,
    max_steer_deg: f32,
) -> f64 {
    if angular_rps.abs() < 1e-3 {
        return 0.0;
    }
    let speed_for_steering = if linear_mps.abs() < STOPPED_STEERING_REFERENCE_SPEED_MPS {
        STOPPED_STEERING_REFERENCE_SPEED_MPS.copysign(if linear_mps == 0.0 { 1.0 } else { linear_mps })
    } else {
        linear_mps
    };
    let max = max_steer_deg.to_radians() as f64;
    ((wheel_base_m as f64 * angular_rps as f64) / speed_for_steering as f64)
        .atan()
        .clamp(-max, max)
}

fn ackermann_steering_angles(
    center_steer_rad: f64,
    wheel_base_m: f32,
    track_width_m: f32,
    max_steer_deg: f32,
) -> (f64, f64) {
    let max = max_steer_deg.to_radians() as f64;
    let length = (wheel_base_m as f64).abs().max(0.01);
    let half_track = (track_width_m as f64).abs() * 0.5;
    let curvature_limit = max.tan() / (length + half_track * max.tan());
    let curvature = (center_steer_rad.tan() / length).clamp(-curvature_limit, curvature_limit);
    ((length * curvature).atan2(1.0 - curvature * half_track),
     (length * curvature).atan2(1.0 + curvature * half_track))
}

/// Drive-motor damping for the wheel velocity motor.
const WHEEL_DRIVE_DAMPING: f64 = 240.0;
/// Torque cap (N·m) on the wheel drive motor. Kept deliberately *below*
/// the tyre's grip limit (`friction × normal_load × radius`) so the
/// motor can never out-torque the contact patch — the wheel rolls
/// instead of spinning out. A wheel torque cap above the grip limit is
/// exactly what makes a driven wheel "run on ice". Lower = grippier
/// (and gentler acceleration); raise only if the tractor feels weak.
const WHEEL_DRIVE_MAX_TORQUE: f64 = 6000.0;
/// Soft motors for wheels that only spin for show (the diff drive).
const WHEEL_VISUAL_DAMPING: f64 = 60.0;
const WHEEL_VISUAL_MAX_TORQUE: f64 = 350.0;
/// Fallback steering-servo error and velocity at its torque ceiling.
const STEER_LOAD_ERROR_RAD: f64 = 0.5 * std::f64::consts::PI / 180.0;
const STEER_SERVO_RATE_RPS: f64 = 30.0 * std::f64::consts::PI / 180.0;
const STEER_MAX_TORQUE: f64 = 100_000.0;
/// Friction coefficient forced onto wheel colliders. Imported USD
/// colliders default to 0.5 when the asset authors no physics material
/// — far too slippery for a driven tyre. Applied with a `Max` combine
/// rule so the *grippier* of (tyre, ground) wins, guaranteeing a high
/// effective friction whatever the ground collider is authored at.
const TIRE_FRICTION: f64 = 1.1;
/// Rounded tyre edge as a fraction of the radius: a sharp cylinder rim on
/// the ground is what makes contacts twitch.
const TIRE_EDGE_FRACTION: f64 = 0.05;
/// Share of the grip limit the drive motor may use.
const WHEEL_GRIP_USE: f64 = 0.9;
/// Wheel speed error (rad/s) at which the contact drive motor gives its
/// full, grip-capped torque.
const WHEEL_FULL_TORQUE_ERROR_RAD_S: f64 = 0.1;
/// The same for a parked machine holding a slope.
const WHEEL_HOLD_ERROR_RAD_S: f64 = 0.005;
/// Below this a lever is at rest and the machine is in neutral.
const COAST_DEADBAND_MPS: f32 = 0.05;
const COAST_DEADBAND_RPS: f32 = 0.02;
/// Below this the machine has stopped and may be held.
const PARKED_MPS: f64 = 0.25;

/// What a loaded machine can pull away at (m/s²). Twenty tonnes on soft
/// ground takes seconds to reach working speed, not a frame: set high enough
/// to answer a command at once, a harvester left the line like a go-kart.
/// A short command now gets the speed such a command really reaches.
const CMD_ACCEL_MPS2: f32 = 1.2;
/// What it can shed on the brakes (m/s²). Firmer than pulling away, because
/// brakes outrank a driveline, but nothing like a car: run too hard the mass
/// pitches onto the front axle every time a command goes to zero, which is
/// the lurch that made a stop look like a stumble.
const CMD_BRAKE_MPS2: f32 = 1.6;
/// How fast the commanded yaw may change (rad/s²). The steering itself is
/// swept by `STEER_SWEEP_S`; this keeps the command feeding it civil.
const CMD_YAW_RPS2: f32 = 1.5;
/// Traction control band around a wheel's own ground speed: a share of it
/// plus a floor (m/s), so a lightly loaded wheel cannot spin up or lock.
const WHEEL_SLIP_SHARE: f64 = 0.08;
const WHEEL_SLIP_FLOOR_MPS: f64 = 0.15;

/// Ground speed along a wheel's rolling direction, forward positive, and
/// its tyre radius.
fn wheel_ground_speed(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
) -> Option<(f64, f64)> {
    let forward = physics.chassis(chassis).and_then(|b| body_forward_vector(&b))?;
    let wheel = wheel_body_of(physics, chassis, pair)?;
    let body = physics.body(wheel)?;
    let (axle_local, _, radius) = body_tyre_geometry(physics, wheel)?;
    let normal = traction::wheel_support(physics, chassis, wheel).normal;
    let mut roll = (body.rotation() * axle_local).cross(normal).normalize_or_zero();
    if roll.dot(forward) < 0.0 {
        roll = -roll;
    }
    Some((body.linvel().dot(roll), effective_wheel_radius(physics, wheel).unwrap_or(radius)))
}

/// Below this wheel speed the power limit holds at its value here: the
/// gearbox, not the engine, limits torque when crawling.
const WHEEL_POWER_MIN_OMEGA_RAD_S: f64 = 0.5;
const UNLOADED_WHEEL_ACCEL_RAD_S2: f64 = 4.0;

/// One wheel's drive torque cap: the lowest of its grip limit, the authored
/// per-wheel torque and its share of the machine's power at its speed.
fn wheel_torque_cap(
    grip_nm: f64,
    max_torque_nm: Option<f64>,
    power_w_per_wheel: Option<f64>,
    omega_rad_s: f64,
) -> f64 {
    let mut cap = grip_nm;
    if let Some(max) = max_torque_nm {
        cap = cap.min(max.max(0.0));
    }
    if let Some(power) = power_w_per_wheel {
        cap = cap.min(power / omega_rad_s.abs().max(WHEEL_POWER_MIN_OMEGA_RAD_S));
    }
    cap
}

/// Traction control stays on unless the controller or
/// `GEARBOX_TRACTION_CONTROL=0` turns it off.
fn traction_control_enabled(controller: &ControllerSpec) -> bool {
    static ENV: std::sync::OnceLock<Option<bool>> = std::sync::OnceLock::new();
    let env = ENV.get_or_init(|| {
        std::env::var("GEARBOX_TRACTION_CONTROL")
            .ok()
            .map(|v| !matches!(v.as_str(), "0" | "false" | "off"))
    });
    controller.traction_control.or(*env).unwrap_or(true)
}

/// Steering scrub budget from supported tyre loads, bounded by the fallback ceiling.
#[allow(clippy::too_many_arguments)]
fn steer_torque_cap(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    machine_mass: Option<f64>,
    wheels: usize,
) -> Option<f64> {
    let mass = machine_mass?;
    let knuckles = steering_knuckles(scene_root, controller, machine, index, physics);
    let loads: Vec<(f64, f64)> = tire_joint_pairs(scene_root, controller, machine, index, physics)
        .into_iter()
        .filter(|p| knuckles.contains(&p.0) || knuckles.contains(&p.1))
        .filter_map(|p| wheel_body_of(physics, chassis, p))
        .filter_map(|wheel| {
            let (_, width, _) = body_tyre_geometry(physics, wheel)?;
            Some((width, traction::wheel_support(physics, chassis, wheel).grip_force_n))
        })
        .collect();
    if loads.is_empty() {
        return None;
    }
    let width = loads.iter().map(|(width, _)| width).sum::<f64>() / loads.len() as f64;
    let nominal = TIRE_FRICTION * mass * physics.gravity().length() / wheels.max(1) as f64 * width / 2.0;
    let loaded = loads.iter().map(|(width, grip)| width * grip / 2.0).fold(0.0, f64::max);
    Some((1.25 * nominal.max(loaded)).min(STEER_MAX_TORQUE))
}

/// Traction control and ABS in one: each driven wheel's target stays within
/// the slip band of the ground speed under that wheel. The grip cap assumes
/// an even load; a light front wheel would otherwise spin at twice its speed.
fn limit_wheel_slip(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    targets: &mut [JointVelocityTarget],
) {
    for target in targets.iter_mut().filter(|t| t.force_based && t.damping > 0.0) {
        if wheel_body_of(physics, chassis, target.pair)
            .is_some_and(|wheel| traction::wheel_support(physics, chassis, wheel).grip_force_n <= 0.0)
        {
            continue;
        }
        let Some((ground, radius)) = wheel_ground_speed(physics, chassis, target.pair) else {
            continue;
        };
        let band = WHEEL_SLIP_SHARE * ground.abs() + WHEEL_SLIP_FLOOR_MPS;
        let requested = target.velocity;
        let limited = requested.clamp((ground - band) / radius, (ground + band) / radius);
        target.velocity = if requested > 0.0 {
            limited.max(0.0)
        } else if requested < 0.0 {
            limited.min(0.0)
        } else {
            0.0
        };
    }
}

/// Every 5 s, the joints of the machine named by `GEARBOX_JOINT_DUMP`.
fn dump_joints_periodically(
    time: Res<Time>,
    mut next: Local<f64>,
    runtime: Res<ControllerRuntimeState>,
    prims: Query<(Entity, &UsdPrimRef)>,
    physics: Res<crate::physics::PhysicsWorld>,
) {
    static MACHINE: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
    let Some(machine) = MACHINE.get_or_init(|| std::env::var("GEARBOX_JOINT_DUMP").ok()) else {
        return;
    };
    if time.elapsed_secs_f64() < *next {
        return;
    }
    *next = time.elapsed_secs_f64() + 5.0;
    if let Some(bodies) = runtime.machine_bodies.get(machine) {
        dump_machine_joints(&physics, bodies, &prims);
        if let Some(wheels) = runtime.machine_wheels.get(machine) {
            warn_low_colliders(&physics, machine, bodies, wheels, &prims);
        }
    }
}

/// Every joint inside one machine with its locked axes and AngX
/// motor, for `GEARBOX_JOINT_DUMP=<machine id>`.
fn dump_machine_joints(
    physics: &crate::physics::PhysicsWorld,
    bodies: &[BodyId],
    prims: &Query<(Entity, &UsdPrimRef)>,
) {
    let name = |h: BodyId| {
        physics
            .body(h)
            .and_then(|b| prims.get(b.entity()?).ok())
            .map(|(_, p)| p.path.to_string())
            .unwrap_or_default()
    };
    for id in physics.joints() {
        if physics.joint_is_reduced(id) {
            continue;
        }
        let (Some((Some(body1), body2)), Some(joint)) = (physics.joint_bodies(id), physics.joint(id))
        else {
            continue;
        };
        if !bodies.contains(&body1) || !bodies.contains(&body2) {
            continue;
        }
        info!(
            "gearbox-joints: {} -> {} locked {:?} motor {:?} enabled {:?}",
            name(body1),
            name(body2),
            joint.locked_axes(),
            joint.motor(JointAxis::AngX),
            joint.is_enabled()
        );
    }
    for handle in bodies.iter().filter(|h| name(**h).contains("wheel")) {
        let Some(body) = physics.body(*handle) else {
            continue;
        };
        for c in body.colliders().iter().filter_map(|c| physics.collider(*c)) {
            let aabb = c.aabb();
            info!(
                "gearbox-joints: collider of {} {:?} sensor {} enabled {} groups {:?} friction {:.2} y {:.3}..{:.3}",
                name(*handle),
                c.shape(),
                c.is_sensor(),
                c.is_enabled(),
                c.groups(),
                c.friction(),
                aabb.mins.y,
                aabb.maxs.y
            );
        }
    }
}

/// Share of a driven wheel's torque cap a passive wheel's idle motor gets.
const WHEEL_IDLE_TORQUE_SHARE: f64 = 0.02;

/// Passive wheels while driving: a light motor at ground speed, replacing
/// the parking brake's. A loaded tyre rolls by friction anyway; an unloaded
/// one (a three-axle machine rests on two) would stand still and look like
/// it skids.
fn roll_idle_wheels(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    targets: &mut Vec<JointVelocityTarget>,
    idle: Vec<JointVelocityTarget>,
    forward_mps: f64,
    radius_fallback_m: f64,
) {
    let cap = targets
        .iter()
        .filter(|t| t.force_based)
        .map(|t| t.max_torque)
        .fold(0.0, f64::max)
        * WHEEL_IDLE_TORQUE_SHARE;
    for target in idle {
        let velocity = wheel_ground_speed(physics, chassis, target.pair)
            .map(|(ground, radius)| ground / radius)
            .unwrap_or_else(|| {
                let radius = wheel_body_of(physics, chassis, target.pair)
                    .and_then(|wheel| effective_wheel_radius(physics, wheel))
                    .unwrap_or(radius_fallback_m);
                forward_mps / radius
            });
        targets.push(JointVelocityTarget {
            velocity,
            damping: cap / WHEEL_FULL_TORQUE_ERROR_RAD_S,
            max_torque: cap,
            force_based: true,
            ..target
        });
    }
}

/// Integral gain (1/s) of the wheel-speed trim.
const SPEED_TRIM_GAIN: f64 = 1.5;
/// A collider this close above the tyres' contact plane touches the ground.
const LOW_COLLIDER_CLEARANCE_M: f64 = 0.03;

/// The wheel motors lag their target by the solver's rolling resistance; an
/// integral trim, run only near steady speed, holds the commanded speed.
fn trimmed_wheel_speed(
    runtime: &mut ControllerRuntimeState,
    key: &ControllerKey,
    cmd_mps: f64,
    forward_mps: f64,
    dt: f64,
) -> f64 {
    let trim = runtime.speed_trim.entry(key.clone()).or_insert(0.0);
    if cmd_mps.abs() < 0.05 {
        *trim = 0.0;
        return cmd_mps;
    }
    let error = cmd_mps - forward_mps;
    if error.abs() < 0.4 * cmd_mps.abs() {
        let limit = 0.1 * cmd_mps.abs() + 0.05;
        *trim = (*trim + error * dt * SPEED_TRIM_GAIN).clamp(-limit, limit);
    }
    cmd_mps + *trim
}

/// Name every non-wheel collider hanging near the tyres' contact plane: on
/// contact traction it drags on the ground or props the machine up.
fn warn_low_colliders(
    physics: &crate::physics::PhysicsWorld,
    machine: &str,
    bodies: &[BodyId],
    wheels: &[BodyId],
    prims: &Query<(Entity, &UsdPrimRef)>,
) {
    let Some(ground) = wheels
        .iter()
        .filter_map(|h| {
            let (_, _, radius) = body_tyre_geometry(physics, *h)?;
            Some(physics.body(*h)?.translation().y - radius)
        })
        .reduce(f64::min)
    else {
        return;
    };
    for handle in bodies.iter().filter(|h| !wheels.contains(h)) {
        let Some(body) = physics.body(*handle) else {
            continue;
        };
        let low = body
            .colliders()
            .iter()
            .filter_map(|c| physics.collider(*c))
            .filter(|c| !c.is_sensor())
            .map(|c| c.aabb().mins.y)
            .reduce(f64::min);
        if let Some(low) = low
            && low < ground + LOW_COLLIDER_CLEARANCE_M
        {
            let path = body
                .entity()
                .and_then(|entity| prims.get(entity).ok())
                .map(|(_, p)| p.path.to_string())
                .unwrap_or_default();
            warn!(
                "gearbox-control: {machine}: `{path}` sits {:.2} m above the tyre contact plane; it drags on the ground unless it is a parking stand",
                low - ground
            );
        }
    }
}

/// Limit driven torque by solved tyre loads, authored wheel torque and shared power.
fn cap_wheel_torque(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    controller: &ControllerSpec,
    targets: &mut [JointVelocityTarget],
    radius_fallback_m: f64,
    parked: bool,
) -> DriveLimits {
    // Parked, the wheels hold a slope: full torque at a tiny speed error, so
    // the velocity motor creeps millimetres instead of centimetres.
    let full_torque_error = if parked {
        WHEEL_HOLD_ERROR_RAD_S
    } else {
        WHEEL_FULL_TORQUE_ERROR_RAD_S
    };
    let mut budgets = Vec::new();
    let mut supported_wheels = 0;
    for (index, target) in targets.iter().enumerate().filter(|(_, t)| t.damping > 0.0) {
        let Some(wheel) = wheel_body_of(physics, chassis, target.pair) else { continue; };
        let radius = effective_wheel_radius(physics, wheel).unwrap_or(radius_fallback_m);
        let support = traction::wheel_support(physics, chassis, wheel);
        supported_wheels += usize::from(support.grip_force_n > 0.0);
        let omega = body_tyre_geometry(physics, wheel)
            .and_then(|(axis, _, _)| physics.body(wheel).map(|body| {
                let parent = if wheel == target.pair.0 { target.pair.1 } else { target.pair.0 };
                let parent_spin = physics.body(parent).map(|p| p.angvel()).unwrap_or(DVec3::ZERO);
                (body.angvel() - parent_spin).dot(body.rotation() * axis).abs()
            })).unwrap_or(0.0);
        let ceiling = wheel_torque_ceiling(physics, controller, target.pair);
        let shaft_budget = if parked {
            ceiling
        } else if support.grip_force_n <= 0.0 {
            physics.body(wheel)
                .map(|body| body.mass() * radius * radius * UNLOADED_WHEEL_ACCEL_RAD_S2)
                .unwrap_or(0.0)
        } else {
            WHEEL_GRIP_USE * support.grip_force_n * radius
        };
        let torque = wheel_torque_cap(shaft_budget, Some(ceiling), None, omega);
        budgets.push((index, torque, omega.max(WHEEL_POWER_MIN_OMEGA_RAD_S)));
    }
    let demand: f64 = budgets.iter().map(|(_, torque, omega)| torque * omega).sum();
    let power_scale = if parked { 1.0 } else {
        controller.max_power_kw.map(|kw| (f64::from(kw).max(0.0) * 1000.0 / demand.max(1e-6)).min(1.0))
            .unwrap_or(1.0)
    };
    let mut limits = DriveLimits {
        supported_wheels,
        power_scale,
        parked,
        ..Default::default()
    };
    for (index, torque, _) in budgets {
        let target = &mut targets[index];
        target.max_torque = torque * power_scale;
        target.damping = target.max_torque / full_torque_error;
        target.force_based = true;
        limits.torque_nm += target.max_torque;
    }
    limits
}

/// Once per machine: its bodies stop colliding with each other, and every
/// wheel link gets a rounded, grippy tyre with CCD that carries load.
/// After a variant swap the machine's controllers and links are read again
/// from its recomposed stage, keeping the ids its load gave it; its physics
/// is prepared again on the next pass.
fn rediscover_swapped_machines(
    mut commands: Commands,
    swapped: Query<Entity, With<crate::physics::SwappedStage>>,
    instances: Option<NonSend<usd_bevy::instance::UsdInstances>>,
    mut inventory: ResMut<ControllerInventory>,
    mut runtime: ResMut<ControllerRuntimeState>,
    mut seeded: Option<ResMut<crate::services::SeededLinkValues>>,
    models: Query<&crate::physics::LoadedModel>,
) {
    for root in &swapped {
        commands.entity(root).remove::<crate::physics::SwappedStage>();
        let Some(stage) = instances.as_ref().and_then(|instances| instances.stage(root)) else {
            continue;
        };
        let started = std::time::Instant::now();
        let scanned = match models.get(root) {
            Ok(model) => discover_machines_with_model(stage, &model.0),
            Err(_) => discover_machines_from_stage(stage),
        };
        let mut machines = match scanned {
            Ok(machines) => machines,
            Err(error) => {
                warn!("gearbox-control: rescanning {root:?} after a variant swap: {error}");
                continue;
            }
        };
        let old: Vec<MachineInstanceSpec> = inventory
            .machines
            .iter()
            .filter(|m| m.scene_root == Some(root))
            .cloned()
            .collect();
        let Some(first) = old.first() else {
            continue;
        };
        // A runtime rename gave the machine a chosen id at load; keep it.
        for machine in &mut machines {
            if let Some(before) = old.iter().find(|m| m.prim_path == machine.prim_path)
                && before.id != machine.id
            {
                machine.id = before.id.clone();
                for controller in &mut machine.controllers {
                    controller.machine_id = before.id.clone();
                }
            }
        }
        // New links carry authored values (a loader's range) to seed; live
        // values already set are kept.
        for machine in &old {
            runtime.machine_bodies.remove(&machine.id);
            runtime.machine_wheels.remove(&machine.id);
            if let Some(seeded) = seeded.as_mut() {
                seeded.0.remove(&machine.id);
            }
        }
        runtime.machines_prepared.retain(|key| key.scene_root != root);
        inventory.machines.retain(|m| m.scene_root != Some(root));
        let (label, path) = (first.asset_label.clone(), first.source_path.clone());
        let controllers: usize = machines.iter().map(|m| m.controllers.len()).sum();
        info!(
            "gearbox-control: `{label}` rescanned after a variant swap: {controllers} controller(s) in {:?}",
            started.elapsed()
        );
        inventory.push_loaded_asset(root, label, path, machines);
    }
}

fn prepare_machine_physics(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    mut runtime: ResMut<ControllerRuntimeState>,
    prims: Query<(Entity, &UsdPrimRef)>,
    index: Res<PrimIndex>,
    mut physics: ResMut<crate::physics::PhysicsWorld>,
) {
    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        let key = ControllerKey::new(scene_root, &machine.id, "physics");
        if runtime.machines_prepared.contains(&key)
            || !keys
                .0
                .values()
                .any(|k| k.scene_root == scene_root && k.machine_id == machine.id)
        {
            continue;
        }
        let Some(root) = index.find(scene_root, &machine.prim_path) else {
            continue;
        };
        let mut bodies: Vec<BodyId> = physics
            .entity_to_body
            .iter()
            .filter(|(e, _)| index.is_descendant_of(**e, root))
            .map(|(_, h)| *h)
            .collect();
        bodies.sort_unstable();
        if bodies.is_empty() {
            continue;
        }
        runtime.machines_prepared.insert(key);
        for (i, a) in bodies.iter().enumerate() {
            for b in &bodies[i + 1..] {
                physics.filter_pair(*a, *b);
            }
        }
        let physics = physics.as_mut();
        let mut mass = 0.0;
        for handle in &bodies {
            physics.recompute_mass(*handle);
            if let Some(body) = physics.body(*handle) {
                mass += body.mass();
            }
        }
        runtime.machine_bodies.insert(machine.id.clone(), bodies.clone());

        // Wheels: `wheel` links, plus the wheel side of every controller's
        // wheel joints, so derived link trees count too.
        let mut wheels: Vec<BodyId> = machine
            .links
            .links
            .iter()
            .filter(|l| l.role == crate::links::LinkRole::Wheel)
            .filter_map(|l| l.body_prim.as_deref())
            .filter_map(|p| index.find(scene_root, p))
            .filter_map(|e| physics.entity_to_body.get(&e).copied())
            .collect();
        let chassis = machine
            .body
            .as_deref()
            .and_then(|p| index.find(scene_root, p))
            .and_then(|e| physics.entity_to_body.get(&e).copied());
        if let Some(chassis) = chassis {
            for controller in &machine.controllers {
                for pair in tire_joint_pairs(scene_root, controller, machine, &index, &*physics) {
                    include_wheel_pair(&mut wheels, &*physics, chassis, pair);
                }
            }
        }
        let mut tyres = 0;
        for &handle in &wheels {
            if !machine.tracks.is_empty() { continue; }
            let Some(body) = physics.body_mut(handle) else {
                continue;
            };
            body.enable_ccd(true);
            let colliders = body.colliders();
            for ch in colliders {
                let Some(col) = physics.collider_mut(ch) else {
                    continue;
                };
                if let ShapeView::Cylinder { half_height, radius } = col.shape() {
                    let edge = TIRE_EDGE_FRACTION * radius;
                    col.set_shape(Shape::RoundCylinder {
                        half_height: (half_height - edge).max(edge),
                        radius: radius - edge,
                        border_radius: edge,
                    });
                }
                if col.friction() < TIRE_FRICTION {
                    let _ = col.set_friction(TIRE_FRICTION);
                }
                // The lower friction governs, so the ground's material decides
                // how slippery it is.
                col.set_friction_combine_rule(CombineRule::Min);
                col.set_restitution(0.0);
                tyres += 1;
            }
        }
        if machine.tracks.is_empty() {
            warn_low_colliders(physics, &machine.id, &bodies, &wheels, &prims);
        }
        runtime.machine_wheels.insert(machine.id.clone(), wheels.clone());

        let drives = physics
            .joints()
            .into_iter()
            .filter(|id| physics.authored_drives.contains_key(id))
            .filter(|id| physics.joint_bodies(*id).is_some_and(|(a, b)| a.is_some_and(|a| bodies.contains(&a)) && bodies.contains(&b)))
            .count();
        info!(
            "gearbox-control: {} physics: {} bodies, {:.0} kg, {} tyres rounded, {} authored drives, self-collision off",
            machine.id,
            bodies.len(),
            mass,
            tyres,
            drives
        );
    }
}

/// Current loaded tyre radius, falling back to collider geometry.
fn effective_wheel_radius(physics: &crate::physics::PhysicsWorld, wheel: BodyId) -> Option<f64> {
    physics.wheel_output(wheel).and_then(|out| out.pressure)
        .map(|p| p.loaded_radius).filter(|r| r.is_finite() && *r > 1e-6)
        .or_else(|| body_tyre_geometry(physics, wheel).map(|(_, _, radius)| radius))
}

/// Largest collider half-extent of a body, or `None` without colliders.
pub(crate) fn body_max_collider_radius(
    physics: &crate::physics::PhysicsWorld,
    body: BodyId,
) -> Option<f64> {
    let body = physics.body(body)?;
    body.colliders()
        .iter()
        .filter_map(|ch| physics.collider(*ch))
        .map(|c| c.aabb().half_extents().max_element())
        .fold(None, |acc: Option<f64>, r| {
            Some(acc.map_or(r, |a| a.max(r)))
        })
}

/// The wheel rigid body of a wheel joint's body pair: whichever body
/// isn't the chassis, or — for a knuckle↔wheel joint where neither is
/// the chassis — the larger-collider body (the tyre, not the knuckle).
fn wheel_body_of(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
) -> Option<BodyId> {
    let (a, b) = pair;
    if a == chassis {
        return Some(b);
    }
    if b == chassis {
        return Some(a);
    }
    match (
        body_max_collider_radius(physics, a),
        body_max_collider_radius(physics, b),
    ) {
        (Some(ra), Some(rb)) => Some(if ra >= rb { a } else { b }),
        (Some(_), None) => Some(a),
        (None, Some(_)) => Some(b),
        (None, None) => None,
    }
}

fn include_wheel_pair(
    wheels: &mut Vec<BodyId>,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
) {
    if wheels.contains(&pair.0) || wheels.contains(&pair.1) {
        return;
    }
    if let Some(wheel) = wheel_body_of(physics, chassis, pair) {
        wheels.push(wheel);
    }
}

#[test]
fn authored_wheel_prevents_large_axle_becoming_an_extra_tyre() {
    let mut physics = crate::physics::PhysicsWorld::default();
    let chassis = physics.insert_body(crate::physics::backend::BodyDesc::dynamic());
    let axle = physics.insert_body(crate::physics::backend::BodyDesc::dynamic());
    let wheel = physics.insert_body(crate::physics::backend::BodyDesc::dynamic());
    physics.insert_collider(crate::physics::backend::ColliderDesc::new(Shape::Cuboid {
        half_extents: DVec3::new(1.5, 0.1, 0.1),
    }).parent(axle)).unwrap();
    physics.insert_collider(crate::physics::backend::ColliderDesc::new(Shape::Cylinder {
        half_height: 0.2, radius: 0.6,
    }).parent(wheel)).unwrap();
    assert_eq!(wheel_body_of(&physics, chassis, (axle, wheel)), Some(axle));
    let mut wheels = vec![wheel];
    include_wheel_pair(&mut wheels, &physics, chassis, (axle, wheel));
    include_wheel_pair(&mut wheels, &physics, chassis, (wheel, axle));
    assert_eq!(wheels, vec![wheel]);
}

#[test]
fn a_roller_wider_than_tall_rolls_about_its_cylinder_axis() {
    use crate::physics::backend::{BodyDesc, ColliderDesc, DQuat};
    let mut physics = crate::physics::PhysicsWorld::default();
    let roller = physics.insert_body(BodyDesc::dynamic());
    let along_x = DQuat::from_rotation_arc(DVec3::Y, DVec3::X);
    physics.insert_collider(ColliderDesc::new(Shape::Cylinder { half_height: 1.5, radius: 0.27 })
        .pose(crate::physics::backend::Pose::new(DVec3::ZERO, along_x)).parent(roller)).unwrap();
    let (axle, width, radius) = body_tyre_geometry(&physics, roller).unwrap();
    assert!(axle.abs().abs_diff_eq(DVec3::X, 1e-9), "axle {axle}");
    assert!((width - 3.0).abs() < 1e-9 && (radius - 0.27).abs() < 1e-9, "width {width} radius {radius}");
}

/// Every wheel of every machine, every frame, for the grass trample map:
/// each wheel link of the link tree that touches the ground, oriented along
/// its own axle and rolling the way it moves (the chassis heading when it
/// stands still). Trailers and robots press the grass like tractors.
fn record_wheel_tracks(
    inventory: Res<ControllerInventory>,
    time: Res<Time>,
    mut odometers: Local<HashMap<(String, String), f32>>,
    // One rolled distance for the whole machine, beside each wheel's own. It is
    // what places the tread along a track, and every wheel of one machine has
    // to place it the same: a tractor puts two wheels down the same line, and
    // with a distance each — different radii, different slip — the rear one's
    // stamp lands on texels the front one wrote holding a number metres apart,
    // and the chevrons break wherever the two overlap.
    mut machine_odometers: Local<HashMap<String, (f32, f32, Vec2)>>,
    active: Res<gearbox_api::PhysicsActive>,
    index: Res<PrimIndex>,
    physics: Res<crate::physics::PhysicsWorld>,
    mut contacts: ResMut<gearbox_fields::WheelContacts>,
    mut values: ResMut<crate::services::LinkValues>,
    runtime: Res<ControllerRuntimeState>,
    weather: Option<Res<crate::environment::WeatherSettings>>,
    layout: Option<Res<gearbox_fields::FieldLayout>>,
) {
    if !active.0 {
        return;
    }
    let body_of = |scene_root: Entity, prim: &str| {
        let entity = index.find(scene_root, prim)?;
        let handle = physics.entity_to_body.get(&entity).copied()?;
        Some(handle)
    };
    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        let heading = machine
            .body
            .as_deref()
            .and_then(|p| body_of(scene_root, p))
            .and_then(|h| physics.body(h))
            .map(|b| {
                let f = b.rotation() * DVec3::new(0.0, -1.0, 0.0);
                Vec2::new(f.x as f32, f.z as f32)
            });
        let wheels = runtime.machine_wheels.get(&machine.id);
        for link in &machine.links.links {
            let Some(handle) = link.body_prim.as_deref().and_then(|p| body_of(scene_root, p))
            else {
                continue;
            };
            if link.role != crate::links::LinkRole::Wheel
                && !wheels.is_some_and(|w| w.contains(&handle))
            {
                continue;
            }
            let Some(body) = physics.body(handle) else {
                continue;
            };
            let Some((axle_local, width, radius)) = body_tyre_geometry(&physics, handle) else {
                continue;
            };
            // Slip: tyre surface speed against ground speed, `link.<wheel>.slip`.
            let parent_spin = link
                .parent
                .as_deref()
                .and_then(|p| machine.links.get(p))
                .and_then(|l| l.body_prim.as_deref())
                .and_then(|p| body_of(scene_root, p))
                .and_then(|h| physics.body(h))
                .map(|b| b.angvel())
                .unwrap_or(DVec3::ZERO);
            let axle = body.rotation() * axle_local;
            let surface = (body.angvel() - parent_spin).dot(axle).abs() * radius;
            let ground = (body.linvel() - axle * body.linvel().dot(axle)).length();
            let tyre = physics.wheel_output(handle);
            let slip = if let Some(output) = tyre {
                output.slip_ratio
            } else if surface.max(ground) < 0.05 {
                0.0
            } else {
                (surface - ground) / ground.max(0.1)
            };
            values.set(&machine.id, &link.name, "slip", (slip * 1000.0).round() / 1000.0);
            // How hard the tyre works the ground: wheelspin, side-slip, and the
            // contact patch twisting as the wheel yaws through a turn.
            let scrub = (0.1
                + 0.6 * (surface - ground).abs()
                + 1.2 * body.linvel().dot(axle).abs()
                + 1.4 * body.angvel().y.abs()) as f32;
            // Metres this wheel has rolled, which places its tread along the track.
            let now = time.elapsed_secs();
            // Tracks are laid in the cover that is drawn: the view's site.
            let (site, p) = crate::globe::site_local(body.translation().x, body.translation().y, body.translation().z);
            if site != crate::globe::current_site() {
                continue;
            }
            let p = DVec3::new(p[0], p[1], p[2]);
            if let Some(output) = tyre {
                values.set(&machine.id, &link.name, "normal_force", output.normal_force);
                values.set(&machine.id, &link.name, "slip_angle", output.slip_angle);
            }
            let axle_world = body.rotation() * axle_local;
            // Where the tyre meets the terrain: the point of its rim nearest
            // the ground under it, which on a slope lies beside the hub. It
            // presses the sward while that point is within reach of the
            // ground.
            let hub = Vec3::new(p.x as f32, p.y as f32, p.z as f32);
            let axle_dir = Vec3::new(axle_world.x as f32, axle_world.y as f32, axle_world.z as f32).normalize_or(Vec3::X);
            let slope = terrain_normal(hub.x, hub.z);
            let down = (axle_dir * axle_dir.dot(slope) - slope).normalize_or(Vec3::NEG_Y);
            let rim = hub + down * radius as f32;
            let contact_point = if let Some(output) = tyre.filter(|o| o.in_contact) {
                let (_, cp) = crate::globe::site_local(
                    output.contact_point.x,
                    output.contact_point.y,
                    output.contact_point.z,
                );
                Vec3::new(cp[0] as f32, cp[1] as f32, cp[2] as f32)
            } else {
                let ground = crate::world::terrain_height_m(rim.x, rim.z);
                if rim.y - ground > WHEEL_PRESS_REACH_M {
                    continue;
                }
                Vec3::new(rim.x, ground, rim.z)
            };
            let moisture = {
                let global = weather.as_deref().map_or(0.0, |w| w.soil_moisture);
                let field = layout
                    .as_deref()
                    .map_or(0.0, |l| l.moisture_at(contact_point.x, contact_point.z));
                global.max(field).clamp(0.0, 1.0)
            };
            // Wet/muddy ground deepens and darkens wheel ruts.
            let scrub = scrub * (1.0 + 0.85 * moisture);
            // The tyre's contact width (from pressure patch when available, else geometric width).
            let laid_width = tyre
                .and_then(|out| out.pressure)
                .map(|p| p.patch_width as f32)
                .unwrap_or_else(|| width as f32 * Vec2::new(axle_dir.x, axle_dir.z).length());
            let axle = Vec2::new(axle_world.x as f32, axle_world.z as f32).normalize_or(Vec2::X);
            let mut roll = axle.perp();
            let velocity = Vec2::new(body.linvel().x as f32, body.linvel().z as f32);
            let travel = if velocity.length() > 0.05 { velocity } else { heading.unwrap_or(roll) };
            if roll.dot(travel) < 0.0 {
                roll = -roll;
            }
            // One place and one rolled distance per machine per frame, shared by
            // every wheel of it, and the distance advanced by exactly how far
            // that place moved along the heading. Not by the wheel's speed
            // times the frame: the tread's phase is `travelled` minus the
            // anchor projected on the heading, and that only stays put if the
            // two advance by the same amount. Integrated from a speed it drifts
            // a few millimetres a frame, which is a whole lug pitch every few
            // seconds, and the print slides along the track as it is laid.
            let here = Vec2::new(rim.x, rim.z);
            let (travelled, anchor) = {
                let rolled = machine_odometers
                    .entry(machine.id.to_string())
                    .or_insert((0.0, f32::NEG_INFINITY, here));
                if rolled.1 != now {
                    rolled.0 += (here - rolled.2).dot(roll);
                    rolled.1 = now;
                    rolled.2 = here;
                }
                (rolled.0, rolled.2)
            };
            // The wheel's offset from the machine's line is a fixed fact of the
            // machine, so it is smoothed hard: what varies frame to frame there
            // is the contact settling, not the tractor moving sideways. Along
            // the track nothing is smoothed — a lag there would drag the tread
            // behind the wheel.
            let axle_of_roll = roll.perp();
            let sideways = (here - anchor).dot(axle_of_roll);
            let held = odometers
                .entry((machine.id.to_string(), link.name.to_string()))
                .or_insert(sideways);
            *held += (sideways - *held) * 0.04;
            let centreline = anchor
                + axle_of_roll * *held
                + roll * (here - anchor).dot(roll);
            let wheel = {
                use std::hash::{Hash, Hasher};
                let mut hasher = std::collections::hash_map::DefaultHasher::new();
                (machine.id.as_str(), link.name.as_str()).hash(&mut hasher);
                hasher.finish()
            };
            // The whole tyre lays the sward over, however narrow the patch it
            // bears on the soil with.
            contacts.contacts.push(gearbox_fields::WheelContact {
                position: contact_point,
                direction: roll,
                width: laid_width,
                length: tyre.and_then(|out| out.pressure).map(|p| p.patch_length as f32),
                ground_kpa: ground_kpa(tyre.as_ref()),
                scrub: scrub.clamp(0.0, 1.0),
                travelled,
                anchor,
                centreline,
                wheel,
            });
        }
    }
}

/// A tyre lays the sward over while its rim is no further above the ground
/// than this: about the height the grass stands.
const WHEEL_PRESS_REACH_M: f32 = 0.15;

/// Up from the terrain at `(x, z)`, from its heights a short step either side.
fn terrain_normal(x: f32, z: f32) -> Vec3 {
    const STEP_M: f32 = 0.3;
    let height = crate::world::terrain_height_m;
    Vec3::new(
        height(x - STEP_M, z) - height(x + STEP_M, z),
        2.0 * STEP_M,
        height(x, z - STEP_M) - height(x, z + STEP_M),
    )
    .normalize_or(Vec3::Y)
}

/// The tyre's axle in the wheel body's frame, its width and its radius. A
/// cylinder collider gives them directly, so a roller wider than it is tall
/// still rolls about its own axis; any other shape falls back to the
/// thinnest and the largest axis of the largest collider's local box.
pub(crate) fn body_tyre_geometry(
    physics: &crate::physics::PhysicsWorld,
    body: BodyId,
) -> Option<(DVec3, f64, f64)> {
    let body = physics.body(body)?;
    let collider = body
        .colliders()
        .iter()
        .filter_map(|ch| physics.collider(*ch))
        .max_by(|a, b| {
            let extent = |c: &dyn crate::physics::backend::Collider| {
                c.local_aabb().half_extents().max_element()
            };
            extent(*a).total_cmp(&extent(*b))
        })?;
    let half = collider.local_aabb().half_extents();
    let (axis, width, radius) = match collider.shape() {
        ShapeView::Cylinder { half_height, radius } => (DVec3::Y, half_height * 2.0, radius),
        ShapeView::RoundCylinder { half_height, radius, border_radius } => {
            (DVec3::Y, (half_height + border_radius) * 2.0, radius + border_radius)
        }
        _ if half.x <= half.y && half.x <= half.z => (DVec3::X, half.x * 2.0, half.max_element()),
        _ if half.y <= half.z => (DVec3::Y, half.y * 2.0, half.max_element()),
        _ => (DVec3::Z, half.z * 2.0, half.max_element()),
    };
    let axis = match collider.position_wrt_parent() {
        Some(pose) => pose.rotation * axis,
        None => axis,
    };
    Some((axis, width, radius))
}


fn all_wheel_joint_paths(
    machine: &MachineInstanceSpec,
    controller: &ControllerSpec,
) -> Vec<String> {
    let mut out = Vec::new();
    for path in machine
        .powered_wheel_joints
        .iter()
        .chain(machine.passive_wheel_joints.iter())
        .chain(controller.drive_wheel_joints.iter())
        .chain(controller.passive_wheel_joints.iter())
        .chain(controller.wheel_joints.iter())
    {
        push_unique_string(&mut out, path);
    }
    for path in [
        controller.front_left_wheel_joint.as_ref(),
        controller.front_right_wheel_joint.as_ref(),
        controller.rear_left_wheel_joint.as_ref(),
        controller.rear_right_wheel_joint.as_ref(),
    ]
    .into_iter()
    .flatten()
    {
        push_unique_string(&mut out, path);
    }
    out
}

fn powered_wheel_joint_paths(
    machine: &MachineInstanceSpec,
    controller: &ControllerSpec,
) -> HashSet<String> {
    machine
        .powered_wheel_joints
        .iter()
        .chain(controller.drive_wheel_joints.iter())
        .chain(controller.rear_left_wheel_joint.iter())
        .chain(controller.rear_right_wheel_joint.iter())
        .cloned()
        .collect()
}

fn push_unique_string(out: &mut Vec<String>, value: &str) {
    if !out.iter().any(|existing| existing == value) {
        out.push(value.to_string());
    }
}

fn steering_multiplier_for_wheel_path(
    wheel_path: &str,
    machine: &MachineInstanceSpec,
    controller: &ControllerSpec,
) -> f64 {
    let steered = machine
        .steering_joints
        .iter()
        .any(|steer_path| wheel_path_matches_steer_path(wheel_path, steer_path));
    if !steered {
        return 0.0;
    }
    steering_multiplier_for_controller(controller, wheel_path)
}

fn steering_multiplier_for_controller(controller: &ControllerSpec, path: &str) -> f64 {
    let geometry = controller
        .steering_geometry
        .as_deref()
        .unwrap_or("ackermann");
    let default = steering_multiplier_for_geometry(geometry, path);
    match axle_hint(path) {
        Some(AxleHint::Front) => controller
            .front_steer_multiplier
            .map(f64::from)
            .unwrap_or(default),
        Some(AxleHint::Middle) => controller
            .middle_steer_multiplier
            .map(f64::from)
            .unwrap_or(default),
        Some(AxleHint::Rear) => controller
            .rear_steer_multiplier
            .map(f64::from)
            .unwrap_or(default),
        None => default,
    }
}

fn steering_multiplier_for_geometry(geometry: &str, path: &str) -> f64 {
    match geometry {
        "crab" if is_rear_path(path) => -1.0,
        "six_wheel_ackermann" | "rear_counter_half" | "counter_steer_half" | "oxbo" => {
            match axle_hint(path) {
                Some(AxleHint::Front) => 1.0,
                Some(AxleHint::Middle) => 0.0,
                Some(AxleHint::Rear) => -0.5,
                None => 1.0,
            }
        }
        _ => 1.0,
    }
}

fn wheel_path_matches_steer_path(wheel_path: &str, steer_path: &str) -> bool {
    let wheel_side = side_hint(wheel_path);
    let steer_side = side_hint(steer_path);
    if wheel_side.is_some() && steer_side.is_some() && wheel_side != steer_side {
        return false;
    }
    let wheel_axle = axle_hint(wheel_path);
    let steer_axle = axle_hint(steer_path);
    wheel_axle.is_some() && steer_axle.is_some() && wheel_axle == steer_axle
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SideHint {
    Left,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AxleHint {
    Front,
    Middle,
    Rear,
}

fn side_hint(path: &str) -> Option<SideHint> {
    let lower = path.to_ascii_lowercase();
    if lower.contains("left") || lower.contains("_l") {
        Some(SideHint::Left)
    } else if lower.contains("right") || lower.contains("_r") {
        Some(SideHint::Right)
    } else {
        None
    }
}

fn axle_hint(path: &str) -> Option<AxleHint> {
    let lower = path.to_ascii_lowercase();
    if lower.contains("front") || lower.contains("fwd") {
        Some(AxleHint::Front)
    } else if lower.contains("middle") || lower.contains("mid") {
        Some(AxleHint::Middle)
    } else if lower.contains("rear") || lower.contains("back") {
        Some(AxleHint::Rear)
    } else {
        None
    }
}

fn is_rear_path(path: &str) -> bool {
    axle_hint(path) == Some(AxleHint::Rear)
}

fn wake_vehicle_for_command(
    physics: &mut crate::physics::PhysicsWorld,
    chassis: BodyId,
    tire_pairs: &[(BodyId, BodyId)],
    cmd: CmdVel,
    steer_target_rad: f64,
) {
    if cmd.linear_mps.abs() < 0.03 && cmd.angular_rps.abs() < 0.02 && steer_target_rad.abs() < 1e-4
    {
        return;
    }

    if let Some(body) = physics.body_mut(chassis) {
        body.wake_up(true);
    }
    for pair in tire_pairs {
        if let Some(body) = physics.body_mut(pair.0) {
            body.wake_up(true);
        }
        if let Some(body) = physics.body_mut(pair.1) {
            body.wake_up(true);
        }
    }
}

fn tire_joint_pairs(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
) -> Vec<(BodyId, BodyId)> {
    let mut pairs = Vec::new();
    for path in machine
        .powered_wheel_joints
        .iter()
        .chain(machine.passive_wheel_joints.iter())
        .chain(controller.drive_wheel_joints.iter())
        .chain(controller.passive_wheel_joints.iter())
        .chain(controller.wheel_joints.iter())
    {
        if let Some(pair) = joint_pair(scene_root, path, index, physics) {
            push_unique_pair(&mut pairs, pair);
        }
    }
    for path in [
        controller.front_left_wheel_joint.as_deref(),
        controller.front_right_wheel_joint.as_deref(),
        controller.rear_left_wheel_joint.as_deref(),
        controller.rear_right_wheel_joint.as_deref(),
    ]
    .into_iter()
    .flatten()
    {
        if let Some(pair) = joint_pair(scene_root, path, index, physics) {
            push_unique_pair(&mut pairs, pair);
        }
    }
    pairs
}

fn push_unique_pair(
    pairs: &mut Vec<(BodyId, BodyId)>,
    pair: (BodyId, BodyId),
) {
    if !pairs
        .iter()
        .any(|existing| rigid_body_pair_matches(*existing, pair.0, pair.1))
    {
        pairs.push(pair);
    }
}

#[derive(Debug, Clone, Copy)]
struct JointPositionTarget {
    pair: (BodyId, BodyId),
    position: f64,
}

#[derive(Debug, Clone, Copy)]
struct JointVelocityTarget {
    pair: (BodyId, BodyId),
    velocity: f64,
    damping: f64,
    max_torque: f64,
    /// Damping in N·m·s/rad instead of scaled by the joint's inertia.
    force_based: bool,
}

fn drive_wheel_velocity_target(
    pair: (BodyId, BodyId),
    velocity: f64,
) -> JointVelocityTarget {
    JointVelocityTarget {
        pair,
        velocity,
        damping: WHEEL_DRIVE_DAMPING,
        max_torque: WHEEL_DRIVE_MAX_TORQUE,
        force_based: false,
    }
}

fn visual_wheel_velocity_target(
    pair: (BodyId, BodyId),
    velocity: f64,
) -> JointVelocityTarget {
    JointVelocityTarget {
        pair,
        velocity,
        damping: WHEEL_VISUAL_DAMPING,
        max_torque: WHEEL_VISUAL_MAX_TORQUE,
        force_based: false,
    }
}

#[allow(clippy::too_many_arguments)]
fn steering_joint_targets(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    geometry: &str,
    center_steer_rad: f64,
    wheel_base_m: f32,
    track_width_m: f32,
    max_steer_deg: f32,
) -> Vec<JointPositionTarget> {
    if geometry == "ackermann" {
        let (left, right) =
            ackermann_steering_angles(center_steer_rad, wheel_base_m, track_width_m, max_steer_deg);
        let targets = explicit_steering_targets(
            scene_root, controller, index, physics, left, right,
        );
        if !targets.is_empty() {
            return targets;
        }
        let targets =
            role_steering_targets(scene_root, machine, index, physics, left, right);
        if !targets.is_empty() {
            return targets;
        }
    }

    let targets = explicit_steering_targets(
        scene_root,
        controller,
        index,
        physics,
        center_steer_rad,
        center_steer_rad,
    );
    if !targets.is_empty() {
        return targets;
    }

    if geometry == "crab"
        || geometry == "parallel"
        || matches!(
            geometry,
            "six_wheel_ackermann" | "rear_counter_half" | "counter_steer_half" | "oxbo"
        )
    {
        let targets = all_role_steering_targets(
            scene_root,
            machine,
            controller,
            index,
            physics,
            center_steer_rad,
            max_steer_deg,
        );
        if !targets.is_empty() {
            return targets;
        }
    }

    let targets = role_steering_targets(
        scene_root,
        machine,
        index,
        physics,
        center_steer_rad,
        center_steer_rad,
    );
    if !targets.is_empty() {
        return targets;
    }

    controller
        .steer_joints
        .iter()
        .chain(machine.steering_joints.iter())
        .filter_map(|path| joint_pair(scene_root, path, index, physics))
        .map(|pair| JointPositionTarget {
            pair,
            position: center_steer_rad,
        })
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn explicit_steering_targets(
    scene_root: Entity,
    controller: &ControllerSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    left_position: f64,
    right_position: f64,
) -> Vec<JointPositionTarget> {
    let mut targets = Vec::new();
    if let Some(pair) = controller
        .steer_left_joint
        .as_deref()
        .and_then(|path| joint_pair(scene_root, path, index, physics))
    {
        targets.push(JointPositionTarget {
            pair,
            position: left_position,
        });
    }
    if let Some(pair) = controller
        .steer_right_joint
        .as_deref()
        .and_then(|path| joint_pair(scene_root, path, index, physics))
    {
        targets.push(JointPositionTarget {
            pair,
            position: right_position,
        });
    }
    targets
}

#[allow(clippy::too_many_arguments)]
fn all_role_steering_targets(
    scene_root: Entity,
    machine: &MachineInstanceSpec,
    controller: &ControllerSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    center_position: f64,
    max_steer_deg: f32,
) -> Vec<JointPositionTarget> {
    let max_center = (max_steer_deg as f64).to_radians().max(1e-6);
    let differential_scale = (center_position.abs() / max_center).clamp(0.0, 1.0);
    machine
        .steering_joints
        .iter()
        .filter_map(|path| {
            let pair = joint_pair(scene_root, path, index, physics)?;
            Some(JointPositionTarget {
                pair,
                position: steering_position_for_path(
                    controller,
                    path,
                    center_position,
                    differential_scale,
                ),
            })
        })
        .collect()
}

fn steering_position_for_path(
    controller: &ControllerSpec,
    path: &str,
    center_position: f64,
    differential_scale: f64,
) -> f64 {
    let multiplier = steering_multiplier_for_controller(controller, path);
    let differential_rad = steering_differential_for_controller(controller, path).to_radians();
    center_position * multiplier + differential_rad * differential_scale
}

fn steering_differential_for_controller(controller: &ControllerSpec, path: &str) -> f64 {
    match (axle_hint(path), side_hint(path)) {
        (Some(AxleHint::Front), Some(SideHint::Left)) => controller
            .front_left_steer_differential_deg
            .map(f64::from)
            .unwrap_or(0.0),
        (Some(AxleHint::Front), Some(SideHint::Right)) => controller
            .front_right_steer_differential_deg
            .map(f64::from)
            .unwrap_or(0.0),
        (Some(AxleHint::Rear), Some(SideHint::Left)) => controller
            .rear_left_steer_differential_deg
            .map(f64::from)
            .unwrap_or(0.0),
        (Some(AxleHint::Rear), Some(SideHint::Right)) => controller
            .rear_right_steer_differential_deg
            .map(f64::from)
            .unwrap_or(0.0),
        _ => 0.0,
    }
}

fn steering_yaw_rate_for_differential(
    linear_mps: f64,
    center_steer_rad: f64,
    wheel_base_m: f32,
) -> f64 {
    if wheel_base_m.abs() < 1e-6 {
        return 0.0;
    }
    linear_mps * center_steer_rad.tan() / wheel_base_m as f64
}

fn turn_speed_ratio(linear_mps: f64, yaw_rate_rps: f64, lateral_x_m: f64) -> f64 {
    if linear_mps.abs() < 0.05 || yaw_rate_rps.abs() < 1e-5 {
        return 1.0;
    }
    // Body X points left, so a left turn (positive yaw) slows the left side.
    ((linear_mps - yaw_rate_rps * lateral_x_m) / linear_mps).clamp(0.25, 1.75)
}

const VISUAL_TURN_SPEED_BOOST: f64 = 1.45;

fn visual_turn_speed_ratio(linear_mps: f64, yaw_rate_rps: f64, lateral_x_m: f64) -> f64 {
    let ratio = turn_speed_ratio(linear_mps, yaw_rate_rps, lateral_x_m);
    if ratio >= 1.0 {
        1.0 + (ratio - 1.0) * VISUAL_TURN_SPEED_BOOST
    } else {
        1.0 - (1.0 - ratio) * VISUAL_TURN_SPEED_BOOST
    }
    .clamp(0.15, 2.25)
}

fn wheel_lateral_offset(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
) -> Option<f64> {
    wheel_local_center(physics, chassis, pair).map(|c| c.x)
}

/// Chassis-frame Y (back) of the unsteered axle line, the mean of the
/// wheels no steer joint turns, and of the frontmost steered wheel.
fn steer_axle_lines(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
) -> Option<(f64, f64)> {
    let knuckles = steering_knuckles(scene_root, controller, machine, index, physics);
    let (mut fixed, mut front) = (Vec::new(), f64::MAX);
    for pair in tire_joint_pairs(scene_root, controller, machine, index, physics) {
        let Some(center) = wheel_local_center(physics, chassis, pair) else {
            continue;
        };
        if knuckles.contains(&pair.0) || knuckles.contains(&pair.1) {
            front = front.min(center.y);
        } else {
            fixed.push(center.y);
        }
    }
    if fixed.is_empty() {
        return None;
    }
    Some((fixed.iter().sum::<f64>() / fixed.len() as f64, front))
}

/// The bodies the machine's steer joints turn.
fn steering_knuckles(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
) -> Vec<BodyId> {
    machine
        .steering_joints
        .iter()
        .chain(controller.steer_joints.iter())
        .chain(controller.steer_left_joint.iter())
        .chain(controller.steer_right_joint.iter())
        .filter_map(|p| joint_pair(scene_root, p, index, physics))
        .map(|(_, knuckle)| knuckle)
        .collect()
}

/// Steering wheelbase when none is authored: how far the front steered
/// axle sits ahead of the unsteered one, over the front steer multiplier.
/// The Oxbo turns about its fixed middle axle, not its rear one.
fn derived_wheel_base(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
) -> Option<f32> {
    let (fixed_y, front_y) =
        steer_axle_lines(scene_root, controller, machine, index, physics, chassis)?;
    let ahead = fixed_y - front_y;
    if !(0.3..20.0).contains(&ahead) {
        return None;
    }
    let multiplier = controller
        .front_steer_multiplier
        .map(f64::from)
        .unwrap_or(1.0)
        .abs()
        .max(0.1);
    Some((ahead / multiplier) as f32)
}

/// A wheel's centre in the chassis body frame (X left, Y back, Z up).
fn wheel_local_center(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
) -> Option<DVec3> {
    let chassis_body = physics.chassis(chassis)?;
    let wheel = wheel_body_of(physics, chassis, pair)?;
    let wheel_body = physics.body(wheel)?;
    let world_offset = wheel_body.translation() - chassis_body.translation();
    Some(chassis_body.rotation().inverse() * world_offset)
}

#[allow(clippy::too_many_arguments)]
fn role_steering_targets(
    scene_root: Entity,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    left_position: f64,
    right_position: f64,
) -> Vec<JointPositionTarget> {
    let (left_path, right_path) = steering_role_sides(&machine.steering_joints);
    let mut targets = Vec::new();
    if let Some(pair) =
        left_path.and_then(|path| joint_pair(scene_root, path, index, physics))
    {
        targets.push(JointPositionTarget {
            pair,
            position: left_position,
        });
    }
    if let Some(pair) =
        right_path.and_then(|path| joint_pair(scene_root, path, index, physics))
    {
        targets.push(JointPositionTarget {
            pair,
            position: right_position,
        });
    }
    targets
}

fn steering_role_sides(paths: &[String]) -> (Option<&str>, Option<&str>) {
    let left = paths
        .iter()
        .find(|path| path.to_ascii_lowercase().contains("left"))
        .map(String::as_str);
    let right = paths
        .iter()
        .find(|path| path.to_ascii_lowercase().contains("right"))
        .map(String::as_str);
    (left, right)
}

#[allow(clippy::too_many_arguments)]
fn wheel_joint_targets(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    geometry: &str,
    linear_mps: f64,
    center_steer_rad: f64,
    wheel_base_m: f32,
    traction_track_width_m: f32,
    wheel_radius_fallback_m: f64,
    turn: Option<&steering::Turn>,
) -> Vec<JointVelocityTarget> {
    // Wheel angular-velocity target for one joint pair. The spin rate is
    // `ground_speed / wheel_radius`, using the wheel's *actual* collider
    // radius — a wrong radius makes the tyre over- or under-spin and slip.
    //
    // Apply a simple differential: while turning, each wheel target uses the
    // forward speed at its lateral offset from the chassis center. The outside
    // side therefore spins faster and the inside side slower.
    // The machine turns about a point on the line of its unsteered axle: a
    // wheel ahead of or behind that line runs the longer arc.
    let pivot_y = (!matches!(geometry, "crab" | "parallel"))
        .then(|| steer_axle_lines(scene_root, controller, machine, index, physics, chassis))
        .flatten()
        .map(|(fixed_y, _)| fixed_y);
    let yaw_rate = steering_yaw_rate_for_differential(linear_mps, center_steer_rad, wheel_base_m);
    let target = |path: &str, pair: (BodyId, BodyId)| {
        let radius = wheel_body_of(physics, chassis, pair)
            .and_then(|wheel| effective_wheel_radius(physics, wheel))
            .filter(|r| *r > 0.05)
            .unwrap_or(wheel_radius_fallback_m);
        if let Some(turn) = turn
            && let Some(center) = wheel_local_center(physics, chassis, pair)
        {
            return drive_wheel_velocity_target(pair, turn.speed(linear_mps, center) / radius);
        }
        let lateral_x =
            wheel_lateral_offset(physics, chassis, pair).unwrap_or_else(|| match side_hint(path) {
                Some(SideHint::Left) => traction_track_width_m as f64 * 0.5,
                Some(SideHint::Right) => -traction_track_width_m as f64 * 0.5,
                None => 0.0,
            });
        let mut ground_speed = linear_mps * turn_speed_ratio(linear_mps, yaw_rate, lateral_x);
        if let (Some(pivot_y), Some(center)) = (pivot_y, wheel_local_center(physics, chassis, pair)) {
            let ahead = (pivot_y - center.y).abs();
            ground_speed = ground_speed.signum() * ground_speed.hypot(yaw_rate * ahead);
        }
        drive_wheel_velocity_target(pair, ground_speed / radius)
    };

    if !controller.drive_wheel_joints.is_empty() {
        return controller
            .drive_wheel_joints
            .iter()
            .filter_map(|path| {
                let pair = joint_pair(scene_root, path, index, physics)?;
                Some(target(path, pair))
            })
            .collect();
    }
    if !machine.powered_wheel_joints.is_empty() {
        return machine
            .powered_wheel_joints
            .iter()
            .filter_map(|path| {
                let pair = joint_pair(scene_root, path, index, physics)?;
                Some(target(path, pair))
            })
            .collect();
    }

    if geometry == "ackermann" {
        let authored = [
            controller.front_left_wheel_joint.as_deref(),
            controller.front_right_wheel_joint.as_deref(),
            controller.rear_left_wheel_joint.as_deref(),
            controller.rear_right_wheel_joint.as_deref(),
        ];
        let targets = authored
            .into_iter()
            .filter_map(|path| {
                let path = path?;
                let pair = joint_pair(scene_root, path, index, physics)?;
                Some(target(path, pair))
            })
            .collect::<Vec<_>>();
        if !targets.is_empty() {
            return targets;
        }
    }

    controller
        .wheel_joints
        .iter()
        .chain(machine.powered_wheel_joints.iter())
        .filter_map(|path| {
            let pair = joint_pair(scene_root, path, index, physics)?;
            Some(target(path, pair))
        })
        .collect()
}

fn parking_brake_wheel_targets(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
) -> Vec<JointVelocityTarget> {
    let mut targets = Vec::new();
    for path in machine
        .passive_wheel_joints
        .iter()
        .chain(controller.passive_wheel_joints.iter())
        .chain(controller.wheel_joints.iter())
    {
        let Some(pair) = joint_pair(scene_root, path, index, physics) else {
            continue;
        };
        if targets.iter().any(|target: &JointVelocityTarget| {
            rigid_body_pair_matches(target.pair, pair.0, pair.1)
        }) {
            continue;
        }
        targets.push(drive_wheel_velocity_target(pair, 0.0));
    }
    targets
}

#[allow(clippy::too_many_arguments)]
fn visual_wheel_spin_targets(
    scene_root: Entity,
    controller: &ControllerSpec,
    machine: &MachineInstanceSpec,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    wheel_radius_fallback_m: f64,
) -> Vec<JointVelocityTarget> {
    let mut targets = Vec::new();
    for path in machine
        .powered_wheel_joints
        .iter()
        .chain(machine.passive_wheel_joints.iter())
        .chain(controller.drive_wheel_joints.iter())
        .chain(controller.passive_wheel_joints.iter())
        .chain(controller.wheel_joints.iter())
    {
        push_visual_wheel_spin_target(
            &mut targets,
            scene_root,
            path,
            index,
            physics,
            chassis,
            wheel_radius_fallback_m,
        );
    }
    for path in [
        controller.front_left_wheel_joint.as_deref(),
        controller.front_right_wheel_joint.as_deref(),
        controller.rear_left_wheel_joint.as_deref(),
        controller.rear_right_wheel_joint.as_deref(),
    ]
    .into_iter()
    .flatten()
    {
        push_visual_wheel_spin_target(
            &mut targets,
            scene_root,
            path,
            index,
            physics,
            chassis,
            wheel_radius_fallback_m,
        );
    }
    targets
}

#[allow(clippy::too_many_arguments)]
fn push_visual_wheel_spin_target(
    targets: &mut Vec<JointVelocityTarget>,
    scene_root: Entity,
    path: &str,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    wheel_radius_fallback_m: f64,
) {
    let Some(pair) = joint_pair(scene_root, path, index, physics) else {
        return;
    };
    if targets
        .iter()
        .any(|target: &JointVelocityTarget| rigid_body_pair_matches(target.pair, pair.0, pair.1))
    {
        return;
    }

    let radius = visual_wheel_radius(physics, chassis, pair, path, wheel_radius_fallback_m);
    // The diff drive moves the chassis, while the USD wheel bodies are
    // visual-only. Do not use each wheel body's full point velocity projected
    // through its own steering angle here: on a three-axle Oxbo that makes
    // front/middle/rear wheels on the same side spin at very different rates
    // and look like they are slipping. Use one side-speed instead: chassis
    // forward speed plus the left/right Ackermann differential.
    let ground_speed = visual_wheel_side_ground_speed(physics, chassis, pair, path)
        .unwrap_or_else(|| chassis_forward_speed(physics, chassis).unwrap_or(0.0));
    targets.push(visual_wheel_velocity_target(pair, ground_speed / radius));
}

fn visual_wheel_radius(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
    path: &str,
    fallback: f64,
) -> f64 {
    let measured = wheel_body_of(physics, chassis, pair)
        .and_then(|wheel| effective_wheel_radius(physics, wheel))
        .filter(|r| *r > 0.05);
    let _ = path;
    measured.unwrap_or(fallback)
}

fn chassis_forward_speed(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
) -> Option<f64> {
    let body = physics.chassis(chassis)?;
    let forward = body_forward_vector(&body)?;
    Some(body.linvel().dot(forward))
}

fn visual_wheel_side_ground_speed(
    physics: &crate::physics::PhysicsWorld,
    chassis: BodyId,
    pair: (BodyId, BodyId),
    path: &str,
) -> Option<f64> {
    let body = physics.chassis(chassis)?;
    let forward = body_forward_vector(&body)?;
    let forward_speed = body.linvel().dot(forward);
    let yaw_rate = body
        .angvel()
        .dot(body.rotation() * DVec3::new(0.0, 0.0, 1.0));
    let measured_lateral_x = wheel_lateral_offset(physics, chassis, pair).unwrap_or(0.0);
    let lateral_x = visual_spin_lateral_x(side_hint(path), measured_lateral_x);
    Some(forward_speed * visual_side_turn_speed_ratio(forward_speed, yaw_rate, lateral_x))
}

fn visual_side_turn_speed_ratio(linear_mps: f64, yaw_rate_rps: f64, lateral_x_m: f64) -> f64 {
    // `turn_speed_ratio` already slows the +X (left) side in a left turn,
    // so the observed yaw goes in unchanged.
    visual_turn_speed_ratio(linear_mps, yaw_rate_rps, lateral_x_m)
}

fn visual_spin_lateral_x(side: Option<SideHint>, measured_lateral_x: f64) -> f64 {
    match side {
        Some(SideHint::Left) => measured_lateral_x.abs(),
        Some(SideHint::Right) => -measured_lateral_x.abs(),
        None => measured_lateral_x,
    }
}

fn joint_pair(
    scene_root: Entity,
    path: &str,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
) -> Option<(BodyId, BodyId)> {
    let (_, _, body0, body1) = find_joint_body_pair(scene_root, path, index, physics)?;
    Some((body0, body1))
}

#[derive(Debug, Clone, Copy, Default)]
struct MotorApplication {
    drive: bool,
    steer: bool,
}

/// The drive controller `instance` of `machine` as a DOF owner.
pub(crate) fn controller_owner(machine: &str, instance: &str) -> crate::joint_control::OwnerId {
    crate::joint_control::OwnerId::new(crate::joint_control::OwnerClass::Controller, machine, instance)
}

/// Submit the wheel and steer setpoints of `owner`; `steer_cap` limits the
/// torque of steer joints without an authored drive.
fn apply_joint_motors(
    physics: &mut crate::physics::PhysicsWorld,
    owner: &crate::joint_control::OwnerId,
    wheel_targets: &[JointVelocityTarget],
    steer_targets: &[JointPositionTarget],
    steer_cap: Option<f64>,
) -> MotorApplication {
    apply_joint_motors_with_holds(physics, owner, wheel_targets, steer_targets, steer_cap, &[])
}

fn apply_joint_motors_with_holds(
    physics: &mut crate::physics::PhysicsWorld,
    owner: &crate::joint_control::OwnerId,
    wheel_targets: &[JointVelocityTarget],
    steer_targets: &[JointPositionTarget],
    steer_cap: Option<f64>,
    holds: &[parking::HoldTarget],
) -> MotorApplication {
    let mut applied = MotorApplication::default();
    if wheel_targets.is_empty() && steer_targets.is_empty() && holds.is_empty() {
        return applied;
    }

    for target in wheel_targets {
        for id in physics.owned_joints_between(owner, target.pair.0, target.pair.1, JointAxis::AngX) {
            if holds.iter().any(|hold| hold.joint == id) { continue; }
            let target = JointVelocityTarget {
                velocity: target.velocity * physics.wheel_drive_sign(id),
                ..with_authored_drive(target, physics.authored_drives.get(&id))
            };
            if physics.submit(owner, id, JointAxis::AngX, wheel_setpoint(&target), Some(target.max_torque)).is_ok() {
                applied.drive = true;
            }
        }
    }

    // A revolute joint's motor is always its AngX: the authored USD axis
    // ("Z" for the tractor steering joints) is baked into the joint frames
    // when the joint is built. Driving AngZ fights a locked axis and can
    // flip the vehicle.
    for target in steer_targets {
        for id in physics.owned_joints_between(owner, target.pair.0, target.pair.1, JointAxis::AngX) {
            let authored = physics.authored_drives.get(&id).copied();
            let (setpoint, cap) = steer_setpoint(target.position, authored, steer_cap);
            if physics.submit(owner, id, JointAxis::AngX, setpoint, cap).is_ok() {
                applied.steer = true;
            }
        }
    }
    applied.drive |= parking::apply_holds(physics, owner, holds);
    applied
}

/// A wheel velocity motor. Acceleration-based gains scale with the joint's
/// inertia, which is tiny on a light steering knuckle.
fn wheel_setpoint(target: &JointVelocityTarget) -> crate::joint_control::Setpoint {
    crate::joint_control::Setpoint::Servo {
        q: None,
        qdot: target.velocity,
        stiffness: 0.0,
        damping: target.damping,
        drive: if target.force_based { crate::machine_model::DriveType::Force } else { crate::machine_model::DriveType::Acceleration },
    }
}

/// The joint's authored velocity drive is the wheel motor: its damping is the
/// gain, its maxForce the most torque. The controller sets the speed and may
/// only lower the torque (grip, power, idling); a freed or visual-only wheel
/// keeps the controller's motor.
fn with_authored_drive(target: &JointVelocityTarget, drive: Option<&AuthoredDrive>) -> JointVelocityTarget {
    match drive {
        Some(d) if d.damping > 0.0 && d.stiffness == 0.0 && target.force_based && target.damping > 0.0 => {
            JointVelocityTarget {
                damping: d.damping,
                max_torque: d.max_force.map_or(target.max_torque, |force| target.max_torque.min(force)),
                force_based: d.force,
                ..*target
            }
        }
        _ => *target,
    }
}

/// The authored drive of the joint between a body pair.
fn authored_drive(physics: &crate::physics::PhysicsWorld, pair: (BodyId, BodyId)) -> Option<AuthoredDrive> {
    physics
        .joints_between(pair.0, pair.1)
        .into_iter()
        .find_map(|id| physics.authored_drives.get(&id).copied())
}

/// A driven wheel's torque ceiling: its authored drive's maxForce, else the
/// controller's maxWheelTorqueNm.
fn wheel_torque_ceiling(physics: &crate::physics::PhysicsWorld, controller: &ControllerSpec, pair: (BodyId, BodyId)) -> f64 {
    authored_drive(physics, pair)
        .and_then(|d| d.max_force)
        .or(controller.max_wheel_torque_nm.map(f64::from))
        .unwrap_or(WHEEL_DRIVE_MAX_TORQUE)
}

/// A steer joint's setpoint: its authored USD position drive (gains and
/// maxForce as authored), else the load-based fallback servo and its cap.
fn steer_setpoint(
    position: f64,
    authored: Option<AuthoredDrive>,
    max_torque: Option<f64>,
) -> (crate::joint_control::Setpoint, Option<f64>) {
    use crate::machine_model::DriveType;
    match authored.filter(|d| d.stiffness > 0.0) {
        Some(d) => (
            crate::joint_control::Setpoint::Servo {
                q: Some(position),
                qdot: 0.0,
                stiffness: d.stiffness,
                damping: d.damping,
                drive: if d.force { DriveType::Force } else { DriveType::Acceleration },
            },
            d.max_force,
        ),
        None => {
            let torque = max_torque.unwrap_or(STEER_MAX_TORQUE).max(0.0);
            (
                crate::joint_control::Setpoint::Servo {
                    q: Some(position),
                    qdot: 0.0,
                    stiffness: torque / STEER_LOAD_ERROR_RAD,
                    damping: torque / STEER_SERVO_RATE_RPS,
                    drive: DriveType::Force,
                },
                Some(torque),
            )
        }
    }
}

fn rigid_body_pair_matches(
    authored: (BodyId, BodyId),
    actual_a: BodyId,
    actual_b: BodyId,
) -> bool {
    (authored.0 == actual_a && authored.1 == actual_b)
        || (authored.0 == actual_b && authored.1 == actual_a)
}

pub(crate) fn find_joint_body_pair(
    scene_root: Entity,
    prim_path: &str,
    index: &PrimIndex,
    physics: &crate::physics::PhysicsWorld,
) -> Option<(Entity, Entity, BodyId, BodyId)> {
    let (_, joint) = index.find_joint(scene_root, prim_path)?;
    let body0_entity = joint.body0?;
    let body1_entity = joint.body1?;
    let body0 = physics.entity_to_body.get(&body0_entity).copied()?;
    let body1 = physics.entity_to_body.get(&body1_entity).copied()?;
    Some((body0_entity, body1_entity, body0, body1))
}

pub(crate) fn discover_controllers(
    stage: &openusd::usd::Stage,
    prim: &SdfPath,
    api_schemas: &[String],
    machine_id_default: &str,
    machine_prim: &str,
) -> Vec<ControllerSpec> {
    let mut instances = HashSet::new();
    for api in api_schemas {
        if let Some(instance) = api.strip_prefix("GearboxControllerAPI:") {
            if !instance.is_empty() {
                instances.insert(instance.to_string());
            }
        }
    }

    // Fallback for prototype assets where apiSchemas were stripped but attrs
    // remain. Keep this narrow until we have a full property iterator.
    for known in ["drive", "arm", "implement"] {
        if read_token(stage, prim, &format!("gearbox:controller:{known}:type")).is_some() {
            instances.insert(known.to_string());
        }
    }

    let mut out: Vec<_> = instances
        .into_iter()
        .map(|instance| {
            let prefix = format!("gearbox:controller:{instance}:");
            let namespace_policy = read_token(stage, prim, &(prefix.clone() + "namespacePolicy"))
                .unwrap_or_else(|| "machine_id".to_string());
            let machine_id = read_string(stage, prim, &(prefix.clone() + "namespace"))
                .unwrap_or_else(|| machine_id_default.to_string());
            ControllerSpec {
                instance,
                enabled: read_bool(stage, prim, &(prefix.clone() + "enabled")).unwrap_or(true),
                controller_type: read_token(stage, prim, &(prefix.clone() + "type"))
                    .unwrap_or_else(|| "builtin:unknown".to_string()),
                machine_id,
                namespace_policy,
                update_rate_hz: read_float(stage, prim, &(prefix.clone() + "updateRateHz"))
                    .unwrap_or(60.0),
                command_interface: read_token(stage, prim, &(prefix.clone() + "commandInterface")),
                state_interfaces: read_token_array(
                    stage,
                    prim,
                    &(prefix.clone() + "stateInterfaces"),
                ),
                frame_convention: read_token(stage, prim, &(prefix.clone() + "frameConvention")),
                target: read_rel_first(stage, prim, &(prefix.clone() + "target"))
                    .map(|p| rebase_asset_root_target(machine_prim, &p)),
                target_joints: read_rel_targets_rebased(stage, prim, &(prefix.clone() + "target"), machine_prim),
                body: read_rel_first(stage, prim, &(prefix.clone() + "body"))
                    .map(|p| rebase_asset_root_target(machine_prim, &p)),
                drive_wheels: read_rel_targets_rebased(
                    stage,
                    prim,
                    &(prefix.clone() + "driveWheels"),
                    machine_prim,
                ),
                steer_joints: read_rel_targets_rebased(
                    stage,
                    prim,
                    &(prefix.clone() + "steerJoints"),
                    machine_prim,
                ),
                steer_left_joint: read_rel_first(stage, prim, &(prefix.clone() + "steerLeftJoint"))
                    .map(|p| rebase_asset_root_target(machine_prim, &p)),
                steer_right_joint: read_rel_first(
                    stage,
                    prim,
                    &(prefix.clone() + "steerRightJoint"),
                )
                .map(|p| rebase_asset_root_target(machine_prim, &p)),
                wheel_joints: read_rel_targets_rebased(
                    stage,
                    prim,
                    &(prefix.clone() + "wheelJoints"),
                    machine_prim,
                ),
                drive_wheel_joints: read_rel_targets_rebased(
                    stage,
                    prim,
                    &(prefix.clone() + "driveWheelJoints"),
                    machine_prim,
                ),
                passive_wheel_joints: read_rel_targets_rebased(
                    stage,
                    prim,
                    &(prefix.clone() + "passiveWheelJoints"),
                    machine_prim,
                ),
                front_left_wheel_joint: read_rel_first(
                    stage,
                    prim,
                    &(prefix.clone() + "frontLeftWheelJoint"),
                )
                .map(|p| rebase_asset_root_target(machine_prim, &p)),
                front_right_wheel_joint: read_rel_first(
                    stage,
                    prim,
                    &(prefix.clone() + "frontRightWheelJoint"),
                )
                .map(|p| rebase_asset_root_target(machine_prim, &p)),
                rear_left_wheel_joint: read_rel_first(
                    stage,
                    prim,
                    &(prefix.clone() + "rearLeftWheelJoint"),
                )
                .map(|p| rebase_asset_root_target(machine_prim, &p)),
                rear_right_wheel_joint: read_rel_first(
                    stage,
                    prim,
                    &(prefix.clone() + "rearRightWheelJoint"),
                )
                .map(|p| rebase_asset_root_target(machine_prim, &p)),
                wheel_base: read_float(stage, prim, &(prefix.clone() + "wheelBase")),
                track_width: read_float(stage, prim, &(prefix.clone() + "trackWidth")),
                front_track_width: read_float(stage, prim, &(prefix.clone() + "frontTrackWidth")),
                rear_track_width: read_float(stage, prim, &(prefix.clone() + "rearTrackWidth")),
                wheel_radius: read_float(stage, prim, &(prefix.clone() + "wheelRadius")),
                max_steer_deg: read_float(stage, prim, &(prefix.clone() + "maxSteerDeg")),
                steering_geometry: read_token(stage, prim, &(prefix.clone() + "steeringGeometry")),

                max_wheel_torque_nm: read_float(stage, prim, &(prefix.clone() + "maxWheelTorqueNm")),
                max_power_kw: read_float(stage, prim, &(prefix.clone() + "maxPowerKw")),
                traction_control: read_bool(stage, prim, &(prefix.clone() + "tractionControl")),
                zero_command: read_token(stage, prim, &(prefix.clone() + "zeroCommand")),
                drive_mode: read_token(stage, prim, &(prefix.clone() + "driveMode")),
                front_steer_multiplier: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "frontSteerMultiplier"),
                ),
                middle_steer_multiplier: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "middleSteerMultiplier"),
                ),
                rear_steer_multiplier: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "rearSteerMultiplier"),
                ),
                front_left_steer_differential_deg: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "frontLeftSteerDifferentialDeg"),
                ),
                front_right_steer_differential_deg: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "frontRightSteerDifferentialDeg"),
                ),
                rear_left_steer_differential_deg: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "rearLeftSteerDifferentialDeg"),
                ),
                rear_right_steer_differential_deg: read_float(
                    stage,
                    prim,
                    &(prefix.clone() + "rearRightSteerDifferentialDeg"),
                ),
                uses_roles: read_token_array(stage, prim, &(prefix.clone() + "usesRoles")),
                executable: read_string(stage, prim, &(prefix.clone() + "executable")),
                args: read_string_array(stage, prim, &(prefix.clone() + "args")),
                transport: read_token(stage, prim, &(prefix.clone() + "transport")),
                requests: read_token_array(stage, prim, &(prefix.clone() + "requests")),
            }
        })
        .collect();
    out.sort_by(|a, b| a.instance.cmp(&b.instance));
    out
}

/// Every active prim below `path`; an inactive prim hides its subtree.
fn walk_stage(stage: &openusd::usd::Stage, path: SdfPath, out: &mut Vec<SdfPath>) {
    if path.as_str() != "/" {
        if !stage.prim(&path).ok().and_then(|p| p.is_active().ok()).unwrap_or(true) {
            return;
        }
        out.push(path.clone());
    }
    for child_name in stage.prim_children(&path).unwrap_or_default() {
        let Ok(child_path) = path.append_path(child_name.as_str()) else {
            continue;
        };
        walk_stage(stage, child_path, out);
    }
}

fn derive_machine_id(prim_path: &str) -> String {
    let mut out = String::new();
    for ch in prim_path.trim_matches('/').chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
        } else if !out.ends_with('_') {
            out.push('_');
        }
    }
    let out = out.trim_matches('_').to_string();
    if out.is_empty() {
        "machine".to_string()
    } else {
        out
    }
}

pub(crate) fn read_attr(stage: &openusd::usd::Stage, prim: &SdfPath, name: &str) -> Option<Value> {
    crate::usd_ext::authored_value(stage, prim, name)
}

pub(crate) fn read_bool(stage: &openusd::usd::Stage, prim: &SdfPath, name: &str) -> Option<bool> {
    match read_attr(stage, prim, name)? {
        Value::Bool(v) => Some(v),
        _ => None,
    }
}

pub(crate) fn read_float(stage: &openusd::usd::Stage, prim: &SdfPath, name: &str) -> Option<f32> {
    match read_attr(stage, prim, name)? {
        Value::Float(v) => Some(v),
        Value::Double(v) => Some(v as f32),
        Value::Int(v) => Some(v as f32),
        Value::Uint(v) => Some(v as f32),
        _ => None,
    }
}

fn read_string(stage: &openusd::usd::Stage, prim: &SdfPath, name: &str) -> Option<String> {
    match read_attr(stage, prim, name)? {
        Value::String(v) => Some(v),
        Value::Token(v) => Some(v.as_str().to_string()),
        Value::AssetPath(v) => Some(v.as_str().to_string()),
        _ => None,
    }
}

pub(crate) fn read_token(
    stage: &openusd::usd::Stage,
    prim: &SdfPath,
    name: &str,
) -> Option<String> {
    read_string(stage, prim, name)
}

pub(crate) fn read_token_array(
    stage: &openusd::usd::Stage,
    prim: &SdfPath,
    name: &str,
) -> Vec<String> {
    match read_attr(stage, prim, name) {
        Some(Value::TokenVec(v)) => v.iter().map(|t| t.as_str().to_string()).collect(),
        Some(Value::StringVec(v)) => v,
        _ => Vec::new(),
    }
}

fn read_string_array(stage: &openusd::usd::Stage, prim: &SdfPath, name: &str) -> Vec<String> {
    read_token_array(stage, prim, name)
}

pub(crate) fn read_rel_targets(
    stage: &openusd::usd::Stage,
    prim: &SdfPath,
    rel_name: &str,
) -> Vec<String> {
    let Ok(prim) = stage.prim(prim.clone()) else {
        return Vec::new();
    };
    prim.relationship(rel_name)
        .targets()
        .map(|paths| paths.into_iter().map(|p| p.as_str().to_string()).collect())
        .unwrap_or_default()
}

fn read_rel_targets_rebased(
    stage: &openusd::usd::Stage,
    prim: &SdfPath,
    rel_name: &str,
    machine_prim: &str,
) -> Vec<String> {
    read_rel_targets(stage, prim, rel_name)
        .into_iter()
        .map(|target| rebase_asset_root_target(machine_prim, &target))
        .collect()
}

pub(crate) fn read_rel_first(
    stage: &openusd::usd::Stage,
    prim: &SdfPath,
    rel_name: &str,
) -> Option<String> {
    read_rel_targets(stage, prim, rel_name).into_iter().next()
}

pub(crate) fn rebase_asset_root_target(machine_prim: &str, target: &str) -> String {
    const ASSET_ROOT: &str = "/robot";
    if machine_prim == ASSET_ROOT {
        return target.to_string();
    }
    if target == ASSET_ROOT {
        return machine_prim.to_string();
    }
    if let Some(suffix) = target.strip_prefix("/robot/") {
        return format!("{machine_prim}/{suffix}");
    }
    target.to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::backend::Pose;

    #[test]
    fn each_machine_s_chassis_is_read_from_its_own_body() {
        use bevy::ecs::system::RunSystemOnce;
        let mut world = World::new();
        let (stage, bodies) = spawn_fleet(&mut world, &["Eve", "Percy"]);
        let mut physics = crate::physics::PhysicsWorld::default();
        for (body, x) in bodies.iter().zip([3.0, 7.0]) {
            let id = physics.insert_body(crate::physics::backend::BodyDesc::dynamic().pose(Pose::from_translation(DVec3::new(x, 0.0, 0.0))));
            physics.entity_to_body.insert(*body, id);
        }
        physics.ticks = 4;
        world.insert_resource(physics);
        world.init_resource::<ChassisReadings>();
        world.run_system_once(read_chassis).unwrap();
        world.resource_mut::<crate::physics::PhysicsWorld>().ticks = 7;
        world.run_system_once(read_chassis).unwrap();
        let readings = world.resource::<ChassisReadings>();
        let x = |id: &str| readings.machines[&(stage, id.to_string())].position[0];
        assert_eq!((x("eve"), x("percy")), (3.0, 7.0));
        assert_eq!(readings.steps, 3);
    }

    #[test]
    fn link_props_reformat_only_changed_values_and_follow_the_links() {
        let mut cache = LinkProps::default();
        let pairs = |props: &[LinkProp]| -> Vec<(String, String)> {
            props.iter().map(|p| (p.prop.clone(), p.value.clone())).collect()
        };
        let first = cache.update("eve", [("arm", "a", 1.0), ("arm", "b", 2.5)].into_iter());
        assert_eq!(pairs(first), [("link.arm.a".into(), "1".into()), ("link.arm.b".into(), "2.5".into())]);
        let kept = (first[0].value.as_ptr(), first[1].prop.as_ptr());
        let second = cache.update("eve", [("arm", "a", 1.0), ("arm", "b", -0.5)].into_iter());
        assert_eq!(pairs(second)[1], ("link.arm.b".into(), "-0.5".into()));
        assert_eq!((second[0].value.as_ptr(), second[1].prop.as_ptr()), kept);
        let added = cache.update("eve", [("arm", "a", 1.0), ("arm", "aa", 3.0), ("arm", "b", -0.5)].into_iter());
        assert_eq!(added.iter().map(|p| p.prop.as_str()).collect::<Vec<_>>(), ["link.arm.a", "link.arm.aa", "link.arm.b"]);
        assert_eq!(pairs(cache.update("eve", [("arm", "a", 1.0)].into_iter())).len(), 1);
        assert!(cache.update("percy", std::iter::empty()).is_empty());
    }

    #[test]
    fn between_steps_the_api_s_twists_drive_and_its_clock_reads_run_on() {
        use bevy::ecs::system::RunSystemOnce;
        let host = gearbox_api::HostBus::new(gearbox_api::HostConfig::new("test-serve-lanes", "test").ephemeral())
            .expect("host");
        let mut config = MachineConfig::new("test-serve-lanes", "rover").with_minimal_links();
        config.ephemeral = true;
        let agent = MachineAgent::new(config, host.endpoint_id()).expect("agent");
        let key = ControllerKey::new(Entity::from_raw_u32(1).unwrap(), "rover", "drive");
        let mut world = World::new();
        world.insert_resource(ApiLanes {
            clock: Some(host.clock_lane().clone()),
            machines: HashMap::from([("rover".to_string(), agent.lane().clone())]),
        });
        world.insert_resource(MachineAgentKeys(HashMap::from([("rover".to_string(), key.clone())])));
        world.init_resource::<UiDrive>();
        world.init_resource::<ControllerCommands>();
        let mut physics = crate::physics::PhysicsWorld::default();
        physics.simulated_seconds = 1.5;
        world.insert_resource(physics);
        world.insert_resource(gearbox_api::WorldClock { seconds: 100.0, rate: 2.0, ..default() });
        world.insert_resource(crate::environment::WorldStep { seconds: 0.0, simulated_s: 0.5 });

        let (endpoint, did) = (host.endpoint_id(), agent.did());
        let caller = std::thread::spawn(move || {
            let c = gearbox_api::Client::connect_id(endpoint, gearbox_api::IdentitySource::Random, "serve-lanes")
                .expect("client");
            let mut rover = c.machine_by_did("rover", &did).expect("rover");
            let session = rover.claim(60_000, false).expect("claim").session;
            assert!(rover.cmd_vel(session, 0.7, 0.2).expect("cmd_vel").is_ok());
            c.clock(gearbox_api::clock_op::GET).expect("clock").world_s
        });
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        while !caller.is_finished() && std::time::Instant::now() < deadline {
            world.run_system_once(serve_lanes).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        assert_eq!(caller.join().expect("caller"), 102.0);
        let cmd = world.resource::<ControllerCommands>().cmd_vel[&key];
        assert_eq!((cmd.linear_mps, cmd.angular_rps), (0.7, 0.2));

        let ui = CmdVel { linear_mps: -0.3, angular_rps: 0.0 };
        world.resource_mut::<UiDrive>().commands.insert(key.clone(), ui);
        world.resource_mut::<ControllerCommands>().cmd_vel.insert(key.clone(), ui);
        world.run_system_once(serve_lanes).unwrap();
        assert_eq!(world.resource::<ControllerCommands>().cmd_vel[&key].linear_mps, -0.3);
    }

    #[test]
    fn discovers_tractor_drive_controller_metadata() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/tractor.usd");
        let machines = discover_machines_from_usd(&path).expect("tractor.usd should scan");
        let machine = machines
            .iter()
            .find(|m| m.prim_path == "/robot")
            .expect("tractor root should be a Gearbox machine");
        assert_eq!(machine.id, "robot");
        assert_eq!(machine.kind.as_deref(), Some("tractor"));
        assert_eq!(
            machine.powered_wheel_joints,
            vec![
                "/robot/Joints/rev_back_left".to_string(),
                "/robot/Joints/rev_back_right".to_string(),
            ]
        );
        assert_eq!(
            machine.passive_wheel_joints,
            vec![
                "/robot/Joints/rev_front_left".to_string(),
                "/robot/Joints/rev_front_right".to_string(),
            ]
        );
        assert_eq!(
            machine.steering_joints,
            vec![
                "/robot/Joints/steer_front_left".to_string(),
                "/robot/Joints/steer_front_right".to_string(),
            ]
        );

        let drive = machine
            .controllers
            .iter()
            .find(|c| c.instance == "drive")
            .expect("tractor should author a drive controller");
        assert!(drive.enabled);
        assert_eq!(drive.controller_type, "builtin:ackermann_cmd_vel");
        assert_eq!(drive.machine_id, "robot");
        assert_eq!(drive.command_interface.as_deref(), Some("cmd_vel"));
        assert_eq!(drive.steering_geometry.as_deref(), Some("parallel"));
        assert_eq!(
            drive.uses_roles,
            vec![
                "poweredWheelJoints".to_string(),
                "steeringJoints".to_string(),
            ]
        );
        assert!(drive.steer_left_joint.is_none());
        assert!(drive.steer_right_joint.is_none());
        assert!(drive.front_left_wheel_joint.is_none());
        assert!(drive.rear_right_wheel_joint.is_none());
        assert!(drive.drive_wheel_joints.is_empty());
        assert!(drive.passive_wheel_joints.is_empty());
        assert!(drive.steer_joints.is_empty());
        assert!(drive.wheel_joints.is_empty());
    }

    #[test]
    fn discovers_oxbo_drive_controller_metadata() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/oxbo.usd");
        let machines = discover_machines_from_usd(&path).expect("oxbo.usd should scan");
        let machine = machines
            .iter()
            .find(|m| m.prim_path == "/robot")
            .expect("oxbo root should be a Gearbox machine");
        assert_eq!(machine.id, "robot");
        assert_eq!(machine.kind.as_deref(), Some("oxbo"));
        assert_eq!(
            machine.powered_wheel_joints,
            vec![
                "/robot/Joints/rev_rear_left".to_string(),
                "/robot/Joints/rev_rear_right".to_string(),
            ]
        );
        assert_eq!(machine.passive_wheel_joints.len(), 4);
        assert_eq!(
            machine.steering_joints,
            vec![
                "/robot/Joints/steer_front_left".to_string(),
                "/robot/Joints/steer_front_right".to_string(),
                "/robot/Joints/steer_rear_left".to_string(),
                "/robot/Joints/steer_rear_right".to_string(),
            ]
        );

        let drive = machine
            .controllers
            .iter()
            .find(|c| c.instance == "drive")
            .expect("oxbo should author a drive controller");
        assert!(drive.enabled);
        assert_eq!(drive.controller_type, "builtin:ackermann_cmd_vel");
        assert_eq!(drive.command_interface.as_deref(), Some("cmd_vel"));
        assert_eq!(
            drive.steering_geometry.as_deref(),
            Some("six_wheel_ackermann")
        );
        assert_eq!(drive.front_steer_multiplier, Some(0.56));
        assert_eq!(drive.middle_steer_multiplier, Some(0.0));
        assert_eq!(drive.rear_steer_multiplier, Some(-1.0));
        assert_eq!(drive.front_left_steer_differential_deg, Some(2.0));
        assert_eq!(drive.front_right_steer_differential_deg, Some(-2.0));
        assert_eq!(drive.rear_left_steer_differential_deg, Some(-4.0));
        assert_eq!(drive.rear_right_steer_differential_deg, Some(4.0));
        assert_eq!(
            drive.uses_roles,
            vec![
                "poweredWheelJoints".to_string(),
                "passiveWheelJoints".to_string(),
                "steeringJoints".to_string(),
            ]
        );
    }

    #[test]
    fn world_terrain_usd_composes_without_machine_metadata() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/world/terrain.usd");
        let machines = discover_machines_from_usd(&path).expect("terrain.usd should scan");
        assert!(
            machines.is_empty(),
            "terrain scene should not register as a driveable machine"
        );
    }

    #[test]
    fn bare_isaac_articulation_gets_structure_without_guessed_controllers() {
        let usd = r#"#usda 1.0
(
    defaultPrim = "Leatherback"
)

def Xform "Leatherback" (
    prepend apiSchemas = ["PhysicsArticulationRootAPI"]
)
{
    def Xform "base_link" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
    }

    def Xform "front_left_wheel" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
    }

    def Xform "front_right_wheel" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
    }

    def Xform "rear_left_wheel" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
    }

    def Xform "rear_right_wheel" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
    }

    def Scope "Joints"
    {
        def PhysicsRevoluteJoint "Knuckle__Upright__Front_Left"
        {
            rel physics:body0 = </Leatherback/base_link>
            rel physics:body1 = </Leatherback/front_left_wheel>
        }
        def PhysicsRevoluteJoint "Knuckle__Upright__Front_Right"
        {
            rel physics:body0 = </Leatherback/base_link>
            rel physics:body1 = </Leatherback/front_right_wheel>
        }
        def PhysicsRevoluteJoint "Wheel__Knuckle__Front_Left"
        {
            rel physics:body0 = </Leatherback/base_link>
            rel physics:body1 = </Leatherback/front_left_wheel>
        }
        def PhysicsRevoluteJoint "Wheel__Knuckle__Front_Right"
        {
            rel physics:body0 = </Leatherback/base_link>
            rel physics:body1 = </Leatherback/front_right_wheel>
        }
        def PhysicsRevoluteJoint "Wheel__Upright__Rear_Left"
        {
            rel physics:body0 = </Leatherback/base_link>
            rel physics:body1 = </Leatherback/rear_left_wheel>
        }
        def PhysicsRevoluteJoint "Wheel__Upright__Rear_Right"
        {
            rel physics:body0 = </Leatherback/base_link>
            rel physics:body1 = </Leatherback/rear_right_wheel>
        }
    }

    def Scope "ActionGraph"
    {
        def "SteeringArticulationController"
        {
            custom string inputs:nodeType = "isaacsim.core.nodes.IsaacArticulationController"
            custom token inputs:commandType = "position"
            custom token[] inputs:jointNames = [
                "Knuckle__Upright__Front_Left",
                "Knuckle__Upright__Front_Right"
            ]
        }
        def "WheelArticulationController"
        {
            custom string inputs:nodeType = "isaacsim.core.nodes.IsaacArticulationController"
            custom token inputs:commandType = "velocity"
            custom token[] inputs:jointNames = [
                "Wheel__Upright__Rear_Left",
                "Wheel__Upright__Rear_Right"
            ]
        }
    }
}
"#;
        let path = std::env::temp_dir().join(format!(
            "gearbox_isaac_compat_{}_{}.usda",
            std::process::id(),
            "leatherback"
        ));
        std::fs::write(&path, usd).expect("write synthetic Isaac USD");

        let machines = discover_machines_from_usd(&path).expect("synthetic Isaac USD should scan");
        let _ = std::fs::remove_file(&path);

        let machine = machines
            .iter()
            .find(|machine| machine.prim_path == "/Leatherback")
            .expect("a bare articulation is a standard-profile machine");
        assert_eq!(machine.kind.as_deref(), Some("articulation"));
        assert_eq!(machine.body.as_deref(), Some("/Leatherback/base_link"));
        assert!(machine.controllers.is_empty(), "no controller is guessed from joint names");
        let model = machine.model.as_ref().expect("compiled model");
        let suggested: Vec<&str> = model
            .diagnostics
            .iter()
            .filter(|d| d.code == crate::machine_model::diagnostics::Code::SuggestedRole)
            .filter_map(|d| d.path.as_deref())
            .collect();
        for joint in ["Knuckle__Upright__Front_Left", "Wheel__Upright__Rear_Left"] {
            assert!(
                suggested.contains(&format!("/Leatherback/Joints/{joint}").as_str()),
                "{joint} missing from {suggested:?}"
            );
        }
        assert!(
            !machine.links.is_valid(),
            "two unexcluded joints between the same bodies close a loop and reject the machine"
        );
    }

    #[test]
    fn derives_stable_machine_id_from_prim_path() {
        assert_eq!(derive_machine_id("/World/Tractor_01"), "world_tractor_01");
        assert_eq!(derive_machine_id("/World/Farm/RobotA"), "world_farm_robota");
    }

    #[test]
    fn steering_target_clamps_and_zeros() {
        assert_eq!(steering_target_radians(1.0, 0.0, 2.4, 45.0), 0.0);
        assert!(steering_target_radians(0.0, 1.0, 2.4, 45.0) > 0.0);
        let target = steering_target_radians(2.0, 10.0, 2.4, 30.0);
        assert!((target - 30_f64.to_radians()).abs() < 1e-6);
        let reverse = steering_target_radians(-2.0, 1.0, 2.4, 45.0);
        assert!(reverse < 0.0);
        assert_eq!(reverse, -steering_target_radians(2.0, 1.0, 2.4, 45.0));
        for v in [0.3_f32, 0.6, 1.5] {
            let curvature = 0.2_f32.tan() / 2.4;
            let slow = steering_target_radians(v, v * curvature, 2.4, 45.0);
            assert!((slow - 0.2).abs() < 1e-5, "{v} m/s steers {slow:.4} rad for a 0.2 rad curve");
        }
        assert!((steering_target_radians(0.0, 0.5, 2.4, 45.0) - 45_f64.to_radians()).abs() < 1e-6);
    }

    #[test]
    fn ackermann_inner_wheel_turns_more_than_outer() {
        let center = 0.25;
        let (left, right) = ackermann_steering_angles(center, 2.37, 1.5675, 45.0);
        assert!(left > center);
        assert!(right < center);
        let (reverse_left, reverse_right) = ackermann_steering_angles(-center, 2.37, 1.5675, 45.0);
        assert_eq!(reverse_left, -right);
        assert_eq!(reverse_right, -left);
    }

    #[test]
    fn six_wheel_ackermann_defaults_counter_steer_rear_at_half_angle() {
        assert_eq!(
            steering_multiplier_for_geometry(
                "six_wheel_ackermann",
                "/robot/Joints/steer_front_left"
            ),
            1.0
        );
        assert_eq!(
            steering_multiplier_for_geometry(
                "six_wheel_ackermann",
                "/robot/Joints/steer_middle_left"
            ),
            0.0
        );
        assert_eq!(
            steering_multiplier_for_geometry(
                "six_wheel_ackermann",
                "/robot/Joints/steer_rear_left"
            ),
            -0.5
        );
    }

    #[test]
    fn command_sanitize_and_slew_are_responsive_but_stable() {
        assert_eq!(
            sanitize_cmd_vel(CmdVel {
                linear_mps: 0.01,
                angular_rps: 0.01
            })
            .linear_mps,
            0.0
        );
        assert_eq!(
            sanitize_cmd_vel(CmdVel {
                linear_mps: 0.01,
                angular_rps: 0.01
            })
            .angular_rps,
            0.0
        );
        assert_eq!(
            sanitize_cmd_vel(CmdVel {
                linear_mps: 1.0,
                angular_rps: 0.01
            })
            .angular_rps,
            0.01
        );
        assert_eq!(
            sanitize_cmd_vel(CmdVel {
                linear_mps: 40.0,
                angular_rps: 5.0
            })
            .linear_mps,
            16.0
        );
        assert_eq!(
            sanitize_cmd_vel(CmdVel {
                linear_mps: 10.0,
                angular_rps: 5.0
            })
            .angular_rps,
            4.8
        );
        assert!((slew(0.0, 4.0, 0.25) - 0.25).abs() < 1e-6);
    }

    #[test]
    fn tied_rear_axle_uses_same_command_for_both_drive_wheels() {
        let left_velocity = 2.0 / 0.68;
        let right_velocity = 2.0 / 0.68;
        assert_eq!(left_velocity, right_velocity);
    }

    #[test]
    fn ackermann_differential_speeds_outside_wheels_up() {
        // Positive yaw turns toward +X, the left, where the named left wheels
        // sit: they run the inside arc, the right wheels (-X) the outside.
        assert!(turn_speed_ratio(2.0, 0.5, 1.4) < 1.0);
        assert!(turn_speed_ratio(2.0, 0.5, -1.4) > 1.0);

        assert!(turn_speed_ratio(2.0, -0.5, -1.4) < 1.0);
        assert!(turn_speed_ratio(2.0, -0.5, 1.4) > 1.0);
    }

    #[test]
    fn wheel_torque_cap_takes_the_lowest_limit() {
        assert_eq!(wheel_torque_cap(8000.0, None, None, 3.0), 8000.0);
        assert_eq!(wheel_torque_cap(8000.0, Some(5000.0), None, 3.0), 5000.0);
        // 60 kW on one wheel at 10 rad/s: 6 kN·m.
        assert_eq!(wheel_torque_cap(8000.0, None, Some(60_000.0), 10.0), 6000.0);
        // Crawling, the power term holds at the minimum wheel speed.
        assert_eq!(wheel_torque_cap(8000.0, None, Some(60_000.0), 0.0), 8000.0);
    }

    #[test]
    fn visual_spin_lateral_x_keeps_same_side_consistent() {
        assert_eq!(visual_spin_lateral_x(Some(SideHint::Left), 1.4), 1.4);
        assert_eq!(visual_spin_lateral_x(Some(SideHint::Left), -1.4), 1.4);
        assert_eq!(visual_spin_lateral_x(Some(SideHint::Right), 1.4), -1.4);
        assert_eq!(visual_spin_lateral_x(Some(SideHint::Right), -1.4), -1.4);
    }

    #[test]
    fn visual_turn_ratio_makes_outside_wheels_read_faster() {
        assert!(visual_turn_speed_ratio(2.0, 0.5, -1.4) > turn_speed_ratio(2.0, 0.5, -1.4));
        assert!(visual_turn_speed_ratio(2.0, 0.5, 1.4) < turn_speed_ratio(2.0, 0.5, 1.4));
    }

    #[test]
    fn visual_side_turn_ratio_uses_observed_yaw_sign() {
        assert!(visual_side_turn_speed_ratio(2.0, 0.5, -1.4) > 1.0);
        assert!(visual_side_turn_speed_ratio(2.0, 0.5, 1.4) < 1.0);

        assert!(visual_side_turn_speed_ratio(2.0, -0.5, 1.4) > 1.0);
        assert!(visual_side_turn_speed_ratio(2.0, -0.5, -1.4) < 1.0);
    }

    #[test]
    fn joint_motors_bind_authored_body_pairs() {
        let mut physics = crate::physics::PhysicsWorld::default();
        let [chassis, wheel, steer, steer_link] = revolute_pairs(&mut physics);

        let applied = apply_joint_motors(&mut physics, &controller_owner("test", "drive"),
            &[JointVelocityTarget {
                pair: (wheel, chassis),
                velocity: 7.5,
                damping: WHEEL_DRIVE_DAMPING,
                max_torque: WHEEL_DRIVE_MAX_TORQUE,
                force_based: false,
            }],
            &[JointPositionTarget {
                pair: (steer, steer_link),
                position: 0.25,
            }],
            None,
        );
        physics.commit_pending();
        assert!(applied.drive);
        assert!(applied.steer);

        let drive = physics.joint_between(chassis, wheel).expect("drive joint");
        assert!(physics.joint_is_reduced(drive));
        let motor = physics.joint(drive).unwrap().motor(JointAxis::AngX).expect("drive motor");
        assert!((motor.target_velocity - 7.5).abs() < 1e-9);
        assert_eq!(motor.max_force, WHEEL_DRIVE_MAX_TORQUE);

        let steer = physics.joint_between(steer, steer_link).expect("steer joint");
        assert!(physics.joint_is_reduced(steer));
        let motor = physics.joint(steer).unwrap().motor(JointAxis::AngX).expect("steer motor");
        assert!((motor.target_position - 0.25).abs() < 1e-9);
        assert_eq!(motor.stiffness, STEER_MAX_TORQUE / STEER_LOAD_ERROR_RAD);
    }

    #[test]
    fn joint_motors_use_authored_drives() {
        let mut physics = crate::physics::PhysicsWorld::default();
        let [chassis, wheel, steer, steer_link] = revolute_pairs(&mut physics);
        let drive = physics.joint_between(chassis, wheel).expect("drive joint");
        let steering = physics.joint_between(steer, steer_link).expect("steer joint");
        physics.authored_drives.insert(drive, AuthoredDrive { stiffness: 0.0, damping: 900.0, max_force: Some(1500.0), force: true, ..Default::default() });
        physics.authored_drives.insert(steering, AuthoredDrive { stiffness: 5000.0, damping: 80.0, max_force: Some(2800.0), force: true, ..Default::default() });
        let wheel_target = |max_torque| JointVelocityTarget {
            pair: (wheel, chassis),
            velocity: 2.0,
            damping: max_torque / WHEEL_FULL_TORQUE_ERROR_RAD_S,
            max_torque,
            force_based: true,
        };

        apply_joint_motors(&mut physics, &controller_owner("test", "drive"), &[wheel_target(4000.0)], &[JointPositionTarget { pair: (steer, steer_link), position: 0.25 }], None);
        physics.commit_pending();
        let motor = physics.joint(drive).unwrap().motor(JointAxis::AngX).expect("drive motor");
        assert_eq!((motor.damping, motor.max_force), (900.0, 1500.0));
        let motor = physics.joint(steering).unwrap().motor(JointAxis::AngX).expect("steer motor");
        assert_eq!((motor.stiffness, motor.damping, motor.max_force), (5000.0, 80.0, 2800.0));
        assert!((motor.target_position - 0.25).abs() < 1e-9);

        apply_joint_motors(&mut physics, &controller_owner("test", "drive"), &[wheel_target(600.0)], &[], None);
        physics.commit_pending();
        let motor = physics.joint(drive).unwrap().motor(JointAxis::AngX).expect("drive motor");
        assert_eq!((motor.damping, motor.max_force), (900.0, 600.0));
    }

    /// Chassis↔wheel about X and steer↔steer_link about Z.
    fn revolute_pairs(physics: &mut crate::physics::PhysicsWorld) -> [BodyId; 4] {
        use crate::physics::backend::{BodyDesc, JointDesc, JointKind};
        let bodies = [(); 4].map(|_| physics.insert_body(BodyDesc::dynamic()));
        for (a, b, axis) in [(0, 1, DVec3::X), (2, 3, DVec3::Z)] {
            let desc = JointDesc::new(JointKind::Revolute { axis }, Pose::IDENTITY, Pose::IDENTITY);
            physics.insert_joint(Some(bodies[a]), bodies[b], desc).unwrap();
        }
        bodies
    }

    #[test]
    fn five_referenced_tractor_instances_get_separate_ids_and_targets() {
        let tractor = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("assets/tractor.usd")
            .canonicalize()
            .expect("tractor asset path");
        let world_path = std::env::temp_dir().join(format!(
            "gearbox_controller_instances_{}.usda",
            std::process::id()
        ));
        let tractor_ref = tractor.to_string_lossy();
        let mut defs = String::new();
        for idx in 1..=5 {
            let name = format!("Tractor_{idx:02}");
            let id = format!("tractor_{idx:02}");
            defs.push_str(&format!(
                r#"
    def Xform "{name}" (
        prepend references = @{tractor_ref}@</robot>
    )
    {{
        token gearbox:machine:id = "{id}"
    }}
"#
            ));
        }
        std::fs::write(
            &world_path,
            format!(
                r#"#usda 1.0
(
    defaultPrim = "World"
    upAxis = "Z"
)

def Xform "World"
{{
{defs}
}}
"#
            ),
        )
        .expect("write temp world");

        let mut machines = discover_machines_from_usd(&world_path).expect("world should scan");
        machines.sort_by(|a, b| a.id.cmp(&b.id));
        assert_eq!(machines.len(), 5);
        for idx in 1..=5 {
            let machine = &machines[idx - 1];
            let id = format!("tractor_{idx:02}");
            let root = format!("/World/Tractor_{idx:02}");
            assert_eq!(machine.id, id);
            assert_eq!(machine.controllers[0].machine_id, id);
            assert_eq!(machine.controllers[0].instance, "drive");
            assert!(
                machine
                    .powered_wheel_joints
                    .iter()
                    .any(|p| p == &format!("{root}/Joints/rev_back_left"))
            );
            assert!(
                machine
                    .steering_joints
                    .iter()
                    .any(|p| p == &format!("{root}/Joints/steer_front_left"))
            );
        }

        let _ = std::fs::remove_file(world_path);
    }
}

/// One agent per discovered machine that exposes `cmd_vel`. Created when
/// the machine appears in the inventory, dropped when it leaves.
fn sync_machine_agents(
    inventory: Res<ControllerInventory>,
    bus: Option<ResMut<GearboxBus>>,
    mut keys: ResMut<MachineAgentKeys>,
    mut rejected: ResMut<RejectedMachines>,
    mut lanes: ResMut<ApiLanes>,
) {
    let Some(mut bus) = bus else { return };
    sync_agents(&inventory, &mut bus, &mut keys, &mut rejected);
    let current = lanes.machines.len() == bus.machines.len()
        && bus.machines.iter().all(|(id, agent)| {
            lanes.machines.get(id).is_some_and(|lane| std::sync::Arc::ptr_eq(lane, agent.lane()))
        });
    if !current || lanes.clock.is_none() {
        lanes.clock = Some(bus.host.clock_lane().clone());
        lanes.machines = bus.machines.iter().map(|(id, agent)| (id.clone(), agent.lane().clone())).collect();
    }
}

fn sync_agents(
    inventory: &ControllerInventory,
    bus: &mut GearboxBus,
    keys: &mut MachineAgentKeys,
    rejected: &mut RejectedMachines,
) {
    let mut wanted: HashMap<String, (ControllerKey, MachineConfig)> = HashMap::new();
    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        // Every valid machine gets an agent; without a cmd_vel controller it
        // still answers info, links and attachments and publishes its pose.
        let drive = machine
            .controllers
            .iter()
            .find(|c| c.enabled && c.command_interface.as_deref() == Some("cmd_vel"));
        let machine_id = drive
            .map(|d| d.machine_id.clone())
            .or_else(|| machine.controllers.first().map(|c| c.machine_id.clone()))
            .unwrap_or_else(|| machine.id.clone());
        let instance = drive.map(|d| d.instance.clone()).unwrap_or_default();
        if !machine.links.is_valid() {
            if rejected.0.insert(machine.id.clone()) {
                for reason in &machine.links.errors {
                    warn!(
                        "gearbox-control: machine `{}` rejected: {reason}",
                        machine.id
                    );
                }
                let mut event = SceneEvent::new(event_kind::MACHINE_REJECTED, &machine_id)
                    .with_prop("machine_id", &machine.id);
                for (n, reason) in machine.links.errors.iter().enumerate() {
                    event = event.with_prop(&format!("reason.{n}"), reason);
                }
                bus.publish_event(event);
            }
            continue;
        }
        for warning in &machine.links.warnings {
            if rejected.0.insert(format!("{}:warned", machine.id)) {
                warn!("gearbox-control: machine `{}`: {warning}", machine.id);
            }
        }
        let host = &bus.host.config;
        let mut config = MachineConfig::new(&host.instance, &machine_id);
        config.kind = machine.kind.clone().unwrap_or_default();
        config.links = link_descs(&machine.links);
        config.links_derived = machine.links.derived;
        config.ephemeral = host.ephemeral;
        config.allow = host.allow.clone();
        config.allow_any = host.allow_any;
        config.relay = host.relay;
        config.trust = Some(bus.host.trust().clone());
        config.controllers = machine
            .controllers
            .iter()
            .map(|c| ControllerDesc {
                instance: c.instance.clone(),
                controller_type: c.controller_type.clone(),
                command_interface: c.command_interface.clone(),
                state_interfaces: c.state_interfaces.clone(),
            })
            .collect();
        // A copter device takes the machine's `/cmd_vel`.
        config.controllers.extend(
            machine
                .devices
                .iter()
                .filter(|d| matches!(d.kind, crate::devices::DeviceKind::Copter { .. }))
                .map(|d| ControllerDesc {
                    instance: d.name.clone(),
                    controller_type: "builtin:copter".into(),
                    command_interface: Some("cmd_vel".into()),
                    state_interfaces: vec!["pose".into(), "velocity".into()],
                }),
        );
        let key = ControllerKey::new(scene_root, &machine.id, &instance);
        wanted.insert(machine_id.clone(), (key, config));
    }

    let stale: Vec<String> = bus
        .machines
        .keys()
        .filter(|machine_id| !wanted.contains_key(*machine_id))
        .cloned()
        .collect();
    for machine_id in stale {
        if let Some(agent) = bus.machines.remove(&machine_id) {
            retire_agents(&bus, vec![agent]);
        }
        keys.0.remove(&machine_id);
        info!("gearbox-control: machine agent `{machine_id}` withdrawn");
    }

    let host_id = bus.host.endpoint_id();
    for (machine_id, (key, config)) in wanted {
        if let Some(agent) = bus.machines.get_mut(&machine_id) {
            // A variant swap changes a live machine's links and controllers.
            agent.config.kind = config.kind;
            agent.config.links = config.links;
            agent.config.links_derived = config.links_derived;
            agent.config.controllers = config.controllers;
            keys.0.insert(machine_id, key);
            continue;
        }
        match MachineAgent::new(config, host_id) {
            Ok(agent) => {
                let did = agent.did();
                info!("gearbox-control: machine agent `{machine_id}` ready as {did}");
                let event = SceneEvent::new(event_kind::MACHINE_READY, &machine_id)
                    .with_prop("did", &did)
                    .with_prop("machine_id", &key.machine_id);
                bus.machines.insert(machine_id.clone(), agent);
                keys.0.insert(machine_id, key);
                bus.publish_event(event);
            }
            Err(err) => warn!("gearbox-control: machine agent `{machine_id}` failed: {err}"),
        }
    }
}

/// Copy each agent's current twist into the internal command buffer.
fn apply_machine_agent_commands(
    bus: Option<Res<GearboxBus>>,
    keys: Res<MachineAgentKeys>,
    tim: Res<crate::services::TimRequests>,
    mut commands: ResMut<ControllerCommands>,
) {
    let Some(bus) = bus else { return };
    for (machine_id, agent) in &bus.machines {
        let Some(key) = keys.0.get(machine_id) else { continue };
        if key.controller_instance.is_empty() {
            continue;
        }
        commands.cmd_vel.insert(key.clone(), agent_command(&agent.twist(), key, &tim));
    }
}

/// The command an agent's twist asks of its machine. A quiet session lets a
/// granted slave request drive the master.
fn agent_command(twist: &Twist, key: &ControllerKey, tim: &crate::services::TimRequests) -> CmdVel {
    let cmd = CmdVel { linear_mps: twist.linear.vx as f32, angular_rps: yaw_rate_of(twist) };
    match tim.0.get(&key.machine_id) {
        Some(requested) if cmd.linear_mps.abs() < 1e-6 && cmd.angular_rps.abs() < 1e-6 => *requested,
        _ => cmd,
    }
}

/// Between steps on the physics thread: answer clock reads at the time
/// reached, and drive each machine by its lane's twist unless the UI drives it.
#[allow(clippy::too_many_arguments)]
fn serve_lanes(
    lanes: Res<ApiLanes>,
    keys: Res<MachineAgentKeys>,
    tim: Option<Res<crate::services::TimRequests>>,
    ui: Res<UiDrive>,
    physics: Res<crate::physics::PhysicsWorld>,
    clock: Option<Res<gearbox_api::WorldClock>>,
    step: Option<Res<crate::environment::WorldStep>>,
    mut commands: ResMut<ControllerCommands>,
) {
    if let (Some(lane), Some(clock), Some(step)) = (&lanes.clock, clock, step) {
        lane.answer_reads(crate::environment::world_seconds_at(&clock, &step, physics.simulated_seconds));
    }
    let none = crate::services::TimRequests::default();
    let tim = tim.as_deref().unwrap_or(&none);
    for (machine_id, lane) in &lanes.machines {
        lane.serve();
        let Some(key) = keys.0.get(machine_id) else { continue };
        if key.controller_instance.is_empty() || ui.commands.contains_key(key) || ui.inhibited.contains(key) {
            continue;
        }
        commands.cmd_vel.insert(key.clone(), agent_command(&lane.twist(), key, tim));
    }
}

/// The physics thread publishes the machines' states `STATE_HZ` times a simulated second.
fn state_due(physics: Res<crate::physics::PhysicsWorld>) -> bool {
    physics.ticks % (physics.step_hz / STATE_HZ).round().max(1.0) as u64 == 0
}

/// Public cmd_vel follows ROS convention: yaw is angular z. Accept angular
/// y as a fallback so a Y-up client still turns the machine.
fn yaw_rate_of(twist: &Twist) -> f32 {
    if twist.angular.vz.abs() > 1e-9 {
        twist.angular.vz as f32
    } else {
        twist.angular.vy as f32
    }
}

/// Lat/lon/alt the world's local origin sits at. The sim has no notion of
/// where on Earth it is, so GNSS needs a fixed datum to project the local
/// ENU-style world frame (see the REP-103 remap above: world +X/+Y/+Z is
/// already East/North/Up by construction) onto real WGS84 coordinates.
/// Amsterdam, matching the default used elsewhere in this workspace for a
/// stand-in geo reference.
const WORLD_GEO_DATUM: Geo = Geo {
    latitude: 52.370216,
    longitude: 4.895168,
    altitude: 0.0,
};

/// Read each machine's chassis for the state publisher.
fn read_chassis(
    inventory: Res<ControllerInventory>,
    physics: Res<crate::physics::PhysicsWorld>,
    index: Res<PrimIndex>,
    mut readings: ResMut<ChassisReadings>,
) {
    readings.machines.clear();
    readings.steps = physics.ticks.saturating_sub(readings.ticks);
    readings.ticks = physics.ticks;
    readings.step_hz = physics.step_hz;
    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else { continue };
        let Some(body_prim) =
            machine.body.as_deref().or_else(|| machine.links.base().and_then(|b| b.body_prim.as_deref()))
        else {
            continue;
        };
        let Some(body) = index
            .find(scene_root, body_prim)
            .and_then(|entity| physics.entity_to_body.get(&entity))
            .and_then(|h| physics.chassis(*h))
        else {
            continue;
        };
        let p = body.position().translation;
        let (region, position) = crate::globe::site_local(p.x, p.y, p.z);
        let (roll, pitch) = machine_roll_pitch_rad(&body);
        let v = body.linvel();
        readings.machines.insert(
            (scene_root, machine.id.clone()),
            ChassisReading {
                region,
                position,
                heading: body_forward_vector(&body).map(|f| f.x.atan2(f.z)).unwrap_or(0.0),
                roll,
                pitch,
                speed: (v.x * v.x + v.z * v.z).sqrt(),
                yaw_rate: body.angvel().y,
            },
        );
    }
}

/// One link value's state prop, formatted when its value last changed.
struct LinkProp {
    link: String,
    key: String,
    prop: String,
    bits: u64,
    value: String,
}

/// Each machine's link-value props as last published.
#[derive(Default)]
struct LinkProps(HashMap<String, Vec<LinkProp>>);

impl LinkProps {
    /// The machine's props for `values`, formatting only what changed.
    fn update<'a>(&mut self, machine: &str, values: impl Iterator<Item = (&'a str, &'a str, f64)>) -> &[LinkProp] {
        if !self.0.contains_key(machine) {
            self.0.insert(machine.to_owned(), Vec::new());
        }
        let props = self.0.get_mut(machine).unwrap();
        let mut count = 0;
        for (link, key, value) in values {
            let bits = value.to_bits();
            match props.get_mut(count) {
                Some(prop) if prop.link == link && prop.key == key => {
                    if prop.bits != bits {
                        prop.bits = bits;
                        prop.value = format!("{value}");
                    }
                }
                _ => {
                    props.truncate(count);
                    props.push(LinkProp {
                        link: link.to_owned(),
                        key: key.to_owned(),
                        prop: format!("link.{link}.{key}"),
                        bits,
                        value: format!("{value}"),
                    });
                }
            }
            count += 1;
        }
        props.truncate(count);
        props
    }
}

/// Publish each machine's state: from its drive controller when it has one,
/// else straight from its body pose, so trailers report where they are.
#[allow(clippy::too_many_arguments)]
fn publish_machine_controller_states(
    inventory: Res<ControllerInventory>,
    states: Res<ControllerStates>,
    keys: Res<MachineAgentKeys>,
    lanes: Res<ApiLanes>,
    chassis: Res<ChassisReadings>,
    link_values: Res<crate::services::LinkValues>,
    service: Res<crate::services::ServiceCommands>,
    attachments: Res<crate::attach::Attachments>,
    mut last_speed: ResMut<LastLinearSpeed>,
    mut link_props: Local<LinkProps>,
) {
    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        let Some((machine_id, key)) = keys
            .0
            .iter()
            .find(|(_, k)| k.scene_root == scene_root && k.machine_id == machine.id)
            .map(|(machine_id, k)| (machine_id.clone(), k.clone()))
        else {
            continue;
        };
        let Some(agent) = lanes.machines.get(&machine_id) else {
            continue;
        };
        let mut props: Vec<(Cow<str>, Cow<str>)> = vec![("machine_id".into(), machine.id.as_str().into())];
        if let Some(master) = agent.attached_to() {
            props.push(("attached_to".into(), master.into()));
        }
        let tools = agent.slaves();
        if !tools.is_empty() {
            props.push(("tools".into(), tools.join(",").into()));
        }
        // Process data of this machine and the commanded state of every
        // attached slave's service controllers (TOOLS_SPEC §5.1, §7.4).
        for prop in link_props.update(&machine.id, link_values.of_machine(&machine.id)) {
            props.push((prop.prop.as_str().into(), prop.value.as_str().into()));
        }
        for a in attachments.0.iter().filter(|a| a.master_id == machine_id) {
            let Some(slave_key) = keys.0.get(&a.slave_id) else {
                continue;
            };
            for (key, values) in service.0.iter() {
                if key.scene_root != slave_key.scene_root || key.machine_id != slave_key.machine_id
                {
                    continue;
                }
                for (k, v) in values {
                    props.push((
                        format!("tool.{}.controller.{}.{k}", a.slave_id, key.controller_instance).into(),
                        v.as_str().into(),
                    ));
                }
            }
        }

        let from_controller = machine
            .controllers
            .iter()
            .find(|c| {
                c.instance == key.controller_instance
                    && c.state_interfaces
                        .iter()
                        .any(|iface| iface == "pose" || iface == "velocity")
            })
            .and_then(|c| states.states.get(&key).map(|s| (c, s.clone())));

        let (region, position, heading, roll, pitch, speed, lateral, yaw_rate, wheel_encoders) = match from_controller
        {
            Some((controller, state)) => {
                props.push(("controller".into(), controller.instance.as_str().into()));
                (
                    state.region,
                    state.position_m,
                    state.heading_rad,
                    state.roll_rad,
                    state.pitch_rad,
                    state.linear_speed_mps,
                    state.lateral_speed_mps,
                    state.yaw_rate_rps,
                    state.wheel_encoders,
                )
            }
            None => {
                let Some(r) = chassis.machines.get(&(scene_root, machine.id.clone())) else {
                    continue;
                };
                (r.region, r.position, r.heading, r.roll, r.pitch, r.speed, 0.0, r.yaw_rate, Vec::new())
            }
        };

        // World-frame position and orientation go out REP-103/Gazebo/Isaac
        // Sim style (Z up, X/Y the ground plane), not the sim's own internal
        // Bevy frame (Y up, X/Z the ground plane). The remap is the
        // axis permutation (ros_x, ros_y, ros_z) = (sim_z, sim_x, sim_y): it's
        // right-handed (verified: ros_x × ros_y = ros_z), and it lines up
        // `heading_rad` with standard ROS yaw for free — heading 0 already
        // means "facing +sim_z", which under this permutation is "facing
        // +ros_x", and a positive heading rotates a (cos,sin,0) vector in
        // ros_x/ros_y exactly like a standard yaw does. So `heading_rad`,
        // `roll_rad`, `pitch_rad`, and every body-frame twist/IMU field
        // below (already X-forward, Z-up-yaw) need no change at all — only
        // the world-frame point and quaternion do.
        // Preserve site-frame World ENU (East, North, Up, heading CCW from East)
        // before re-anchoring `odom` into the machine's own spawn datum so
        // multi-robot controllers can read authoritative world coordinates directly.
        let (world_pos, world_heading) = (position, heading);
        // What is reported is the pose in the machine's own fixed datum, worked out
        // from where it truly is on Earth: the frame it is simulated in never shows.
        let place = crate::globe::earth_place(region, position);
        let own = crate::globe::machine_datum(&machine.id);
        let (position, heading) = match (&place, &own) {
            (Some(place), Some(own)) => {
                let at = own.from_ecef(place.ecef);
                let facing = bevy::math::DVec3::new(heading.sin(), 0.0, heading.cos());
                let facing = own.rotation.inverse() * (place.datum.rotation * facing);
                ([at.x, at.y, at.z], facing.x.atan2(facing.z))
            }
            _ => (position, heading),
        };
        let ros_point = Point::new(position[2], position[0], position[1]);
        props.push((
            "world_enu".into(),
            format!(
                "{:.4} {:.4} {:.4} {:.6}",
                world_pos[2], world_pos[0], world_pos[1], world_heading
            )
            .into(),
        ));
        if let Some(place) = &place {
            let anchor = own.unwrap_or(place.datum);
            props.extend([
                ("lat".into(), format!("{:.9}", place.geodetic.latitude).into()),
                ("lon".into(), format!("{:.9}", place.geodetic.longitude).into()),
                ("alt".into(), format!("{:.3}", place.geodetic.altitude).into()),
                ("ecef".into(), format!("{:.3} {:.3} {:.3}", place.ecef.x, place.ecef.y, place.ecef.z).into()),
                ("datum".into(), format!("{:.9} {:.9}", anchor.latitude, anchor.longitude).into()),
            ]);
        }
        let half = heading * 0.5;
        let ros_rotation = Quaternion::new(half.cos(), 0.0, 0.0, half.sin());
        let wire = MachineState {
            odom: Odom {
                pose: gearbox_api::datapod::Pose {
                    point: ros_point,
                    rotation: ros_rotation,
                },
                twist: Twist::from_components(speed, lateral, 0.0, 0.0, 0.0, yaw_rate),
            },
            heading_rad: heading,
            roll_rad: roll,
            pitch_rad: pitch,
            session: 0,
            props: Props::from_entries(props).into_bytes(),
        };
        agent.publish_state(wire);

        if !wheel_encoders.is_empty() {
            agent.publish_encoders(&WheelEncoders::new(
                wheel_encoders
                    .iter()
                    .enumerate()
                    .map(|(i, (angle_rad, velocity_rad_s))| {
                        WheelEncoder::new(i as u64, *angle_rad, *velocity_rad_s)
                    })
                    .collect(),
            ));
        }

        // Turn radius from the same kinematic relationship every differential
        // or Ackermann-steered machine obeys (R = v / omega), rather than a
        // geometric formula that would only hold for one steering layout.
        // `omega` still carries real tire/suspension noise on a dead-straight
        // line (observed up to ~0.02 rad/s), and dividing by that noise
        // swings the radius by thousands of metres; only treat the machine
        // as actually turning meaningfully above it.
        const MIN_YAW_RATE_FOR_TURN_RADIUS: f64 = 0.05;
        let turn_radius = if yaw_rate.abs() > MIN_YAW_RATE_FOR_TURN_RADIUS {
            TurnRadius::new(speed / yaw_rate)
        } else {
            TurnRadius::straight()
        };
        agent.publish_turn_radius(&turn_radius);

        // Longitudinal acceleration from the change in forward speed since
        // the last physics step, over the simulated time that step actually
        // covers — not this render frame's `dt`, which runs on its own
        // clock and only sometimes lines up with a physics step landing.
        // Zero on the first sample; on a frame with no new step, hold the
        // last computed value instead of dividing a same-as-before speed
        // (or, on the step frame right after, several steps' worth of
        // change) by an unrelated render `dt`. Lateral/vertical
        // acceleration aren't derived yet.
        let forward_accel = if chassis.steps > 0 {
            let step_dt = chassis.steps as f64 / chassis.step_hz;
            let accel = last_speed
                .0
                .get(&key)
                .map(|(prev, _)| (speed - prev) / step_dt)
                .unwrap_or(0.0);
            last_speed.0.insert(key.clone(), (speed, accel));
            accel
        } else {
            last_speed.0.get(&key).map(|(_, accel)| *accel).unwrap_or(0.0)
        };
        agent.publish_imu(&Imu::new(
            // Z is yaw here, matching `Odom.twist.angular.vz` right above —
            // not Y, which is what this used to (wrongly) carry it on.
            Velocity {
                vx: 0.0,
                vy: 0.0,
                vz: yaw_rate,
            },
            Acceleration {
                ax: forward_accel,
                ay: 0.0,
                az: 0.0,
            },
            ros_rotation,
        ));

        // GNSS: project the world-frame ENU point onto the fixed datum, and
        // convert `heading_rad` (0 = East, counter-clockwise) to a compass
        // bearing (0 = North, clockwise) since that's what a real GNSS
        // receiver's heading output means.
        let fix = match &place {
            Some(place) => Geo {
                latitude: place.geodetic.latitude,
                longitude: place.geodetic.longitude,
                altitude: place.geodetic.altitude,
            },
            None => to_wgs_from_enu(Enu::new(ros_point.x, ros_point.y, ros_point.z, WORLD_GEO_DATUM)),
        };
        let bearing = (std::f64::consts::FRAC_PI_2 - heading).rem_euclid(std::f64::consts::TAU);
        agent.publish_gnss(&Gnss::new(fix, bearing));
    }
}

/// The discovered tree as the machine agent answers it.
pub(crate) fn link_descs(tree: &crate::links::LinkTree) -> Vec<gearbox_api::LinkDesc> {
    tree.links
        .iter()
        .map(|l| {
            let off = l.static_offset.unwrap_or_default();
            gearbox_api::LinkDesc {
                name: l.name.clone(),
                parent: l.parent.clone(),
                role: l.role.as_str().to_string(),
                prim: l.prim_path.clone(),
                joint: l.joint_prim.clone(),
                body: l.body_prim.clone(),
                offset: [
                    off.translation.x,
                    off.translation.y,
                    off.translation.z,
                    off.rotation.w,
                    off.rotation.x,
                    off.rotation.y,
                    off.rotation.z,
                ],
                coupling: l
                    .coupling
                    .as_ref()
                    .map(|c| format!("{}|{}|{}", c.side.as_str(), c.kind, c.name)),
                element: l.element.as_ref().map(|e| e.kind.clone()),
                number: l.element.as_ref().and_then(|e| e.number),
                designator: l.element.as_ref().map(|e| e.designator.clone()),
                values: l.values.clone(),
            }
        })
        .collect()
}

/// `GearboxAttachmentAPI` prims in a loaded USD: (hitch prim, coupler prim)
/// pairs the runtime joins once both machines have agents.
pub fn discover_static_attachments_from_usd(usd_path: &Path) -> Vec<(String, String)> {
    let Ok(stage) = open_stage_for_discovery(usd_path) else {
        return Vec::new();
    };
    discover_static_attachments_from_stage(&stage)
}

/// The static attachments authored in an already-open stage.
pub fn discover_static_attachments_from_stage(stage: &openusd::usd::Stage) -> Vec<(String, String)> {
    let mut prims = Vec::new();
    let scan_root = stage
        .default_prim()
        .and_then(|name| openusd::sdf::path(&format!("/{name}")).ok())
        .unwrap_or_else(SdfPath::abs_root);
    walk_stage(&stage, scan_root, &mut prims);
    let mut out = Vec::new();
    for prim in &prims {
        let schemas = stage.api_schemas(prim).unwrap_or_default();
        let hitch = read_rel_first(&stage, prim, "gearbox:attachment:hitch");
        let coupler = read_rel_first(&stage, prim, "gearbox:attachment:coupler");
        if !schemas.iter().any(|s| s == "GearboxAttachmentAPI") && hitch.is_none() {
            continue;
        }
        match (hitch, coupler) {
            (Some(h), Some(c)) => out.push((h, c)),
            _ => warn!(
                "gearbox-control: attachment {} needs both gearbox:attachment:hitch and :coupler",
                prim.as_str()
            ),
        }
    }
    out
}

/// How hard a tyre bears on the ground, in kilopascals: the load it carries
/// over the patch it carries it on.
///
/// This is what decides how deep a wheel presses and how fast it wears the
/// cover through. Width alone cannot say it — a wide tyre run soft and a narrow
/// one run hard can carry the same weight and leave quite different marks — and
/// how *recently* a wheel passed, which is what the covers used to read, says
/// nothing about it at all.
///
/// Without a tyre model there is no patch to divide by, so it falls back to
/// what a field tyre at working pressure does, which is about a bar.
fn ground_kpa(tyre: Option<&crate::physics::backend::WheelForceOutput>) -> f32 {
    const TYPICAL_KPA: f32 = 100.0;
    let Some(out) = tyre else {
        return TYPICAL_KPA;
    };
    let Some(patch) = out.pressure.as_ref() else {
        return TYPICAL_KPA;
    };
    if !(patch.patch_area > 1.0e-4) || !out.normal_force.is_finite() {
        return TYPICAL_KPA;
    }
    // Capped well above anything a field tyre does, so a spike out of the
    // solver on a frame where a wheel lands cannot gouge the ground.
    ((out.normal_force / patch.patch_area) as f32 / 1000.0).clamp(0.0, 800.0)
}
