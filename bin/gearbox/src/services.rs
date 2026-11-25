//! Service controllers (`docs/specs/TOOLS_SPEC.md` §6.2, §7.2, §7.4) and the
//! exchange between a master and its slaves: the master's state reaches
//! every slave controller as inputs, a slave's granted requests act on the
//! master, and bound PTO and valve joints on the slave follow the master's
//! services. Every working part is a link of the tree; values live on links
//! and a controller that drives a joint reads the values of the link that
//! joint moves.

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::physics::{PhysicsWorld, TickResourcesExt};
use bevy::prelude::*;
use gearbox_api::GearboxBus;
use crate::physics::backend::{BodyId, JointAxis, JointId};

use crate::attach::Attachments;
use crate::controller::{
    CmdVel, ControllerInventory, ControllerKey, ControllerSpec, ControllerStates, MachineAgentKeys,
    MachineInstanceSpec, body_forward_vector,
};
use crate::prim_index::PrimIndex;
use crate::links::{CouplingSide, LinkSpec, LinkTree};

pub const SERVICE_TYPES: [&str; 7] = [
    "builtin:hitch",
    "builtin:pto",
    "builtin:hydraulic_valve",
    "builtin:joint_position",
    "builtin:joint_velocity",
    "builtin:brake",
    "builtin:trailer_steer",
];

pub const PROCESS_TYPES: [&str; 2] = ["builtin:section_control", "builtin:rate_control"];

/// What a slave controller sees of its master each step (§5.2).
#[derive(Debug, Clone, Default)]
pub struct MasterState {
    pub master_id: String,
    pub ground_speed_mps: f64,
    pub heading_rad: f64,
    pub roll_rad: f64,
    pub pitch_rad: f64,
    /// `builtin:hitch` instance → position 0..1.
    pub hitch: HashMap<String, f64>,
    /// `builtin:pto` instance → (rpm, engaged).
    pub pto: HashMap<String, (f64, bool)>,
    /// `builtin:hydraulic_valve` flows −1..1 in controller order.
    pub valves: Vec<f64>,
}

impl MasterState {
    /// The first engaged PTO's shaft speed in rad/s, else zero.
    pub fn pto_rad_s(&self) -> f64 {
        self.pto
            .values()
            .find(|(_, engaged)| *engaged)
            .map(|(rpm, _)| rpm * std::f64::consts::TAU / 60.0)
            .unwrap_or(0.0)
    }
}

/// Slave machine id → its master's state.
#[derive(Resource, Default, Clone)]
pub struct MasterInputs(pub HashMap<String, MasterState>);

/// Master machine id → the twist a granted slave request asks for.
#[derive(Resource, Default, Clone)]
pub struct TimRequests(pub HashMap<String, CmdVel>);

/// Latest `/cmd` props per service controller, merged over time.
#[derive(Resource, Default, Clone)]
pub struct ServiceCommands(pub HashMap<ControllerKey, HashMap<String, String>>);

/// Live named values per link: (machine id, link name, value name) → value,
/// in order, so one machine's or one link's values are a range.
#[derive(Resource, Default, Clone)]
pub struct LinkValues(pub BTreeMap<(String, String, String), f64>);

impl crate::physics::Merge for LinkValues {
    fn merge(&mut self, sent: &Self, back: Self) {
        for (key, value) in &back.0 {
            if sent.0.get(key) != Some(value) {
                self.0.insert(key.clone(), *value);
            }
        }
        for key in sent.0.keys().filter(|key| !back.0.contains_key(*key)) {
            self.0.remove(key);
        }
    }
}

impl LinkValues {
    pub fn get(&self, machine: &str, link: &str, name: &str) -> Option<f64> {
        self.0
            .get(&(machine.to_string(), link.to_string(), name.to_string()))
            .copied()
    }

    pub fn set(&mut self, machine: &str, link: &str, name: &str, value: f64) {
        self.0.insert(
            (machine.to_string(), link.to_string(), name.to_string()),
            value,
        );
    }

    /// Every value of one link, by name.
    pub fn of_link<'a>(&'a self, machine: &'a str, link: &'a str) -> impl Iterator<Item = (&'a str, f64)> + 'a {
        self.0
            .range((machine.to_string(), link.to_string(), String::new())..)
            .take_while(move |((m, l, _), _)| m == machine && l == link)
            .map(|((_, _, n), v)| (n.as_str(), *v))
    }

    /// Every value of one machine, by link then name.
    pub fn of_machine<'a>(&'a self, machine: &'a str) -> impl Iterator<Item = (&'a str, &'a str, f64)> + 'a {
        self.0
            .range((machine.to_string(), String::new(), String::new())..)
            .take_while(move |((m, _, _), _)| m == machine)
            .map(|((_, l, n), v)| (l.as_str(), n.as_str(), *v))
    }
}

#[derive(Resource, Default, Clone)]
struct WarnedOnce(HashSet<String>);

/// Machines whose authored link values have been copied into `LinkValues`.
#[derive(Resource, Default)]
pub(crate) struct SeededLinkValues(pub(crate) HashSet<String>);

pub struct ServicesPlugin;

#[cfg(test)]
pub(crate) fn benchmark_schedule(app: &mut App) -> bevy::ecs::schedule::Schedule {
    app.init_resource::<MasterInputs>().init_resource::<ServiceCommands>().init_resource::<WarnedOnce>()
        .init_resource::<crate::joint_control::runtime::ControlClock>();
    let mut schedule = bevy::ecs::schedule::Schedule::default();
    schedule.add_systems(apply_service_controllers);
    schedule
}

#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub(crate) struct ServiceCommandSet;

impl Plugin for ServicesPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<MasterInputs>()
            .init_resource::<TimRequests>()
            .init_resource::<ServiceCommands>()
            .init_resource::<LinkValues>()
            .init_resource::<WarnedOnce>()
            .init_resource::<SeededLinkValues>()
            .tick_reads::<ServiceCommands>()
            .tick_reads::<MasterInputs>()
            .tick_writes::<WarnedOnce>()
            .tick_merges::<LinkValues>()
            .add_systems(
                Update,
                (
                    seed_link_values,
                    drain_service_commands.after(crate::attach::serve_attachments).in_set(ServiceCommandSet),
                    apply_process_controllers,
                )
                    .chain(),
            )
            .add_systems(
                crate::physics::ControlTick,
                apply_service_controllers.in_set(crate::joint_control::runtime::ControlSet::Services),
            )
            .add_systems(PostUpdate, feed_master_inputs);
    }
}

fn machine_for<'a>(
    inventory: &'a ControllerInventory,
    keys: &MachineAgentKeys,
    machine_id: &str,
) -> Option<&'a MachineInstanceSpec> {
    let key = keys.0.get(machine_id)?;
    inventory
        .machines
        .iter()
        .find(|m| m.scene_root == Some(key.scene_root) && m.id == key.machine_id)
}

fn has_agent(keys: &MachineAgentKeys, machine: &MachineInstanceSpec) -> bool {
    machine.scene_root.is_some_and(|root| {
        keys.0
            .values()
            .any(|k| k.scene_root == root && k.machine_id == machine.id)
    })
}

fn num(props: &HashMap<String, String>, key: &str) -> Option<f64> {
    props.get(key).and_then(|v| v.parse().ok())
}

fn flag(props: &HashMap<String, String>, key: &str) -> Option<bool> {
    props
        .get(key)
        .map(|v| matches!(v.as_str(), "1" | "true" | "on" | "yes"))
}

/// A joint's controller props: the controller's own, overlaid by the values
/// of the link the joint moves, and its group leader's position over both.
struct Props<'a> {
    service: Option<&'a HashMap<String, String>>,
    link: Vec<(&'a str, f64)>,
    position: Option<f64>,
}

impl Props<'_> {
    fn overlay(&self, key: &str) -> Option<f64> {
        self.position
            .filter(|_| key == "position")
            .or_else(|| self.link.iter().find(|(name, _)| *name == key).map(|(_, value)| *value))
    }

    fn num(&self, key: &str) -> Option<f64> {
        self.overlay(key).or_else(|| num(self.service?, key))
    }

    fn flag(&self, key: &str) -> Option<bool> {
        match self.overlay(key) {
            Some(value) => Some(value == 1.0),
            None => flag(self.service?, key),
        }
    }
}

/// Values authored on the links become the live values once per machine.
fn seed_link_values(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    mut values: ResMut<LinkValues>,
    mut seeded: ResMut<SeededLinkValues>,
) {
    for machine in &inventory.machines {
        if !has_agent(&keys, machine) || !seeded.0.insert(machine.id.clone()) {
            continue;
        }
        for link in &machine.links.links {
            for (name, value) in &link.values {
                if values.get(&machine.id, &link.name, name).is_none() {
                    values.set(&machine.id, &link.name, name, *value);
                }
            }
        }
    }
}

/// Write a granted slave request onto the master (`TOOLS_SPEC.md` §5.3).
fn apply_request(
    request: &str,
    value: f64,
    master: &MachineInstanceSpec,
    service: &mut ServiceCommands,
    tim: &mut TimRequests,
) -> bool {
    let Some(scene_root) = master.scene_root else {
        return false;
    };
    match request {
        "speed" => {
            tim.0.entry(master.id.clone()).or_default().linear_mps = value as f32;
            true
        }
        "steering" => {
            tim.0.entry(master.id.clone()).or_default().angular_rps = value as f32;
            true
        }
        _ => {
            let (kind, name) = request.split_once(':').unwrap_or((request, ""));
            let controller = match kind {
                "hitch" => master
                    .controllers
                    .iter()
                    .find(|c| c.controller_type == "builtin:hitch" && c.instance == name),
                "pto" => master
                    .controllers
                    .iter()
                    .find(|c| c.controller_type == "builtin:pto" && c.instance == name),
                "aux_valve" => name.parse::<usize>().ok().and_then(|n| {
                    master
                        .controllers
                        .iter()
                        .filter(|c| c.controller_type == "builtin:hydraulic_valve")
                        .nth(n)
                }),
                _ => None,
            };
            let Some(controller) = controller else {
                return false;
            };
            let key = ControllerKey::new(scene_root, &master.id, &controller.instance);
            let props = service.0.entry(key).or_default();
            match kind {
                "hitch" => {
                    props.insert("position".into(), value.to_string());
                }
                "pto" => {
                    props.insert("rpm".into(), value.abs().to_string());
                    props.insert("engaged".into(), (value > 0.0).to_string());
                }
                _ => {
                    props.insert("flow".into(), value.to_string());
                }
            }
            true
        }
    }
}

/// Commands from the bus land per controller; `request=` commands from an
/// attached slave act on the master when granted; `link=` + `name=` set a
/// value on a link of the tree.
fn drain_service_commands(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    bus: Option<ResMut<GearboxBus>>,
    attachments: Res<Attachments>,
    mut service: ResMut<ServiceCommands>,
    mut tim: ResMut<TimRequests>,
    mut values: ResMut<LinkValues>,
    mut warned: ResMut<WarnedOnce>,
) {
    let Some(mut bus) = bus else { return };
    let machine_ids: Vec<String> = bus.machines.keys().cloned().collect();
    for machine_id in machine_ids {
        let Some(machine) = machine_for(&inventory, &keys, &machine_id) else {
            continue;
        };
        let scene_root = machine.scene_root.expect("keyed machines have a root");
        let Some(agent) = bus.machines.get_mut(&machine_id) else {
            continue;
        };
        let mut keep = Vec::new();
        let mut explicit_brake_this_frame = false;
        for cmd in agent.commands.drain(..) {
            let mut props: HashMap<String, String> = cmd.props().iter().into_iter().collect();
            if props.contains_key("tool") {
                keep.push(cmd);
                continue;
            }
            let value = num(&props, "value").unwrap_or(cmd.value);
            if let Some(raw_brake) = props.get("drive_brake") {
                let engaged = numeric(raw_brake).unwrap_or(value) >= 0.5;
                values.set(&machine.id, "__drive", "brake", if engaged { 1.0 } else { 0.0 });
                explicit_brake_this_frame = true;
                continue;
            }
            if let Some(scope) = props.get("tyre_pressure_scope") {
                if let Err(error) = crate::controller::wheel_forces::set_pressure_group(machine, &mut values, scope, value) {
                    warn!("gearbox-services: pressure request rejected for {machine_id}: {error}");
                }
                continue;
            }
            if let Some(request) = props.get("request").cloned() {
                let Some(att) = attachments.0.iter().find(|a| a.slave_id == machine_id) else {
                    if warned.0.insert(format!("{machine_id}:request:{request}")) {
                        warn!("gearbox-services: `{machine_id}` requested `{request}` but is not attached");
                    }
                    continue;
                };
                let Some(master) = machine_for(&inventory, &keys, &att.master_id) else {
                    continue;
                };
                if !master.grants.iter().any(|g| *g == request) {
                    if warned.0.insert(format!("{machine_id}:denied:{request}")) {
                        warn!(
                            "gearbox-services: `{}` does not grant `{request}` to `{machine_id}`; ignored",
                            att.master_id
                        );
                    }
                    continue;
                }
                if !apply_request(&request, value, master, &mut service, &mut tim)
                    && warned.0.insert(format!("{machine_id}:norequest:{request}"))
                {
                    warn!(
                        "gearbox-services: `{}` grants `{request}` but has no controller for it",
                        att.master_id
                    );
                }
                continue;
            }
            if let Some(link) = props.get("link").cloned() {
                let Some(name) = props.get("name").cloned() else {
                    if warned.0.insert(format!("{machine_id}:link:noname")) {
                        warn!("gearbox-services: `{machine_id}`: a link value needs `name`");
                    }
                    continue;
                };
                if machine.links.get(&link).is_some() {
                    values.set(&machine.id, &link, &name, value);
                } else if warned.0.insert(format!("{machine_id}:link:{link}")) {
                    warn!("gearbox-services: `{machine_id}` has no link `{link}`; value dropped");
                }
                continue;
            }
            let Some(instance) = props.remove("controller") else {
                continue;
            };
            let Some(controller) = machine.controllers.iter().find(|c| c.instance == instance)
            else {
                if warned.0.insert(format!("{machine_id}:controller:{instance}")) {
                    warn!("gearbox-services: `{machine_id}` has no controller `{instance}`");
                }
                continue;
            };
            if !SERVICE_TYPES.contains(&controller.controller_type.as_str()) {
                continue;
            }
            if !props.contains_key("value") {
                props.insert("value".to_string(), cmd.value.to_string());
            }
            // The link this controller's joint moves takes the same values,
            // so `cmd` and `set-value` agree on what the link is doing.
            for prim in controller_joints(machine, controller) {
                let Some(link) = moved_link(&machine.links, prim) else {
                    continue;
                };
                for (k, v) in &props {
                    if let Some(v) = numeric(v) {
                        values.set(&machine.id, &link.name, k, v);
                    }
                }
            }
            let key = ControllerKey::new(scene_root, &machine.id, &instance);
            service.0.entry(key).or_default().extend(props);
        }
        agent.commands = keep;
        // Any non-zero drive twist automatically releases an explicit active brake.
        if !explicit_brake_this_frame
            && values.get(&machine.id, "__drive", "brake").is_some_and(|v| v >= 0.5)
        {
            let tw = agent.twist();
            if tw.linear.vx.abs() >= 0.05 || tw.angular.vz.abs() >= 0.02 || tw.angular.vy.abs() >= 0.02 {
                values.set(&machine.id, "__drive", "brake", 0.0);
            }
        }
    }
}

fn numeric(v: &str) -> Option<f64> {
    match v {
        "true" | "on" | "yes" => Some(1.0),
        "false" | "off" | "no" => Some(0.0),
        _ => v.parse().ok(),
    }
}

/// The joint a controller drives: the exact physics joint of its prim, the
/// bodies it connects and its axis.
struct JointRef {
    joint: Option<JointId>,
    body0: BodyId,
    body1: BodyId,
    axis: JointAxis,
}

fn resolve_joint(
    scene_root: Entity,
    prim_path: &str,
    index: &PrimIndex,
    physics: &PhysicsWorld,
) -> Option<JointRef> {
    let (entity, joint) = index.find_joint(scene_root, prim_path)?;
    let id = physics.entity_to_joint.get(&entity).copied();
    let (body0, body1) = match id.and_then(|id| physics.joint_bodies(id)) {
        Some((Some(body0), body1)) => (body0, body1),
        Some((None, _)) => return None,
        None => (physics.entity_to_body.get(&joint.body0?).copied()?, physics.entity_to_body.get(&joint.body1?).copied()?),
    };
    let axis = match joint.kind {
        crate::physics::markers::UsdJointKind::Prismatic => JointAxis::LinX,
        _ => JointAxis::AngX,
    };
    Some(JointRef { joint: id, body0, body1, axis })
}

/// What a service controller asks of its joint.
#[derive(Clone, Copy, Debug)]
enum Actuation {
    /// Hold a position (rad or m).
    Position(f64),
    /// Run at a velocity (rad/s or m/s); `max_force` caps the runtime's own
    /// servo and an authored drive without a force limit, a motor device
    /// keeps its own limit.
    Velocity { target: f64, max_force: f64 },
    /// Hold the joint still with this share (0..1) of the brake servo.
    Brake(f64),
    /// Hold no position: the joint swings free, only damped, so what hangs
    /// on it rests its own weight on whatever is under it.
    Float,
}

/// The joint of the controller's prim; without one, the joint between its
/// two bodies, a constraint joint winning over a reduced-coordinate one.
/// The named joint itself; a joint that was not built drives nothing.
fn joint_between(physics: &PhysicsWorld, j: &JointRef) -> Option<JointId> {
    j.joint.filter(|id| physics.joint(*id).is_some())
}

/// The service controller `instance` of `machine` as a DOF owner; joints a
/// coupler binds to the master belong to its `coupling` owner.
pub(crate) fn service_owner(machine: &str, instance: &str) -> crate::joint_control::OwnerId {
    crate::joint_control::OwnerId::new(crate::joint_control::OwnerClass::Service, machine, instance)
}

/// A service controller's setpoint for its joint: through its motor device
/// when it has one (which moves the joint's authored drive when there is
/// one), else a position target through its authored position drive or a
/// velocity target through its authored velocity drive, otherwise the
/// runtime's own servo. A brake is a capped zero-velocity servo: Molla's
/// joint damping on a tyred wheel whose axle rocks on a bogie feeds energy
/// into the trailer, so it is not used for parking.
fn actuate(physics: &mut PhysicsWorld, owner: &crate::joint_control::OwnerId, j: &JointRef, act: Actuation) -> bool {
    use crate::joint_control::Setpoint;
    use crate::machine_model::DriveType;
    let Some(id) = joint_between(physics, j) else {
        return false;
    };
    let device = physics.has_motor(id);
    let drive = physics.authored_drives.get(&id).copied();
    let spring = drive.filter(|d| d.stiffness > 0.0);
    let damper = drive.filter(|d| d.stiffness == 0.0 && d.damping > 0.0);
    let model = |force: bool| if force { DriveType::Force } else { DriveType::Acceleration };
    let servo = |q: Option<f64>, qdot: f64, stiffness: f64, damping: f64, drive: DriveType| Setpoint::Servo { q, qdot, stiffness, damping, drive };
    let (setpoint, cap) = match act {
        Actuation::Brake(level) => (servo(None, 0.0, 0.0, level * BRAKE_FACTOR, DriveType::Acceleration), Some(level * MOTOR_MAX_FORCE)),
        // A motor device rewrites its joint every step: it floats by pushing
        // with no force at all.
        Actuation::Float if device => (Setpoint::Effort { force: 0.0 }, None),
        Actuation::Float => (
            servo(None, 0.0, 0.0, drive.map_or(POSITION_DAMPING, |d| d.damping), DriveType::Force),
            Some(drive.and_then(|d| d.max_force).unwrap_or(MOTOR_MAX_FORCE)),
        ),
        Actuation::Position(target) if device => (Setpoint::Position { q: target, qdot: None }, None),
        Actuation::Velocity { target, .. } if device => (Setpoint::Velocity { qdot: target }, None),
        Actuation::Position(target) if spring.is_some() => {
            let d = spring.unwrap();
            (servo(Some(target), 0.0, d.stiffness, d.damping, model(d.force)), d.max_force)
        }
        Actuation::Velocity { target, max_force } if damper.is_some() => {
            let d = damper.unwrap();
            (servo(None, target, 0.0, d.damping, model(d.force)), Some(d.max_force.unwrap_or(max_force)))
        }
        Actuation::Position(target) => {
            (servo(Some(target), 0.0, POSITION_STIFFNESS, POSITION_DAMPING, DriveType::Acceleration), Some(MOTOR_MAX_FORCE))
        }
        Actuation::Velocity { target, max_force } => (servo(None, target, 0.0, VELOCITY_FACTOR, DriveType::Acceleration), Some(max_force)),
    };
    physics.submit(owner, id, j.axis, setpoint, cap).is_ok()
}

const POSITION_STIFFNESS: f64 = 4_000.0;
const POSITION_DAMPING: f64 = 400.0;
const MOTOR_MAX_FORCE: f64 = 50_000.0;
const VELOCITY_FACTOR: f64 = 200.0;
const BRAKE_FACTOR: f64 = 400.0;
const DEFAULT_PTO_RPM: f64 = 540.0;
const MAX_PTO_RPM: f64 = 1200.0;
/// A PTO stub weighs a few kilograms; the hitch torque cap would throw the
/// machine.
const PTO_MAX_TORQUE: f64 = 150.0;
const JOINT_VELOCITY_MAX_TORQUE: f64 = 2_000.0;
const DEFAULT_VALVE_RATE: f64 = 0.5;
/// Seconds a hitch takes over its whole stroke unless `rate=` (of the
/// stroke a second) says otherwise: it lifts and lowers at the pace of a
/// tractor's hydraulics, not in a jump.
const HITCH_STROKE_S: f64 = 5.0;
const DEFAULT_TRAILER_STEER_DEG: f64 = 35.0;

pub(crate) fn controller_joints<'a>(
    machine: &'a MachineInstanceSpec,
    c: &'a ControllerSpec,
) -> Vec<&'a str> {
    match c.controller_type.as_str() {
        "builtin:brake" => {
            let mut v: Vec<&str> = c.wheel_joints.iter().map(String::as_str).collect();
            if v.is_empty() {
                v.extend(machine.brake_joints.iter().map(String::as_str));
            }
            if v.is_empty() {
                v.extend(machine.powered_wheel_joints.iter().map(String::as_str));
                v.extend(machine.passive_wheel_joints.iter().map(String::as_str));
            }
            v
        }
        "builtin:trailer_steer" => {
            let mut v: Vec<&str> = c.steer_joints.iter().map(String::as_str).collect();
            if v.is_empty() {
                v.extend(machine.steering_joints.iter().map(String::as_str));
            }
            v
        }
        _ if !c.target_joints.is_empty() => c.target_joints.iter().map(String::as_str).collect(),
        _ => c
            .target
            .as_deref()
            .into_iter()
            .chain(machine.tool_joints.iter().map(String::as_str).take(1))
            .take(1)
            .collect(),
    }
}

/// The link a joint moves: the tree link connected through that joint prim.
pub(crate) fn moved_link<'a>(tree: &'a LinkTree, joint_prim: &str) -> Option<&'a LinkSpec> {
    tree.links
        .iter()
        .find(|l| l.joint_prim.as_deref() == Some(joint_prim))
}

fn grouped_position(machine: &MachineInstanceSpec, controller: &ControllerSpec, values: &LinkValues) -> Option<f64> {
    if controller.target_joints.len() < 2
        || !matches!(controller.controller_type.as_str(), "builtin:hitch" | "builtin:joint_position")
    {
        return None;
    }
    let leader = moved_link(&machine.links, &controller.target_joints[0])?;
    values.get(&machine.id, &leader.name, "position")
}

/// The slave-side coupler binding this machine's joints to its master's
/// PTO and valves, when attached.
fn coupler_bindings(machine: &MachineInstanceSpec) -> Option<(Option<String>, Vec<String>)> {
    machine
        .links
        .couplings()
        .find(|(_, c)| c.side == CouplingSide::Coupler)
        .map(|(_, c)| (c.pto_joint.clone(), c.valve_joints.clone()))
}

fn apply_service_controllers(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    service: Res<ServiceCommands>,
    mut values: ResMut<LinkValues>,
    inputs: Res<MasterInputs>,
    active: Res<gearbox_api::PhysicsActive>,
    mut physics: ResMut<PhysicsWorld>,
    index: Res<PrimIndex>,
    mut warned: ResMut<WarnedOnce>,
    clock: Res<crate::joint_control::runtime::ControlClock>,
    mut strokes: Local<HashMap<String, f64>>,
    mut mastered: Local<HashSet<String>>,
) {
    if !active.0 {
        return;
    }
    let live = |id: &str| inventory.machines.iter().any(|m| m.id == id);
    strokes.retain(|key, _| key.split('/').next().is_some_and(live));
    mastered.retain(|id| live(id));

    for machine in &inventory.machines {
        let Some(scene_root) = machine.scene_root else {
            continue;
        };
        if !machine.accepted() || !has_agent(&keys, machine) {
            continue;
        }
        let master = inputs.0.get(&machine.id);
        let bindings = coupler_bindings(machine);
        let bound_pto = bindings.as_ref().and_then(|(p, _)| p.clone());
        let bound_valves = bindings.map(|(_, v)| v).unwrap_or_default();

        for controller in &machine.controllers {
            if !controller.enabled || !SERVICE_TYPES.contains(&controller.controller_type.as_str())
            {
                continue;
            }
            let Some(dt) = clock.due(&machine.id, &controller.instance) else {
                continue;
            };
            let key = ControllerKey::new(scene_root, &machine.id, &controller.instance);
            let owner = service_owner(&machine.id, &controller.instance);
            let joint_prims = controller_joints(machine, controller);
            if joint_prims.is_empty() {
                if warned
                    .0
                    .insert(format!("{}:{}:nojoint", machine.id, controller.instance))
                {
                    warn!(
                        "gearbox-services: {} controller `{}` on `{}` names no joint (target or role)",
                        controller.controller_type, controller.instance, machine.id
                    );
                }
                continue;
            }
            for prim in joint_prims {
                let Some(j) = resolve_joint(scene_root, prim, &index, &physics) else {
                    continue;
                };
                // Controller props, overlaid by the values of the link this
                // joint moves, so a link addressed from the tree moves.
                let link = moved_link(&machine.links, prim);
                let position = grouped_position(machine, controller, &values);
                if let (Some(position), Some(link)) = (position, link) {
                    values.set(&machine.id, &link.name, "position", position);
                }
                let props = &Props {
                    service: service.0.get(&key),
                    link: link.map(|link| values.of_link(&machine.id, &link.name).collect()).unwrap_or_default(),
                    position,
                };
                let ok = match controller.controller_type.as_str() {
                    "builtin:joint_position" | "builtin:hitch" => {
                        let position = props.num("position")
                            .or_else(|| props.num("value"))
                            .unwrap_or(0.0)
                            .clamp(0.0, 1.0);
                        let range = props.num("range").unwrap_or(1.0);
                        let hitch = controller.controller_type == "builtin:hitch";
                        let now = joint_between(&physics, &j)
                            .and_then(|id| physics.joint(id))
                            .and_then(|joint| joint.motor_position(j.axis));
                        // A hitch moves over its stroke at its pace, from
                        // where its arms are when first asked.
                        let position = if hitch {
                            let rate = props.num("rate").unwrap_or(1.0 / HITCH_STROKE_S).abs();
                            let stroke = strokes
                                .entry(format!("{}/{}/{prim}", machine.id, controller.instance))
                                .or_insert_with(|| {
                                    now.filter(|_| range != 0.0)
                                        .map_or(position, |now| (now / range).clamp(0.0, 1.0))
                                });
                            *stroke += (position - *stroke).clamp(-rate * dt, rate * dt);
                            *stroke
                        } else {
                            position
                        };
                        let target = position * range;
                        // A hitch in float lifts but never presses: above its
                        // position it hangs free and the implement's weight
                        // rests on the ground; only below it does it hold.
                        let floating = hitch
                            && props.flag("float").unwrap_or(false)
                            && now.is_some_and(|now| (now - target) * range.signum() > 0.0);
                        let act = if floating {
                            Actuation::Float
                        } else {
                            Actuation::Position(target)
                        };
                        actuate(&mut physics, &owner, &j, act)
                    }
                    "builtin:joint_velocity" => {
                        let bound = bound_pto.as_deref() == Some(prim);
                        let vel = match (props.num("velocity"), bound, master) {
                            (Some(v), _, _) => v,
                            (None, true, Some(m)) => m.pto_rad_s(),
                            _ => 0.0,
                        };
                        let act = Actuation::Velocity { target: vel, max_force: JOINT_VELOCITY_MAX_TORQUE };
                        actuate(&mut physics, &owner, &j, act)
                    }
                    "builtin:pto" => {
                        let rpm = props.num("rpm")
                            .unwrap_or(DEFAULT_PTO_RPM)
                            .clamp(0.0, MAX_PTO_RPM);
                        let engaged = props.flag("engaged").unwrap_or(false);
                        let vel = if engaged {
                            rpm * std::f64::consts::TAU / 60.0
                        } else {
                            0.0
                        };
                        actuate(&mut physics, &owner, &j, Actuation::Velocity { target: vel, max_force: PTO_MAX_TORQUE })
                    }
                    "builtin:hydraulic_valve" => {
                        let flow = props.num("flow")
                            .or_else(|| props.num("value"))
                            .unwrap_or(0.0)
                            .clamp(-1.0, 1.0);
                        let rate = props.num("rate").unwrap_or(DEFAULT_VALVE_RATE);
                        let act = Actuation::Velocity { target: flow * rate, max_force: MOTOR_MAX_FORCE };
                        actuate(&mut physics, &owner, &j, act)
                    }
                    "builtin:brake" => {
                        // Uncoupled and uncommanded, a trailer holds itself
                        // like a parking brake; hitched, it rolls free.
                        let parked = if master.is_none() { 1.0 } else { 0.0 };
                        let level = props.num("level")
                            .or_else(|| props.num("value"))
                            .unwrap_or(parked)
                            .clamp(0.0, 1.0);
                        actuate(&mut physics, &owner, &j, Actuation::Brake(level))
                    }
                    "builtin:trailer_steer" => {
                        let max = controller
                            .max_steer_deg
                            .map(|d| d as f64)
                            .unwrap_or(DEFAULT_TRAILER_STEER_DEG)
                            .to_radians();
                        let angle = match props.num("angle_rad") {
                            Some(a) => a,
                            None => auto_trailer_steer(
                                machine, scene_root, &inputs, &physics, &index,
                            )
                            .unwrap_or(0.0),
                        }
                        .clamp(-max, max);
                        actuate(&mut physics, &owner, &j, Actuation::Position(angle))
                    }
                    _ => true,
                };
                if !ok
                    && warned
                        .0
                        .insert(format!("{}:{}:{prim}", machine.id, controller.instance))
                {
                    warn!(
                        "gearbox-services: no physics joint for {prim} on `{}`; `{}` cannot drive it",
                        machine.id, controller.instance
                    );
                }
            }
        }

        // Bound joints with no controller of their own follow the master's
        // services directly (§6.2): the PTO stub spins, valve joints move.
        // Without a master they stop where they are.
        let Some(m) = master else {
            if mastered.remove(&machine.id) {
                physics.control.arbiter.quiesce(&service_owner(&machine.id, "coupling"));
            }
            continue;
        };
        mastered.insert(machine.id.clone());
        let controlled: HashSet<&str> = machine
            .controllers
            .iter()
            .flat_map(|c| controller_joints(machine, c))
            .collect();
        if let Some(pto) = bound_pto.as_deref()
            && !controlled.contains(pto)
            && let Some(j) = resolve_joint(scene_root, pto, &index, &physics)
        {
            actuate(&mut physics, &service_owner(&machine.id, "coupling"), &j, Actuation::Velocity { target: m.pto_rad_s(), max_force: PTO_MAX_TORQUE });
        }
        for (n, valve_joint) in bound_valves.iter().enumerate() {
            if controlled.contains(valve_joint.as_str()) {
                continue;
            }
            let flow = m.valves.get(n).copied().unwrap_or(0.0);
            if let Some(j) = resolve_joint(scene_root, valve_joint, &index, &physics) {
                let act = Actuation::Velocity { target: flow * DEFAULT_VALVE_RATE, max_force: MOTOR_MAX_FORCE };
                actuate(&mut physics, &service_owner(&machine.id, "coupling"), &j, act);
            }
        }
    }
}

/// A steered trailer axle follows the master's heading when nobody commands
/// an angle.
fn auto_trailer_steer(
    machine: &MachineInstanceSpec,
    scene_root: Entity,
    inputs: &MasterInputs,
    physics: &PhysicsWorld,
    index: &PrimIndex,
) -> Option<f64> {
    let master = inputs.0.get(&machine.id)?;
    let body_prim = machine
        .body
        .as_deref()
        .or_else(|| machine.links.base().and_then(|b| b.body_prim.as_deref()))?;
    let entity = index.find(scene_root, body_prim)?;
    let body = physics
        .entity_to_body
        .get(&entity)
        .and_then(|h| physics.body(*h))?;
    let heading = body_forward_vector(body).map(|f| f.x.atan2(f.z))?;
    let diff = master.heading_rad - heading;
    let articulation =
        (diff + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    // Forced steering: the steered axle sits behind the coupler, so it turns
    // against the tractor's turn and the trailer tracks the tractor's path. A
    // positive angle turns the wheels to the trailer's left.
    Some(-TRAILER_STEER_GAIN * articulation)
}

/// Trailer steer angle per radian of articulation between tractor and trailer.
const TRAILER_STEER_GAIN: f64 = 1.0;

fn element_kind(link: &LinkSpec) -> Option<&str> {
    link.element.as_ref().map(|e| e.kind.as_str())
}

/// Section and rate control over the link tree (`TOOLS_SPEC.md` §7.4):
/// work state follows the setpoint while the master moves, totals and tank
/// content follow speed × active width. Every value lives on a link.
fn apply_process_controllers(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    inputs: Res<MasterInputs>,
    active: Res<gearbox_api::PhysicsActive>,
    time: Res<Time>,
    mut values: ResMut<LinkValues>,
) {
    if !active.0 {
        return;
    }
    let dt = time.delta_secs_f64();
    for machine in &inventory.machines {
        if !has_agent(&keys, machine) {
            continue;
        }
        let speed = inputs
            .0
            .get(&machine.id)
            .map(|m| m.ground_speed_mps)
            .unwrap_or(0.0);
        let id = machine.id.as_str();
        let tree = &machine.links;
        for controller in &machine.controllers {
            if !controller.enabled || !PROCESS_TYPES.contains(&controller.controller_type.as_str())
            {
                continue;
            }
            let target = controller.target.as_deref().and_then(|t| tree.by_prim(t));
            match controller.controller_type.as_str() {
                "builtin:section_control" => {
                    let function = target
                        .filter(|l| element_kind(l) == Some("function"))
                        .or_else(|| {
                            tree.links
                                .iter()
                                .find(|l| element_kind(l) == Some("function"))
                        });
                    let Some(function) = function else { continue };
                    let sections: Vec<&LinkSpec> = tree
                        .links
                        .iter()
                        .filter(|l| {
                            element_kind(l) == Some("section")
                                && l.parent.as_deref() == Some(function.name.as_str())
                        })
                        .collect();
                    let control_on = values
                        .get(id, &function.name, "SectionControlState")
                        .unwrap_or(1.0)
                        > 0.5;
                    let mut active_width = 0.0;
                    for s in &sections {
                        let setpoint = values.get(id, &s.name, "SetpointWorkState").unwrap_or(0.0);
                        let working = control_on && setpoint > 0.5 && speed > 0.05;
                        values.set(id, &s.name, "ActualWorkState", working as u8 as f64);
                        if working {
                            active_width +=
                                values.get(id, &s.name, "ActualWorkingWidth").unwrap_or(0.0);
                        }
                    }
                    if !sections.is_empty() {
                        values.set(
                            id,
                            &function.name,
                            "ActualWorkState",
                            (active_width > 0.0) as u8 as f64,
                        );
                    }
                    let area = values.get(id, &function.name, "TotalArea").unwrap_or(0.0);
                    values.set(
                        id,
                        &function.name,
                        "TotalArea",
                        area + speed * active_width * dt / 10_000.0,
                    );
                    let dist = values
                        .get(id, &function.name, "EffectiveTotalDistance")
                        .unwrap_or(0.0);
                    values.set(
                        id,
                        &function.name,
                        "EffectiveTotalDistance",
                        dist + if active_width > 0.0 { speed * dt } else { 0.0 },
                    );
                }
                "builtin:rate_control" => {
                    let bin = target
                        .filter(|l| element_kind(l) == Some("bin"))
                        .or_else(|| tree.links.iter().find(|l| element_kind(l) == Some("bin")));
                    let Some(bin) = bin else { continue };
                    let setpoint = values
                        .get(id, &bin.name, "SetpointVolumePerAreaApplicationRate")
                        .unwrap_or(0.0);
                    let active_width: f64 = tree
                        .links
                        .iter()
                        .filter(|l| element_kind(l) == Some("section"))
                        .filter(|l| values.get(id, &l.name, "ActualWorkState").unwrap_or(0.0) > 0.5)
                        .map(|l| values.get(id, &l.name, "ActualWorkingWidth").unwrap_or(0.0))
                        .sum();
                    let content = values
                        .get(id, &bin.name, "ActualVolumeContent")
                        .unwrap_or(0.0);
                    let applying = active_width > 0.0 && content > 0.0 && speed > 0.05;
                    let actual = if applying { setpoint } else { 0.0 };
                    values.set(id, &bin.name, "ActualVolumePerAreaApplicationRate", actual);
                    if applying {
                        // l/ha × ha/s → litres drained this step.
                        let drained = actual * speed * active_width * dt / 10_000.0;
                        values.set(
                            id,
                            &bin.name,
                            "ActualVolumeContent",
                            (content - drained).max(0.0),
                        );
                    }
                }
                _ => {}
            }
        }
    }
}

/// Every attached slave learns its master's state, hitch, PTO and valve
/// values.
fn feed_master_inputs(
    attachments: Res<Attachments>,
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    states: Res<ControllerStates>,
    service: Res<ServiceCommands>,
    mut inputs: ResMut<MasterInputs>,
) {
    inputs.0.clear();
    for a in &attachments.0 {
        let Some(master) = machine_for(&inventory, &keys, &a.master_id) else {
            continue;
        };
        let Some(slave) = machine_for(&inventory, &keys, &a.slave_id) else {
            continue;
        };
        let Some(scene_root) = master.scene_root else {
            continue;
        };
        let mut state = MasterState {
            master_id: master.id.clone(),
            ..Default::default()
        };
        if let Some(key) = keys.0.get(&a.master_id)
            && let Some(s) = states.states.get(key)
        {
            state.ground_speed_mps = s.linear_speed_mps.abs();
            state.heading_rad = s.heading_rad;
            state.roll_rad = s.roll_rad;
            state.pitch_rad = s.pitch_rad;
        }
        for c in &master.controllers {
            let key = ControllerKey::new(scene_root, &master.id, &c.instance);
            let props = service.0.get(&key);
            match c.controller_type.as_str() {
                "builtin:hitch" => {
                    let position = props
                        .and_then(|p| num(p, "position").or_else(|| num(p, "value")))
                        .unwrap_or(0.0);
                    state.hitch.insert(c.instance.clone(), position);
                }
                "builtin:pto" => {
                    let rpm = props
                        .and_then(|p| num(p, "rpm"))
                        .unwrap_or(DEFAULT_PTO_RPM)
                        .clamp(0.0, MAX_PTO_RPM);
                    let engaged = props.and_then(|p| flag(p, "engaged")).unwrap_or(false);
                    state.pto.insert(c.instance.clone(), (rpm, engaged));
                }
                "builtin:hydraulic_valve" => {
                    let flow = props
                        .and_then(|p| num(p, "flow").or_else(|| num(p, "value")))
                        .unwrap_or(0.0);
                    state.valves.push(flow);
                }
                _ => {}
            }
        }
        // A nested slave inherits its master's inherited inputs.
        if let Some(inherited) = inputs.0.get(&master.id).cloned() {
            if state.pto.is_empty() {
                state.pto = inherited.pto;
            }
            if state.ground_speed_mps == 0.0 {
                state.ground_speed_mps = inherited.ground_speed_mps;
            }
        }
        inputs.0.insert(slave.id.clone(), state);
    }
}

#[cfg(test)]
#[path = "services_hitch_tests.rs"]
mod hitch_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::Merge;
    use crate::physics::backend::{BodyDesc, ColliderDesc, DVec3, DeviceCommand, DeviceLimits, JointDesc, JointKind, MotorModel, Pose, Shape};

    #[test]
    fn link_values_keep_the_frame_s_edits_and_take_the_tick_s() {
        let values = |pairs: &[(&str, f64)]| {
            let mut values = LinkValues::default();
            for (name, value) in pairs {
                values.set("rover", "hitch", name, *value);
            }
            values
        };
        let sent = values(&[("lift", 1.0), ("tilt", 2.0), ("gone", 7.0)]);
        let back = values(&[("lift", 1.0), ("tilt", 5.0), ("pto", 3.0)]);
        let mut own = values(&[("lift", 9.0), ("tilt", 2.0), ("gone", 7.0), ("target", 4.0)]);
        own.merge(&sent, back);
        assert_eq!(own.0, values(&[("lift", 9.0), ("tilt", 5.0), ("pto", 3.0), ("target", 4.0)]).0);
    }

    #[test]
    fn a_link_s_values_leave_out_links_and_machines_named_after_it() {
        let mut values = LinkValues::default();
        for (machine, link, name, value) in
            [("rover", "arm", "lift", 1.0), ("rover", "arm2", "lift", 2.0), ("rover2", "arm", "lift", 3.0), ("rover", "arm", "", 4.0)]
        {
            values.set(machine, link, name, value);
        }
        assert_eq!(values.of_link("rover", "arm").collect::<Vec<_>>(), vec![("", 4.0), ("lift", 1.0)]);
        assert_eq!(
            values.of_machine("rover").collect::<Vec<_>>(),
            vec![("arm", "", 4.0), ("arm", "lift", 1.0), ("arm2", "lift", 2.0)]
        );
        assert_eq!(values.of_link("rover", "ar").count(), 0);
    }

    /// An arm on a revolute joint to a fixed post, in zero gravity.
    fn arm() -> (PhysicsWorld, JointRef, JointId) {
        let mut world = PhysicsWorld::default();
        world.set_gravity(DVec3::ZERO);
        let mut body = |desc: BodyDesc, at: DVec3| {
            let id = world.insert_body(desc.pose(Pose::from_translation(at)));
            world.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.1 }).density(1000.0).parent(id)).unwrap();
            id
        };
        let (post, arm) = (body(BodyDesc::fixed(), DVec3::ZERO), body(BodyDesc::dynamic(), DVec3::X));
        let desc = JointDesc::new(JointKind::Revolute { axis: DVec3::Y }, Pose::IDENTITY, Pose::from_translation(DVec3::NEG_X));
        let joint = world.backend.insert_joint(Some(post), arm, desc).unwrap();
        (world, JointRef { joint: Some(joint), body0: post, body1: arm, axis: JointAxis::AngX }, joint)
    }

    #[test]
    fn service_commands_go_to_the_joints_motor_device() {
        let (mut world, j, joint) = arm();
        let limits = DeviceLimits { max_velocity: 0.5, ..Default::default() };
        world.insert_motor(joint, limits, 500.0).unwrap();
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Position(0.3)));
        world.step();
        let motor = world.motor_output(joint).unwrap();
        assert_eq!(motor.command, DeviceCommand::Position(0.3));
        assert!((motor.commanded_velocity - 0.5).abs() < 1e-9, "{motor:?}");
        for _ in 0..240 {
            world.step();
        }
        assert!((world.motor_output(joint).unwrap().position - 0.3).abs() < 1e-3);
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Velocity { target: -0.2, max_force: 1.0 }));
        world.step();
        assert_eq!(world.motor_output(joint).unwrap().command, DeviceCommand::Velocity(-0.2));
    }

    #[test]
    fn joints_without_a_device_keep_the_runtime_servo_and_brakes_hold_them() {
        let (mut world, j, joint) = arm();
        assert!(!world.has_motor(joint));
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Position(0.3)));
        for _ in 0..600 {
            world.step();
        }
        let angle = world.joint(joint).unwrap().motor_position(JointAxis::AngX).unwrap();
        assert!((angle - 0.3).abs() < 1e-2, "{angle}");
        world.joint_mut(joint, true).unwrap().set_motor_velocity(JointAxis::AngX, 1.0, 1.0e6);
        world.step();
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Brake(1.0)));
        for _ in 0..120 {
            world.step();
        }
        let motor = world.joint(joint).unwrap().motor(JointAxis::AngX).unwrap();
        assert_eq!((motor.target_velocity, motor.max_force), (0.0, MOTOR_MAX_FORCE));
        assert!(world.body(j.body1).unwrap().angvel().length() < 1e-3);
    }

    #[test]
    fn position_commands_set_the_target_of_an_authored_drive() {
        let (mut world, j, joint) = arm();
        let drive = crate::physics::AuthoredDrive { stiffness: 900.0, damping: 60.0, max_force: Some(700.0), force: true, ..Default::default() };
        world.authored_drives.insert(joint, drive);
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Position(0.3)));
        world.commit_pending();
        let motor = world.joint(joint).unwrap().motor(JointAxis::AngX).unwrap();
        assert_eq!(
            (motor.target_position, motor.stiffness, motor.damping, motor.max_force, motor.model),
            (0.3, 900.0, 60.0, 700.0, MotorModel::Force)
        );
        for _ in 0..600 {
            world.step();
        }
        let angle = world.joint(joint).unwrap().motor_position(JointAxis::AngX).unwrap();
        assert!((angle - 0.3).abs() < 1e-2, "{angle}");
    }

    #[test]
    fn a_motor_device_moves_the_target_of_the_joints_authored_drive() {
        let (mut world, j, joint) = arm();
        let drive = crate::physics::AuthoredDrive { stiffness: 900.0, damping: 60.0, max_force: Some(700.0), force: true, ..Default::default() };
        world.authored_drives.insert(joint, drive);
        let limits = DeviceLimits { max_velocity: 0.5, ..Default::default() };
        world.insert_motor(joint, limits, 50.0).unwrap();
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Position(0.3)));
        world.step();
        let motor = world.joint(joint).unwrap().motor(JointAxis::AngX).unwrap();
        assert!((motor.target_position - 0.5 * world.dt()).abs() < 1e-12, "{motor:?}");
        assert_eq!((motor.target_velocity, motor.stiffness, motor.damping, motor.max_force), (0.5, 900.0, 60.0, 700.0));
        for _ in 0..240 {
            world.step();
        }
        let output = world.motor_output(joint).unwrap();
        assert_eq!(output.command, DeviceCommand::Position(0.3));
        assert!((output.position - 0.3).abs() < 1e-2, "{output:?}");
        assert_eq!(world.joint(joint).unwrap().motor(JointAxis::AngX).unwrap().target_position, 0.3);
    }

    #[test]
    fn a_motor_device_ramps_the_velocity_of_the_joints_authored_drive() {
        let (mut world, j, joint) = arm();
        let drive = crate::physics::AuthoredDrive { stiffness: 0.0, damping: 400.0, max_force: None, force: true, ..Default::default() };
        world.authored_drives.insert(joint, drive);
        let limits = DeviceLimits { max_velocity: 20.0, acceleration: Some(10.0), ..Default::default() };
        world.insert_motor(joint, limits, 300.0).unwrap();
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Velocity { target: 5.0, max_force: 1.0 }));
        world.step();
        let motor = world.joint(joint).unwrap().motor(JointAxis::AngX).unwrap();
        assert!((motor.target_velocity - 10.0 * world.dt()).abs() < 1e-12, "{motor:?}");
        assert_eq!((motor.stiffness, motor.damping, motor.max_force), (0.0, 400.0, 300.0));
        for _ in 0..120 {
            world.step();
        }
        let output = world.motor_output(joint).unwrap();
        assert!((output.velocity - 5.0).abs() < 0.1, "{output:?}");
    }

    #[test]
    fn velocity_commands_run_an_authored_velocity_drive() {
        let (mut world, j, joint) = arm();
        let drive = crate::physics::AuthoredDrive { stiffness: 0.0, damping: 400.0, max_force: Some(300.0), force: true, ..Default::default() };
        world.authored_drives.insert(joint, drive);
        assert!(actuate(&mut world, &service_owner("arm", "service"), &j, Actuation::Velocity { target: 2.0, max_force: 1.0 }));
        world.commit_pending();
        let motor = world.joint(joint).unwrap().motor(JointAxis::AngX).unwrap();
        assert_eq!((motor.target_velocity, motor.damping, motor.max_force), (2.0, 400.0, 300.0));
    }

    #[test]
    fn a_motor_device_heads_for_the_authored_target_of_its_drive() {
        let (mut world, _, joint) = arm();
        let drive = crate::physics::AuthoredDrive {
            stiffness: 900.0,
            damping: 60.0,
            max_force: Some(700.0),
            force: true,
            target_position: Some(0.3),
            ..Default::default()
        };
        world.authored_drives.insert(joint, drive);
        world.insert_motor(joint, DeviceLimits { max_velocity: 0.5, ..Default::default() }, 50.0).unwrap();
        for _ in 0..240 {
            world.step();
        }
        let output = world.motor_output(joint).unwrap();
        assert_eq!(output.command, DeviceCommand::Position(0.3));
        assert!((output.position - 0.3).abs() < 1e-2, "{output:?}");
    }

    #[test]
    fn props_read_as_the_controller_props_overlaid_with_link_values_and_position() {
        let service: HashMap<String, String> =
            [("position", "0.25"), ("value", "0.7"), ("engaged", "on"), ("flow", "x"), ("float", "yes")]
                .into_iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect();
        let link = vec![("position", 0.5), ("range", -0.0), ("engaged", 1.0), ("float", 0.0), ("level", f64::NAN), ("rpm", 1e-300)];
        let keys = ["position", "value", "range", "engaged", "float", "flow", "level", "rpm", "rate"];
        for position in [None, Some(1.0), Some(0.3)] {
            let mut overlaid = service.clone();
            for (name, value) in &link {
                overlaid.insert(name.to_string(), value.to_string());
            }
            if let Some(position) = position {
                overlaid.insert("position".to_string(), position.to_string());
            }
            let props = Props { service: Some(&service), link: link.clone(), position };
            for key in keys {
                assert_eq!(props.num(key).map(f64::to_bits), num(&overlaid, key).map(f64::to_bits), "{key} at {position:?}");
                assert_eq!(props.flag(key), flag(&overlaid, key), "{key} at {position:?}");
            }
        }
        let bare = Props { service: None, link: Vec::new(), position: None };
        assert_eq!((bare.num("position"), bare.flag("engaged")), (None, None));
    }

    #[test]
    fn a_motor_device_runs_at_the_authored_velocity_of_its_damper() {
        let (mut world, _, joint) = arm();
        let drive = crate::physics::AuthoredDrive { damping: 400.0, force: true, target_velocity: Some(2.0), ..Default::default() };
        world.authored_drives.insert(joint, drive);
        world.insert_motor(joint, DeviceLimits { max_velocity: 20.0, ..Default::default() }, 300.0).unwrap();
        for _ in 0..120 {
            world.step();
        }
        let output = world.motor_output(joint).unwrap();
        assert_eq!(output.command, DeviceCommand::Velocity(2.0));
        assert!((output.velocity - 2.0).abs() < 0.05, "{output:?}");
    }
}
