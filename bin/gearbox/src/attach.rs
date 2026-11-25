//! Runtime attachments (`docs/specs/TOOLS_SPEC.md`): a slave's coupler hangs on
//! a master's hitch through a Molla joint shaped by the coupling type. The
//! master's agent answers the requests, the slave's agent refuses commands
//! while attached, and the master's `/links` grows the slave's tree.

use crate::physics::{HitchHold, PhysicsWorld};
use bevy::prelude::*;
use gearbox_api::{
    AttachRequest, DetachRequest, GearboxBus, LinkDesc, SceneEvent, Status, ToolDesc, code,
    event_kind,
};
use peerbus::ReqReplyToken;
use crate::physics::backend::{
    BodyId, BodyKind, DQuat, DVec3, JointAxes, JointAxis, JointDesc, JointId, JointKind, Pose,
};

use crate::controller::{
    ControllerInventory, MachineAgentKeys, MachineInstanceSpec, link_descs,
};
use crate::links::{CouplingSide, LinkSpec, LinkTree};
use crate::prim_index::PrimIndex;

/// Without teleport the coupler must already be this close to the hitch.
pub(crate) const SNAP_DISTANCE_M: f64 = 0.5;
pub(crate) const SNAP_ANGLE_RAD: f64 = 30.0_f64.to_radians();
/// A coupler this close to a hitch of its type is offered for connecting,
/// and the hitch shows its `near` variant.
pub(crate) const COUPLING_REACH_M: f64 = 3.0;
/// A hitch in its `near` variant goes back to `far` only beyond this.
const COUPLING_LEAVE_M: f64 = 3.5;
/// The top link closes a loop, so it stays compliant; stiff enough that
/// carrying an implement does not stretch it by more than millimetres.
const TOP_LINK_HZ: f64 = 400.0;

#[derive(Clone, PartialEq, Eq)]
pub(crate) enum LocalAttachmentAction {
    Connect {
        master: String,
        slave: String,
        hitch: String,
        coupler: String,
    },
    Disconnect {
        master: String,
        slave: String,
    },
}

#[derive(Resource, Default)]
pub(crate) struct LocalAttachments {
    pub pending: Vec<LocalAttachmentAction>,
    pub feedback: Option<(bool, String)>,
}

enum Reply {
    Remote(ReqReplyToken),
    Local,
    Static,
}

#[derive(Debug, Clone)]
pub struct Attachment {
    pub master_id: String,
    pub slave_id: String,
    pub hitch: String,
    pub hitch_link: String,
    pub coupler: String,
    pub kind: String,
    pub joint: HitchJoint,
    /// The top link from the master's top-link pin to the implement's upper
    /// hitch point, closing the three-point linkage.
    pub top_link: Option<HitchJoint>,
    pub slave_mass_kg: f64,
    pub controlled: bool,
    /// Slave requests the master does not grant (`TOOLS_SPEC.md` §5.3).
    pub denied: Vec<String>,
    /// The slave's parking stand (`gearbox:coupling:stand` on the coupler),
    /// hidden and without collision while hitched.
    pub stand: Option<String>,
}

#[derive(Resource, Default, Clone)]
pub struct Attachments(pub Vec<Attachment>);

/// A loaded static USD prop (`UsdLoad[<id>]`) currently grasped by a machine's
/// hitch through a rigid Fixed joint.
#[derive(Debug, Clone)]
pub struct PropAttachment {
    pub master_id: String,
    pub prop_id: String,
    pub prop_entity: Entity,
    pub prop_body: BodyId,
    pub hitch_body: BodyId,
    pub master_bodies: Vec<BodyId>,
    pub hitch: String,
    pub joint: HitchJoint,
}

/// Grace window after detaching a prop so tines/spears can slide smoothly out
/// of the prop's collider before cross-collisions re-enable.
#[derive(Debug, Clone)]
struct DetachedPropGrace {
    hitch_body: BodyId,
    prop_body: BodyId,
    master_bodies: Vec<BodyId>,
    remaining_frames: u32,
}

const DETACHED_PROP_GRACE_FRAMES: u32 = 90;
const DETACHED_PROP_CLEAR_DISTANCE_M: f64 = 2.6;

#[derive(Resource, Default, Clone)]
pub struct PropAttachments {
    pub active: Vec<PropAttachment>,
    grace: Vec<DetachedPropGrace>,
}

/// An attachment authored in a world layer, waiting for both machines to
/// have agents before it is applied like a runtime attach with teleport.
#[derive(Debug, Clone)]
pub struct StaticAttachment {
    pub scene_root: Entity,
    pub hitch_prim: String,
    pub coupler_prim: String,
    pub frames_waited: u32,
}

#[derive(Resource, Default)]
pub struct PendingStaticAttachments(pub Vec<StaticAttachment>);

const STATIC_ATTACH_MAX_FRAMES: u32 = 1200;

pub struct AttachPlugin;

impl Plugin for AttachPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Attachments>()
            .init_resource::<PropAttachments>()
            .init_resource::<LocalAttachments>()
            .init_resource::<PendingStaticAttachments>()
            .add_systems(Update, (serve_attachments, select_hitch_variants));
    }
}

/// Each hitch with a variant shows `near` while it holds a coupler, or while a
/// free coupler of its type on another machine is within reach; `far`
/// otherwise.
fn select_hitch_variants(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    attachments: Res<Attachments>,
    index: Res<PrimIndex>,
    parents: Query<&'static ChildOf>,
    transforms: Query<&'static GlobalTransform>,
    instances: Option<NonSend<usd_bevy::instance::UsdInstances>>,
    mut overrides: Query<&mut usd_bevy::instance::UsdInstanceOverrides>,
    swapping: Query<(), With<crate::physics::VariantSwapRequested>>,
    mut commands: Commands,
) {
    let Some(instances) = instances else { return };
    let scene = Scene {
        inventory: &inventory,
        keys: &keys,
        index: &index,
        parents: &parents,
        transforms: &transforms,
    };
    let mut couplers: Vec<(&str, &str, DVec3)> = Vec::new();
    for id in keys.0.keys() {
        if attachments.0.iter().any(|a| &a.slave_id == id) {
            continue;
        }
        let Some(machine) = scene.machine(id) else { continue };
        for (link, coupling) in machine.links.couplings() {
            if coupling.side == CouplingSide::Coupler
                && let Some(at) = scene.frame(machine, &link.prim_path)
            {
                couplers.push((id, &coupling.kind, at.translation));
            }
        }
    }
    for (id, key) in &keys.0 {
        let Some(machine) = scene.machine(id) else { continue };
        if swapping.contains(key.scene_root) {
            continue;
        }
        let (Some(stage), Ok(path)) = (instances.stage(key.scene_root), openusd::sdf::path(&machine.prim_path)) else {
            continue;
        };
        for (link, hitch) in machine.links.couplings() {
            let Some(variant) = hitch.variant.as_ref() else { continue };
            let Some(at) = scene.frame(machine, &link.prim_path) else { continue };
            let current = usd_bevy::read::variants::variant_selection(stage, &path, &variant.set);
            let reach = if current.as_deref() == Some(&variant.near) { COUPLING_LEAVE_M } else { COUPLING_REACH_M };
            let near = attachments.0.iter().any(|a| &a.master_id == id && a.hitch == hitch.name)
                || couplers.iter().any(|(owner, kind, p)| {
                    owner != id && *kind == hitch.kind && p.distance(at.translation) <= reach
                });
            let wanted = if near { &variant.near } else { &variant.far };
            if current.as_ref() == Some(wanted) {
                continue;
            }
            let Ok(mut o) = overrides.get_mut(key.scene_root) else { continue };
            info!("gearbox-attach: `{id}` hitch {} selects {} {wanted}", hitch.name, variant.set);
            o.variants.retain(|(p, s, _)| !(p == &machine.prim_path && s == &variant.set));
            o.variants.push((machine.prim_path.clone(), variant.set.clone(), wanted.clone()));
            commands.entity(key.scene_root).insert(crate::physics::VariantSwapRequested);
        }
    }
}

#[derive(Clone, Copy)]
struct Frame {
    translation: DVec3,
    rotation: DQuat,
}

impl Frame {
    fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self {
            translation: -(rotation * self.translation),
            rotation,
        }
    }

    fn then(&self, other: &Frame) -> Self {
        Self {
            translation: self.translation + self.rotation * other.translation,
            rotation: self.rotation * other.rotation,
        }
    }

    fn pose(&self) -> Pose {
        Pose {
            translation: self.translation,
            rotation: self.rotation,
        }
    }

    fn from_pose(p: &Pose) -> Self {
        Self {
            translation: p.translation,
            rotation: p.rotation,
        }
    }

    fn from_global(gt: &GlobalTransform) -> Self {
        let (_, rot, tr) = gt.to_scale_rotation_translation();
        Self {
            translation: DVec3::new(tr.x as f64, tr.y as f64, tr.z as f64),
            rotation: DQuat::from_xyzw(rot.x as f64, rot.y as f64, rot.z as f64, rot.w as f64),
        }
    }
}

/// The rigid body a prim entity rides on (its own or the nearest
/// ancestor's) and the prim's position in that body's frame.
pub(crate) fn pin(
    entity: Entity,
    parents: &Query<&'static ChildOf>,
    transforms: &Query<&'static GlobalTransform>,
    physics: &PhysicsWorld,
) -> Option<(BodyId, DVec3)> {
    let prim_world = Frame::from_global(transforms.get(entity).ok()?);
    let mut current = entity;
    loop {
        if let Some(&body) = physics.entity_to_body.get(&current) {
            let body_world = Frame::from_global(transforms.get(current).ok()?);
            return Some((body, body_world.inverse().then(&prim_world).translation));
        }
        current = parents.get(current).ok()?.parent();
    }
}

struct Scene<'w, 's> {
    inventory: &'w ControllerInventory,
    keys: &'w MachineAgentKeys,
    index: &'w PrimIndex,
    parents: &'w Query<'w, 's, &'static ChildOf>,
    transforms: &'w Query<'w, 's, &'static GlobalTransform>,
}

impl Scene<'_, '_> {
    fn machine(&self, machine_id: &str) -> Option<&MachineInstanceSpec> {
        let key = self.keys.0.get(machine_id)?;
        self.inventory
            .machines
            .iter()
            .find(|m| m.scene_root == Some(key.scene_root) && m.id == key.machine_id)
    }

    fn entity(&self, machine: &MachineInstanceSpec, prim: &str) -> Option<Entity> {
        self.index.find(machine.scene_root?, prim)
    }

    fn frame(&self, machine: &MachineInstanceSpec, prim: &str) -> Option<Frame> {
        let entity = self.entity(machine, prim)?;
        self.transforms.get(entity).ok().map(Frame::from_global)
    }

    fn body(
        &self,
        machine: &MachineInstanceSpec,
        prim: &str,
        physics: &PhysicsWorld,
    ) -> Option<BodyId> {
        let entity = self.entity(machine, prim)?;
        physics.entity_to_body.get(&entity).copied()
    }

    fn pin(
        &self,
        machine: &MachineInstanceSpec,
        prim: &str,
        physics: &PhysicsWorld,
    ) -> Option<(BodyId, DVec3)> {
        pin(self.entity(machine, prim)?, self.parents, self.transforms, physics)
    }

    fn bodies(
        &self,
        machine: &MachineInstanceSpec,
        physics: &PhysicsWorld,
    ) -> Vec<BodyId> {
        machine
            .links
            .links
            .iter()
            .filter_map(|l| l.body_prim.as_deref())
            .filter_map(|p| self.body(machine, p, physics))
            .collect()
    }
}

/// A parked trailer stands nose-up on its stand; levelled onto the hitch its
/// axles swing into the ground. Pitch the slave about the hitch until no tyre
/// is below the terrain.
fn lift_tyres_out_of_terrain(
    physics: &mut PhysicsWorld,
    bodies: &[BodyId],
    wheels: &[BodyId],
    pivot: DVec3,
    axis: DVec3,
) -> Result<(), String> {
    for _ in 0..3 {
        let deepest = wheels
            .iter()
            .filter_map(|w| {
                let (_, _, radius) = crate::controller::body_tyre_geometry(physics, *w)?;
                let p = physics.body(*w)?.position().translation;
                let ground = crate::globe::ground_height_at_physics(p.x, p.z);
                let offset = p - pivot;
                let reach = (offset - axis * offset.dot(axis)).length();
                (reach > 0.5).then_some((ground - (p.y - radius), reach, offset))
            })
            .max_by(|a, b| (a.0 / a.1).total_cmp(&(b.0 / b.1)));
        let Some((depth, reach, offset)) = deepest else {
            return Ok(());
        };
        if depth <= 0.005 {
            return Ok(());
        }
        let up = DQuat::from_axis_angle(axis, (depth / reach).atan());
        let turn = if (up * offset).y > offset.y {
            up
        } else {
            up.inverse()
        };
        let poses: Vec<_> = bodies.iter().filter_map(|handle| {
            physics.body(*handle).map(|body| {
                let pose = body.position();
                let moved = Pose {
                    translation: pivot + turn * (pose.translation - pivot),
                    rotation: turn * pose.rotation,
                };
                (*handle, moved)
            })
        }).collect();
        physics.set_body_poses(&poses, true)?;
    }
    Ok(())
}

/// A slave unhitched at working depth has its parked stand under the
/// ground, and turned back on there the stand throws the machine. Raise the
/// slave until the stand's lowest collider stands on the terrain.
fn stand_out_of_terrain(physics: &mut PhysicsWorld, bodies: &[BodyId], stand: BodyId) -> Result<(), String> {
    let colliders = physics.body(stand).map(|b| b.colliders()).unwrap_or_default();
    let depth = colliders
        .iter()
        .filter_map(|c| physics.collider(*c).map(|c| c.aabb()))
        .map(|bounds| {
            let middle = (bounds.mins + bounds.maxs) * 0.5;
            crate::globe::ground_height_at_physics(middle.x, middle.z) - bounds.mins.y
        })
        .fold(f64::NEG_INFINITY, f64::max);
    if depth <= 0.0 {
        return Ok(());
    }
    let poses: Vec<_> = bodies
        .iter()
        .filter_map(|handle| {
            physics.body(*handle).map(|body| {
                let mut pose = body.position();
                pose.translation.y += depth + 0.01;
                (*handle, pose)
            })
        })
        .collect();
    physics.set_body_poses(&poses, true)
}

/// The rigid-body link a (possibly body-less) link rides on.
pub(crate) fn body_link<'a>(tree: &'a LinkTree, link: &'a LinkSpec) -> Option<&'a LinkSpec> {
    let mut cur = link;
    for _ in 0..64 {
        if cur.body_prim.is_some() {
            return Some(cur);
        }
        cur = tree.get(cur.parent.as_deref()?)?;
    }
    None
}

fn refused(message: impl Into<String>) -> Status {
    Status::err(code::REFUSED, &message.into())
}

fn not_found(message: impl Into<String>) -> Status {
    Status::err(code::NOT_FOUND, &message.into())
}

/// Pick the coupling a request means: by name, else the only free one of a
/// matching type.
fn pick_coupling<'a>(
    tree: &'a LinkTree,
    side: CouplingSide,
    name: Option<&str>,
    kind: Option<&str>,
    occupied: &dyn Fn(&str) -> bool,
    what: &str,
) -> Result<&'a LinkSpec, Status> {
    let mut candidates: Vec<&LinkSpec> = tree
        .couplings()
        .filter(|(_, c)| c.side == side)
        .filter(|(_, c)| name.is_none_or(|n| n == c.name))
        .filter(|(_, c)| kind.is_none_or(|k| k == c.kind))
        .filter(|(_, c)| name.is_some() || !occupied(&c.name))
        .map(|(l, _)| l)
        .collect();
    if let (Some(n), true) = (name, candidates.is_empty()) {
        let all: Vec<String> = tree
            .couplings()
            .filter(|(_, c)| c.side == side)
            .map(|(_, c)| format!("{} ({})", c.name, c.kind))
            .collect();
        return Err(not_found(format!(
            "no {what} named `{n}`; {what}s: {}",
            if all.is_empty() {
                "none".to_string()
            } else {
                all.join(", ")
            }
        )));
    }
    match candidates.len() {
        0 => Err(Status::err(
            code::UNSUPPORTED,
            &format!("no free {what} of a matching type"),
        )),
        1 => Ok(candidates.remove(0)),
        _ => Err(Status::err(
            code::USAGE,
            &format!(
                "several {what}s match, name one: {}",
                candidates
                    .iter()
                    .filter_map(|l| l.coupling.as_ref())
                    .map(|c| format!("{} ({})", c.name, c.kind))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        )),
    }
}

fn joint_for(kind: &str, top_link: bool, frame1: Pose, frame2: Pose) -> (JointDesc, HitchHold) {
    let lin = JointAxes::LIN;
    let deg = |d: f64| d.to_radians();
    // Coupling frames are prim frames on bodies that keep the USD basis:
    // X right, Y back, Z up. So yaw is about Z, pitch about X, roll about Y.
    // A carried implement hangs rigidly: on the lower-link pins, pitching
    // as the top link lets it, or fixed.
    let carried = match kind {
        "three_point_mounted" if top_link => Some(JointKind::Revolute { axis: DVec3::X }),
        "three_point_mounted" | "chassis_mounted" | "loader_carriage" => Some(JointKind::Fixed),
        _ => None,
    };
    if let Some(joint) = carried {
        let mut desc = JointDesc::new(joint, frame1, frame2);
        desc.softness = Some((30.0, 1.0));
        return (desc, HitchHold::Rigid);
    }
    let (mask, limits): (JointAxes, Vec<(JointAxis, f64)>) = match kind {
        // Pinned at the eye, pitch and yaw free, roll locked: the tractor
        // carries the trailer's nose.
        "drawbar" => (lin.with(JointAxis::AngY), vec![]),
        "clevis" => (
            lin.with(JointAxis::AngY),
            vec![(JointAxis::AngX, deg(20.0))],
        ),
        "piton" | "fifth_wheel" => (
            lin.with(JointAxis::AngY),
            vec![(JointAxis::AngX, deg(15.0))],
        ),
        "pivot_wagon" | "three_point_semi_mounted" => {
            (lin.with(JointAxis::AngX).with(JointAxis::AngY), vec![])
        }
        "hitch_hook" => (
            lin,
            vec![(JointAxis::AngX, deg(25.0)), (JointAxis::AngY, deg(25.0))],
        ),
        "cuna" => (
            lin,
            vec![(JointAxis::AngX, deg(20.0)), (JointAxis::AngY, deg(20.0))],
        ),
        "ball" => (
            lin,
            vec![(JointAxis::AngX, deg(30.0)), (JointAxis::AngY, deg(30.0))],
        ),
        _ => (lin, vec![]),
    };
    let mut desc = JointDesc::new(JointKind::Generic { locked: mask }, frame1, frame2);
    desc.softness = Some((30.0, 1.0));
    desc.limits = limits
        .into_iter()
        .map(|(axis, limit)| (axis, [-limit, limit]))
        .collect();
    (desc, HitchHold::Soft(30.0))
}

/// Suppress only the connected machines' body pairs; keep authored filters unchanged.
fn set_cross_collisions(
    physics: &mut PhysicsWorld,
    a: &[BodyId],
    b: &[BodyId],
    enabled: bool,
) {
    for &a in a {
        for &b in b {
            for pair in [(a, b), (b, a)] {
                if enabled {
                    physics.attachment_filtered_pairs.remove(&pair);
                } else {
                    physics.attachment_filtered_pairs.insert(pair);
                }
            }
        }
    }
}

/// The physical hitch: a joint from the master's hitch body to the slave's
/// coupler.
pub type HitchJoint = JointId;

fn insert_hitch_joint(
    physics: &mut PhysicsWorld,
    hitch_body: BodyId,
    coupler_body: BodyId,
    joint: JointDesc,
) -> HitchJoint {
    physics
        .insert_joint(Some(hitch_body), coupler_body, joint)
        .expect("valid hitch joint")
}

/// The body a top-link rod slides on: the parent of a prismatic joint whose
/// child is `rod`.
fn slide_carrier(physics: &PhysicsWorld, rod: BodyId) -> Option<BodyId> {
    let slide = JointAxes::ALL.without(JointAxis::LinX);
    physics.joints().into_iter().find_map(|id| {
        let (parent, child) = physics.joint_bodies(id)?;
        let parent = parent?;
        (child == rod && physics.joint(id)?.locked_axes() == slide).then_some(parent)
    })
}

/// Most an implement swings about its lower-link pins to meet its top link.
const TOP_LINK_SWING_RAD: f64 = 0.26;
const TOP_LINK_SWING_STEPS: i32 = 26;
/// Slack on the top link's length and on its hinge's travel.
const TOP_LINK_SLACK_M: f64 = 0.02;
const TOP_LINK_SLACK_RAD: f64 = 0.02;

/// Whether a top link reaches the implement's upper point: with the
/// implement moved by `drawn` to where the hitch draws its coupler, and swung
/// up to [`TOP_LINK_SWING_RAD`] about the lower-link pins (`pins`, axis X),
/// the mast must lie within the top link's length, its rod's travel
/// included, and within its pitch hinge's limits.
fn top_link_reaches(physics: &PhysicsWorld, pins: &Pose, drawn: &Frame, ((link, end), (implement, mast)): ((BodyId, DVec3), (BodyId, DVec3))) -> bool {
    let at = |body: BodyId, point: DVec3| physics.body(body).map(|b| b.position()).map(|p| p.translation + p.rotation * point);
    let mast = at(implement, mast).map(|p| drawn.translation + drawn.rotation * p);
    let child_of = |child: BodyId, free: JointAxis| {
        physics.joints().into_iter().find(|id| {
            physics.joint_bodies(*id).is_some_and(|(_, c)| c == child)
                && physics.joint(*id).is_some_and(|j| j.locked_axes() == JointAxes::ALL.without(free))
        })
    };
    let barrel = slide_carrier(physics, link).unwrap_or(link);
    let (Some(pin), Some(mast), Some(hinge)) = (at(link, end), mast, child_of(barrel, JointAxis::AngX)) else {
        return false;
    };
    let (Some((Some(parent), _)), Some(joint)) = (physics.joint_bodies(hinge), physics.joint(hinge)) else {
        return false;
    };
    let Some(parent) = physics.body(parent).map(|b| b.position()) else {
        return false;
    };
    let frame = joint.frame1();
    let origin = parent.translation + parent.rotation * frame.translation;
    let axis = parent.rotation * frame.rotation * DVec3::X;
    let flat = |p: DVec3| (p - origin) - axis * (p - origin).dot(axis);
    let reach = flat(pin);
    let (shorter, longer) = (link != barrel)
        .then(|| child_of(link, JointAxis::LinX))
        .flatten()
        .and_then(|id| {
            let slide = physics.joint(id)?;
            Some((slide.motor_position(JointAxis::LinX)?, slide.limits(JointAxis::LinX)?))
        })
        .map_or((0.0, 0.0), |(now, [lo, hi])| (now - lo, hi - now));
    let length = reach.length() - shorter - TOP_LINK_SLACK_M..=reach.length() + longer + TOP_LINK_SLACK_M;
    let angle = joint.motor_position(JointAxis::AngX).unwrap_or(0.0);
    let limits = joint.limits(JointAxis::AngX);
    let swing_axis = pins.rotation * DVec3::X;
    (-TOP_LINK_SWING_STEPS..=TOP_LINK_SWING_STEPS).any(|i| {
        let swing = DQuat::from_axis_angle(swing_axis, TOP_LINK_SWING_RAD * i as f64 / TOP_LINK_SWING_STEPS as f64);
        let to = flat(pins.translation + swing * (mast - pins.translation));
        let turn = axis.dot(reach.cross(to)).atan2(reach.dot(to));
        length.contains(&to.length())
            && limits.is_none_or(|[lo, hi]| (lo - TOP_LINK_SLACK_RAD..=hi + TOP_LINK_SLACK_RAD).contains(&(angle + turn)))
    })
}

/// Joins a coupler to a hitch, each given as a body and the coupling's
/// frame in it, and, with both top-link pins, closes the three-point loop.
/// Both joints are caught where the bodies are now and drawn together.
/// A top-link pin on a rod that slides on the top link loads the top link at
/// the rod's pin: the hydraulic cylinder holds, the rod sets the length.
/// A top link that cannot reach the implement's upper point is left off and
/// the implement is fixed to the lower link.
pub(crate) fn join_hitch(
    physics: &mut PhysicsWorld,
    kind: &str,
    (hitch_body, hitch): (BodyId, Pose),
    (coupler_body, coupler): (BodyId, Pose),
    top_pins: Option<((BodyId, DVec3), (BodyId, DVec3))>,
) -> Option<(HitchJoint, Option<HitchJoint>)> {
    let hitch_pose = physics.body(hitch_body)?.position();
    let coupler_pose = physics.body(coupler_body)?.position();
    let current_hitch = Frame::from_pose(&hitch_pose).then(&Frame::from_pose(&hitch));
    // The move that puts the coupler on the hitch, as the join draws it.
    let drawn = current_hitch
        .then(&Frame::from_pose(&coupler).inverse())
        .then(&Frame::from_pose(&coupler_pose).inverse());
    let top_pins = top_pins.filter(|pins| top_link_reaches(physics, &current_hitch.pose(), &drawn, *pins));
    let initial = Frame::from_pose(&coupler_pose).inverse().then(&current_hitch);
    let (mut joint, hold) = joint_for(kind, top_pins.is_some(), hitch, initial.pose());
    joint.softness = Some((8.0, 1.0));
    let handle = insert_hitch_joint(physics, hitch_body, coupler_body, joint);
    physics.capture_hitch(handle, coupler, hold);
    let top_link = top_pins.and_then(|((link, end), (implement, mast))| {
        let (link_pose, implement_pose) = (physics.body(link)?.position(), physics.body(implement)?.position());
        // Caught where the link's end hangs now, then drawn onto the mast.
        let pin = link_pose.translation + link_pose.rotation * end;
        let reach = implement_pose.rotation.inverse() * (pin - implement_pose.translation);
        let mut desc = JointDesc::new(
            JointKind::Generic { locked: JointAxes::LIN },
            Pose::new(end, DQuat::IDENTITY),
            Pose::new(reach, DQuat::IDENTITY),
        );
        desc.softness = Some((8.0, 1.0));
        desc.loop_closure = true;
        let joint = insert_hitch_joint(physics, link, implement, desc);
        physics.capture_hitch(joint, Pose::new(mast, DQuat::IDENTITY), HitchHold::Soft(TOP_LINK_HZ));
        Some(joint)
    });
    Some((handle, top_link))
}

/// Removes the top link, then the hitch joint it closes a loop over.
fn remove_hitch_joints(physics: &mut PhysicsWorld, attachment: &Attachment) {
    if let Some(top_link) = attachment.top_link {
        physics.remove_joint(top_link);
    }
    physics.remove_joint(attachment.joint);
}

/// The prim a slave's coupler names as its parking stand.
fn stand_of(
    scene: &Scene,
    instances: Option<&usd_bevy::instance::UsdInstances>,
    slave_id: &str,
    coupler: &str,
) -> Option<String> {
    let slave = scene.machine(slave_id)?;
    let stage = instances?.stage(slave.scene_root?)?;
    let link = slave
        .links
        .links
        .iter()
        .find(|l| l.coupling.as_ref().is_some_and(|c| c.name == coupler))?;
    let prim = openusd::sdf::path(&link.prim_path).ok()?;
    crate::controller::read_rel_first(stage, &prim, "gearbox:coupling:stand")
}

/// Hitched, a slave selects its `coupling` variant `hitched` (the stand
/// disappears) and the stand stops colliding; parked reverses both.
fn set_stand(
    scene: &Scene,
    physics: &mut PhysicsWorld,
    overrides: &mut Query<&mut usd_bevy::instance::UsdInstanceOverrides>,
    slave_id: &str,
    stand: &str,
    hitched: bool,
) {
    let Some(slave) = scene.machine(slave_id) else {
        return;
    };
    if let Some(body) = scene.body(slave, stand, physics) {
        let colliders = physics.body(body).map(|b| b.colliders()).unwrap_or_default();
        for handle in colliders {
            if let Some(c) = physics.collider_mut(handle) {
                c.set_enabled(!hitched);
            }
        }
    }
    let Some(root) = slave.scene_root else {
        return;
    };
    let option = if hitched { "hitched" } else { "parked" };
    info!("gearbox-attach: `{slave_id}` stand {stand} {option}");
    if let Ok(mut o) = overrides.get_mut(root) {
        o.variants
            .retain(|(prim, set, _)| !(prim == &slave.prim_path && set == "coupling"));
        o.variants.push((
            slave.prim_path.clone(),
            "coupling".to_string(),
            option.to_string(),
        ));
    }
}

/// Does `candidate_master` already hang, directly or through others, below
/// `slave`? Attaching would then close a loop.
pub(crate) fn would_loop(attachments: &[Attachment], candidate_master: &str, slave: &str) -> bool {
    let mut cur = candidate_master.to_string();
    for _ in 0..64 {
        if cur == slave {
            return true;
        }
        match attachments.iter().find(|a| a.slave_id == cur) {
            Some(a) => cur = a.master_id.clone(),
            None => return false,
        }
    }
    true
}

struct Attached {
    attachment: Attachment,
    event: SceneEvent,
}

fn try_attach(
    master_id: &str,
    req: &AttachRequest,
    scene: &Scene,
    bus: &GearboxBus,
    physics: &mut PhysicsWorld,
    attachments: &[Attachment],
) -> Result<Attached, Status> {
    let slave_id = req.slave();
    if slave_id.is_empty() {
        return Err(Status::err(code::USAGE, "attach needs a `slave` id"));
    }
    if slave_id == master_id {
        return Err(refused("a machine cannot attach to itself"));
    }
    let master_agent = bus
        .machines
        .get(master_id)
        .ok_or_else(|| not_found(format!("no machine `{master_id}`")))?;
    if master_agent.session_id() != req.session {
        return Err(refused(format!(
            "session {} does not hold `{master_id}`",
            req.session
        )));
    }
    let slave_agent = bus
        .machines
        .get(&slave_id)
        .ok_or_else(|| not_found(format!("no machine `{slave_id}`")))?;
    if let Some(already) = slave_agent.attached_to() {
        return Err(refused(format!(
            "`{slave_id}` is already attached to `{already}`"
        )));
    }
    if would_loop(attachments, master_id, &slave_id) {
        return Err(refused(format!(
            "`{master_id}` already hangs below `{slave_id}`; attaching would close a loop"
        )));
    }
    let master = scene
        .machine(master_id)
        .ok_or_else(|| not_found(format!("`{master_id}` has no loaded machine")))?;
    let slave = scene
        .machine(&slave_id)
        .ok_or_else(|| not_found(format!("`{slave_id}` has no loaded machine")))?;

    let hitch_busy = |name: &str| {
        attachments
            .iter()
            .any(|a| a.master_id == master_id && a.hitch == name)
    };
    let coupler_kind_hint = req.coupler().and_then(|c| {
        slave
            .links
            .couplings()
            .find(|(_, k)| k.name == c)
            .map(|(_, k)| k.kind.clone())
    });
    let hitch_link = pick_coupling(
        &master.links,
        CouplingSide::Hitch,
        req.hitch().as_deref(),
        coupler_kind_hint.as_deref(),
        &hitch_busy,
        "hitch",
    )?;
    let hitch = hitch_link.coupling.as_ref().expect("coupling link");
    if hitch_busy(&hitch.name) {
        return Err(Status::with(
            code::BUSY,
            &[("message", "hitch is occupied"), ("hitch", &hitch.name)],
        ));
    }
    let coupler_link = pick_coupling(
        &slave.links,
        CouplingSide::Coupler,
        req.coupler().as_deref(),
        Some(&hitch.kind),
        &|_| false,
        "coupler",
    )?;
    let coupler = coupler_link.coupling.as_ref().expect("coupling link");
    if coupler.kind != hitch.kind {
        return Err(refused(format!(
            "hitch `{}` is {} but coupler `{}` is {}",
            hitch.name, hitch.kind, coupler.name, coupler.kind
        )));
    }

    let hitch_body_link = body_link(&master.links, hitch_link)
        .ok_or_else(|| refused(format!("hitch `{}` rides on no rigid body", hitch.name)))?;
    let coupler_body_link = body_link(&slave.links, coupler_link)
        .ok_or_else(|| refused(format!("coupler `{}` rides on no rigid body", coupler.name)))?;
    let hitch_body = scene
        .body(
            master,
            hitch_body_link.body_prim.as_deref().unwrap_or_default(),
            physics,
        )
        .ok_or_else(|| refused("hitch body has no physics yet"))?;
    let coupler_body = scene
        .body(
            slave,
            coupler_body_link.body_prim.as_deref().unwrap_or_default(),
            physics,
        )
        .ok_or_else(|| refused("coupler body has no physics yet"))?;
    let hitch_world = scene
        .frame(master, &hitch_link.prim_path)
        .ok_or_else(|| refused("hitch prim has no transform yet"))?;
    let coupler_world = scene
        .frame(slave, &coupler_link.prim_path)
        .ok_or_else(|| refused("coupler prim has no transform yet"))?;
    let hitch_body_world = Frame::from_pose(
        &physics
            .body(hitch_body)
            .ok_or_else(|| refused("hitch body vanished"))?
            .position(),
    );
    let coupler_body_world = Frame::from_pose(
        &physics
            .body(coupler_body)
            .ok_or_else(|| refused("coupler body vanished"))?
            .position(),
    );

    let hitch_scene_body = scene
        .frame(
            master,
            hitch_body_link.body_prim.as_deref().unwrap_or_default(),
        )
        .ok_or_else(|| refused("hitch body transform is unavailable"))?;
    let coupler_scene_body = scene
        .frame(
            slave,
            coupler_body_link.body_prim.as_deref().unwrap_or_default(),
        )
        .ok_or_else(|| refused("coupler body transform is unavailable"))?;
    let hitch_world = hitch_body_world.then(&hitch_scene_body.inverse().then(&hitch_world));
    let coupler_world = coupler_body_world.then(&coupler_scene_body.inverse().then(&coupler_world));

    // The coupling frames are whole frames: the coupler frame is brought
    // onto the hitch frame.
    let target = hitch_world;
    let frame1 = hitch_body_world.inverse().then(&hitch_world);
    let frame2 = coupler_body_world.inverse().then(&coupler_world);

    let slave_bodies = scene.bodies(slave, physics);
    if req.teleport != 0 {
        let delta = target.then(&coupler_world.inverse());
        let poses: Vec<_> = slave_bodies.iter().filter_map(|handle| {
            physics.body(*handle).map(|body| {
                let cur = Frame::from_pose(&body.position());
                let moved = delta.then(&cur);
                (*handle, moved.pose())
            })
        }).collect();
        physics.set_body_poses(&poses, true).map_err(refused)?;
        let wheels: Vec<BodyId> = slave
            .links
            .links
            .iter()
            .filter(|l| l.role == crate::links::LinkRole::Wheel)
            .filter_map(|l| l.body_prim.as_deref())
            .filter_map(|p| scene.body(slave, p, physics))
            .collect();
        lift_tyres_out_of_terrain(
            &mut *physics,
            &slave_bodies,
            &wheels,
            target.translation,
            target.rotation * DVec3::X,
        ).map_err(refused)?;
    } else {
        let gap = (coupler_world.translation - target.translation).length();
        let turn = coupler_world.rotation.angle_between(target.rotation);
        if gap > SNAP_DISTANCE_M || turn > SNAP_ANGLE_RAD {
            return Err(refused(format!(
                "coupler is {gap:.2} m and {:.0}° from the hitch; move closer or pass teleport",
                turn.to_degrees()
            )));
        }
    }

    let slave_mass_kg: f64 = slave_bodies
        .iter()
        .filter_map(|h| physics.body(*h))
        .map(|b| b.mass())
        .sum();
    // A three-point implement hangs on the lower-link pins; the top link
    // runs from the master's top-link pin to the implement's upper point.
    let top_pins = match (hitch.top_link.as_deref(), coupler.top_link.as_deref()) {
        (Some(end), Some(mast)) if hitch.kind == "three_point_mounted" => {
            scene.pin(master, end, physics).zip(scene.pin(slave, mast, physics))
        }
        _ => None,
    };
    let (handle, top_link) = join_hitch(
        physics,
        &hitch.kind,
        (hitch_body, frame1.pose()),
        (coupler_body, frame2.pose()),
        top_pins,
    )
    .ok_or_else(|| refused("the hitch or the coupler has no physics body"))?;
    if top_pins.is_some() && top_link.is_none() {
        warn!(
            "gearbox-attach: `{master_id}` top link cannot reach `{slave_id}`'s upper point; the implement rides on the lower links"
        );
    }
    let master_bodies = scene.bodies(master, physics);
    set_cross_collisions(physics, &master_bodies, &slave_bodies, false);

    let mut denied: Vec<String> = slave
        .controllers
        .iter()
        .flat_map(|c| c.requests.iter())
        .filter(|r| !master.grants.contains(*r))
        .cloned()
        .collect();
    denied.sort();
    denied.dedup();
    if !denied.is_empty() {
        warn!(
            "gearbox-attach: `{master_id}` does not grant `{slave_id}` these requests: {}",
            denied.join(", ")
        );
    }
    let event = SceneEvent::new(event_kind::ATTACHED, &slave_id)
        .with_prop("master", master_id)
        .with_prop("slave", &slave_id)
        .with_prop("hitch", &hitch.name)
        .with_prop("coupler", &coupler.name)
        .with_prop("type", &hitch.kind)
        .with_prop("denied", &denied.join(","));
    Ok(Attached {
        attachment: Attachment {
            master_id: master_id.to_string(),
            slave_id,
            hitch: hitch.name.clone(),
            hitch_link: hitch_link.name.clone(),
            coupler: coupler.name.clone(),
            kind: hitch.kind.clone(),
            joint: handle,
            top_link,
            slave_mass_kg,
            controlled: !slave.controllers.is_empty(),
            denied,
            stand: None,
        },
        event,
    })
}

/// The master's composite: attachments depth-first and every slave's links
/// re-parented under the hitch link, names prefixed with the slave path.
fn composite(
    master_id: &str,
    attachments: &[Attachment],
    scene: &Scene,
) -> (Vec<ToolDesc>, Vec<LinkDesc>) {
    let mut tools = Vec::new();
    let mut links = Vec::new();
    fn walk(
        owner: &str,
        prefix: &str,
        depth: u32,
        attachments: &[Attachment],
        scene: &Scene,
        tools: &mut Vec<ToolDesc>,
        links: &mut Vec<LinkDesc>,
    ) {
        if depth > 16 {
            return;
        }
        for a in attachments.iter().filter(|a| a.master_id == owner) {
            tools.push(ToolDesc {
                slave: a.slave_id.clone(),
                hitch: a.hitch.clone(),
                coupler: a.coupler.clone(),
                kind: a.kind.clone(),
                controlled: a.controlled,
                depth,
                denied: a.denied.join(","),
            });
            let slave_prefix = format!("{prefix}{}/", a.slave_id);
            let hitch_parent = format!("{prefix}{}", a.hitch_link);
            if let Some(slave) = scene.machine(&a.slave_id) {
                for mut l in link_descs(&slave.links) {
                    l.parent = Some(match &l.parent {
                        None => hitch_parent.clone(),
                        Some(p) => format!("{slave_prefix}{p}"),
                    });
                    if l.role == "base" {
                        l.role = "link".to_string();
                    }
                    l.name = format!("{slave_prefix}{}", l.name);
                    links.push(l);
                }
            }
            walk(
                &a.slave_id,
                &slave_prefix,
                depth + 1,
                attachments,
                scene,
                tools,
                links,
            );
        }
    }
    walk(master_id, "", 0, attachments, scene, &mut tools, &mut links);
    (tools, links)
}

fn refresh_masters(bus: &mut GearboxBus, attachments: &[Attachment], scene: &Scene) {
    let masters: Vec<String> = bus.machines.keys().cloned().collect();
    for machine_id in masters {
        let (tools, links) = composite(&machine_id, attachments, scene);
        if let Some(agent) = bus.machines.get_mut(&machine_id) {
            agent.set_tools(tools, links);
        }
    }
}

/// Collect every rigid body belonging to `root_id` and any machines attached
/// above or below it (e.g. a front-loader fork + its parent tractor).
fn connected_machine_bodies(
    root_id: &str,
    attachments: &[Attachment],
    scene: &Scene,
    physics: &PhysicsWorld,
) -> Vec<BodyId> {
    let mut visited = std::collections::HashSet::new();
    let mut queue = std::collections::VecDeque::new();
    visited.insert(root_id.to_string());
    queue.push_back(root_id.to_string());
    let mut bodies = Vec::new();
    while let Some(id) = queue.pop_front() {
        if let Some(m) = scene.machine(&id) {
            bodies.extend(scene.bodies(m, physics));
        }
        for a in attachments {
            if a.master_id == id && visited.insert(a.slave_id.clone()) {
                queue.push_back(a.slave_id.clone());
            } else if a.slave_id == id && visited.insert(a.master_id.clone()) {
                queue.push_back(a.master_id.clone());
            }
        }
    }
    bodies.sort_by_key(|b| b.0);
    bodies.dedup();
    bodies
}

/// Physically join a static USD prop body onto a machine's hitch body via a
/// rigid `JointKind::Fixed` joint. When `teleport` is true, the prop's geometric
/// center (`local_center` in Bevy Y-up body coordinates) is aligned directly
/// onto `hitch_world` (USD Z-up coupling frame).
fn join_prop_to_hitch(
    physics: &mut PhysicsWorld,
    hitch_body: BodyId,
    hitch_world: Frame,
    prop_body: BodyId,
    local_center: DVec3,
    teleport: bool,
) -> Result<HitchJoint, Status> {
    let hitch_body_world = Frame::from_pose(
        &physics
            .body(hitch_body)
            .ok_or_else(|| refused("hitch body vanished"))?
            .position(),
    );
    let prop_world_before = Frame::from_pose(
        &physics
            .body(prop_body)
            .ok_or_else(|| refused("prop body vanished"))?
            .position(),
    );
    if !teleport {
        let prop_center_world =
            prop_world_before.translation + prop_world_before.rotation * local_center;
        let gap = (prop_center_world - hitch_world.translation).length();
        if gap > COUPLING_REACH_M {
            return Err(refused(format!(
                "prop is {gap:.2} m from the hitch (reach {COUPLING_REACH_M:.1} m); move closer or pass teleport"
            )));
        }
    }
    if let Some(body) = physics.body_mut(prop_body) {
        body.set_kind(BodyKind::Dynamic, true);
        body.set_linvel(DVec3::ZERO, true);
        body.set_angvel(DVec3::ZERO, true);
    }
    let frame2 = if teleport {
        // USD coupling frames are Z-up; loaded prop root bodies are Bevy Y-up.
        // Rotating by +pi/2 about X maps USD +Z (up) onto Bevy +Y (up).
        let usd_to_bevy_up = DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let target_rot = hitch_world.rotation * usd_to_bevy_up;
        let target_pos = hitch_world.translation - target_rot * local_center;
        let target_pose = Pose::new(target_pos, target_rot);
        physics
            .set_body_poses(&[(prop_body, target_pose)], true)
            .map_err(refused)?;
        Frame::from_pose(&target_pose).inverse().then(&hitch_world)
    } else {
        prop_world_before.inverse().then(&hitch_world)
    };
    let frame1 = hitch_body_world.inverse().then(&hitch_world);
    let mut desc = JointDesc::new(JointKind::Fixed, frame1.pose(), frame2.pose());
    desc.softness = Some((30.0, 1.0));
    Ok(insert_hitch_joint(physics, hitch_body, prop_body, desc))
}

struct AttachedPropOutcome {
    attachment: PropAttachment,
    event: SceneEvent,
}

fn try_attach_prop(
    master_id: &str,
    req: &AttachRequest,
    scene: &Scene,
    bus: &GearboxBus,
    physics: &mut PhysicsWorld,
    attachments: &[Attachment],
    prop_attachments: &[PropAttachment],
    prop_entity: Entity,
    prop: &crate::world::StaticUsdPhysicsProp,
) -> Result<AttachedPropOutcome, Status> {
    let prop_id = req.slave();
    let master_agent = bus
        .machines
        .get(master_id)
        .ok_or_else(|| not_found(format!("no machine `{master_id}`")))?;
    if master_agent.session_id() != req.session {
        return Err(refused(format!(
            "session {} does not hold `{master_id}`",
            req.session
        )));
    }
    if let Some(existing) = prop_attachments.iter().find(|p| p.prop_id == prop_id) {
        return Err(refused(format!(
            "prop `{prop_id}` is already attached to `{}`",
            existing.master_id
        )));
    }
    let master = scene
        .machine(master_id)
        .ok_or_else(|| not_found(format!("`{master_id}` has no loaded machine")))?;
    let hitch_busy = |name: &str| {
        attachments
            .iter()
            .any(|a| a.master_id == master_id && a.hitch == name)
            || prop_attachments
                .iter()
                .any(|p| p.master_id == master_id && p.hitch == name)
    };
    let hitch_link = pick_coupling(
        &master.links,
        CouplingSide::Hitch,
        req.hitch().as_deref(),
        None,
        &hitch_busy,
        "hitch",
    )?;
    let hitch = hitch_link.coupling.as_ref().expect("coupling link");
    if hitch_busy(&hitch.name) {
        return Err(Status::with(
            code::BUSY,
            &[("message", "hitch is occupied"), ("hitch", &hitch.name)],
        ));
    }
    let hitch_body_link = body_link(&master.links, hitch_link)
        .ok_or_else(|| refused(format!("hitch `{}` rides on no rigid body", hitch.name)))?;
    let hitch_body = scene
        .body(
            master,
            hitch_body_link.body_prim.as_deref().unwrap_or_default(),
            physics,
        )
        .ok_or_else(|| refused("hitch body has no physics yet"))?;
    let hitch_world_scene = scene
        .frame(master, &hitch_link.prim_path)
        .ok_or_else(|| refused("hitch prim has no transform yet"))?;
    let hitch_body_world = Frame::from_pose(
        &physics
            .body(hitch_body)
            .ok_or_else(|| refused("hitch body vanished"))?
            .position(),
    );
    let hitch_scene_body = scene
        .frame(
            master,
            hitch_body_link.body_prim.as_deref().unwrap_or_default(),
        )
        .ok_or_else(|| refused("hitch body transform is unavailable"))?;
    let hitch_world = hitch_body_world.then(&hitch_scene_body.inverse().then(&hitch_world_scene));

    let local_center = DVec3::new(
        prop.local_center.x as f64,
        prop.local_center.y as f64,
        prop.local_center.z as f64,
    );
    let joint = join_prop_to_hitch(
        physics,
        hitch_body,
        hitch_world,
        prop.body,
        local_center,
        req.teleport != 0,
    )?;
    let master_bodies = connected_machine_bodies(master_id, attachments, scene, physics);
    set_cross_collisions(physics, &master_bodies, &[prop.body], false);

    let event = SceneEvent::new(event_kind::ATTACHED, &prop_id)
        .with_prop("master", master_id)
        .with_prop("slave", &prop_id)
        .with_prop("hitch", &hitch.name)
        .with_prop("kind", "prop");
    Ok(AttachedPropOutcome {
        attachment: PropAttachment {
            master_id: master_id.to_string(),
            prop_id,
            prop_entity,
            prop_body: prop.body,
            hitch_body,
            master_bodies,
            hitch: hitch.name.clone(),
            joint,
        },
        event,
    })
}

pub(crate) fn serve_attachments(
    inventory: Res<ControllerInventory>,
    keys: Res<MachineAgentKeys>,
    bus: Option<ResMut<GearboxBus>>,
    mut attachments: ResMut<Attachments>,
    mut prop_attachments: ResMut<PropAttachments>,
    mut prop_query: Query<(Entity, &Name, &mut crate::world::StaticUsdPhysicsProp)>,
    mut published_poses: ResMut<crate::world::PublishedUsdPoses>,
    mut commands: Commands,
    mut physics: ResMut<PhysicsWorld>,
    mut pending_static: ResMut<PendingStaticAttachments>,
    index: Res<PrimIndex>,
    parents: Query<&'static ChildOf>,
    transforms: Query<&'static GlobalTransform>,
    instances: Option<NonSend<usd_bevy::instance::UsdInstances>>,
    mut overrides: Query<&mut usd_bevy::instance::UsdInstanceOverrides>,
    mut local: ResMut<LocalAttachments>,
) {
    let Some(mut bus) = bus else { return };
    let scene = Scene {
        inventory: &inventory,
        keys: &keys,
        index: &index,
        parents: &parents,
        transforms: &transforms,
    };

    // Machines that left the scene take their attachments with them.
    let before = attachments.0.len();
    let mut dropped = Vec::new();
    attachments.0.retain(|a| {
        let alive =
            bus.machines.contains_key(&a.master_id) && bus.machines.contains_key(&a.slave_id);
        if !alive {
            dropped.push(a.clone());
        }
        alive
    });
    for a in dropped {
        remove_hitch_joints(physics.as_mut(), &a);
        if let Some(slave) = bus.machines.get_mut(&a.slave_id) {
            slave.set_attached_to(None);
        }
    }
    if attachments.0.len() != before {
        let physics = physics.as_mut();
        let backend = &physics.backend;
        physics
            .attachment_filtered_pairs
            .retain(|(a, b)| backend.contains_body(*a) && backend.contains_body(*b));
    }
    let mut changed = attachments.0.len() != before;

    // Clean up prop attachments whose master or prop body left the scene.
    let mut dropped_props = Vec::new();
    prop_attachments.active.retain(|pa| {
        let alive =
            bus.machines.contains_key(&pa.master_id) && physics.body(pa.prop_body).is_some();
        if !alive {
            dropped_props.push(pa.clone());
        }
        alive
    });
    for pa in dropped_props {
        physics.remove_joint(pa.joint);
        set_cross_collisions(physics.as_mut(), &pa.master_bodies, &[pa.prop_body], true);
        if prop_query.get(pa.prop_entity).is_ok() {
            commands
                .entity(pa.prop_entity)
                .remove::<crate::world::AttachedProp>();
        }
    }

    // Re-enable cross-collisions for recently detached props once the hitch
    // pulls clear (or the grace window expires).
    let mut reenable_grace = Vec::new();
    prop_attachments.grace.retain_mut(|g| {
        g.remaining_frames = g.remaining_frames.saturating_sub(1);
        let clear = match (physics.body(g.hitch_body), physics.body(g.prop_body)) {
            (Some(hb), Some(pb)) => {
                (hb.position().translation - pb.position().translation).length()
                    >= DETACHED_PROP_CLEAR_DISTANCE_M
            }
            _ => true,
        };
        if clear || g.remaining_frames == 0 {
            reenable_grace.push((g.master_bodies.clone(), g.prop_body));
            false
        } else {
            true
        }
    });
    for (master_bodies, prop_body) in reenable_grace {
        set_cross_collisions(physics.as_mut(), &master_bodies, &[prop_body], true);
    }

    let mut attach_reqs: Vec<(String, AttachRequest, Reply)> = Vec::new();
    let mut detach_reqs: Vec<(String, DetachRequest, Reply)> = Vec::new();
    for (machine_id, agent) in bus.machines.iter_mut() {
        for (req, token) in agent.pending_attach.drain(..) {
            attach_reqs.push((machine_id.clone(), req, Reply::Remote(token)));
        }
        for (req, token) in agent.pending_detach.drain(..) {
            detach_reqs.push((machine_id.clone(), req, Reply::Remote(token)));
        }
    }

    for action in std::mem::take(&mut local.pending) {
        let (master, slave) = match &action {
            LocalAttachmentAction::Connect { master, slave, .. }
            | LocalAttachmentAction::Disconnect { master, slave } => (master, slave),
        };
        let safe = [master, slave].into_iter().all(|machine_id| {
            let Some(agent) = bus.machines.get(machine_id) else {
                return false;
            };
            let Some(machine) = scene.machine(machine_id) else {
                return false;
            };
            let Some(body) = machine
                .body
                .as_deref()
                .and_then(|p| scene.body(machine, p, &physics))
                .and_then(|h| physics.body(h))
            else {
                return false;
            };
            agent.session_id() == 0 && body.linvel().length() < 0.3 && body.angvel().length() < 0.2
        });
        if !safe {
            local.feedback = Some((
                false,
                "Stop both machines and release external control first.".into(),
            ));
            continue;
        }
        match action {
            LocalAttachmentAction::Connect {
                master,
                slave,
                hitch,
                coupler,
            } => {
                attach_reqs.push((
                    master,
                    AttachRequest::new(0, &slave)
                        .with_hitch(&hitch)
                        .with_coupler(&coupler),
                    Reply::Local,
                ));
            }
            LocalAttachmentAction::Disconnect { master, slave } => {
                detach_reqs.push((master, DetachRequest::new(0, &slave), Reply::Local));
            }
        }
    }

    // World-layer attachments join once both machines have agents.
    let mut still_pending = Vec::new();
    for mut sa in pending_static.0.drain(..) {
        let owner = |prim: &str| {
            inventory
                .machines
                .iter()
                .filter(|m| m.scene_root == Some(sa.scene_root))
                .find(|m| prim == m.prim_path || prim.starts_with(&format!("{}/", m.prim_path)))
        };
        let ns_of = |m: &MachineInstanceSpec| {
            keys.0
                .iter()
                .find(|(_, k)| Some(k.scene_root) == m.scene_root && k.machine_id == m.id)
                .map(|(machine_id, _)| machine_id.clone())
        };
        let ready = match (owner(&sa.hitch_prim), owner(&sa.coupler_prim)) {
            (Some(master), Some(slave)) => match (ns_of(master), ns_of(slave)) {
                (Some(master_id), Some(slave_id))
                    if bus.machines.contains_key(&master_id)
                        && bus.machines.contains_key(&slave_id) =>
                {
                    let hitch = master
                        .links
                        .by_prim(&sa.hitch_prim)
                        .and_then(|l| l.coupling.as_ref())
                        .map(|c| c.name.clone());
                    let coupler = slave
                        .links
                        .by_prim(&sa.coupler_prim)
                        .and_then(|l| l.coupling.as_ref())
                        .map(|c| c.name.clone());
                    match (hitch, coupler) {
                        (Some(h), Some(c)) => {
                            let req = AttachRequest::new(0, &slave_id)
                                .with_hitch(&h)
                                .with_coupler(&c)
                                .teleporting();
                            attach_reqs.push((master_id, req, Reply::Static));
                            true
                        }
                        _ => {
                            warn!(
                                "gearbox-attach: static attachment {} -> {} names prims that are not couplings",
                                sa.hitch_prim, sa.coupler_prim
                            );
                            true
                        }
                    }
                }
                _ => false,
            },
            _ => false,
        };
        if !ready {
            sa.frames_waited += 1;
            if sa.frames_waited > STATIC_ATTACH_MAX_FRAMES {
                warn!(
                    "gearbox-attach: static attachment {} -> {} never found both machines",
                    sa.hitch_prim, sa.coupler_prim
                );
            } else {
                still_pending.push(sa);
            }
        }
    }
    pending_static.0 = still_pending;

    for (master_id, req, token) in attach_reqs {
        let slave_id = req.slave();
        let prop_match = if !bus.machines.contains_key(&slave_id) && !slave_id.is_empty() {
            prop_query
                .iter()
                .find(|(_, name, _)| crate::world::parse_loaded_usd_id(name.as_str()) == Some(slave_id.as_str()))
                .map(|(entity, _, prop)| (entity, *prop))
        } else {
            None
        };
        let status = if let Some((prop_entity, prop_copy)) = prop_match {
            match try_attach_prop(
                &master_id,
                &req,
                &scene,
                &bus,
                &mut physics,
                &attachments.0,
                &prop_attachments.active,
                prop_entity,
                &prop_copy,
            ) {
                Ok(done) => {
                    // Cancel any pending detach grace on this prop.
                    prop_attachments
                        .grace
                        .retain(|g| g.prop_body != done.attachment.prop_body);
                    commands
                        .entity(prop_entity)
                        .insert(crate::world::AttachedProp);
                    info!(
                        "gearbox-attach: prop `{}` on `{master_id}` via {}",
                        done.attachment.prop_id, done.attachment.hitch
                    );
                    let pid = done.attachment.prop_id.clone();
                    prop_attachments.active.push(done.attachment);
                    bus.publish_event(done.event);
                    Status::ok_with(&gearbox_api::Props::from_pairs(&[
                        ("slave", pid.as_str()),
                        ("kind", "prop"),
                    ]))
                }
                Err(status) => {
                    warn!(
                        "gearbox-attach: `{master_id}` refused prop attach of `{slave_id}`: {}",
                        status.message()
                    );
                    status
                }
            }
        } else {
            let outcome = try_attach(&master_id, &req, &scene, &bus, &mut physics, &attachments.0);
            match outcome {
                Ok(mut done) => {
                    let slave_id = done.attachment.slave_id.clone();
                    done.attachment.stand = stand_of(
                        &scene,
                        instances.as_deref(),
                        &slave_id,
                        &done.attachment.coupler,
                    );
                    if let Some(stand) = done.attachment.stand.clone() {
                        set_stand(
                            &scene,
                            physics.as_mut(),
                            &mut overrides,
                            &slave_id,
                            &stand,
                            true,
                        );
                    }
                    info!(
                        "gearbox-attach: `{slave_id}` on `{master_id}` via {} / {} ({})",
                        done.attachment.hitch, done.attachment.coupler, done.attachment.kind
                    );
                    attachments.0.push(done.attachment);
                    if let Some(slave) = bus.machines.get_mut(&slave_id) {
                        slave.set_attached_to(Some(master_id.clone()));
                    }
                    bus.publish_event(done.event);
                    changed = true;
                    Status::ok_with(&gearbox_api::Props::from_pairs(&[(
                        "slave",
                        slave_id.as_str(),
                    )]))
                }
                Err(status) => {
                    warn!(
                        "gearbox-attach: `{master_id}` refused attach of `{}`: {}",
                        req.slave(),
                        status.message()
                    );
                    status
                }
            }
        };
        match token {
            Reply::Remote(token) => {
                if let Some(agent) = bus.machines.get_mut(&master_id) {
                    agent.respond_attach(token, &status);
                }
            }
            Reply::Local => {
                local.feedback = Some((
                    status.is_ok(),
                    if status.is_ok() {
                        format!("{} connected to {master_id}", req.slave())
                    } else {
                        status.message()
                    },
                ))
            }
            Reply::Static => {}
        }
    }

    for (master_id, req, token) in detach_reqs {
        let slave_id = req.slave();
        let status = match bus.machines.get(&master_id) {
            Some(agent) if agent.session_id() != req.session => refused(format!(
                "session {} does not hold `{master_id}`",
                req.session
            )),
            _ => match attachments
                .0
                .iter()
                .position(|a| a.master_id == master_id && a.slave_id == slave_id)
            {
                None => match prop_attachments
                    .active
                    .iter()
                    .position(|p| p.master_id == master_id && p.prop_id == slave_id)
                {
                    None => not_found(format!("`{slave_id}` is not attached to `{master_id}`")),
                    Some(pi) => {
                        let pa = prop_attachments.active.remove(pi);
                        physics.remove_joint(pa.joint);
                        if let Some(body) = physics.body_mut(pa.prop_body) {
                            body.set_kind(BodyKind::Dynamic, true);
                            body.set_linvel(DVec3::ZERO, true);
                            body.set_angvel(DVec3::ZERO, true);
                        }
                        if let Ok((_, _, mut prop)) = prop_query.get_mut(pa.prop_entity) {
                            prop.frames_alive = 0;
                        }
                        commands
                            .entity(pa.prop_entity)
                            .remove::<crate::world::AttachedProp>();
                        published_poses.published.remove(&pa.prop_entity);
                        prop_attachments.grace.push(DetachedPropGrace {
                            hitch_body: pa.hitch_body,
                            prop_body: pa.prop_body,
                            master_bodies: pa.master_bodies,
                            remaining_frames: DETACHED_PROP_GRACE_FRAMES,
                        });
                        info!(
                            "gearbox-attach: prop `{slave_id}` detached from `{master_id}`"
                        );
                        bus.publish_event(
                            SceneEvent::new(event_kind::DETACHED, &slave_id)
                                .with_prop("master", &master_id)
                                .with_prop("slave", &slave_id)
                                .with_prop("hitch", &pa.hitch)
                                .with_prop("kind", "prop"),
                        );
                        Status::ok()
                    }
                },
                Some(i) => {
                    let a = attachments.0.remove(i);
                    remove_hitch_joints(physics.as_mut(), &a);
                    if let (Some(m), Some(s)) =
                        (scene.machine(&master_id), scene.machine(&slave_id))
                    {
                        let (mb, sb) = (scene.bodies(m, &physics), scene.bodies(s, &physics));
                        set_cross_collisions(physics.as_mut(), &mb, &sb, true);
                    }
                    if let Some(stand) = a.stand.as_deref() {
                        if let Some(slave) = scene.machine(&slave_id)
                            && let Some(body) = scene.body(slave, stand, &physics)
                        {
                            let bodies = scene.bodies(slave, &physics);
                            if let Err(error) = stand_out_of_terrain(physics.as_mut(), &bodies, body) {
                                warn!("gearbox-attach: `{slave_id}` stand not lifted out of the ground: {error}");
                            }
                        }
                        set_stand(
                            &scene,
                            physics.as_mut(),
                            &mut overrides,
                            &slave_id,
                            stand,
                            false,
                        );
                    }
                    if let Some(slave) = bus.machines.get_mut(&slave_id) {
                        slave.set_attached_to(None);
                    }
                    info!("gearbox-attach: `{slave_id}` detached from `{master_id}`");
                    bus.publish_event(
                        SceneEvent::new(event_kind::DETACHED, &slave_id)
                            .with_prop("master", &master_id)
                            .with_prop("slave", &slave_id)
                            .with_prop("hitch", &a.hitch)
                            .with_prop("coupler", &a.coupler),
                    );
                    changed = true;
                    Status::ok()
                }
            },
        };
        match token {
            Reply::Remote(token) => {
                if let Some(agent) = bus.machines.get_mut(&master_id) {
                    agent.respond_detach(token, &status);
                }
            }
            Reply::Local => {
                local.feedback = Some((
                    status.is_ok(),
                    if status.is_ok() {
                        format!("{slave_id} disconnected")
                    } else {
                        status.message()
                    },
                ))
            }
            Reply::Static => {}
        }
    }

    if changed {
        refresh_masters(&mut bus, &attachments.0, &scene);
    }

    // Commands aimed at a slave through its master land in the slave's queue.
    let masters: Vec<String> = bus.machines.keys().cloned().collect();
    for machine_id in masters {
        let routed: Vec<(String, gearbox_api::ControllerCommand)> = {
            let Some(agent) = bus.machines.get_mut(&machine_id) else {
                continue;
            };
            let mut keep = Vec::new();
            let mut routed = Vec::new();
            for cmd in agent.commands.drain(..) {
                match cmd.props().get("tool") {
                    Some(tool) => routed.push((tool, cmd)),
                    None => keep.push(cmd),
                }
            }
            agent.commands = keep;
            routed
        };
        for (tool, cmd) in routed {
            let leaf = tool.rsplit('/').next().unwrap_or(&tool).to_string();
            let reachable = attachments.0.iter().any(|a| a.slave_id == leaf);
            if let (true, Some(slave)) = (reachable, bus.machines.get_mut(&leaf)) {
                // The slave sees the command as its own; the route is spent.
                let mut props = gearbox_api::Props::new();
                for (k, v) in cmd.props().iter() {
                    if k != "tool" {
                        props.set(&k, &v);
                    }
                }
                slave.commands.push(gearbox_api::ControllerCommand {
                    props: props.into_bytes(),
                    ..cmd
                });
            } else {
                warn!("gearbox-attach: `{machine_id}` has no attached tool `{tool}`; command dropped");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::backend::{BodyDesc, ColliderDesc, MotorDesc, MotorModel, MotorTarget, Shape};

    fn hold(axis: JointAxis) -> MotorDesc {
        MotorDesc {
            axis,
            target: Some(MotorTarget::Position { target: 0.0, stiffness: 1e5, damping: 1e3 }),
            max_force: Some(1e5),
            model: Some(MotorModel::Force),
        }
    }

    fn hitched(mast: f64) -> (PhysicsWorld, [BodyId; 3], JointId, Option<JointId>) {
        hitched_from(mast, DVec3::ZERO)
    }

    /// A hydraulic top link on a post in zero gravity: a barrel on a held
    /// pitch hinge about X, a rod sliding ±0.1 m along Y with its pin 1 m
    /// from the hinge, and a free implement on a lower pin 0.5 m below that
    /// pin, its mast `mast` above the implement's origin at the top pin,
    /// parked `parked` away from where the hitch draws it.
    fn hitched_from(mast: f64, parked: DVec3) -> (PhysicsWorld, [BodyId; 3], JointId, Option<JointId>) {
        let mut world = PhysicsWorld::default();
        world.set_gravity(DVec3::ZERO);
        let mut body = |desc: BodyDesc, at: DVec3| {
            let id = world.insert_body(desc.pose(Pose::from_translation(at)));
            world.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.05 }).density(1000.0).parent(id)).unwrap();
            id
        };
        let (post, barrel, rod) = (body(BodyDesc::fixed(), DVec3::ZERO), body(BodyDesc::dynamic(), DVec3::ZERO), body(BodyDesc::dynamic(), DVec3::ZERO));
        let implement = body(BodyDesc::dynamic(), DVec3::Y + parked);
        let mut hinge = JointDesc::new(JointKind::Revolute { axis: DVec3::X }, Pose::IDENTITY, Pose::IDENTITY);
        hinge.limits = vec![(JointAxis::AngX, [-0.5, 0.5])];
        hinge.motors.push(hold(JointAxis::AngX));
        world.backend.insert_joint(Some(post), barrel, hinge).unwrap();
        let mut slide = JointDesc::new(JointKind::Prismatic { axis: DVec3::Y }, Pose::IDENTITY, Pose::IDENTITY);
        slide.limits = vec![(JointAxis::LinX, [-0.1, 0.1])];
        slide.motors.push(hold(JointAxis::LinX));
        let slide = world.backend.insert_joint(Some(barrel), rod, slide).unwrap();
        let (_, top) = join_hitch(
            &mut world,
            "three_point_mounted",
            (post, Pose::from_translation(DVec3::new(0.0, 1.0, -0.5))),
            (implement, Pose::from_translation(DVec3::new(0.0, 0.0, -0.5))),
            Some(((rod, DVec3::Y), (implement, DVec3::new(0.0, 0.0, mast)))),
        )
        .unwrap();
        (world, [barrel, rod, implement], slide, top)
    }

    /// The rod carries the top link and lengthens it, and the implement
    /// pitches back.
    #[test]
    fn a_sliding_top_link_rod_carries_the_pin() {
        let (mut world, [_, rod, implement], slide, top) = hitched(0.0);
        let top = top.unwrap();
        assert_eq!(world.joint_bodies(top), Some((Some(rod), implement)));
        world.joint_mut(slide, true).unwrap().set_motor_position(JointAxis::LinX, 0.1, 1e5, 1e3);
        for _ in 0..480 {
            world.step();
        }
        let rod_pose = world.body(rod).unwrap().position();
        let pin = rod_pose.translation + rod_pose.rotation * world.joint(top).unwrap().frame1().translation;
        assert!((pin.length() - 1.1).abs() < 1e-2, "{pin}");
        let pitch = world.body(implement).unwrap().position().rotation.to_euler(glam::EulerRot::XYZ).0;
        assert!(pitch < -0.05, "{pitch}");
    }

    /// A mast 2 m above the top link's reach leaves the top link off.
    #[test]
    fn a_top_link_that_cannot_reach_the_mast_is_left_off() {
        assert!(hitched(0.0).3.is_some());
        assert!(hitched(2.0).3.is_none());
    }

    /// An implement parked short of the hitch is reached where the hitch
    /// draws it, not where it stands.
    #[test]
    fn a_top_link_reaches_an_implement_parked_short_of_the_hitch() {
        assert!(hitched_from(0.0, DVec3::new(0.0, 0.3, 0.15)).3.is_some());
        assert!(hitched_from(2.0, DVec3::new(0.0, 0.3, 0.15)).3.is_none());
    }

    /// A stand left under the ground comes up onto it, and the rest of the
    /// slave with it.
    #[test]
    fn an_unhitched_stand_is_lifted_onto_the_ground() {
        let mut world = PhysicsWorld::default();
        let mut body = |at: f64| {
            let id = world.insert_body(BodyDesc::dynamic().pose(Pose::from_translation(DVec3::new(0.0, at, 0.0))));
            world.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.05 }).density(1000.0).parent(id)).unwrap();
            id
        };
        let (stand, chassis) = (body(-0.3), body(0.5));
        stand_out_of_terrain(&mut world, &[stand, chassis], stand).unwrap();
        let ground = crate::globe::ground_height_at_physics(0.0, 0.0);
        let lifted = world.body(stand).unwrap().position().translation.y;
        assert!((lifted - 0.05 - 0.01 - ground).abs() < 1e-6, "{lifted}");
        assert!((world.body(chassis).unwrap().position().translation.y - (lifted + 0.8)).abs() < 1e-6);
    }

    /// A static USD prop can be grasped onto a hitch via a rigid Fixed joint,
    /// lifted cleanly with the hitch, and detached to fall under gravity.
    #[test]
    fn prop_attaches_carries_and_detaches_under_gravity() {
        let mut world = PhysicsWorld::default();
        let hitch_body = world.insert_body(
            BodyDesc::fixed().pose(Pose::from_translation(DVec3::new(0.0, 2.0, 0.0))),
        );
        let prop_body = world.insert_body(
            BodyDesc::fixed().pose(Pose::from_translation(DVec3::new(5.0, 0.0, 0.0))),
        );
        world
            .insert_collider(
                ColliderDesc::new(Shape::Ball { radius: 0.5 })
                    .density(80.0)
                    .parent(prop_body),
            )
            .unwrap();
        let hitch_world = Frame {
            translation: DVec3::new(0.0, 2.0, 0.0),
            rotation: DQuat::from_rotation_x(-std::f64::consts::FRAC_PI_2),
        };
        let local_center = DVec3::new(0.0, 0.72, 0.0);
        let joint = join_prop_to_hitch(
            &mut world,
            hitch_body,
            hitch_world,
            prop_body,
            local_center,
            true,
        )
        .expect("prop attaches");
        // Prop center sits directly on hitch_world (y = 2.0 -> root y = 1.28)
        let after_attach = world.body(prop_body).unwrap().position();
        assert!((after_attach.translation.y - 1.28).abs() < 1e-3, "{:?}", after_attach);
        for _ in 0..60 {
            world.step();
        }
        let held = world.body(prop_body).unwrap().position();
        assert!(
            (held.translation.y - 1.28).abs() < 0.05,
            "held prop sagged: {:?}",
            held
        );
        // Detaching frees the prop to fall under gravity.
        world.remove_joint(joint);
        for _ in 0..60 {
            world.step();
        }
        let fallen = world.body(prop_body).unwrap().position();
        assert!(
            fallen.translation.y < held.translation.y - 0.5,
            "detached prop did not fall: before={} after={}",
            held.translation.y,
            fallen.translation.y
        );
    }
}
