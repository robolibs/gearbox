//! Soil tools working the ground.
//!
//! A machine whose `gearbox:machine:kind` names a soil tool — a disc harrow —
//! works the field where its soil-engaging parts touch it. Those parts are
//! the prims named for them (its discs), and what says a part is working is
//! its collider against the ground: a physics contact, or the collider within
//! a few centimetres of the surface between the solver's contacts as the
//! frame bounces over it. A part lifted clear works nothing, and on a turn
//! each part works the path it takes itself, the outer ones further than the
//! inner. A part works the ground from itself halfway to its neighbours in
//! its own gang: one gang of angled discs cuts the whole width.

use std::collections::HashMap;

use bevy::prelude::*;
use gearbox_fields::{ToolContact, ToolContacts, ToolKind};
use usd_bevy::UsdPrimRef;

use super::ControllerInventory;
use crate::physics::PhysicsWorld;
use crate::physics::backend::{ColliderId, DVec3, JointAxis, JointId, Shape, ShapeView};

/// Slower than this along the ground and the tool is taken as standing.
const MOVING_M_S: f32 = 0.15;
/// How far the tool has to get before its speed is measured again: far
/// enough that a tool settling in place, shaking back and forth a few
/// centimetres, is never taken as going anywhere.
const STRIDE_M: f32 = 0.2;
/// Longer than this to cover a stride and the tool has stopped.
const STALL_S: f32 = 1.5;
/// Further than this in one frame is a jump — the tool put somewhere — not
/// travel over the ground.
const JUMP_M: f32 = 1.0;
/// How deep a disc harrow works.
const DISC_DEPTH_M: f32 = 0.10;
/// A part's collider this close to the ground is still in it.
const TOUCH_M: f32 = 0.05;
/// Discs in the ground cut into it: their colliders give up this much reach,
/// so the frame settles onto what rides on the surface — the packer roller —
/// while the discs still bear on the soil they cut. Lifted this far clear,
/// they have their whole reach back.
const SINK_M: f32 = 0.025;
/// The most torque the soil a disc cuts can put on it, N·m: its share of the
/// frame's weight bearing on its rim through the soil's friction.
const SOIL_GRIP_NM: f64 = 150.0;
const LIFTED_M: f32 = 0.2;
/// How far along the ground a disc cuts either side of its middle.
const CUT_M: f32 = 0.15;
/// How far across a part works at most, either side of itself.
const REACH_M: f32 = 0.3;
/// Parts further apart than this along the way the tool goes stand in
/// different gangs.
const GANG_GAP_M: f32 = 0.2;
/// A ground contact pushes the part at least this upright.
const UPRIGHT: f64 = 0.3;
/// How much of the sideways wander of the tool's middle each frame keeps: the
/// ridges are laid out from it, and would wobble with the physics settling.
const STEADY_SIDEWAYS: f32 = 0.9;

/// What a tool remembers between frames: its working parts' colliders, where
/// each part in the soil was, the tool's middle, where and when its last
/// stride began, and the line its parts stand across.
#[derive(Default)]
pub(super) struct ToolTrack {
    parts: Vec<(Entity, ColliderId)>,
    in_soil: HashMap<ColliderId, Vec2>,
    /// Discs sunk into the soil, with the reach they had above it.
    sunk: HashMap<ColliderId, f64>,
    /// The discs that turn on a rolling joint: the joint, its free axis in
    /// the joint's frame, and the disc's radius.
    rolling: HashMap<ColliderId, (JointId, DVec3, f64)>,
    /// The packer rollers riding the soil behind the discs, likewise.
    rollers: Vec<(ColliderId, (JointId, DVec3, f64))>,
    middle: Option<Vec2>,
    stride: Option<(Vec2, f32)>,
    moving: bool,
    axle: Option<Vec2>,
}

/// The names a ground-working implement part goes by (discs, tines, plough
/// shares, mower blades/cutter bars, sprayer booms/nozzles, seed openers).
fn works_soil(prim_path: &str) -> bool {
    let leaf = prim_path.rsplit('/').next().unwrap_or(prim_path).to_ascii_lowercase();
    leaf.contains("disc")
        || leaf.contains("tine")
        || leaf.contains("share")
        || leaf.contains("blade")
        || leaf.contains("knife")
        || leaf.contains("cutter")
        || leaf.contains("nozzle")
        || leaf.contains("coulter")
        || leaf.contains("opener")
}

/// The rate a part turning on `joint` about `axis` (in the joint's frame)
/// would roll at on the ground going by under it: (up × velocity) / radius,
/// about its axle.
fn rolling_rate(physics: &PhysicsWorld, joint: JointId, axis: DVec3, radius: f64) -> Option<f64> {
    let frame = physics.joint(joint)?.frame1();
    let (parent, part) = physics.joint_bodies(joint)?;
    let parent_rot = match parent {
        Some(p) => physics.body(p)?.rotation(),
        None => glam::DQuat::IDENTITY,
    };
    let axle = parent_rot * frame.rotation * axis;
    Some(DVec3::Y.cross(physics.body(part)?.linvel()).dot(axle) / radius.max(0.05))
}

/// The names a part riding the worked soil goes by: the packer roller.
fn rides_soil(prim_path: &str) -> bool {
    let leaf = prim_path
        .rsplit('/')
        .next()
        .unwrap_or(prim_path)
        .to_ascii_lowercase();
    leaf.contains("roller") || leaf.contains("packer")
}

/// Every descendant of `root`, the root included.
fn descendants(root: Entity, children: &Query<&Children>) -> Vec<Entity> {
    let mut out = vec![root];
    let mut at = 0;
    while at < out.len() {
        if let Ok(kids) = children.get(out[at]) {
            out.extend(kids.iter());
        }
        at += 1;
    }
    out
}

/// The way the points spread furthest, through their middle: the line a row
/// of parts stands across. Turned to agree with `held`, so it never flips.
fn spread(points: &[Vec2], middle: Vec2, held: Option<Vec2>) -> Option<Vec2> {
    let (mut xx, mut xz, mut zz) = (0.0, 0.0, 0.0);
    for point in points {
        let d = *point - middle;
        xx += d.x * d.x;
        xz += d.x * d.y;
        zz += d.y * d.y;
    }
    if xx + zz < 1.0e-6 {
        return None;
    }
    let axis = Vec2::from_angle(0.5 * (2.0 * xz).atan2(xx - zz));
    Some(if held.is_some_and(|held| held.dot(axis) < 0.0) { -axis } else { axis })
}

/// Whether the physics has a part's collider on the ground: a contact with
/// anything that is not a moving body, pushing the part up.
fn on_ground(physics: &PhysicsWorld, collider: ColliderId) -> bool {
    physics.contacts_with(collider).iter().any(|manifold| {
        let (other, toward) = if manifold.collider1 == collider {
            (manifold.collider2, -1.0)
        } else {
            (manifold.collider1, 1.0)
        };
        let moving = physics
            .collider(other)
            .and_then(|other| other.parent())
            .and_then(|body| physics.body(body))
            .is_some_and(|body| body.is_dynamic());
        !moving
            && (manifold.normal * toward).y >= UPRIGHT
            && manifold.points.iter().any(|point| point.dist <= 0.01)
    })
}

/// How far either side of each part it works, across: halfway to its
/// neighbours in its own gang, an end part as far out as in, and never
/// beyond `REACH_M`. Gangs are told apart by where the parts lie along.
fn bands(across: &[f32], along: &[f32]) -> Vec<(f32, f32)> {
    let mut by_along: Vec<usize> = (0..along.len()).collect();
    by_along.sort_by(|a, b| along[*a].total_cmp(&along[*b]));
    let mut out = vec![(REACH_M, REACH_M); across.len()];
    for gang in by_along.chunk_by(|a, b| along[*b] - along[*a] <= GANG_GAP_M) {
        let mut order = gang.to_vec();
        order.sort_by(|a, b| across[*a].total_cmp(&across[*b]));
        for (rank, &part) in order.iter().enumerate() {
            let gap = |other: Option<&usize>| other.map(|other| (across[*other] - across[part]).abs() * 0.5);
            let before = rank.checked_sub(1).and_then(|rank| order.get(rank));
            let (low, high) = (gap(before), gap(order.get(rank + 1)));
            let low = low.or(high).unwrap_or(REACH_M).min(REACH_M);
            let high = high.unwrap_or(low).min(REACH_M);
            out[part] = (low, high);
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
pub(super) fn record_soil_work(
    inventory: Res<ControllerInventory>,
    active: Res<gearbox_api::PhysicsActive>,
    mut physics: ResMut<PhysicsWorld>,
    time: Res<Time>,
    prims: Query<&UsdPrimRef>,
    children: Query<&Children>,
    transforms: Query<&GlobalTransform>,
    heights: Option<Res<gearbox_fields::CoverHeights>>,
    weather: Option<Res<crate::environment::WeatherSettings>>,
    layout: Option<Res<gearbox_fields::FieldLayout>>,
    worked_cells: Option<Res<gearbox_fields::tillage::WorkedCells>>,
    mut values: ResMut<crate::services::LinkValues>,
    mut contacts: ResMut<ToolContacts>,
    mut tracks: Local<HashMap<String, ToolTrack>>,
) {
    if !active.0 {
        return;
    }
    let Some(heights) = heights else {
        return;
    };
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    let mut seen = Vec::new();
    let mut grips = HashMap::new();
    for machine in &inventory.machines {
        let (Some(scene_root), Some(kind)) = (
            machine.scene_root,
            machine.kind.as_deref().and_then(ToolKind::of_machine),
        ) else {
            continue;
        };
        seen.push(machine.id.clone());
        let track = tracks.entry(machine.id.clone()).or_default();
        // The working parts' colliders, found once and again if one is gone.
        if track.parts.is_empty() || track.parts.iter().any(|(_, collider)| physics.collider(*collider).is_none()) {
            let mut parts: Vec<(Entity, ColliderId)> = descendants(scene_root, &children)
                .into_iter()
                .filter(|entity| {
                    prims.get(*entity).is_ok_and(|prim| {
                        prim.path.starts_with(&machine.prim_path) && works_soil(&prim.path)
                    })
                })
                .flat_map(|part| descendants(part, &children))
                .filter_map(|entity| physics.entity_to_collider.get(&entity).map(|collider| (entity, *collider)))
                .collect();
            parts.sort_unstable_by_key(|(entity, _)| *entity);
            parts.dedup();
            let turning = |collider: ColliderId| {
                let part = physics.collider(collider)?;
                let radius = match part.shape() {
                    ShapeView::Ball { radius } | ShapeView::Cylinder { radius, .. } => radius,
                    _ => return None,
                };
                let (joint, axis) = physics.rolling_joint(part.parent()?)?;
                let axis = match axis {
                    JointAxis::AngY => DVec3::Y,
                    JointAxis::AngZ => DVec3::Z,
                    _ => DVec3::X,
                };
                Some((joint, axis, radius))
            };
            track.rolling = parts
                .iter()
                .filter_map(|(_, collider)| Some((*collider, turning(*collider)?)))
                .collect();
            track.rollers = descendants(scene_root, &children)
                .into_iter()
                .filter(|entity| {
                    prims.get(*entity).is_ok_and(|prim| {
                        prim.path.starts_with(&machine.prim_path) && rides_soil(&prim.path)
                    })
                })
                .flat_map(|part| descendants(part, &children))
                .filter_map(|entity| physics.entity_to_collider.get(&entity).copied())
                .filter_map(|collider| Some((collider, turning(collider)?)))
                .collect();
            track.rollers.dedup_by_key(|(collider, _)| *collider);
            track.parts = parts;
            track.in_soil.clear();
            track.sunk.clear();
        }
        let places: Vec<Vec2> = track
            .parts
            .iter()
            .filter_map(|(entity, _)| transforms.get(*entity).ok())
            .map(|transform| transform.translation().xz())
            .collect();
        if places.len() != track.parts.len() || places.is_empty() {
            continue;
        }
        // The discs sink into the soil together once the tool is down, so its
        // frame settles level onto the roller; lifted clear, they all come
        // back to their whole reach.
        let gaps: Vec<Option<f32>> = track
            .parts
            .iter()
            .zip(&places)
            .map(|((_, collider), place)| {
                let bottom = physics.collider(*collider)?.aabb().mins.y as f32;
                Some(bottom - heights.0.height(place.x, place.y))
            })
            .collect();
        let down = track.parts.iter().zip(&gaps).any(|((_, collider), gap)| {
            gap.is_some_and(|gap| gap <= TOUCH_M) || on_ground(&physics, *collider)
        });
        let lifted = gaps.iter().flatten().all(|gap| *gap > LIFTED_M)
            && !track
                .parts
                .iter()
                .any(|(_, collider)| on_ground(&physics, *collider));
        for (_, collider) in &track.parts {
            let shape = physics.collider(*collider).map(|c| c.shape());
            match (track.sunk.get(collider).copied(), shape) {
                (None, Some(ShapeView::Ball { radius })) if down => {
                    if let Some(disc) = physics.collider_mut(*collider) {
                        disc.set_shape(Shape::Ball {
                            radius: radius - f64::from(SINK_M),
                        });
                        track.sunk.insert(*collider, radius);
                    }
                }
                (Some(radius), _) if lifted => {
                    if let Some(disc) = physics.collider_mut(*collider) {
                        disc.set_shape(Shape::Ball { radius });
                    }
                    track.sunk.remove(collider);
                }
                _ => {}
            }
        }
        let middle = places.iter().sum::<Vec2>() / places.len() as f32;
        let Some(mut axle) = spread(&places, middle, track.axle) else {
            continue;
        };
        let now = time.elapsed_secs();
        let previous = track.middle.replace(middle);
        let Some(previous) = previous.filter(|previous| previous.distance(middle) <= JUMP_M) else {
            track.stride = Some((middle, now));
            track.moving = false;
            track.in_soil.clear();
            track.axle = Some(axle);
            continue;
        };
        // Whether the tool is going anywhere is measured a stride at a time;
        // which way it goes turns the line its parts stand across forward.
        let (start, since) = *track.stride.get_or_insert((middle, now));
        let travel = middle - start;
        if travel.length() >= STRIDE_M {
            track.moving = travel.length() / (now - since).max(dt) >= MOVING_M_S;
            if axle.perp().dot(travel) < 0.0 {
                axle = -axle;
            }
            track.stride = Some((middle, now));
        } else if now - since > STALL_S {
            track.moving = false;
            track.stride = Some((middle, now));
        }
        track.axle = Some(axle);
        if !track.moving {
            track.in_soil.clear();
            continue;
        }
        let heading = axle.perp();
        // The ridges are laid out across from a steady middle line: what
        // wanders sideways frame to frame is the physics settling.
        let moved = middle - previous;
        let steady = previous + heading * moved.dot(heading) + axle * moved.dot(axle) * (1.0 - STEADY_SIDEWAYS);
        track.middle = Some(steady);
        let across: Vec<f32> = places.iter().map(|place| (*place - steady).dot(axle)).collect();
        let along: Vec<f32> = places.iter().map(|place| (*place - steady).dot(heading)).collect();
        let bands = bands(&across, &along);
        // Each part in the soil works from where it was last frame to where
        // it is now, and as far again as its disc cuts.
        let mut in_soil = HashMap::new();
        let first = contacts.contacts.len();
        let mut edges = Vec2::new(f32::MAX, f32::MIN);
        let depth = kind.default_depth_m();
        let engage_reach = match kind {
            ToolKind::Mower => 0.35,
            ToolKind::Sprayer => 1.50,
            _ => TOUCH_M,
        };
        let mut active_width = 0.0f32;
        let mut engage_bodies: Vec<crate::physics::backend::BodyId> = Vec::new();
        for (index, (_, collider)) in track.parts.iter().enumerate() {
            let place = places[index];
            let Some(bottom) = physics.collider(*collider).map(|collider| collider.aabb().mins.y as f32) else {
                continue;
            };
            let ground = heights.0.height(place.x, place.y);
            if bottom - ground > engage_reach && !on_ground(&physics, *collider) {
                continue;
            }
            in_soil.insert(*collider, place);
            if let Some(parent_body) = physics.collider(*collider).and_then(|c| c.parent())
                && !engage_bodies.contains(&parent_body)
            {
                engage_bodies.push(parent_body);
            }
            if let Some(&(joint, axis, radius)) = track.rolling.get(collider)
                && let Some(rate) = rolling_rate(&physics, joint, axis, radius)
            {
                grips.insert(joint, (rate, SOIL_GRIP_NM));
            }
            let back = track
                .in_soil
                .get(collider)
                .filter(|last| last.distance(place) <= JUMP_M)
                .map_or(0.0, |last| (place - *last).dot(heading).max(0.0));
            let (low, high) = bands[index];
            let side = (high - low) * 0.5;
            let centre = place - heading * back * 0.5 + axle * side;
            let patch_w = low + high;
            active_width += patch_w;
            edges = Vec2::new(edges.x.min(across[index] - low), edges.y.max(across[index] + high));
            contacts.contacts.push(ToolContact {
                kind,
                position: Vec3::new(centre.x, ground, centre.y),
                direction: heading,
                across: across[index] + side,
                width: patch_w,
                edges: Vec2::ZERO,
                length: back + CUT_M * 2.0,
                depth,
            });
        }
        // The strip's edges are those of the outermost parts in the soil.
        for contact in &mut contacts.contacts[first..] {
            contact.edges = edges;
        }
        // Apply physical ASABE soil draft resistance force opposite travel
        // direction onto the working implement bodies, and publish live
        // implement work telemetry via LinkValues.
        let speed_mps = (moved.dot(heading) / dt).abs();
        let moisture = {
            let global = weather.as_deref().map_or(0.0, |w| w.soil_moisture);
            let field = layout
                .as_deref()
                .map_or(0.0, |l| l.moisture_at(middle.x, middle.y));
            global.max(field).clamp(0.0, 1.0)
        };
        let draft_n = if active_width > 0.0 && speed_mps >= MOVING_M_S {
            kind.draft_force_n(active_width, depth, speed_mps, moisture)
        } else {
            0.0
        };
        if draft_n > 0.0 && !engage_bodies.is_empty() {
            let per_body = draft_n / engage_bodies.len() as f64;
            let drag_dir = DVec3::new(-heading.x as f64, 0.0, -heading.y as f64).normalize_or_zero();
            for body_id in engage_bodies {
                if let Some(body) = physics.body_mut(body_id)
                    && body.is_dynamic()
                {
                    body.add_force(drag_dir * per_body, true);
                }
            }
        }
        let worked_area = worked_cells
            .as_deref()
            .map_or(0.0, |c| c.worked_area_for(kind) as f64);
        values.set(&machine.id, "__work", "active", if active_width > 0.0 { 1.0 } else { 0.0 });
        values.set(&machine.id, "__work", "working_width_m", active_width as f64);
        values.set(&machine.id, "__work", "draft_force_n", draft_n);
        values.set(&machine.id, "__work", "worked_area_m2", worked_area);
        // The packer rollers on the soil are turned by it as the discs are.
        for (collider, (joint, axis, radius)) in &track.rollers {
            let Some(bounds) = physics.collider(*collider).map(|c| c.aabb()) else {
                continue;
            };
            let middle = ((bounds.mins + bounds.maxs) * 0.5).as_vec3();
            let gap = bounds.mins.y as f32 - heights.0.height(middle.x, middle.z);
            if (gap <= TOUCH_M || on_ground(&physics, *collider))
                && let Some(rate) = rolling_rate(&physics, *joint, *axis, *radius)
            {
                grips.insert(*joint, (rate, SOIL_GRIP_NM));
            }
        }
        track.in_soil = in_soil;
    }
    tracks.retain(|id, _| seen.contains(id));
    physics.soil_grips = grips;
}

#[cfg(test)]
mod tests {
    use super::{REACH_M, bands, spread, works_soil};
    use bevy::prelude::Vec2;

    #[test]
    fn discs_tines_and_shares_work_the_soil_and_nothing_else_does() {
        assert!(works_soil("/robot/chassis/visual_074_centerDiscs_part00/centerDiscs_part00_001"));
        assert!(works_soil("/robot/chassis/extraDisc_001"));
        assert!(works_soil("/robot/left_tine_carrier/tine_04"));
        assert!(works_soil("/robot/deck/mower_blade_01"));
        assert!(works_soil("/robot/boom/spray_nozzle_07"));
        assert!(!works_soil("/robot/chassis/frame_beam"));
        // Only the prim's own name counts, not a parent's.
        assert!(!works_soil("/robot/disc_frame/bolt_02"));
    }

    #[test]
    fn implement_draft_scales_with_kind_depth_speed_and_moisture() {
        use gearbox_fields::ToolKind;
        assert_eq!(ToolKind::of_machine("plough"), Some(ToolKind::Plough));
        assert_eq!(ToolKind::of_machine("mower"), Some(ToolKind::Mower));
        assert_eq!(ToolKind::of_machine("sprayer"), Some(ToolKind::Sprayer));
        assert!(ToolKind::Plough.lifts_soil_relief());
        assert!(!ToolKind::Mower.lifts_soil_relief());
        assert!(!ToolKind::Sprayer.lifts_soil_relief());

        let disc_dry = ToolKind::DiscHarrow.draft_force_n(3.0, 0.10, 2.5, 0.0);
        let disc_wet = ToolKind::DiscHarrow.draft_force_n(3.0, 0.10, 2.5, 1.0);
        let plough = ToolKind::Plough.draft_force_n(3.0, 0.24, 2.5, 0.0);
        let mower = ToolKind::Mower.draft_force_n(3.0, 0.02, 2.5, 0.0);
        let sprayer = ToolKind::Sprayer.draft_force_n(12.0, 0.01, 3.0, 0.0);
        assert!(disc_wet > disc_dry * 1.3, "wet={disc_wet} dry={disc_dry}");
        assert!(plough > disc_dry * 4.0, "plough={plough} disc={disc_dry}");
        assert!(mower > 500.0 && mower < disc_dry);
        assert_eq!(sprayer, 0.0);
    }

    #[test]
    fn each_part_works_halfway_to_its_neighbours_in_its_own_gang() {
        let bands = bands(&[0.5, -0.5, 0.0, 2.0, 0.25], &[0.4, 0.4, 0.4, 0.4, -0.4]);
        assert_eq!(bands[2], (0.25, 0.25));
        assert_eq!(bands[1], (0.25, 0.25), "an end part reaches out as far as in");
        assert_eq!(bands[0], (0.25, REACH_M), "a wide gap is not filled");
        assert_eq!(bands[3], (REACH_M, REACH_M));
        assert_eq!(bands[4], (REACH_M, REACH_M), "the other gang's parts are not neighbours");
    }

    #[test]
    fn a_row_of_parts_stands_across_the_line_it_spreads_along() {
        let row: Vec<Vec2> = (0..12)
            .map(|i| Vec2::new(i as f32 * 0.5, 0.3 * (i % 2) as f32))
            .map(|p| Vec2::from_angle(0.4).rotate(p))
            .collect();
        let middle = row.iter().sum::<Vec2>() / row.len() as f32;
        let axle = spread(&row, middle, None).unwrap();
        assert!(axle.dot(Vec2::from_angle(0.4)).abs() > 0.99, "{axle}");
        let held = spread(&row, middle, Some(-axle)).unwrap();
        assert!(held.dot(-axle) > 0.99, "keeps to the way it was held");
    }
}
