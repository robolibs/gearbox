//! Authentic Molla scanned apple orchard (`apple_tree1.json`) with full GPU-accelerated
//! turbulent wind (`GpuAir`), two-way 6-DOF aerodynamic leaf blades (`GpuAttachments`),
//! and elastic wooden trunks, limbs, and tapered twig shoots (`GpuStrands`).
//!
//! Faithfully reproduces the tree architecture (`apple_tree_model.rs`), collision-checked
//! twig shoots and leaf phyllotaxis (`leafy_model.rs`), natural turbulent wind and
//! petiole dynamics (`orchard_sim.rs`), and curved cambered blade geometry (`leafy_draw.rs`)
//! from Molla's drone orchard simulation.

use std::collections::BTreeSet;
use std::path::PathBuf;

use bevy::asset::RenderAssetUsages;
use bevy::image::{
    CompressedImageFormats, ImageAddressMode, ImageSampler, ImageSamplerDescriptor, ImageType,
};
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use molla_compute::Engine;
use molla_geometry::convex_cut::ConvexCell;
use molla_math::{Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_solvers::airflow::{AirConfig, AirForces, AirState, CylinderDrag, GpuAir, Grid};
use molla_solvers::attachments::{
    Anchor, Attachment, BladeFrame, Config as LeafConfig, GpuAttachments, LeafBody, Particle,
    Petiole,
};
use molla_solvers::strands::{
    Bond, BondMaterial, CoupledConfig, Fiber, GpuStrandLimits, GpuStrands, Pin, StepConfig,
    StrandModel,
};
use serde_json::Value;

use super::orchard_contact::{
    apply_wood_loads, branch_junctions, project_wood, ray_triangle, segment_witness,
};

// Exact tree/wind constants tuned for authentic Malus domestica orchard foliage.
const DEFAULT_LIMBS: usize = 20;
const TRUNK_CLEAR_HEIGHT: f64 = 0.30;
const TRUNK_FLEXIBILITY: f64 = 1.25;
const SCAFFOLD_FLEXIBILITY: f64 = 2.9;
const OUTER_BRANCH_FLEXIBILITY: f64 = 10.1;
const TWIG_FLEXIBILITY: f64 = 10.8;
const WOOD_TORSION_FLEX: f64 = 3.0;
const LEAF_SPACING: f64 = 0.0038;
const LEAF_LENGTH: f64 = 0.086;
const ATTACHMENT_STRENGTH: f64 = 2.6;
const LEAF_STRENGTH_SCALE: f64 = 4.0;
const SETTLING_STRENGTH_SCALE: f64 = 1e9;
const PETIOLE_BENDING_HZ: [f64; 2] = [3.0, 4.8];
const PETIOLE_SHELTERING: f64 = 0.32;
const PETIOLE_TWIST_TO_BEND: f64 = 4.2;
const PETIOLE_DAMPING_RATIO: f64 = 0.24;
const EXTERIOR_WAKE_LENGTH: f64 = 3.0;
const TURBULENCE_STRENGTH: f64 = 2.2;
const ORCHARD_DT: f64 = 1.0 / 60.0;
const AIR_DT: f64 = 1.0 / 60.0;
const LEAF_COLUMNS: usize = 3;
const LEAF_ROWS: usize = 3;
const TINT_STRENGTH: f64 = 0.62;
pub const APPLE_STEM_MESH_LENGTH: f32 = 0.026;

/// Convert a Molla Z-up vector `(x, y, z)` to Bevy Y-up `(x, z, -y)`.
#[inline]
pub fn z_up_to_y_up_vec(v: MVec3) -> Vec3 {
    Vec3::new(v.x as f32, v.z as f32, -v.y as f32)
}

/// Convert a Molla Z-up `MVec3` to Bevy Y-up `MVec3`.
#[inline]
pub fn z_up_to_y_up_mvec(v: MVec3) -> MVec3 {
    MVec3::new(v.x, v.z, -v.y)
}

/// Convert a Bevy Y-up `MVec3` to Molla Z-up `MVec3`.
#[inline]
pub fn y_up_to_z_up_mvec(v: MVec3) -> MVec3 {
    MVec3::new(v.x, -v.z, v.y)
}

/// Convert a Molla Z-up rigid-body transform to a Bevy Y-up `Transform`.
#[inline]
pub fn z_up_to_y_up_transform(t: MTransform, offset: Vec3) -> Transform {
    let q_conv = Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    let q_molla = Quat::from_xyzw(
        t.rotation.x as f32,
        t.rotation.y as f32,
        t.rotation.z as f32,
        t.rotation.w as f32,
    );
    Transform {
        translation: z_up_to_y_up_vec(t.position) + offset,
        rotation: q_conv * q_molla,
        scale: Vec3::ONE,
    }
}

fn data_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/apple_harvest/data")
}

/// Deterministic uniform `[0, 1)` PRNG matching `leafy_model::random`.
pub fn random(i: usize, salt: usize) -> f64 {
    let mut x = (i as u64)
        .wrapping_mul(0x9e3779b97f4a7c15)
        .wrapping_add(salt as u64);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    ((x ^ (x >> 31)) >> 11) as f64 / ((1u64 << 53) as f64)
}

fn hash2(x: i32, y: i32, seed: usize) -> f32 {
    let n = (x as u32)
        .wrapping_mul(374_761_393)
        .wrapping_add((y as u32).wrapping_mul(668_265_263))
        .wrapping_add((seed as u32).wrapping_mul(2_246_822_519));
    let n = (n ^ (n >> 13)).wrapping_mul(1_274_126_177);
    ((n ^ (n >> 16)) & 0x00ff_ffff) as f32 / 16_777_215.0
}

fn value_noise2(x: f32, y: f32, seed: usize) -> f32 {
    let xi = x.floor() as i32;
    let yi = y.floor() as i32;
    let xf = x - xi as f32;
    let yf = y - yi as f32;
    let u = xf * xf * (3.0 - 2.0 * xf);
    let v = yf * yf * (3.0 - 2.0 * yf);
    let a = hash2(xi, yi, seed);
    let b = hash2(xi + 1, yi, seed);
    let c = hash2(xi, yi + 1, seed);
    let d = hash2(xi + 1, yi + 1, seed);
    (a + (b - a) * u) * (1.0 - v) + (c + (d - c) * u) * v
}

fn fbm2(x: f32, y: f32, seed: usize) -> f32 {
    let mut sum = 0.0;
    let mut amp = 0.5;
    let mut freq = 1.0;
    for oct in 0..4 {
        sum += amp * value_noise2(x * freq, y * freq, seed + oct * 17);
        freq *= 2.03;
        amp *= 0.5;
    }
    sum
}

/// Cell-local UV for `(t, u)` in the 3x3 CC0 `apple_leaves_color.jpg` atlas (`t` base->tip, `u` in `[-1, 1]`).
#[inline]
fn leaf_cell_uv(t: f64, u: f64, mirror: bool) -> [f32; 2] {
    let su = if mirror { -u } else { u };
    let cu = (0.5 + 0.485 * su) as f32;
    let cv = (0.985 - 0.970 * t) as f32;
    [cu, cv]
}

/// Natural Malus domestica chlorophyll palette (deep shaded orchard green -> vibrant sunlit foliage -> tender shoot lime).
fn leaf_linear_tint(tint: f64) -> [f32; 4] {
    let palette = [
        [0.34, 0.56, 0.24],
        [0.42, 0.68, 0.28],
        [0.52, 0.78, 0.30],
        [0.64, 0.86, 0.34],
        [0.78, 0.92, 0.38],
        [0.86, 0.88, 0.36],
    ];
    let pos = tint.clamp(0.0, 1.0) * (palette.len() - 1) as f64;
    let idx = (pos.floor() as usize).min(palette.len() - 2);
    let u = pos - idx as f64;
    let r = (palette[idx][0] * (1.0 - u) + palette[idx + 1][0] * u) as f32;
    let g = (palette[idx][1] * (1.0 - u) + palette[idx + 1][1] * u) as f32;
    let b = (palette[idx][2] * (1.0 - u) + palette[idx + 1][2] * u) as f32;
    let mix = TINT_STRENGTH as f32;
    Color::srgb(
        0.58 * (1.0 - mix) + r * mix,
        0.74 * (1.0 - mix) + g * mix,
        0.34 * (1.0 - mix) + b * mix,
    )
    .to_linear()
    .to_f32_array()
}

fn parse_points_yup(val: &Value) -> Vec<MVec3> {
    let mut out = Vec::new();
    let Some(arr) = val.as_array() else {
        return out;
    };
    for item in arr {
        if let Some(xyz) = item.as_array()
            && xyz.len() == 3
            && let (Some(x), Some(y), Some(z)) = (xyz[0].as_f64(), xyz[1].as_f64(), xyz[2].as_f64())
        {
            let p = MVec3::new(x, z, -y);
            if out
                .last()
                .is_none_or(|prev: &MVec3| prev.distance(p) > 1e-5)
            {
                out.push(p);
            }
        }
    }
    out
}

fn path_length(pts: &[MVec3]) -> Real {
    pts.windows(2).map(|w| w[0].distance(w[1])).sum()
}

fn smooth_polyline(pts: &mut Vec<MVec3>) {
    if pts.len() < 3 {
        return;
    }
    for _ in 0..4 {
        let mut next = pts.clone();
        for i in 1..pts.len() - 1 {
            next[i] = pts[i] * 0.5 + (pts[i - 1] + pts[i + 1]) * 0.25;
        }
        *pts = next;
    }
}

fn sampled(pts: &[MVec3]) -> Vec<MVec3> {
    let mut result = vec![pts[0]];
    let mut distance = 0.0;
    for i in 1..pts.len() - 1 {
        distance += pts[i].distance(pts[i - 1]);
        if distance >= 0.17 && pts[i].distance(*pts.last().unwrap()) > 0.06 {
            result.push(pts[i]);
            distance = 0.0;
        }
    }
    result.push(*pts.last().unwrap());
    result
}

fn tapered_cell(r0: Real, r1: Real, length: Real) -> ConvexCell {
    let prism = ConvexCell::prism(1.0, length, 8).expect("prism");
    let vertices = prism
        .vertices()
        .iter()
        .map(|v| {
            let r = if v.z < 0.0 { r0 } else { r1 };
            MVec3::new(v.x * r, v.y * r, v.z)
        })
        .collect();
    ConvexCell::new(vertices, prism.faces().to_vec()).expect("tapered cell")
}

fn fiber_length(f: &Fiber) -> Real {
    let mut lo = Real::INFINITY;
    let mut hi = Real::NEG_INFINITY;
    for v in f.shape.vertices() {
        lo = lo.min(v.z);
        hi = hi.max(v.z);
    }
    (hi - lo).max(1e-4)
}

fn fiber_radii(f: &Fiber) -> (f32, f32) {
    let mut r0 = 0.0f64;
    let mut r1 = 0.0f64;
    for v in f.shape.vertices() {
        let r = v.x.hypot(v.y);
        if v.z < 0.0 {
            r0 = r0.max(r);
        } else {
            r1 = r1.max(r);
        }
    }
    (r0.max(0.0015) as f32, r1.max(0.0012) as f32)
}

fn radial_direction(axis: MVec3, angle: Real) -> MVec3 {
    let reference = if axis.y.abs() < 0.9 {
        MVec3::Y
    } else {
        MVec3::X
    };
    let side = axis.cross(reference).normalize();
    side * angle.cos() + axis.cross(side) * angle.sin()
}

fn clear_of_wood(shoot: &Fiber, fibers: &[Fiber], excluded: &[u64]) -> bool {
    let radius = |f: &Fiber| {
        f.shape
            .vertices()
            .iter()
            .map(|p| p.distance(f.mass.local_com))
            .fold(0.0, f64::max)
    };
    let shoot_radius = radius(shoot);
    for f in fibers.iter().filter(|f| !excluded.contains(&f.id)) {
        if shoot.center().distance(f.center()) > shoot_radius + radius(f) + 0.001 {
            continue;
        }
        if let Ok(Some(_)) = molla_geometry::cell_contact::cell_manifold(
            &shoot.shape,
            shoot.rest,
            &f.shape,
            f.rest,
            0.001,
        ) {
            return false;
        }
    }
    shoot
        .shape
        .vertices()
        .iter()
        .all(|&p| shoot.rest.transform_point(p).y >= 0.002)
}

fn connect_wood_bond(
    bonds: &mut Vec<Bond>,
    fibers: &[Fiber],
    a: usize,
    b: usize,
    point: MVec3,
    radius: Real,
) {
    let [fa, fb] = [&fibers[a], &fibers[b]];
    let dual = fa.center().distance(fb.center()).max(0.03);
    let area = std::f64::consts::PI * radius.powi(2);
    let moment = std::f64::consts::PI * radius.powi(4) / 4.0;
    let material = BondMaterial {
        translation: MVec3::splat(dual / (4e7 * area)),
        rotation: MVec3::splat(dual / (2e9 * moment)),
        force_limit: MVec3::splat(1e8 * area),
        torque_limit: MVec3::splat(5e7 * moment / radius),
        damage_rate: 0.0,
        damping: 7.5,
    };
    let anchors = [fa, fb].map(|f| f.rest.inverse_transform_point(point));
    if let Ok(bond) = Bond::new(bonds.len() as u64, [fa, fb], anchors, material) {
        bonds.push(bond);
    }
}

struct ScannedLimb {
    points: Vec<MVec3>,
    parent: Option<(usize, usize)>,
    length: Real,
    radius: Real,
}

#[derive(Clone)]
pub struct LeafRecord {
    pub owner: u64,
    pub rest: MTransform,
    pub anchor: MVec3,
    pub offset: MVec3,
    pub direction: MVec3,
    pub normal: MVec3,
    pub length: Real,
    pub petiole_len: Real,
    pub width_scale: Real,
    pub droop_scale: Real,
    pub tint: Real,
    pub layer: usize,
    pub mirror: bool,
    pub linear_tint: [f32; 4],
    pub released_direction: MVec3,
    pub released_normal: MVec3,
}

struct SingleCanopy {
    model: StrandModel,
    trunk_cells: Vec<u64>,
    twigs: Vec<u64>,
    leaves: Vec<LeafRecord>,
    attachments: Vec<Attachment>,
    particles: Vec<Particle>,
}

/// Build ONE unmodified scanned apple tree + collision-free tapered twig shoots + phyllotaxis leaves
/// matching `apple_tree_model::build` and `leafy_model::build_with_foliage`.
fn build_single_scanned_canopy(spacing: f64, leaf_length: f64) -> SingleCanopy {
    let raw = std::fs::read_to_string(data_root().join("apple_tree1.json"))
        .expect("read examples/apple_harvest/data/apple_tree1.json");
    let json: Value = serde_json::from_str(&raw).expect("parse apple_tree1.json");
    let geom = &json["geometry"];

    let mut trunk = parse_points_yup(&geom["trunk_points"]);
    if trunk[0].y > trunk.last().unwrap().y {
        trunk.reverse();
    }
    let base = trunk[0];
    let mut radii: Vec<Real> = geom["trunk_radii"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|v| v.as_f64())
        .filter(|r| r.is_finite() && *r > 0.0)
        .collect();
    radii.sort_by(Real::total_cmp);
    let root_radius = radii[(radii.len() * 9 / 10).min(radii.len() - 1)].clamp(0.015, 0.08);

    let mut pending: Vec<(String, Vec<MVec3>)> = geom["branches"]
        .as_object()
        .unwrap()
        .iter()
        .filter_map(|(id, b)| {
            let pts = parse_points_yup(&b["skeleton"]);
            (pts.len() >= 2).then(|| (id.clone(), pts))
        })
        .collect();
    pending.sort_by(|a, b| a.0.cmp(&b.0));

    let mut limbs = vec![ScannedLimb {
        length: path_length(&trunk),
        points: trunk,
        parent: None,
        radius: root_radius,
    }];
    while !pending.is_empty() {
        let mut best = (Real::INFINITY, 0usize, false, 0usize, 0usize);
        for (i, (_, path)) in pending.iter().enumerate() {
            for (end, flip) in [(path[0], false), (*path.last().unwrap(), true)] {
                for (parent, limb) in limbs.iter().enumerate() {
                    for (vertex, &p) in limb.points.iter().enumerate() {
                        let d2 = end.distance_squared(p);
                        if d2 < best.0 {
                            best = (d2, i, flip, parent, vertex);
                        }
                    }
                }
            }
        }
        let (_, i, flip, parent, vertex) = best;
        let (_, mut path) = pending.remove(i);
        if flip {
            path.reverse();
        }
        path[0] = limbs[parent].points[vertex];
        let frac = path_length(&limbs[parent].points[..=vertex]) / limbs[parent].length.max(1e-4);
        let radius = (limbs[parent].radius * (1.0 - 0.8 * frac) * 0.65).max(0.0035);
        limbs.push(ScannedLimb {
            length: path_length(&path),
            points: path,
            parent: Some((parent, vertex)),
            radius,
        });
    }

    let mut ranked: Vec<usize> = (1..limbs.len()).collect();
    ranked.sort_by(|&a, &b| limbs[b].length.total_cmp(&limbs[a].length));
    let mut selected = BTreeSet::from([0usize]);
    for id in ranked {
        let mut chain = Vec::new();
        let mut cur = id;
        while !selected.contains(&cur) {
            chain.push(cur);
            cur = limbs[cur].parent.unwrap().0;
        }
        if selected.len() + chain.len() <= DEFAULT_LIMBS + 1 {
            selected.extend(chain);
        }
    }

    for i in 0..limbs.len() {
        smooth_polyline(&mut limbs[i].points);
        if let Some((parent, vertex)) = limbs[i].parent {
            limbs[i].points[0] = limbs[parent].points[vertex];
        }
    }

    let mut fibers = Vec::new();
    let mut bonds = Vec::new();
    let mut segments: Vec<Vec<(usize, MVec3, MVec3)>> = vec![Vec::new(); limbs.len()];
    for &id in &selected {
        let limb = &limbs[id];
        let mut path: Vec<MVec3> = sampled(&limb.points)
            .into_iter()
            .map(|p| p - base + MVec3::Y * (0.015 + TRUNK_CLEAR_HEIGHT))
            .collect();
        if id == 0 {
            // Bare 30 cm lower grafted trunk rising cleanly from ground before branching.
            path.insert(0, MVec3::new(0.0, 0.015, 0.0));
        }
        let attachment = limb.parent.map(|(parent, _)| {
            segments[parent]
                .iter()
                .map(|&(fid, a, b)| {
                    let d = b - a;
                    let p = a + d
                        * ((path[0] - a).dot(d) / d.length_squared().max(1e-12)).clamp(0.0, 1.0);
                    (fid, p)
                })
                .min_by(|x, y| {
                    x.1.distance_squared(path[0])
                        .total_cmp(&y.1.distance_squared(path[0]))
                })
                .unwrap()
        });
        if let Some((_, pt)) = attachment {
            path[0] = pt;
        }
        let total = path_length(&path).max(1e-4);
        let mut traveled = 0.0;
        for pair in path.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            let size = a.distance(b);
            if size < 1e-5 {
                continue;
            }
            let r0 = (limb.radius * (1.0 - 0.8 * traveled / total)).max(0.0035);
            traveled += size;
            let r1 = (limb.radius * (1.0 - 0.8 * traveled / total)).max(0.0035);
            let rot = MQuat::from_rotation_arc(MVec3::Z, (b - a) / size);
            let pose = MTransform::new((a + b) * 0.5, rot);
            let index = fibers.len();
            let mut fiber = Fiber::new(index as u64, tapered_cell(r0, r1, size), 650.0, pose)
                .expect("valid wood fiber");
            if index == 0 {
                fiber.pin = Some(Pin {
                    local_point: -MVec3::Z * size * 0.5,
                    pose,
                });
            }
            fibers.push(fiber);
            if let Some(&(prev, _, _)) = segments[id].last() {
                connect_wood_bond(&mut bonds, &fibers, prev, index, a, r0);
            } else if let Some((parent, pt)) = attachment {
                connect_wood_bond(&mut bonds, &fibers, parent, index, pt, r0);
            }
            segments[id].push((index, a, b));
        }
    }

    let trunk_cells: Vec<u64> = segments[0].iter().map(|s| s.0 as u64).collect();
    let limb_cells: Vec<Vec<u64>> = selected
        .iter()
        .filter(|&&id| id != 0)
        .map(|&id| segments[id].iter().map(|s| s.0 as u64).collect())
        .collect();
    let base_model = StrandModel::new(fibers.clone(), bonds.clone()).expect("base tree");

    // Grow collision-checked tapered leafy twig shoots along every limb and up the trunk (`leafy_model.rs`).
    let mut twigs = Vec::new();
    let paths = limb_cells
        .iter()
        .map(|ids| (ids, false))
        .chain(std::iter::once((&trunk_cells, true)));
    for (branch_idx, (ids, is_trunk)) in paths.enumerate() {
        let total: f64 = ids
            .iter()
            .map(|&id| fiber_length(base_model.fiber(id).unwrap()))
            .sum();
        let count = (total / if is_trunk { 0.26 } else { 0.30 }).ceil().max(1.0) as usize;
        for j in 0..count {
            let t = if count == 1 {
                0.72
            } else {
                j as f64 / (count - 1) as f64
            };
            let fraction = if is_trunk {
                0.22 + 0.765 * t
            } else {
                0.20 + 0.75 * t
            };
            let mut distance = total * fraction;
            let mut chosen = None;
            for &id in ids {
                let f = base_model.fiber(id).unwrap();
                let size = fiber_length(f);
                if distance <= size {
                    chosen = Some((
                        id,
                        f.rest.transform_point(MVec3::Z * (distance - size * 0.5)),
                        f.rest.rotation * MVec3::Z,
                    ));
                    break;
                }
                distance -= size;
            }
            let Some((parent, base_pt, axis)) = chosen else {
                continue;
            };
            if is_trunk && base_pt.y < TRUNK_CLEAR_HEIGHT + 0.08 {
                continue;
            }
            let angle = branch_idx as f64 * 1.7 + j as f64 * 2.51;
            let lift = if base_pt.y < 0.28 { 1.1 } else { 0.4 };
            let size = if is_trunk {
                0.08 + 0.16 * (1.0 - fraction)
            } else {
                (0.10 + 0.18 * (1.0 - fraction)) * (total / 0.8).sqrt().clamp(0.65, 1.15)
            };
            let radius = 0.0022 + 0.0015 * (1.0 - fraction);
            let id = fibers.len();
            let mut excluded = vec![parent];
            for bond in bonds.iter().filter(|b| b.fibers.contains(&parent)) {
                excluded.extend(bond.fibers);
            }
            let mut accepted = None;
            for attempt in 0..24 {
                let radial = radial_direction(axis, angle + attempt as f64 * 2.399963229728653);
                let direction = (radial * 0.8 + axis * 0.55 + MVec3::Y * lift).normalize();
                let end = base_pt + direction * size;
                let pose = MTransform::new(
                    (base_pt + end) * 0.5,
                    MQuat::from_rotation_arc(MVec3::Z, direction),
                );
                let shoot = Fiber::new(
                    id as u64,
                    tapered_cell(radius, radius * 0.55, size),
                    650.0,
                    pose,
                )
                .expect("shoot fiber");
                if clear_of_wood(&shoot, &fibers, &excluded) {
                    accepted = Some(shoot);
                    break;
                }
            }
            if let Some(shoot) = accepted {
                fibers.push(shoot);
                connect_wood_bond(&mut bonds, &fibers, parent as usize, id, base_pt, radius);
                twigs.push(id as u64);
            }
        }
    }

    let model = StrandModel::new(fibers, bonds).expect("leafy tree model");

    // Populate natural Malus domestica foliage:
    // 1) Dense alternate phyllotaxis leaves along every twig shoot, and
    // 2) Short fruiting/leafy spur rosettes along secondary limbs (4 leaves per spur).
    let mut leaves = Vec::new();
    let mut attachments = Vec::new();
    let mut particles = Vec::new();

    let pick_leaf_layer = |index: usize| -> usize {
        // 88% full pristine ovate leaves (rows 0..1), 12% organically nibbled leaves (row 2).
        let r = random(index, 0x1eaf);
        if r < 0.88 {
            ((r / 0.88) * 6.0).floor().min(5.0) as usize
        } else {
            6 + (((r - 0.88) / 0.12) * 3.0).floor().min(2.0) as usize
        }
    };

    let mut push_leaf = |id: u64,
                         f: &Fiber,
                         anchor: MVec3,
                         dir: MVec3,
                         normal: MVec3,
                         len: Real,
                         petiole_len: Real,
                         sample_weight: Real| {
        let index = leaves.len();
        let width_scale = 0.82 + 0.36 * random(index, 79);
        let droop_scale = 0.65 + 0.85 * random(index, 83);
        let offset = f.rest.rotation.conjugate() * dir * (len * 0.5 + petiole_len);
        let mass = 0.00024 * (len / 0.075).powi(2) * sample_weight;
        let stiffness = mass * (std::f64::consts::TAU * 11.0).powi(2);
        let tint = random(index, 91);
        let layer = pick_leaf_layer(index);
        let mirror = random(index, 0x5eed) < 0.5;
        leaves.push(LeafRecord {
            owner: id,
            rest: f.rest,
            anchor,
            offset,
            direction: f.rest.rotation.conjugate() * dir,
            normal: f.rest.rotation.conjugate() * normal,
            length: len,
            petiole_len,
            width_scale,
            droop_scale,
            tint,
            layer,
            mirror,
            linear_tint: leaf_linear_tint(tint),
            released_direction: dir,
            released_normal: normal,
        });
        attachments.push(Attachment {
            mass,
            stiffness,
            damping: 1.15 * (mass * stiffness).sqrt(),
            strength: mass * 9.81 * (2.2 + 5.0 * random(index, 101)) * ATTACHMENT_STRENGTH,
            drag: 0.00050 * (len / 0.075).powi(2) * sample_weight,
            radius: 0.002,
            petiole: None,
        });
        particles.push(Particle::attached(f.rest.transform_point(anchor + offset)));
    };

    let mut leaf_idx = 0usize;
    for &id in &twigs {
        let f = model.fiber(id).unwrap();
        let size = fiber_length(f);
        let count = (size / spacing).floor().max(2.0) as usize;
        let sample_weight =
            (size / 0.022).floor().max(1.0) / count.max(1) as f64 * (0.075 / leaf_length).powi(2);
        let axis = f.rest.rotation * MVec3::Z;
        let (r0, r1) = fiber_radii(f);
        for node in 0..count {
            let index = leaf_idx;
            leaf_idx += 1;
            let t = (node as f64 + 0.55) / (count as f64 + 0.35);
            let angle = node as f64 * 2.399963229728653 + random(index, 31) * 0.42;
            let radial = f.rest.rotation * MVec3::new(angle.cos(), angle.sin(), 0.0);
            let dir =
                (radial + MVec3::Y * (0.28 + 0.25 * random(index, 37)) + axis * 0.26).normalize();
            let normal = (MVec3::Y - dir * dir.y + radial * 0.22).normalize();
            let normal = (normal - dir * normal.dot(dir)).normalize();
            let len = leaf_length * (0.72 + 0.52 * random(index, 71));
            let petiole_len = 0.005 + 0.007 * random(index, 73);
            let rad_local = (r0 + (r1 - r0) * t as f32) as f64;
            let anchor = MVec3::Z * (size * (t - 0.5))
                + MVec3::new(
                    angle.cos() * rad_local * 0.85,
                    angle.sin() * rad_local * 0.85,
                    0.0,
                );
            push_leaf(id, f, anchor, dir, normal, len, petiole_len, sample_weight);
        }
    }

    // Short fruiting/leafy spur rosettes along secondary branches (authentic Malus domestica habit).
    for ids in &limb_cells {
        for &id in ids {
            let f = model.fiber(id).unwrap();
            let size = fiber_length(f);
            let (r0, r1) = fiber_radii(f);
            let spur_count = (size / 0.075).floor().max(1.0) as usize;
            let axis = f.rest.rotation * MVec3::Z;
            for sp in 0..spur_count {
                let st = (sp as f64 + 0.5) / spur_count.max(1) as f64;
                let base_ang = (id as f64 * 1.9 + sp as f64 * 2.399963) % std::f64::consts::TAU;
                let rad_local = (r0 + (r1 - r0) * st as f32) as f64;
                let spur_anchor = MVec3::Z * (size * (st - 0.5))
                    + MVec3::new(
                        base_ang.cos() * rad_local * 0.9,
                        base_ang.sin() * rad_local * 0.9,
                        0.0,
                    );
                let spur_out = f.rest.rotation * MVec3::new(base_ang.cos(), base_ang.sin(), 0.0);
                let rosette_n = 4 + ((id as usize + sp) % 3); // 4..6 leaves per spur rosette
                for rj in 0..rosette_n {
                    let index = leaf_idx;
                    leaf_idx += 1;
                    let ra = base_ang + rj as f64 * 2.399963229728653 + random(index, 41) * 0.35;
                    let fan = f.rest.rotation * MVec3::new(ra.cos(), ra.sin(), 0.0);
                    let dir = (spur_out * 0.55
                        + fan * 0.65
                        + MVec3::Y * (0.20 + 0.35 * random(index, 43))
                        + axis * 0.15)
                        .normalize();
                    let normal = (MVec3::Y - dir * dir.y + fan * 0.25).normalize();
                    let normal = (normal - dir * normal.dot(dir)).normalize();
                    let len = leaf_length * (0.68 + 0.48 * random(index, 71));
                    let petiole_len = 0.004 + 0.005 * random(index, 73);
                    push_leaf(id, f, spur_anchor, dir, normal, len, petiole_len, 0.55);
                }
            }
        }
    }

    SingleCanopy {
        model,
        trunk_cells,
        twigs,
        leaves,
        attachments,
        particles,
    }
}

/// Capsule/sphere collider in Bevy Y-up world coordinates used for leaf, branch, and apple physics.
#[derive(Clone, Copy, Debug)]
pub struct SceneCollider {
    pub a: MVec3,
    pub b: MVec3,
    pub radius: Real,
    pub vel: MVec3,
}

impl SceneCollider {
    #[inline]
    pub fn sphere(center: MVec3, radius: Real, vel: MVec3) -> Self {
        Self {
            a: center,
            b: center,
            radius,
            vel,
        }
    }

    #[inline]
    pub fn capsule(a: MVec3, b: MVec3, radius: Real, vel: MVec3) -> Self {
        Self { a, b, radius, vel }
    }

    #[inline]
    pub fn closest_point(&self, p: MVec3) -> MVec3 {
        let ab = self.b - self.a;
        let len2 = ab.length_squared();
        if len2 < 1e-12 {
            self.a
        } else {
            let t = ((p - self.a).dot(ab) / len2).clamp(0.0, 1.0);
            self.a + ab * t
        }
    }
}

/// Live branch attachment point for a harvestable or canopy apple on a `StrandModel` fiber.
#[derive(Clone, Copy, Debug)]
pub struct BranchAppleMount {
    pub fiber_id: u64,
    pub local_anchor: MVec3,
    local_stem_axis: MVec3,
    stem_length: Real,
}

#[derive(Clone, Copy)]
pub struct FruitMount {
    pub anchor: MVec3,
    pub stem_axis: MVec3,
    pub stem_length: Real,
}

impl FruitMount {
    pub fn socket(self) -> MVec3 {
        self.anchor - self.stem_axis * self.stem_length
    }

    pub fn fruit_pose(self, stem_socket_z: Real, yaw: Real) -> MTransform {
        let rotation =
            MQuat::from_rotation_arc(MVec3::Z, self.stem_axis) * MQuat::from_rotation_z(yaw);
        MTransform::new(
            self.socket() - rotation * MVec3::Z * stem_socket_z,
            rotation,
        )
    }
}

fn fruit_mount_on_fiber(
    fiber: &Fiber,
    rod_z: Real,
    outward: MVec3,
    angles: [Real; 2],
    seed: usize,
) -> BranchAppleMount {
    let theta = angles[0] + (angles[1] - angles[0]) * random(seed, 4721);
    let out = MQuat::from_rotation_y((random(seed, 4723) - 0.5) * 1.05) * outward;
    let growth = (out * theta.to_radians().sin() - MVec3::Y * theta.to_radians().cos()).normalize();
    let orientation = fiber.motion.pose.rotation;
    let growth_local = orientation.conjugate() * growth;
    let radial = growth_local.with_z(0.0).normalize_or(MVec3::X);
    let (near, far) = fiber_radii(fiber);
    let along = (0.5 + rod_z / fiber_length(fiber)).clamp(0.0, 1.0);
    let radius = Real::from(near) + along * Real::from(far - near);
    BranchAppleMount {
        fiber_id: fiber.id,
        local_anchor: MVec3::Z * rod_z + radial * (0.93 * radius),
        local_stem_axis: -growth_local,
        stem_length: 0.012 + random(seed, 4725) * 0.009,
    }
}

fn fruit_mount_world(fiber: &Fiber, mount: BranchAppleMount, shift: MVec3) -> FruitMount {
    let pose = fiber.motion.pose;
    FruitMount {
        anchor: y_up_to_z_up_mvec(pose.transform_point(mount.local_anchor) + shift),
        stem_axis: y_up_to_z_up_mvec(pose.rotation * mount.local_stem_axis).normalize(),
        stem_length: mount.stem_length,
    }
}

const ORCHARD_ROWS: usize = 14;
const TREES_PER_ROW: usize = 35;

pub fn orchard_row_x(right_row: Real, row: i32) -> Real {
    let spacing = super::fleet_layout::ROW_SPACING;
    if row >= 0 {
        right_row + Real::from(row) * spacing
    } else {
        -2.20 + Real::from(row + 1) * spacing
    }
}

pub fn orchard_background_sites(right_row: Real) -> Vec<(MVec3, Real)> {
    let mut trees = Vec::with_capacity(ORCHARD_ROWS * TREES_PER_ROW - 3);
    for (row_index, row) in (-6..8).enumerate() {
        let x = orchard_row_x(right_row, row);
        for (station_index, slot) in (-24..11).enumerate() {
            if (row == 0 && (slot == 0 || slot == -1)) || (row == -1 && slot == -1) {
                continue;
            }
            let stagger = if row % 2 == 0 { 0.0 } else { 1.30 };
            let headland = if row == 0 && slot > 0 {
                2.5
            } else if row == -1 && slot >= 0 {
                3.5
            } else {
                0.0
            };
            let seed = 10 + row_index * TREES_PER_ROW + station_index;
            let z = Real::from(slot) * 2.5 + stagger + headland;
            let pos = MVec3::new(
                x + (random(seed, 3101) - 0.5) * 0.19,
                0.0,
                z + (random(seed, 3103) - 0.5) * 0.22,
            );
            trees.push((pos, std::f64::consts::TAU * random(seed, 2701)));
        }
    }
    trees
}

#[cfg(test)]
mod orchard_layout_tests {
    use super::*;

    #[test]
    fn orchard_stations_keep_the_live_rows_and_aisle_clear() {
        let trees = orchard_background_sites(1.08);
        assert_eq!(trees.len() + 3, 490);
        let live = [
            MVec3::new(1.08, 0.0, 0.0),
            MVec3::new(1.16, 0.0, -2.5),
            MVec3::new(-2.20, 0.0, -1.2),
        ];
        for (i, (p, _)) in trees.iter().enumerate() {
            assert!(live.iter().all(|site| site.distance(*p) > 2.2));
            assert!(trees[i + 1..].iter().all(|(q, _)| p.distance(*q) > 2.2));
            assert!(p.x < -2.10 || p.x > 0.98);
        }
    }

    #[test]
    fn inclined_fruit_socket_meets_the_peduncle() {
        let axis = MVec3::new(1.0, 0.0, 1.0).normalize();
        let mount = FruitMount {
            anchor: MVec3::new(1.0, 0.4, 1.3),
            stem_axis: axis,
            stem_length: 0.017,
        };
        let pose = mount.fruit_pose(0.034, 2.0);
        assert!(
            pose.transform_point(MVec3::Z * 0.034)
                .distance(mount.socket())
                < 1e-10
        );
        assert!(((mount.anchor - pose.position).normalize().dot(axis) - 1.0).abs() < 1e-10);
        assert!(
            ((pose.rotation * MVec3::Z).dot(MVec3::Z).acos().to_degrees() - 45.0).abs() < 1e-10
        );
    }
}

/// Visual dimensions of one `Fiber` segment for building tapered bark capsule meshes.
#[derive(Clone, Copy, Debug)]
pub struct FiberVisualSpec {
    pub fiber_id: u64,
    pub r0: f32,
    pub r1: f32,
    pub length: f32,
    pub bark_layer: u8,
}

/// Live multi-tree GPU orchard simulation running Molla's exact `GpuAir` + `GpuAttachments` +
/// `GpuStrands` coupled pipeline from `orchard_sim.rs`.
pub struct DynamicAppleTree {
    engine: Engine,
    pub model: StrandModel,
    gpu_strands: GpuStrands,
    wood_junctions: BTreeSet<(u64, u64)>,
    pub branch_contact_steps: usize,
    air: GpuAir,
    grid: Grid,
    forces: AirForces,
    gpu_attachments: GpuAttachments,
    pub fiber_specs: Vec<FiberVisualSpec>,
    pub leaves: Vec<LeafRecord>,
    pub particles: Vec<Particle>,
    pub leaf_deflect: Vec<MVec3>,
    leaf_deflect_vel: Vec<MVec3>,
    leaf_pruned: Vec<bool>,
    cached_wood_wind: Vec<(u64, MVec3, MVec3)>,
    hero_fiber_stride: u64,
    pub harvest_mounts: Vec<BranchAppleMount>,
    pub canopy_mounts: Vec<BranchAppleMount>,
    pub static_bg_sites: Vec<(MVec3, f64)>,
    front_row_x: Real,
    last_ambient: MVec3,
    tick: usize,
    pub time_s: f64,
}

impl DynamicAppleTree {
    /// Build the three live trees along the robot aisle and place the stationary rows.
    pub fn build(_unused_base: MVec3, _unused_scale: Real) -> Self {
        let base = build_single_scanned_canopy(LEAF_SPACING, LEAF_LENGTH);
        let root_center = base
            .model
            .fibers()
            .iter()
            .find(|f| f.pin.is_some())
            .unwrap()
            .center();
        let axis = MVec3::new(root_center.x, 0.0, root_center.z);

        // Find the natural alley distance & yaw for untouched Tree 0 so outer fruiting branches
        // reach cleanly into the Husky-mounted Panda workspace while clearing the Husky body.
        let mut best_hero = (1.16f64, 0.0f64, -1_000_000i32);
        for &hero_x in &[1.02, 1.10, 1.18, 1.26] {
            for k in 0..32 {
                let yaw = std::f64::consts::TAU * (k as f64) / 32.0;
                let turn = MQuat::from_rotation_y(yaw);
                let xf = MTransform::new(MVec3::new(hero_x, 0.0, 0.0) + axis - turn * axis, turn);
                let mut reach_hits = 0i32;
                let mut robot_penalties = 0i32;
                for f in base.model.fibers() {
                    let p = xf.transform_point(f.center());
                    if p.x < 0.38 && p.y < 1.22 && p.z > -0.45 && p.z < 0.62 {
                        robot_penalties += 1;
                    }
                    if f.id != 0
                        && !base.trunk_cells.contains(&f.id)
                        && (0.48..=0.68).contains(&p.x)
                        && (0.76..=1.22).contains(&p.y)
                        && (-0.24..=0.24).contains(&p.z)
                    {
                        reach_hits += 1;
                    }
                }
                let score = reach_hits * 25 - robot_penalties * 60;
                if score > best_hero.2 {
                    best_hero = (hero_x, yaw, score);
                }
            }
        }
        let (hero_x, hero_yaw, _) = best_hero;

        let sites: [(MVec3, f64); 3] = [
            (MVec3::new(hero_x, 0.0, 0.0), hero_yaw),
            (MVec3::new(hero_x + 0.08, 0.0, -2.5), hero_yaw + 0.10),
            (
                MVec3::new(-2.20, 0.0, -1.2),
                std::f64::consts::TAU * random(3, 2701),
            ),
        ];
        let static_bg_sites = orchard_background_sites(hero_x);

        let fiber_stride = base.model.fibers().iter().map(|f| f.id).max().unwrap() + 1;
        let bond_stride = base.model.bonds().iter().map(|b| b.id).max().unwrap() + 1;
        let trunk_set: BTreeSet<u64> = base.trunk_cells.iter().copied().collect();
        let twig_set: BTreeSet<u64> = base.twigs.iter().copied().collect();

        let mut fibers = Vec::new();
        let mut bonds = Vec::new();
        let mut fiber_specs = Vec::new();
        let mut leaves = Vec::new();
        let mut particles = Vec::new();
        let mut attachments = Vec::new();

        for (tree_idx, &(site, yaw)) in sites.iter().enumerate() {
            let turn = MQuat::from_rotation_y(yaw);
            let xf = MTransform::new(site + axis - turn * axis, turn);
            let id_off = tree_idx as u64 * fiber_stride;

            for orig in base.model.fibers() {
                let mut f = orig.clone();
                f.id += id_off;
                f.rest = xf.compose(&f.rest);
                f.motion.pose = xf.compose(&f.motion.pose);
                f.motion.linear_velocity = xf.rotation * f.motion.linear_velocity;
                f.motion.angular_velocity = xf.rotation * f.motion.angular_velocity;
                if let Some(pin) = &mut f.pin {
                    pin.pose = xf.compose(&pin.pose);
                }
                let (r0, r1) = fiber_radii(&f);
                let len = fiber_length(&f) as f32;
                let bark_layer = if trunk_set.contains(&orig.id) {
                    0
                } else if twig_set.contains(&orig.id) {
                    2
                } else {
                    1
                };
                fiber_specs.push(FiberVisualSpec {
                    fiber_id: f.id,
                    r0,
                    r1,
                    length: len,
                    bark_layer,
                });
                fibers.push(f);
            }
            for orig in base.model.bonds() {
                let mut b = orig.clone();
                let is_twig = b.fibers.iter().any(|id| twig_set.contains(id));
                let is_trunk = b.fibers.iter().all(|id| trunk_set.contains(id));
                let avg_r = b
                    .fibers
                    .iter()
                    .filter_map(|&fid| base.model.fiber(fid))
                    .map(|f| {
                        let (r0, r1) = fiber_radii(f);
                        0.5 * (r0 + r1) as f64
                    })
                    .sum::<f64>()
                    * 0.5;
                let thin_frac = ((0.015 - avg_r) / 0.011).clamp(0.0, 1.0);
                let bend_flex = if is_trunk {
                    TRUNK_FLEXIBILITY
                } else if is_twig {
                    TWIG_FLEXIBILITY
                } else {
                    SCAFFOLD_FLEXIBILITY
                        + (OUTER_BRANCH_FLEXIBILITY - SCAFFOLD_FLEXIBILITY) * thin_frac
                };
                b.material.rotation.x *= bend_flex;
                b.material.rotation.y *= bend_flex;
                b.material.rotation.z *= WOOD_TORSION_FLEX;
                b.material.damping = if is_twig {
                    8.1
                } else if is_trunk {
                    8.0
                } else {
                    7.3
                };
                b.id += tree_idx as u64 * bond_stride;
                b.fibers = b.fibers.map(|id| id + id_off);
                bonds.push(b);
            }
            for orig in &base.leaves {
                let mut leaf = orig.clone();
                leaf.owner += id_off;
                leaf.rest = xf.compose(&leaf.rest);
                leaf.released_direction = xf.rotation * leaf.released_direction;
                leaf.released_normal = xf.rotation * leaf.released_normal;
                leaf.tint = (leaf.tint + tree_idx as f64 * 0.137).fract();
                leaf.linear_tint = leaf_linear_tint(leaf.tint);
                leaves.push(leaf);
            }
            for orig in &base.particles {
                let mut p = *orig;
                p.position = xf.transform_point(p.position);
                p.velocity = xf.rotation * p.velocity;
                particles.push(p);
            }
            attachments.extend_from_slice(&base.attachments);
        }

        // Exact `orchard_sim::hold_leaves` setup: natural petiole bending & torsion dynamics.
        for (i, ((p, leaf), a)) in particles
            .iter_mut()
            .zip(&leaves)
            .zip(&mut attachments)
            .enumerate()
        {
            let direction = leaf.released_direction.normalize();
            let normal = (leaf.released_normal - direction * leaf.released_normal.dot(direction))
                .normalize();
            let body = LeafBody {
                frame: BladeFrame {
                    direction,
                    normal,
                    angular_velocity: MVec3::ZERO,
                },
                length: leaf.length,
                width: leaf.length * 0.6,
                area: a.mass * (8.0 + 5.0 * random(i, 1901)),
                camber: leaf.length * (0.03 + 0.05 * random(i, 1902)),
            };
            let [low, high] = PETIOLE_BENDING_HZ;
            a.petiole = Some(Petiole {
                sheltering: PETIOLE_SHELTERING,
                ..Petiole::from_frequency(
                    a.mass,
                    body,
                    leaf.offset.length() - 0.5 * leaf.length,
                    low + (high - low) * random(i, 1903),
                    PETIOLE_TWIST_TO_BEND,
                    PETIOLE_DAMPING_RATIO,
                )
            });
            p.position += LeafConfig::default().gravity * (a.mass / a.stiffness);
            p.leaf = Some(body);
        }

        let model = StrandModel::new(fibers, bonds).expect("build live orchard strand model");
        let engine = Engine::new_gpu().expect("initialize Molla Vulkan GPU engine");

        let mut gpu_attachments =
            GpuAttachments::new(&engine, attachments, &particles).expect("GpuAttachments");
        let gpu_limits = GpuStrandLimits {
            contact_pairs: 262_144,
            ..Default::default()
        };
        let mut gpu_strands =
            GpuStrands::with_limits(&engine, model.clone(), gpu_limits).expect("GpuStrands");
        let model = gpu_strands
            .snapshot(&engine)
            .expect("initial wood snapshot");

        // Compact 3D Eulerian turbulent wind volume spanning all 3 foreground live trees + alley.
        let grid = Grid::new([40, 26, 48], 0.15, MVec3::new(-3.2, 0.0, -5.0)).expect("Air grid");
        let mut air_cfg = AirConfig::new(grid);
        air_cfg.exterior_decay_length = EXTERIOR_WAKE_LENGTH;
        let init_ambient = MVec3::new(1.35, 0.0, 0.40);
        air_cfg.ambient = init_ambient;
        air_cfg.gust_strength = 0.65;
        air_cfg.turbulence_strength = TURBULENCE_STRENGTH;
        let air = GpuAir::new(&engine, &AirState::new(air_cfg).expect("AirState")).expect("GpuAir");
        gpu_attachments
            .couple_air(&engine, &air.coupling())
            .expect("couple GpuAttachments to GpuAir");

        let n_leaves = leaves.len();
        let mut orchard = Self {
            engine,
            model,
            gpu_strands,
            wood_junctions: BTreeSet::new(),
            branch_contact_steps: 0,
            air,
            grid,
            forces: AirForces::new(grid),
            gpu_attachments,
            fiber_specs,
            leaves,
            particles,
            leaf_deflect: vec![MVec3::ZERO; n_leaves],
            leaf_deflect_vel: vec![MVec3::ZERO; n_leaves],
            leaf_pruned: vec![false; n_leaves],
            cached_wood_wind: Vec::new(),
            hero_fiber_stride: fiber_stride,
            harvest_mounts: Vec::new(),
            canopy_mounts: Vec::new(),
            static_bg_sites,
            front_row_x: hero_x,
            last_ambient: init_ambient,
            tick: 0,
            time_s: 0.0,
        };

        orchard.settle_initial();
        orchard.wood_junctions = branch_junctions(&orchard.model, &orchard.fiber_specs);
        orchard.select_apple_mounts(fiber_stride, &trunk_set, sites.map(|site| site.0));
        orchard
    }

    fn settle_initial(&mut self) {
        for _ in 0..30 {
            self.step_internal(ORCHARD_DT, false, SETTLING_STRENGTH_SCALE, None, &[], &[]);
        }
        self.tick = 0;
        self.time_s = 0.0;
    }

    fn select_apple_mounts(
        &mut self,
        fiber_stride: u64,
        trunk_set: &BTreeSet<u64>,
        sites: [MVec3; 3],
    ) {
        let mut harvest_candidates: [Vec<(BranchAppleMount, MVec3)>; 2] = Default::default();
        let mut canopy_candidates: Vec<(BranchAppleMount, MVec3)> = Vec::new();
        for f in self.model.fibers() {
            let local_id = f.id % fiber_stride;
            if trunk_set.contains(&local_id) {
                continue;
            }
            let tree = (f.id / fiber_stride) as usize;
            let len = fiber_length(f);
            let axis_y = (f.motion.pose.rotation * MVec3::Z).y.abs();
            for (slot, &frac) in [-0.30, 0.0, 0.30].iter().enumerate() {
                let local = MVec3::new(0.0, 0.0, len * frac);
                let p = f.motion.pose.transform_point(local);
                let station_z = -2.5 * tree as Real;
                if tree < harvest_candidates.len()
                    && (0.42..=0.83).contains(&p.x)
                    && (0.85..=1.74).contains(&p.y)
                    && (-0.65..=0.55).contains(&(p.z - station_z))
                {
                    harvest_candidates[tree].push((
                        fruit_mount_on_fiber(
                            f,
                            local.z,
                            -MVec3::X,
                            [22.0, 43.0],
                            f.id as usize * 3 + slot,
                        ),
                        p,
                    ));
                } else if tree != 0 && p.y > 0.84 && p.y < 2.55 && axis_y < 0.84 {
                    canopy_candidates.push((
                        fruit_mount_on_fiber(
                            f,
                            local.z,
                            (p - sites[tree]).with_y(0.0).normalize_or(-MVec3::X),
                            [7.0, 55.0],
                            f.id as usize * 3 + slot,
                        ),
                        p,
                    ));
                }
            }
        }

        let mut harvest_world = Vec::new();
        for (tree, mut candidates) in harvest_candidates.into_iter().enumerate() {
            let reach = |p: MVec3| {
                (p.x - 0.54).hypot(p.z + 2.5 * tree as Real - 0.02) + (p.y - 1.10).abs() * 0.25
            };
            candidates.sort_by(|(_, a), (_, b)| reach(*a).total_cmp(&reach(*b)));
            let mut scored = Vec::new();
            for (m, p) in candidates {
                if scored
                    .iter()
                    .any(|&(_, _, _, q): &(usize, Real, BranchAppleMount, MVec3)| {
                        q.distance(p) < 0.08
                    })
                {
                    continue;
                }
                let p_v3 = Vec3::new(p.x as f32, p.y as f32 - 0.050, p.z as f32);
                let (_, _, occ) =
                    self.best_clear_macro_pose(p_v3, 0.36, 4.5, 0.14, 1.35, 4.85, &[]);
                scored.push((occ, reach(p), m, p));
                if scored.len() == 24 {
                    break;
                }
            }
            scored.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
            let mut selected = 0;
            for (_, _, mount, world) in scored {
                if harvest_world
                    .iter()
                    .all(|q: &MVec3| q.distance(world) > 0.14)
                {
                    self.harvest_mounts.push(mount);
                    harvest_world.push(world);
                    selected += 1;
                    if selected == if tree == 0 { 2 } else { 7 } {
                        break;
                    }
                }
            }
        }
        if self.harvest_mounts.is_empty()
            && let Some(f) = self
                .model
                .fibers()
                .iter()
                .filter(|f| f.id < fiber_stride && !trunk_set.contains(&f.id))
                .min_by(|a, b| {
                    a.center()
                        .distance_squared(MVec3::new(0.56, 0.60, 0.0))
                        .total_cmp(&b.center().distance_squared(MVec3::new(0.56, 0.60, 0.0)))
                })
        {
            self.harvest_mounts.push(fruit_mount_on_fiber(
                f,
                0.0,
                -MVec3::X,
                [23.0, 40.0],
                f.id as usize,
            ));
            harvest_world.push(f.center());
        }

        let mut canopy_world = Vec::new();
        for (mount, w) in canopy_candidates {
            if harvest_world.iter().all(|h| h.distance(w) > 0.12)
                && canopy_world.iter().all(|q: &MVec3| q.distance(w) > 0.16)
            {
                self.canopy_mounts.push(mount);
                canopy_world.push(w);
                if self.canopy_mounts.len() >= 72 {
                    break;
                }
            }
        }

        // Light fruit-zone sun-exposure thinning along the macro camera sightline for the first 2 hero apples
        // (removes only the ~4-10 leaves directly blocking the alley camera view out of 9,867 leaves).
        for &m in self.harvest_mounts.iter().take(2) {
            let p_zup = self.fruit_mount(m).fruit_pose(0.033, 0.0).position;
            let apple_c = z_up_to_y_up_mvec(p_zup);
            let p_v3 = Vec3::new(apple_c.x as f32, apple_c.y as f32, apple_c.z as f32);
            let (cy, cp, _) = self.best_clear_macro_pose(p_v3, 0.34, 2.25, 0.14, 1.35, 4.85, &[]);
            let cam = apple_c
                + MVec3::new(
                    (0.36 * cp.cos() * cy.cos()) as f64,
                    (0.36 * cp.sin()) as f64,
                    (0.36 * cp.cos() * cy.sin()) as f64,
                );
            let seg = apple_c - cam;
            let seg_len = seg.length().max(1e-4);
            let ray = seg / seg_len;
            for (i, pt) in self.particles.iter().enumerate() {
                let rel = pt.position - cam;
                let along = rel.dot(ray);
                if along > 0.0 && along < seg_len + 0.02 {
                    let perp = (rel - ray * along).length();
                    if perp < 0.13 {
                        self.leaf_pruned[i] = true;
                    }
                }
            }
        }
    }

    /// World position of a branch mount in Molla Z-up coordinates (for robot + apple coupling).
    pub fn mount_world_zup(&self, mount: BranchAppleMount) -> MVec3 {
        self.fruit_mount(mount).anchor
    }

    pub fn fruit_mount(&self, mount: BranchAppleMount) -> FruitMount {
        fruit_mount_world(
            self.model
                .fiber(mount.fiber_id)
                .expect("orchard branch mount"),
            mount,
            MVec3::ZERO,
        )
    }

    pub fn tree_index(&self, mount: BranchAppleMount) -> u64 {
        mount.fiber_id / self.hero_fiber_stride
    }

    pub fn engine(&self) -> &Engine {
        &self.engine
    }

    pub fn front_row_x(&self) -> Real {
        self.front_row_x
    }

    pub fn wait_idle(&self) {
        self.engine
            .device()
            .unwrap()
            .poll(wgpu::PollType::wait_indefinitely())
            .expect("drain orchard simulation queue");
        self.engine
            .check_device()
            .expect("orchard simulation device");
    }

    /// Live hero-tree wood branch capsules `(fiber_id, p_a, p_b, radius)` in Molla Z-up coordinates.
    pub fn hero_branch_capsules_zup(&self) -> Vec<(u64, MVec3, MVec3, Real)> {
        let mut out = Vec::with_capacity(self.hero_fiber_stride as usize * 2);
        for f in self.model.fibers() {
            if f.id >= 2 * self.hero_fiber_stride {
                continue;
            }
            let len = fiber_length(f);
            let (r0, r1) = fiber_radii(f);
            let rad = (0.5 * (r0 + r1) as f64).max(0.005);
            let axis = f.motion.pose.rotation * MVec3::Z;
            let pa_y = f.center() - axis * (len * 0.48);
            let pb_y = f.center() + axis * (len * 0.48);
            out.push((f.id, y_up_to_z_up_mvec(pa_y), y_up_to_z_up_mvec(pb_y), rad));
        }
        out
    }

    pub fn attached_leaf_count(&self) -> usize {
        self.particles.iter().filter(|p| p.attached).count()
    }

    /// Pick the `(yaw, pitch)` orbit angle with the fewest leaves/branches/arm links occluding
    /// the sightline from the camera to `target_yup` at `dist` meters.
    pub fn best_clear_macro_pose(
        &self,
        target_yup: Vec3,
        dist: f32,
        pref_yaw: f32,
        pref_pitch: f32,
        yaw_min: f32,
        yaw_max: f32,
        arm_pts_yup: &[Vec3],
    ) -> (f32, f32, usize) {
        let tgt = MVec3::new(
            target_yup.x as f64,
            target_yup.y as f64,
            target_yup.z as f64,
        );
        let mut best = (f64::INFINITY, pref_yaw, pref_pitch, usize::MAX);
        let pitch_samples = [
            pref_pitch - 0.12,
            pref_pitch,
            pref_pitch + 0.14,
            pref_pitch + 0.28,
        ];
        for k in 0..25 {
            let frac = k as f32 / 24.0;
            let yaw = yaw_min + (yaw_max - yaw_min) * frac;
            for &pitch in &pitch_samples {
                let p_clamped = pitch.clamp(-0.08, 0.46);
                let cp = p_clamped.cos();
                let off = MVec3::new(
                    (dist * cp * yaw.cos()) as f64,
                    (dist * p_clamped.sin()) as f64,
                    (dist * cp * yaw.sin()) as f64,
                );
                let cam = tgt + off;
                let seg = tgt - cam;
                let seg_len = seg.length().max(1e-4);
                let ray = seg / seg_len;
                let end = tgt - 0.016 * ray;
                let sight = SceneCollider::capsule(cam, end, 0.0, MVec3::ZERO);
                let mut hits = 0;
                for (i, (leaf, pt)) in self.leaves.iter().zip(&self.particles).enumerate() {
                    if self.leaf_pruned[i]
                        || sight
                            .closest_point(pt.position)
                            .distance_squared(pt.position)
                            > (leaf.length + 0.04).powi(2)
                    {
                        continue;
                    }
                    let (mesh, _, _) =
                        leaf_blade_geometry(leaf, pt, self.leaf_deflect[i], &self.model);
                    let at = |i: usize| MVec3::from_array(mesh[i].map(f64::from));
                    let hit = [
                        [0, 3, 1],
                        [1, 3, 4],
                        [1, 4, 2],
                        [2, 4, 5],
                        [3, 6, 4],
                        [4, 6, 7],
                        [4, 7, 5],
                        [5, 7, 8],
                    ]
                    .into_iter()
                    .any(|ids| ray_triangle(cam, ray, seg_len - 0.016, ids.map(at)));
                    hits += usize::from(hit);
                }
                for spec in &self.fiber_specs {
                    let f = self.model.fiber(spec.fiber_id).unwrap();
                    let center = f.motion.pose.position;
                    let radius = Real::from(spec.r0.max(spec.r1));
                    let half = Real::from(spec.length) * 0.5;
                    if sight.closest_point(center).distance_squared(center)
                        > (half + radius).powi(2)
                    {
                        continue;
                    }
                    let axis = f.motion.pose.rotation * MVec3::Z * half;
                    let (p, q) = segment_witness(cam, end, center - axis, center + axis);
                    hits += usize::from(p.distance_squared(q) < radius.powi(2));
                }
                for (i, link) in arm_pts_yup.windows(2).enumerate() {
                    let a = MVec3::from_array(link[0].to_array().map(f64::from));
                    let b = MVec3::from_array(link[1].to_array().map(f64::from));
                    let (p, q) = segment_witness(cam, end, a, b);
                    hits += usize::from(p.distance(q) < 0.074 - (i as Real) * 0.0048);
                }
                let behind_arm = (yaw - std::f32::consts::PI).abs();
                let ang_bias = ((yaw - pref_yaw).abs() as f64) * 0.14
                    + ((p_clamped - pref_pitch).abs() as f64) * 0.30
                    + f64::from((0.55 - behind_arm).max(0.0));
                let score = 10.0 * hits as Real + ang_bias;
                if score < best.0 {
                    best = (score, yaw, p_clamped, hits);
                }
            }
        }
        (best.1, best.2, best.3)
    }

    /// Step the live trees with wind, stem reactions, and robot and fruit contacts.
    pub fn step(
        &mut self,
        dt: Real,
        wind_yup: MVec3,
        stem_reaction: (u64, MVec3, MVec3),
        leaf_colliders: &[SceneCollider],
        arm_colliders: &[SceneCollider],
    ) {
        // Map Gearbox weather wind into a natural orchard breeze matching `orchard_sim.rs`.
        let speed = wind_yup.length();
        let target_ambient = if speed > 0.05 {
            (wind_yup / speed) * (speed * 0.55).clamp(0.8, 2.8)
        } else {
            MVec3::new(1.2, 0.0, 0.35)
        };
        if target_ambient.distance(self.last_ambient) > 0.08 {
            let _ = self.air.set_background(target_ambient, 0.65);
            self.last_ambient = target_ambient;
        }
        self.step_internal(
            dt,
            true,
            LEAF_STRENGTH_SCALE,
            Some(stem_reaction),
            leaf_colliders,
            arm_colliders,
        );
    }

    fn step_internal(
        &mut self,
        dt: Real,
        with_wind: bool,
        strength_scale: f64,
        stem_reaction: Option<(u64, MVec3, MVec3)>,
        leaf_colliders: &[SceneCollider],
        arm_colliders: &[SceneCollider],
    ) {
        self.time_s += dt;
        self.tick += 1;
        self.forces.clear();

        // 1. Leaf anchors and rest blade frames from live flexing wood fibers.
        let mut anchors = Vec::with_capacity(self.leaves.len());
        let mut blade_frames = Vec::with_capacity(self.leaves.len());
        for (leaf, p) in self.leaves.iter_mut().zip(&self.particles) {
            if let Some(f) = self.model.fiber(leaf.owner) {
                let position = f.motion.pose.transform_point(leaf.anchor + leaf.offset);
                if p.attached {
                    leaf.released_direction = f.motion.pose.rotation * leaf.direction;
                    leaf.released_normal = f.motion.pose.rotation * leaf.normal;
                    let rot = f.motion.pose.rotation;
                    let dir = (rot * leaf.direction).normalize();
                    let nrm = rot * leaf.normal;
                    let nrm = (nrm - dir * nrm.dot(dir)).normalize();
                    blade_frames.push(BladeFrame {
                        direction: dir,
                        normal: nrm,
                        angular_velocity: f.motion.angular_velocity,
                    });
                } else {
                    blade_frames.push(p.leaf.unwrap().frame);
                }
                anchors.push(Anchor {
                    position,
                    velocity: f.motion.linear_velocity
                        + f.motion.angular_velocity.cross(position - f.center()),
                    valid: true,
                });
            } else {
                anchors.push(Anchor {
                    position: p.position,
                    velocity: p.velocity,
                    valid: false,
                });
                blade_frames.push(p.leaf.unwrap().frame);
            }
        }

        // 2. Step all ~5,500 6-DOF leaves on GPU coupled directly to the 3D turbulent `GpuAir` field!
        let leaf_cfg = LeafConfig {
            dt,
            strength_scale,
            ..Default::default()
        };
        if with_wind {
            let _ = self.gpu_attachments.step_coupled_blades(
                &self.engine,
                &anchors,
                leaf_cfg,
                &blade_frames,
                Some(dt / AIR_DT),
            );
        } else {
            let still = vec![MVec3::ZERO; self.particles.len()];
            let _ = self.gpu_attachments.step_spatial_blades(
                &self.engine,
                &anchors,
                leaf_cfg,
                &still,
                &blade_frames,
            );
        }
        let Ok(next_particles) = self.gpu_attachments.snapshot(&self.engine) else {
            return;
        };

        // 3. Aggregate two-way aerodynamic leaf-drag impulses per wooden fiber (`-p.force * dt`) + wood `CylinderDrag`.
        let mut by_fiber: std::collections::HashMap<u64, (MVec3, MVec3, f64)> =
            std::collections::HashMap::with_capacity(self.model.fibers().len());
        for (p, leaf) in next_particles.iter().zip(&self.leaves) {
            if p.attached
                && let Some(f) = self.model.fiber(leaf.owner)
            {
                let imp = -p.force * dt;
                let w = imp.length();
                if w > 1e-12 {
                    let pt = f.motion.pose.transform_point(leaf.anchor);
                    let entry =
                        by_fiber
                            .entry(leaf.owner)
                            .or_insert((MVec3::ZERO, MVec3::ZERO, 0.0));
                    entry.0 += imp;
                    entry.1 += pt * w;
                    entry.2 += w;
                }
            }
        }
        let mut impulses: Vec<(u64, MVec3, MVec3)> = by_fiber
            .into_iter()
            .filter_map(|(fid, (sum_imp, sum_pt, sum_w))| {
                let f = self.model.fiber(fid)?;
                let max_imp = (f.mass.mass * 0.45).max(1e-4);
                let ilen = sum_imp.length();
                let clamped = if ilen > max_imp {
                    sum_imp * (max_imp / ilen)
                } else {
                    sum_imp
                };
                Some((fid, sum_pt / sum_w, clamped))
            })
            .collect();

        if with_wind && self.tick % 2 == 0 {
            self.cached_wood_wind.clear();
            let mut wood_pts = Vec::with_capacity(self.model.fibers().len() * 2);
            let mut queries = Vec::with_capacity(self.model.fibers().len() * 2);
            for f in self.model.fibers() {
                let mut lo = Real::INFINITY;
                let mut hi = Real::NEG_INFINITY;
                let mut max_r = 0.0f64;
                for v in f.shape.vertices() {
                    lo = lo.min(v.z);
                    hi = hi.max(v.z);
                    max_r = max_r.max(v.x.hypot(v.y));
                }
                let axis = f.motion.pose.rotation * MVec3::Z;
                for side in [-1.0, 1.0] {
                    let pt = f.center() + axis * ((hi - lo) / 12.0f64.sqrt() * side);
                    let vel =
                        f.motion.linear_velocity + f.motion.angular_velocity.cross(pt - f.center());
                    queries.push(pt);
                    wood_pts.push((
                        f.id,
                        pt,
                        vel,
                        axis,
                        max_r,
                        hi - lo,
                        f.mass.mass,
                        f.pin.is_some(),
                    ));
                }
            }
            if let Ok(sampled_wind) = self.air.sample(&self.engine, &queries) {
                let inner = self.grid.origin() + MVec3::splat(self.grid.spacing());
                let outer = self.grid.upper() - MVec3::splat(self.grid.spacing());
                for (elem, air_v) in wood_pts.iter().zip(&sampled_wind) {
                    let &(id, pt, vel, axis, radius, len, mass, pinned) = elem;
                    if let Ok(force) = (CylinderDrag {
                        radius,
                        length: len,
                        density: 1.225,
                        transverse_coefficient: 1.1,
                        axial_coefficient: 0.8,
                    })
                    .sample_force(
                        *air_v - vel,
                        axis,
                        if pinned { 0.0 } else { mass.recip() },
                        dt,
                        0.5,
                    ) {
                        if !pinned {
                            self.cached_wood_wind.push((id, pt, force));
                        }
                        if pt.cmpge(inner).all() && pt.cmple(outer).all() {
                            let _ = self.forces.add(pt, -force * (dt * 2.0 / AIR_DT));
                        }
                    }
                }
            }
        }
        if with_wind {
            for &(id, pt, force) in &self.cached_wood_wind {
                impulses.push((id, pt, force * dt));
            }
        }

        // 4. Advance elastic wooden trunks, limbs, and twigs on GPU (`GpuStrands`) + optional robot pull.
        if let Some(reaction) = stem_reaction
            && reaction.2.length_squared() > 1e-16
        {
            impulses.push(reaction);
        }
        let speeds = apply_wood_loads(&self.model, &impulses, dt);
        if !speeds.is_empty() {
            self.model = self
                .gpu_strands
                .project_motions(&self.engine, &self.model, &speeds)
                .expect("publish orchard loads");
        }
        let step_cfg = StepConfig {
            dt,
            iterations: 6,
            gravity: MVec3::new(0.0, -2.2, 0.0),
            air_damping: 1.65,
            coupled: Some(CoupledConfig {
                nonlinear_iterations: 2,
                linear_iterations: 64,
                relative_tolerance: 2e-4,
                absolute_tolerance: 1e-8,
            }),
            contact_margin: None,
            contact_exclusion_hops: 2,
            pair_restitution: 0.0,
            ..Default::default()
        };
        self.gpu_strands
            .step(&self.engine, step_cfg)
            .expect("step elastic orchard contacts");
        let snap = self
            .gpu_strands
            .snapshot(&self.engine)
            .expect("read elastic orchard contacts");
        let projected = project_wood(
            &snap,
            &self.fiber_specs,
            arm_colliders,
            with_wind.then_some(&self.wood_junctions),
            dt,
        );
        self.branch_contact_steps += usize::from(projected.branch_contact);
        self.model = if projected.motions.is_empty() {
            snap
        } else {
            self.gpu_strands
                .project_motions(&self.engine, &snap, &projected.motions)
                .expect("publish orchard contact projection")
        };
        self.particles = next_particles;

        // 4b. Hard-projected elastic spring-damper collision physics between every leaf blade and solid apples/robot links.
        if !leaf_colliders.is_empty() {
            let k_pet = 54.0;
            let c_pet = 11.0;
            for (i, (leaf, p)) in self.leaves.iter().zip(&self.particles).enumerate() {
                if self.leaf_pruned[i] {
                    continue;
                }
                let mut disp = self.leaf_deflect[i];
                let mut vel = self.leaf_deflect_vel[i];
                let acc = -disp * k_pet - vel * c_pet;
                vel += acc * dt;
                disp += vel * dt;
                if p.attached
                    && let Some(f) = self.model.fiber(leaf.owner)
                {
                    let anchor = f.motion.pose.transform_point(leaf.anchor);
                    let extent = leaf.petiole_len + 1.15 * leaf.length;
                    let pivot_vel = f.motion.linear_velocity
                        + f.motion.angular_velocity.cross(anchor - f.center());
                    for col in leaf_colliders {
                        let pad = col.radius + 0.002;
                        if col.closest_point(anchor).distance_squared(anchor)
                            > (extent + pad).powi(2)
                        {
                            continue;
                        }
                        for _ in 0..4 {
                            let (_, base, dir, nrm) = leaf_frame(leaf, p, disp, &self.model);
                            let side = dir.cross(nrm).normalize_or_zero();
                            let mut worst = (0.0, MVec3::ZERO, MVec3::ZERO);
                            for (t, u) in BLADE_GRID_COORDS {
                                let sample =
                                    base + blade_offset(leaf, dir, nrm, side, t, u, true, true);
                                let delta = sample - col.closest_point(sample);
                                let penetration = pad - delta.length();
                                if penetration > worst.0 {
                                    worst = (penetration, sample - anchor, delta.normalize_or(nrm));
                                }
                            }
                            let (penetration, lever, normal) = worst;
                            let jac = lever.cross(normal);
                            if penetration <= 0.0 || jac.length_squared() < 1e-8 {
                                break;
                            }
                            let correction =
                                (jac * (penetration / jac.length_squared())).clamp_length_max(0.32);
                            disp = (MQuat::from_scaled_axis(correction)
                                * MQuat::from_scaled_axis(disp))
                            .to_scaled_axis()
                            .clamp_length_max(1.75);
                            let into = (pivot_vel + vel.cross(lever) - col.vel)
                                .dot(normal)
                                .min(0.0);
                            vel -= jac * (into / jac.length_squared());
                        }
                    }
                }
                self.leaf_deflect[i] = disp.clamp_length_max(1.75);
                self.leaf_deflect_vel[i] = vel.clamp_length_max(14.0);
            }
        }

        // 5. Advance 3D turbulent Eulerian wind field on GPU (`GpuAir`) at 30 Hz.
        if with_wind && self.tick % 2 == 0 {
            let _ = self.air.step(&self.engine, AIR_DT * 2.0, &self.forces);
        }
    }

    /// Build initial dynamic Bevy mesh for all 6-DOF leaves using a 9-vertex (3x3)
    /// curved, V-folded quad (covering the full alpha-masked serrated silhouette) + short petiole stem.
    pub fn build_leaf_mesh(&self) -> Mesh {
        let n = self.leaves.len();
        let verts_per_leaf = 12usize; // 9 curved 3x3 blade vertices + 3 short petiole stem vertices
        let mut positions = Vec::with_capacity(n * verts_per_leaf);
        let mut normals = Vec::with_capacity(n * verts_per_leaf);
        let mut tangents = Vec::with_capacity(n * verts_per_leaf);
        let mut uvs = Vec::with_capacity(n * verts_per_leaf);
        let mut colors = Vec::with_capacity(n * verts_per_leaf);
        let mut indices = Vec::with_capacity(n * 27);

        let petiole_color = Color::srgb(0.36, 0.34, 0.16).to_linear().to_f32_array();

        for (i, (leaf, p)) in self.leaves.iter().zip(&self.particles).enumerate() {
            let (pts, nrms, tan) = if self.leaf_pruned[i] {
                (
                    [[0.0f32; 3]; 12],
                    [[0.0, 1.0, 0.0]; 12],
                    [1.0, 0.0, 0.0, 1.0],
                )
            } else {
                leaf_blade_geometry(leaf, p, self.leaf_deflect[i], &self.model)
            };
            let col = (leaf.layer % LEAF_COLUMNS) as f32;
            let row = (leaf.layer / LEAF_COLUMNS) as f32;
            let lb = (i * verts_per_leaf) as u32;

            for m in 0..9 {
                let (t, u) = BLADE_GRID_COORDS[m];
                let [cu, cv] = leaf_cell_uv(t, u, leaf.mirror);
                positions.push(pts[m]);
                normals.push(nrms[m]);
                tangents.push(tan);
                uvs.push([
                    (col + cu) / LEAF_COLUMNS as f32,
                    (row + cv) / LEAF_ROWS as f32,
                ]);
                colors.push(leaf.linear_tint);
            }
            // Short petiole samples the opaque blade center so alpha mask keeps it solid.
            let pet_uv = [
                (col + 0.5) / LEAF_COLUMNS as f32,
                (row + 0.5) / LEAF_ROWS as f32,
            ];
            for m in 9..12 {
                positions.push(pts[m]);
                normals.push(nrms[m]);
                tangents.push(tan);
                uvs.push(pet_uv);
                colors.push(petiole_color);
            }
            // 3x3 grid (rows r=0..2, cols c=0..2) -> 4 quads = 8 triangles.
            for r in 0..2u32 {
                for c in 0..2u32 {
                    let a = lb + r * 3 + c;
                    let b = a + 1;
                    let d = a + 3;
                    let e = d + 1;
                    indices.extend_from_slice(&[a, d, b, b, d, e]);
                }
            }
            indices.extend_from_slice(&[lb + 9, lb + 10, lb + 11]);
        }

        let mut mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
        );
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
        mesh.insert_attribute(Mesh::ATTRIBUTE_TANGENT, tangents);
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
        mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
        mesh.insert_indices(Indices::U32(indices));
        mesh
    }

    /// Update all live curved 6-DOF leaf blades and short petiole stems in place.
    pub fn sync_leaf_mesh(&self, mesh: &mut Mesh) {
        let n = self.leaves.len();
        let verts_per_leaf = 12usize;
        let mut new_pos: Vec<[f32; 3]> = Vec::with_capacity(n * verts_per_leaf);
        let mut new_nrm: Vec<[f32; 3]> = Vec::with_capacity(n * verts_per_leaf);
        let mut new_tan: Vec<[f32; 4]> = Vec::with_capacity(n * verts_per_leaf);
        for (i, (leaf, p)) in self.leaves.iter().zip(&self.particles).enumerate() {
            let (pts, nrms, tan) = if self.leaf_pruned[i] {
                (
                    [[0.0f32; 3]; 12],
                    [[0.0, 1.0, 0.0]; 12],
                    [1.0, 0.0, 0.0, 1.0],
                )
            } else {
                leaf_blade_geometry(leaf, p, self.leaf_deflect[i], &self.model)
            };
            new_pos.extend_from_slice(&pts);
            new_nrm.extend_from_slice(&nrms);
            for _ in 0..verts_per_leaf {
                new_tan.push(tan);
            }
        }
        if let Some(VertexAttributeValues::Float32x3(pos)) =
            mesh.attribute_mut(Mesh::ATTRIBUTE_POSITION)
            && pos.len() == new_pos.len()
        {
            pos.copy_from_slice(&new_pos);
        }
        if let Some(VertexAttributeValues::Float32x3(nrm)) =
            mesh.attribute_mut(Mesh::ATTRIBUTE_NORMAL)
            && nrm.len() == new_nrm.len()
        {
            nrm.copy_from_slice(&new_nrm);
        }
        if let Some(VertexAttributeValues::Float32x4(tan)) =
            mesh.attribute_mut(Mesh::ATTRIBUTE_TANGENT)
            && tan.len() == new_tan.len()
        {
            tan.copy_from_slice(&new_tan);
        }
    }
}

const BLADE_GRID_COORDS: [(f64, f64); 9] = [
    (0.0, -1.0),
    (0.0, 0.0),
    (0.0, 1.0),
    (0.5, -1.0),
    (0.5, 0.0),
    (0.5, 1.0),
    (1.0, -1.0),
    (1.0, 0.0),
    (1.0, 1.0),
];

fn leaf_frame(
    leaf: &LeafRecord,
    p: &Particle,
    deflect: MVec3,
    wood: &StrandModel,
) -> (Option<MVec3>, MVec3, MVec3, MVec3) {
    let (dir, nrm) = if let Some(blade) = p.leaf {
        (blade.frame.direction, blade.frame.normal)
    } else {
        (leaf.released_direction, leaf.released_normal)
    };
    if p.attached
        && let Some(f) = wood.fiber(leaf.owner)
    {
        let aw = f.motion.pose.transform_point(leaf.anchor);
        let hinge = (p.position - aw).normalize_or(dir);
        let bend = MQuat::from_scaled_axis(deflect);
        (
            Some(aw),
            aw + (bend * hinge) * leaf.petiole_len,
            bend * dir,
            bend * nrm,
        )
    } else {
        (None, p.position - dir * (leaf.length * 0.5), dir, nrm)
    }
}

fn blade_offset(
    leaf: &LeafRecord,
    dir: MVec3,
    nrm: MVec3,
    side: MVec3,
    t: Real,
    u: Real,
    use_droop: bool,
    use_cup: bool,
) -> MVec3 {
    let droop = if use_droop {
        0.11 * leaf.droop_scale * t * t
    } else {
        0.0
    };
    let fold = if use_cup {
        0.08 * u.abs() * (1.0 - 0.35 * t)
    } else {
        0.0
    };
    leaf.length * (dir * t + side * (0.42 * leaf.width_scale * u) + nrm * (fold - droop))
}

fn leaf_blade_geometry(
    leaf: &LeafRecord,
    p: &Particle,
    deflect: MVec3,
    wood: &StrandModel,
) -> ([[f32; 3]; 12], [[f32; 3]; 12], [f32; 4]) {
    let grounded = !p.attached && p.position.y < 0.0021;
    let (anchor_w, base, dir, nrm) = leaf_frame(leaf, p, deflect, wood);
    let side = dir.cross(nrm).normalize_or_zero();

    let rigid_blade = p.leaf.is_some() && !p.attached;
    let use_droop = !(grounded || rigid_blade);
    let use_cup = !rigid_blade;

    let mut pts = [[0.0f32; 3]; 12];
    let mut nrms = [[0.0f32; 3]; 12];
    let to_arr = |v: MVec3| [v.x as f32, v.y as f32, v.z as f32];

    for m in 0..9 {
        let (t, u) = BLADE_GRID_COORDS[m];
        let pt = base + blade_offset(leaf, dir, nrm, side, t, u, use_droop, use_cup);
        let dt_dn = if use_droop {
            -0.22 * leaf.droop_scale * t
        } else {
            0.0
        };
        let du_dn = if use_cup { 0.18 * u.signum() } else { 0.0 };
        let along = dir + nrm * dt_dn;
        let across = side + nrm * du_dn;
        let mut vn = across.cross(along).normalize_or(nrm);
        if vn.dot(nrm) < 0.0 {
            vn = -vn;
        }
        pts[m] = to_arr(pt);
        nrms[m] = to_arr(vn);
    }

    // Short slender woody-green petiole stalk from branch anchor into the leaf base.
    let n_arr = to_arr(nrm);
    if let Some(aw) = anchor_w {
        pts[9] = to_arr(aw - side * 0.0007);
        pts[10] = to_arr(aw + side * 0.0007);
        pts[11] = to_arr(base + dir * 0.004);
    } else {
        pts[9] = pts[1];
        pts[10] = pts[1];
        pts[11] = pts[1];
    }
    nrms[9] = n_arr;
    nrms[10] = n_arr;
    nrms[11] = n_arr;
    let t_sign = if leaf.mirror { -1.0f32 } else { 1.0f32 };
    let tan = [
        (side.x as f32) * t_sign,
        (side.y as f32) * t_sign,
        (side.z as f32) * t_sign,
        t_sign,
    ];
    (pts, nrms, tan)
}

/// Build a smooth tapered bark capsule mesh (axis `+Z`, rounded ends for seamless flexing joints)
/// with cylindrical UVs and tangents for `bark-normal.jpg`.
pub fn build_fiber_bark_mesh(spec: FiberVisualSpec) -> Mesh {
    let segs = match spec.bark_layer {
        0 => 10usize,
        1 => 7usize,
        _ => 5usize,
    };
    let half_l = spec.length * 0.50;
    let r_base = if spec.bark_layer == 0 && spec.fiber_id == 0 {
        spec.r0 * 1.25
    } else {
        spec.r0
    };
    let r_tip = spec.r1;
    let wraps = (std::f32::consts::TAU * 0.5 * (r_base + r_tip) / 0.20)
        .round()
        .max(1.0);
    let v_max = (spec.length / 0.20).max(0.35);

    let profile: [(f32, f32, f32, f32); 7] = [
        (-half_l - r_base * 0.85, 0.0004, -1.0, 0.0),
        (-half_l - r_base * 0.45, r_base * 0.80, -0.5, 0.02),
        (-half_l, r_base, 0.0, 0.05),
        (0.0, 0.5 * (spec.r0 + r_tip), 0.0, v_max * 0.5),
        (half_l, r_tip, 0.0, v_max),
        (half_l + r_tip * 0.45, r_tip * 0.80, 0.5, v_max + 0.02),
        (half_l + r_tip * 0.85, 0.0004, 1.0, v_max + 0.04),
    ];
    let mut positions = Vec::with_capacity(profile.len() * (segs + 1));
    let mut normals = Vec::with_capacity(profile.len() * (segs + 1));
    let mut uvs = Vec::with_capacity(profile.len() * (segs + 1));
    let mut indices = Vec::with_capacity((profile.len() - 1) * segs * 6);

    for &(z, rad, nz, v_uv) in &profile {
        let nr = (1.0 - nz * nz).max(0.0).sqrt();
        for s in 0..=segs {
            let a = std::f32::consts::TAU * (s as f32) / (segs as f32);
            let (sa, ca) = a.sin_cos();
            positions.push([rad * ca, rad * sa, z]);
            normals.push([nr * ca, nr * sa, nz]);
            uvs.push([(s as f32 / segs as f32) * wraps, v_uv]);
        }
    }
    let stride = (segs + 1) as u32;
    for r in 0..(profile.len() - 1) as u32 {
        for s in 0..segs as u32 {
            let a = r * stride + s;
            let b = (r + 1) * stride + s;
            let c = (r + 1) * stride + s + 1;
            let d = r * stride + s + 1;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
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
    let _ = mesh.generate_tangents();
    mesh
}

pub fn build_orchard_tree_template() -> (Mesh, [Mesh; 3], Vec<FruitMount>) {
    let base = build_single_scanned_canopy(LEAF_SPACING * 1.45, LEAF_LENGTH);
    let root_center = base
        .model
        .fibers()
        .iter()
        .find(|f| f.pin.is_some())
        .unwrap()
        .center();
    let shift = MVec3::new(-root_center.x, 0.0, -root_center.z);
    let trunk_set: BTreeSet<u64> = base.trunk_cells.iter().copied().collect();
    let mut local_apples = Vec::<FruitMount>::new();

    let mut w_pos = Vec::new();
    let mut w_nrm = Vec::new();
    let mut w_uv = Vec::new();
    let mut w_idx = Vec::new();

    for f in base.model.fibers() {
        if !trunk_set.contains(&f.id) {
            let wp = f.center() + shift;
            let axis_y = (f.motion.pose.rotation * MVec3::Z).y.abs();
            if wp.y > 0.85 && wp.y < 2.55 && axis_y < 0.84 {
                let out = wp.with_y(0.0).normalize_or(MVec3::X);
                let mount = fruit_mount_on_fiber(f, 0.0, out, [12.0, 52.0], f.id as usize);
                let fruit = fruit_mount_world(f, mount, shift);
                if local_apples
                    .iter()
                    .all(|q| q.anchor.distance(fruit.anchor) > 0.25)
                    && local_apples.len() < 18
                {
                    local_apples.push(fruit);
                }
            }
        }
        let (r0, r1) = fiber_radii(f);
        let len = fiber_length(f);
        let half_l = len * 0.54;
        let segs = 6usize;
        let base_v = w_pos.len() as u32;
        let v_max = (len as f32 / 0.20).max(0.35);
        for (ri, &t) in [0.0f64, 1.0].iter().enumerate() {
            let z = -half_l + t * 2.0 * half_l;
            let rad = r0 as f64 + (r1 - r0) as f64 * t;
            let v_uv = ri as f32 * v_max;
            for s in 0..=segs {
                let a = std::f64::consts::TAU * (s as f64) / (segs as f64);
                let lp = MVec3::new(rad * a.cos(), rad * a.sin(), z);
                let ln = MVec3::new(a.cos(), a.sin(), 0.0);
                let wp = f.motion.pose.transform_point(lp) + shift;
                let wn = (f.motion.pose.rotation * ln).normalize_or_zero();
                w_pos.push([wp.x as f32, wp.y as f32, wp.z as f32]);
                w_nrm.push([wn.x as f32, wn.y as f32, wn.z as f32]);
                w_uv.push([s as f32 / segs as f32, v_uv]);
            }
        }
        let stride = (segs + 1) as u32;
        for s in 0..segs as u32 {
            let a = base_v + s;
            let b = base_v + stride + s;
            let c = base_v + stride + s + 1;
            let d = base_v + s + 1;
            w_idx.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }

    let mut wood_mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    wood_mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, w_pos);
    wood_mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, w_nrm);
    wood_mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, w_uv);
    wood_mesh.insert_indices(Indices::U32(w_idx));
    let _ = wood_mesh.generate_tangents();

    let foliage = [(1, 1.0), (3, 1.48), (9, 2.15)]
        .map(|(stride, scale)| template_foliage(&base, shift, stride, scale));
    (wood_mesh, foliage, local_apples)
}

fn template_foliage(base: &SingleCanopy, shift: MVec3, stride: usize, scale: Real) -> Mesh {
    let mut l_pos = Vec::new();
    let mut l_nrm = Vec::new();
    let mut l_tan = Vec::new();
    let mut l_uv = Vec::new();
    let mut l_wind = Vec::new();
    let mut l_col = Vec::new();
    let mut l_idx = Vec::new();

    for (leaf, p) in base.leaves.iter().zip(&base.particles).step_by(stride) {
        let dir = leaf.released_direction;
        let nrm = leaf.released_normal;
        let side = dir.cross(nrm).normalize_or_zero();
        let length = leaf.length * scale;
        let base_pt = (p.position + shift) - dir * (length * 0.5);
        let half_w = 0.42 * leaf.width_scale * length;
        let col = (leaf.layer % LEAF_COLUMNS) as f32;
        let row = (leaf.layer / LEAF_COLUMNS) as f32;
        let tint = leaf_linear_tint(leaf.tint);
        let lb = l_pos.len() as u32;
        let t_sign = if leaf.mirror { -1.0f32 } else { 1.0f32 };
        let tan = [
            (side.x as f32) * t_sign,
            (side.y as f32) * t_sign,
            (side.z as f32) * t_sign,
            t_sign,
        ];
        for &(t, u) in &BLADE_GRID_COORDS {
            let droop = 0.11 * leaf.droop_scale * t * t;
            let v_fold = 0.08 * u.abs() * (1.0 - 0.35 * t);
            let pt = base_pt
                + dir * (t * length)
                + side * (u * half_w)
                + nrm * ((v_fold - droop) * length);
            let [cu, cv] = leaf_cell_uv(t, u, leaf.mirror);
            l_pos.push([pt.x as f32, pt.y as f32, pt.z as f32]);
            l_nrm.push([nrm.x as f32, nrm.y as f32, nrm.z as f32]);
            l_tan.push(tan);
            l_uv.push([
                (col + cu) / LEAF_COLUMNS as f32,
                (row + cv) / LEAF_ROWS as f32,
            ]);
            l_wind.push([t as f32, leaf.tint as f32]);
            l_col.push(tint);
        }
        for r in 0..2u32 {
            for c in 0..2u32 {
                let a = lb + r * 3 + c;
                let b = a + 1;
                let d = a + 3;
                let e = d + 1;
                l_idx.extend_from_slice(&[a, d, b, b, d, e]);
            }
        }
    }

    let mut leaf_mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, l_pos);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, l_nrm);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_UV_1, l_wind);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_TANGENT, l_tan);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, l_uv);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, l_col);
    leaf_mesh.insert_indices(Indices::U32(l_idx));
    leaf_mesh
}

/// Build identical untouched scanned background orchard trees (wood, curved `leafy_draw` foliage,
/// and hanging apple positions in Bevy Y-up) for the far end of the orchard alley.
#[allow(dead_code)]
pub fn build_far_orchard_tree_meshes(sites: &[(MVec3, f64)]) -> (Mesh, Mesh, Vec<Vec3>) {
    let base = build_single_scanned_canopy(LEAF_SPACING, LEAF_LENGTH);
    let root_center = base
        .model
        .fibers()
        .iter()
        .find(|f| f.pin.is_some())
        .unwrap()
        .center();
    let axis = MVec3::new(root_center.x, 0.0, root_center.z);
    let trunk_set: BTreeSet<u64> = base.trunk_cells.iter().copied().collect();
    let mut bg_apples: Vec<Vec3> = Vec::new();

    let mut w_pos = Vec::new();
    let mut w_nrm = Vec::new();
    let mut w_uv = Vec::new();
    let mut w_idx = Vec::new();

    let mut l_pos = Vec::new();
    let mut l_nrm = Vec::new();
    let mut l_tan = Vec::new();
    let mut l_uv = Vec::new();
    let mut l_col = Vec::new();
    let mut l_idx = Vec::new();

    for (tree_idx, &(site, yaw)) in sites.iter().enumerate() {
        let turn = MQuat::from_rotation_y(yaw);
        let xf = MTransform::new(site + axis - turn * axis, turn);

        for f in base.model.fibers() {
            if !trunk_set.contains(&f.id) {
                let wp = xf.transform_point(f.center());
                let axis_y = (xf.rotation * (f.motion.pose.rotation * MVec3::Z)).y.abs();
                if wp.y > 0.85 && wp.y < 2.55 && axis_y < 0.84 {
                    let pt = Vec3::new(wp.x as f32, wp.y as f32 - 0.055, wp.z as f32);
                    if bg_apples.iter().all(|q| q.distance(pt) > 0.24) && bg_apples.len() < 48 {
                        bg_apples.push(pt);
                    }
                }
            }
            let (r0, r1) = fiber_radii(f);
            let len = fiber_length(f);
            let half_l = len * 0.54;
            let segs = 6usize;
            let base_v = w_pos.len() as u32;
            let v_max = (len as f32 / 0.20).max(0.35);
            for (ri, &t) in [0.0f64, 1.0].iter().enumerate() {
                let z = -half_l + t * 2.0 * half_l;
                let rad = r0 as f64 + (r1 - r0) as f64 * t;
                let v_uv = ri as f32 * v_max;
                for s in 0..=segs {
                    let a = std::f64::consts::TAU * (s as f64) / (segs as f64);
                    let lp = MVec3::new(rad * a.cos(), rad * a.sin(), z);
                    let ln = MVec3::new(a.cos(), a.sin(), 0.0);
                    let wp = xf.transform_point(f.motion.pose.transform_point(lp));
                    let wn = (xf.rotation * (f.motion.pose.rotation * ln)).normalize_or_zero();
                    w_pos.push([wp.x as f32, wp.y as f32, wp.z as f32]);
                    w_nrm.push([wn.x as f32, wn.y as f32, wn.z as f32]);
                    w_uv.push([s as f32 / segs as f32, v_uv]);
                }
            }
            let stride = (segs + 1) as u32;
            for s in 0..segs as u32 {
                let a = base_v + s;
                let b = base_v + stride + s;
                let c = base_v + stride + s + 1;
                let d = base_v + s + 1;
                w_idx.extend_from_slice(&[a, b, c, a, c, d]);
            }
        }

        for (leaf, p) in base.leaves.iter().zip(&base.particles) {
            let dir = xf.rotation * leaf.released_direction;
            let nrm = xf.rotation * leaf.released_normal;
            let side = dir.cross(nrm).normalize_or_zero();
            let base_pt = xf.transform_point(p.position) - dir * (leaf.length * 0.5);
            let half_w = 0.42 * leaf.width_scale * leaf.length;
            let col = (leaf.layer % LEAF_COLUMNS) as f32;
            let row = (leaf.layer / LEAF_COLUMNS) as f32;
            let tint = leaf_linear_tint((leaf.tint + (tree_idx + 3) as f64 * 0.137).fract());
            let lb = l_pos.len() as u32;
            let t_sign = if leaf.mirror { -1.0f32 } else { 1.0f32 };
            let tan = [
                (side.x as f32) * t_sign,
                (side.y as f32) * t_sign,
                (side.z as f32) * t_sign,
                t_sign,
            ];
            for &(t, u) in &BLADE_GRID_COORDS {
                let droop = 0.11 * leaf.droop_scale * t * t;
                let v_fold = 0.08 * u.abs() * (1.0 - 0.35 * t);
                let pt = base_pt
                    + dir * (t * leaf.length)
                    + side * (u * half_w)
                    + nrm * ((v_fold - droop) * leaf.length);
                let [cu, cv] = leaf_cell_uv(t, u, leaf.mirror);
                l_pos.push([pt.x as f32, pt.y as f32, pt.z as f32]);
                l_nrm.push([nrm.x as f32, nrm.y as f32, nrm.z as f32]);
                l_tan.push(tan);
                l_uv.push([
                    (col + cu) / LEAF_COLUMNS as f32,
                    (row + cv) / LEAF_ROWS as f32,
                ]);
                l_col.push(tint);
            }
            for r in 0..2u32 {
                for c in 0..2u32 {
                    let a = lb + r * 3 + c;
                    let b = a + 1;
                    let d = a + 3;
                    let e = d + 1;
                    l_idx.extend_from_slice(&[a, d, b, b, d, e]);
                }
            }
        }
    }

    let mut wood_mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    wood_mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, w_pos);
    wood_mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, w_nrm);
    wood_mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, w_uv);
    wood_mesh.insert_indices(Indices::U32(w_idx));
    let _ = wood_mesh.generate_tangents();

    let mut leaf_mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, l_pos);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, l_nrm);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_TANGENT, l_tan);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, l_uv);
    leaf_mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, l_col);
    leaf_mesh.insert_indices(Indices::U32(l_idx));
    (wood_mesh, leaf_mesh, bg_apples)
}

/// Load CC0 PBR Rosaceae apple bark (3 tiers) and CC0 photogrammetry ovate leaf atlas.
pub fn load_foliage_materials(
    images: &mut Assets<Image>,
    materials: &mut Assets<StandardMaterial>,
) -> ([Handle<StandardMaterial>; 3], Handle<StandardMaterial>) {
    let repeat_sampler = || {
        ImageSampler::Descriptor(ImageSamplerDescriptor {
            address_mode_u: ImageAddressMode::Repeat,
            address_mode_v: ImageAddressMode::Repeat,
            ..default()
        })
    };

    let bark_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/orchard/bark");
    let load_apple_bark = |file: &str, srgb: bool| -> Image {
        let bytes = std::fs::read(bark_dir.join(file)).expect("read CC0 apple bark texture");
        Image::from_buffer(
            &bytes,
            ImageType::Extension("jpg"),
            CompressedImageFormats::NONE,
            srgb,
            repeat_sampler(),
            RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
        )
        .expect("decode CC0 apple bark texture")
    };

    let bark_diff = images.add(load_apple_bark("apple_bark_diff.jpg", true));
    let bark_nor = images.add(load_apple_bark("apple_bark_nor.jpg", false));
    let bark_rough = images.add(load_apple_bark("apple_bark_rough.jpg", false));

    let bark_mats = [
        // Trunk: authentic lenticel-striated scaly grey-brown Rosaceae orchard bark.
        materials.add(StandardMaterial {
            base_color: Color::srgb(0.84, 0.80, 0.76),
            base_color_texture: Some(bark_diff.clone()),
            normal_map_texture: Some(bark_nor.clone()),
            metallic_roughness_texture: Some(bark_rough.clone()),
            metallic: 0.0,
            perceptual_roughness: 0.94,
            reflectance: 0.16,
            ..default()
        }),
        // Limbs: slightly smoother weathered reddish-grey orchard branch bark.
        materials.add(StandardMaterial {
            base_color: Color::srgb(0.86, 0.80, 0.74),
            base_color_texture: Some(bark_diff.clone()),
            normal_map_texture: Some(bark_nor.clone()),
            metallic_roughness_texture: Some(bark_rough),
            metallic: 0.0,
            perceptual_roughness: 0.88,
            reflectance: 0.18,
            ..default()
        }),
        // Young shoots / twigs: darker warm olive-chestnut smooth bark.
        materials.add(StandardMaterial {
            base_color: Color::srgb(0.68, 0.64, 0.52),
            base_color_texture: Some(bark_diff),
            normal_map_texture: Some(bark_nor),
            perceptual_roughness: 0.82,
            reflectance: 0.18,
            ..default()
        }),
    ];

    // Load CC0 surface-photogrammetry 3x3 ovate leaf PBR set (Color + Opacity + NormalGL + Roughness).
    let leaf_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/orchard/leaves");
    let lc_bytes = std::fs::read(leaf_dir.join("apple_leaves_color.jpg"))
        .expect("read apple_leaves_color.jpg");
    let la_bytes = std::fs::read(leaf_dir.join("apple_leaves_opacity.jpg"))
        .expect("read apple_leaves_opacity.jpg");
    let ln_bytes = std::fs::read(leaf_dir.join("apple_leaves_normal.jpg"))
        .expect("read apple_leaves_normal.jpg");
    let lr_bytes = std::fs::read(leaf_dir.join("apple_leaves_roughness.jpg"))
        .expect("read apple_leaves_roughness.jpg");

    let mut leaf_rgba = Image::from_buffer(
        &lc_bytes,
        ImageType::Extension("jpg"),
        CompressedImageFormats::NONE,
        true,
        ImageSampler::Default,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    )
    .expect("decode apple_leaves_color.jpg");
    let leaf_alpha = Image::from_buffer(
        &la_bytes,
        ImageType::Extension("jpg"),
        CompressedImageFormats::NONE,
        false,
        ImageSampler::Default,
        RenderAssetUsages::MAIN_WORLD,
    )
    .expect("decode apple_leaves_opacity.jpg");
    let leaf_normal = Image::from_buffer(
        &ln_bytes,
        ImageType::Extension("jpg"),
        CompressedImageFormats::NONE,
        false,
        ImageSampler::Default,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    )
    .expect("decode apple_leaves_normal.jpg");
    let mut leaf_rough = Image::from_buffer(
        &lr_bytes,
        ImageType::Extension("jpg"),
        CompressedImageFormats::NONE,
        false,
        ImageSampler::Default,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    )
    .expect("decode apple_leaves_roughness.jpg");

    let w = leaf_rgba.texture_descriptor.size.width as usize;
    let h = leaf_rgba.texture_descriptor.size.height as usize;
    let aw = leaf_alpha.texture_descriptor.size.width as usize;
    let ah = leaf_alpha.texture_descriptor.size.height as usize;
    if let (Some(dst), Some(src)) = (leaf_rgba.data.as_mut(), leaf_alpha.data.as_ref()) {
        let bpp = (src.len() / (aw * ah).max(1)).max(1);
        for y in 0..h {
            let ay = (y * ah) / h.max(1);
            for x in 0..w {
                let ax = (x * aw) / w.max(1);
                dst[(y * w + x) * 4 + 3] = src[(ay * aw + ax) * bpp];
            }
        }
    }
    // Map scanned roughness into natural botanical leaf range [0.68..0.94] so sky IBL never washes out foliage.
    if let Some(rm) = leaf_rough.data.as_mut() {
        for px in rm.chunks_exact_mut(4) {
            let r_norm = px[0] as f32 / 255.0;
            let mapped = ((0.68 + 0.26 * r_norm).clamp(0.68, 0.96) * 255.0) as u8;
            px[0] = 0;
            px[1] = mapped;
            px[2] = 0;
            px[3] = 255;
        }
    }

    let leaf_tex = images.add(leaf_rgba);
    let leaf_nrm = images.add(leaf_normal);
    let leaf_mr = images.add(leaf_rough);
    let leaf_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.86, 0.96, 0.72),
        base_color_texture: Some(leaf_tex),
        normal_map_texture: Some(leaf_nrm),
        metallic_roughness_texture: Some(leaf_mr),
        alpha_mode: AlphaMode::Mask(0.42),
        metallic: 0.0,
        perceptual_roughness: 1.0,
        reflectance: 0.14,
        double_sided: true,
        cull_mode: None,
        ..default()
    });

    (bark_mats, leaf_mat)
}

/// Generate procedural warm pine-plank wood-grain material for the orchard harvest crate.
pub fn build_crate_wood_material(
    images: &mut Assets<Image>,
    materials: &mut Assets<StandardMaterial>,
) -> Handle<StandardMaterial> {
    let n = 256u32;
    let mut albedo = vec![0u8; (n * n * 4) as usize];
    for y in 0..n {
        for x in 0..n {
            let u = x as f32 / n as f32;
            let v = y as f32 / n as f32;
            let warp = fbm2(u * 3.0, v * 12.0, 503) * 0.35;
            let rings = ((v * 26.0 + warp * 8.0).sin() * 0.5 + 0.5).powf(0.65);
            let fine = fbm2(u * 40.0, v * 8.0, 709);
            let g = 0.62 * rings + 0.38 * fine;
            let r = 0.52 + 0.24 * g;
            let gr = 0.36 + 0.19 * g;
            let b = 0.18 + 0.10 * g;
            let idx = ((y * n + x) * 4) as usize;
            albedo[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            albedo[idx + 1] = (gr.clamp(0.0, 1.0) * 255.0) as u8;
            albedo[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            albedo[idx + 3] = 255;
        }
    }
    let mut img = Image::new(
        Extent3d {
            width: n,
            height: n,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        albedo,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        ..default()
    });
    let tex = images.add(img);
    materials.add(StandardMaterial {
        base_color: Color::WHITE,
        base_color_texture: Some(tex),
        perceptual_roughness: 0.78,
        ..default()
    })
}

/// Per-apple physical and visual phenotype (unique size, aspect, mass, cultivar skin, and hang tilt).
#[derive(Clone, Copy, Debug)]
pub struct AppleSpecimen {
    pub semi_axes: [Real; 3],
    pub mass: Real,
    pub variant: usize,
    pub yaw: f32,
    pub tilt_x: f32,
    pub tilt_y: f32,
}

/// Deterministic natural variation for one orchard apple (sunlit higher fruit tends redder & fuller;
/// shaded lower fruit has more bi-color green-gold blush and natural size spread 6.2..8.6 cm).
pub fn apple_specimen_params(seed: usize, height_y: Real) -> AppleSpecimen {
    let sun = ((height_y - 0.75) / 1.45).clamp(0.0, 1.0);
    let r_size = random(seed, 4101);
    let r_aspect = random(seed, 4107);
    let r_ecc = random(seed, 4111);
    let r_var = random(seed, 4127);

    // Diameter ~6.2 cm to 8.6 cm, slightly fuller in upper sunlit crown.
    let base_r = 0.031 + (0.0115 * r_size + 0.002 * sun);
    let rx = base_r * (0.96 + 0.08 * r_ecc);
    let ry = base_r * (1.04 - 0.08 * r_ecc);
    let rz = base_r * (0.95 + 0.22 * r_aspect);
    let ref_vol = 0.038 * 0.038 * 0.041;
    let mass = (0.18 * (rx * ry * rz) / ref_vol).clamp(0.11, 0.26);

    // 6 natural orchard phenotypes:
    // 0: Sun-drenched Honeycrisp (deep crimson + honey gold cheek)
    // 1: Striped Gala (carmine streaks over warm yellow-cream)
    // 2: Deep Ruby Red Chief (rich dark burgundy, pronounced 5-crown lobes)
    // 3: Sun-kissed Fuji (rosy coral blush over warm amber-chartreuse + russet)
    // 4: Bi-color Braeburn (flame-red streaks over crisp orchard apple-green)
    // 5: Golden-Blush Pink Lady (luminous rose cheek over pale yellow-green)
    let variant = if sun > 0.55 {
        match (r_var * 6.0) as usize {
            0 => 0,
            1 => 2,
            2 => 0,
            3 => 1,
            4 => 5,
            _ => 3,
        }
    } else {
        match (r_var * 6.0) as usize {
            0 => 4,
            1 => 1,
            2 => 3,
            3 => 5,
            4 => 0,
            _ => 4,
        }
    };

    AppleSpecimen {
        semi_axes: [rx, ry, rz],
        mass,
        variant,
        yaw: (random(seed, 4133) * std::f64::consts::TAU) as f32,
        tilt_x: ((random(seed, 4139) - 0.5) * 0.32) as f32,
        tilt_y: ((random(seed, 4153) - 0.5) * 0.32) as f32,
    }
}

/// Shared library of 6 distinct PBR orchard apple cultivars + organic unit meshes, curved stem, and 5-sepal calyx.
pub struct AppleAssetLibrary {
    pub unit_meshes: Vec<Handle<Mesh>>,
    pub skin_mats: Vec<Handle<StandardMaterial>>,
    pub stem_mesh: Handle<Mesh>,
    pub stem_mat: Handle<StandardMaterial>,
    pub calyx_mesh: Handle<Mesh>,
    pub calyx_mat: Handle<StandardMaterial>,
}

struct CultivarPalette {
    base_rgb: [f32; 3],
    blush_rgb: [f32; 3],
    stripe_rgb: [f32; 3],
    russet_rgb: [f32; 3],
    blush_coverage: f32,
    stripe_strength: f32,
    lenticel_density: f32,
    roughness: f32,
    lobe_strength: f32,
    taper: f32,
}

const CULTIVARS: [CultivarPalette; 6] = [
    // 0: Orchard Honeycrisp (natural mottled crimson over warm honey-gold)
    CultivarPalette {
        base_rgb: [0.74, 0.64, 0.24],
        blush_rgb: [0.54, 0.10, 0.07],
        stripe_rgb: [0.38, 0.05, 0.04],
        russet_rgb: [0.46, 0.34, 0.17],
        blush_coverage: 0.72,
        stripe_strength: 0.34,
        lenticel_density: 0.85,
        roughness: 0.54,
        lobe_strength: 0.028,
        taper: 0.08,
    },
    // 1: Orchard Gala (broken rosy blush over creamy warm yellow)
    CultivarPalette {
        base_rgb: [0.78, 0.68, 0.28],
        blush_rgb: [0.62, 0.16, 0.10],
        stripe_rgb: [0.46, 0.08, 0.05],
        russet_rgb: [0.50, 0.38, 0.19],
        blush_coverage: 0.60,
        stripe_strength: 0.44,
        lenticel_density: 0.70,
        roughness: 0.50,
        lobe_strength: 0.024,
        taper: 0.12,
    },
    // 2: Deep Ruby Red Chief (rich matte-bloomed dark burgundy)
    CultivarPalette {
        base_rgb: [0.44, 0.14, 0.08],
        blush_rgb: [0.34, 0.04, 0.035],
        stripe_rgb: [0.22, 0.025, 0.025],
        russet_rgb: [0.38, 0.27, 0.15],
        blush_coverage: 0.88,
        stripe_strength: 0.26,
        lenticel_density: 0.80,
        roughness: 0.56,
        lobe_strength: 0.042,
        taper: 0.15,
    },
    // 3: Sun-kissed Fuji (dusty rose-coral over warm green-amber + heavier russet)
    CultivarPalette {
        base_rgb: [0.66, 0.66, 0.28],
        blush_rgb: [0.58, 0.20, 0.13],
        stripe_rgb: [0.44, 0.12, 0.08],
        russet_rgb: [0.50, 0.37, 0.20],
        blush_coverage: 0.56,
        stripe_strength: 0.36,
        lenticel_density: 0.95,
        roughness: 0.60,
        lobe_strength: 0.022,
        taper: 0.07,
    },
    // 4: Bi-color Braeburn (natural orchard green + earthy red blush)
    CultivarPalette {
        base_rgb: [0.48, 0.58, 0.19],
        blush_rgb: [0.56, 0.15, 0.08],
        stripe_rgb: [0.40, 0.08, 0.04],
        russet_rgb: [0.44, 0.35, 0.16],
        blush_coverage: 0.44,
        stripe_strength: 0.40,
        lenticel_density: 0.75,
        roughness: 0.58,
        lobe_strength: 0.026,
        taper: 0.09,
    },
    // 5: Golden-Blush Pink Lady (soft rose-pink blush over pale chartreuse-gold)
    CultivarPalette {
        base_rgb: [0.70, 0.72, 0.32],
        blush_rgb: [0.64, 0.18, 0.20],
        stripe_rgb: [0.50, 0.10, 0.12],
        russet_rgb: [0.48, 0.39, 0.20],
        blush_coverage: 0.52,
        stripe_strength: 0.20,
        lenticel_density: 0.72,
        roughness: 0.52,
        lobe_strength: 0.024,
        taper: 0.11,
    },
];

/// Build the 6-cultivar PBR orchard apple library (512x512 natural matte-waxy skins with
/// per-pixel roughness maps, micro-dimple normals, asymmetric unit meshes, stem, and calyx).
pub fn build_apple_asset_library(
    meshes: &mut Assets<Mesh>,
    images: &mut Assets<Image>,
    materials: &mut Assets<StandardMaterial>,
) -> AppleAssetLibrary {
    let n = 512u32;
    let mut nor = vec![0u8; (n * n * 4) as usize];
    for y in 0..n {
        for x in 0..n {
            let u = x as f32 / n as f32;
            let v = y as f32 / n as f32;
            let h_c = fbm2(u * 36.0, v * 36.0, 911) + 0.35 * fbm2(u * 90.0, v * 90.0, 977);
            let h_x = fbm2((u + 1.0 / n as f32) * 36.0, v * 36.0, 911)
                + 0.35 * fbm2((u + 1.0 / n as f32) * 90.0, v * 90.0, 977);
            let h_y = fbm2(u * 36.0, (v + 1.0 / n as f32) * 36.0, 911)
                + 0.35 * fbm2(u * 90.0, (v + 1.0 / n as f32) * 90.0, 977);
            let dx = (h_x - h_c) * 2.2;
            let dy = (h_y - h_c) * 2.2;
            let nn = Vec3::new(-dx, -dy, 1.0).normalize();
            let idx = ((y * n + x) * 4) as usize;
            nor[idx] = ((nn.x * 0.5 + 0.5) * 255.0) as u8;
            nor[idx + 1] = ((nn.y * 0.5 + 0.5) * 255.0) as u8;
            nor[idx + 2] = ((nn.z * 0.5 + 0.5) * 255.0) as u8;
            nor[idx + 3] = 255;
        }
    }
    let mut nor_img = Image::new(
        Extent3d {
            width: n,
            height: n,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        nor,
        TextureFormat::Rgba8Unorm,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    nor_img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    let normal_tex = images.add(nor_img);

    let mut unit_meshes = Vec::with_capacity(CULTIVARS.len());
    let mut skin_mats = Vec::with_capacity(CULTIVARS.len());

    for (vi, pal) in CULTIVARS.iter().enumerate() {
        unit_meshes.push(meshes.add(build_unit_apple_mesh(vi, pal.lobe_strength, pal.taper)));

        let mut albedo = vec![0u8; (n * n * 4) as usize];
        let mut rough_map = vec![0u8; (n * n * 4) as usize];
        for y in 0..n {
            let v = y as f32 / (n - 1) as f32; // 0 = stem cavity (+Z), 1 = blossom calyx (-Z)
            let phi = v * std::f32::consts::PI;
            let sp = phi.sin();
            for x in 0..n {
                let u = x as f32 / n as f32;
                let theta = u * std::f32::consts::TAU;

                let cx = theta.cos();
                let sy = theta.sin();
                let mottle = fbm2(cx * 2.4 + 3.0, v * 4.2 + sy * 2.1, 1200 + vi * 37);
                let fine_mottle = fbm2(cx * 8.5 + 9.0, v * 14.0 + sy * 7.5, 1400 + vi * 41);
                let wax_patch = fbm2(cx * 3.8 + 15.0, v * 6.0 + sy * 3.8, 1600 + vi * 29);

                // Irregular organic sun-blush mask (broken by leaf-shadow mottling).
                let sun_side = 0.5 + 0.5 * (theta - 0.65).cos() * sp.powf(0.42);
                let blush_raw =
                    sun_side * 0.65 + mottle * 0.52 + (pal.blush_coverage - 0.55) * 1.15;
                let blush = ((blush_raw - 0.28) / 0.56).clamp(0.0, 1.0);

                // Subtle broken organic orchard streaks (not uniform candy-cane stripes).
                let streak_noise = fbm2(
                    cx * 14.0 + mottle * 2.5,
                    v * 3.2 + sy * 14.0,
                    1800 + vi * 31,
                );
                let stripe =
                    ((streak_noise - 0.35).max(0.0) * 1.65 * pal.stripe_strength * sp.powf(0.35))
                        .clamp(0.0, 1.0);

                let mut rgb = [0.0f32; 3];
                for c in 0..3 {
                    let b = pal.base_rgb[c] * (1.0 - blush) + pal.blush_rgb[c] * blush;
                    let s_mix = (stripe * (0.30 + 0.65 * blush)).clamp(0.0, 0.68);
                    rgb[c] = b * (1.0 - s_mix) + pal.stripe_rgb[c] * s_mix;
                    // Subtle micro-mottle breaking up flat solid colors.
                    rgb[c] *= 0.90 + 0.20 * fine_mottle;
                }

                // Natural powdery epicuticular bloom roughness (matte-satin 0.46..0.68 on cheeks).
                let mut rough =
                    (pal.roughness + (wax_patch - 0.5) * 0.18 + (fine_mottle - 0.5) * 0.08)
                        .clamp(0.44, 0.76);

                // Rough cinnamon russeting radiating from the stem basin (`v < 0.22`).
                let russet_edge = 0.15 + 0.08 * mottle;
                if v < russet_edge {
                    let r_w = (1.0 - v / russet_edge).powf(1.35) * (0.65 + 0.35 * fine_mottle);
                    for c in 0..3 {
                        rgb[c] = rgb[c] * (1.0 - r_w) + pal.russet_rgb[c] * r_w;
                    }
                    rough = rough * (1.0 - r_w) + 0.88 * r_w;
                }
                // Matte greenish-russet shade around the bottom calyx dimple (`v > 0.84`).
                if v > 0.84 {
                    let c_w = ((v - 0.84) / 0.16).powf(1.5) * 0.50;
                    for c in 0..3 {
                        rgb[c] = rgb[c] * (1.0 - c_w) + pal.base_rgb[c] * c_w;
                    }
                    rough = rough * (1.0 - c_w) + 0.82 * c_w;
                }

                // Fine natural tan/cream lenticel speckles scattered across the cheek.
                let lx = (u * 76.0).floor() as i32;
                let ly = (v * 46.0).floor() as i32;
                let fx = (u * 76.0).fract() - 0.5;
                let fy = (v * 46.0).fract() - 0.5;
                let cell_r = hash2(lx, ly, 2100 + vi * 53);
                if cell_r > 1.0 - 0.22 * pal.lenticel_density && sp > 0.25 {
                    let ox = (hash2(lx, ly, 2201 + vi * 19) - 0.5) * 0.55;
                    let oy = (hash2(lx, ly, 2309 + vi * 23) - 0.5) * 0.55;
                    let d2 = (fx - ox).powi(2) + (fy - oy).powi(2);
                    if d2 < 0.022 {
                        let dot = (1.0 - d2 / 0.022) * 0.42;
                        rgb[0] = rgb[0] * (1.0 - dot) + 0.82 * dot;
                        rgb[1] = rgb[1] * (1.0 - dot) + 0.76 * dot;
                        rgb[2] = rgb[2] * (1.0 - dot) + 0.54 * dot;
                        rough = (rough + 0.14 * dot).min(0.92);
                    }
                }

                let idx = ((y * n + x) * 4) as usize;
                albedo[idx] = (rgb[0].clamp(0.0, 1.0) * 255.0) as u8;
                albedo[idx + 1] = (rgb[1].clamp(0.0, 1.0) * 255.0) as u8;
                albedo[idx + 2] = (rgb[2].clamp(0.0, 1.0) * 255.0) as u8;
                albedo[idx + 3] = 255;

                // glTF metallic-roughness packing: G = roughness, B = metallic (0).
                rough_map[idx] = 0;
                rough_map[idx + 1] = (rough.clamp(0.42, 0.95) * 255.0) as u8;
                rough_map[idx + 2] = 0;
                rough_map[idx + 3] = 255;
            }
        }
        let mut tex_img = Image::new(
            Extent3d {
                width: n,
                height: n,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            albedo,
            TextureFormat::Rgba8UnormSrgb,
            RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
        );
        tex_img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
            address_mode_u: ImageAddressMode::Repeat,
            address_mode_v: ImageAddressMode::ClampToEdge,
            ..default()
        });
        let albedo_tex = images.add(tex_img);

        let mut mr_img = Image::new(
            Extent3d {
                width: n,
                height: n,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            rough_map,
            TextureFormat::Rgba8Unorm,
            RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
        );
        mr_img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
            address_mode_u: ImageAddressMode::Repeat,
            address_mode_v: ImageAddressMode::ClampToEdge,
            ..default()
        });
        let mr_tex = images.add(mr_img);

        skin_mats.push(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            base_color_texture: Some(albedo_tex),
            normal_map_texture: Some(normal_tex.clone()),
            metallic_roughness_texture: Some(mr_tex),
            metallic: 0.0,
            perceptual_roughness: 1.0,
            clearcoat: 0.0,
            reflectance: 0.22,
            ..default()
        }));
    }

    let stem_mesh = meshes.add(build_curved_stem_mesh());
    let stem_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.26, 0.17, 0.09),
        perceptual_roughness: 0.90,
        ..default()
    });
    let calyx_mesh = meshes.add(build_calyx_star_mesh());
    let calyx_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.16, 0.13, 0.07),
        perceptual_roughness: 0.96,
        ..default()
    });

    AppleAssetLibrary {
        unit_meshes,
        skin_mats,
        stem_mesh,
        stem_mat,
        calyx_mesh,
        calyx_mat,
    }
}

/// Unit-scale (`rx=ry=rz=1.0`, scaled per apple via `Transform.scale`) contoured orchard apple mesh
/// in Molla Z-up (`+Z` = stem cavity, `-Z` = 5-lobed calyx crown) with seamless UVs and tangents.
fn build_unit_apple_mesh(variant: usize, lobe_strength: f32, taper: f32) -> Mesh {
    let rings = 30usize;
    let segs = 36usize;
    let mut positions = Vec::with_capacity((rings + 1) * (segs + 1));
    let mut normals = Vec::with_capacity((rings + 1) * (segs + 1));
    let mut uvs = Vec::with_capacity((rings + 1) * (segs + 1));
    let mut indices = Vec::with_capacity(rings * segs * 6);

    let asym_phase = variant as f32 * 1.23;
    let asym_amp = 0.022 + 0.012 * (variant % 3) as f32;

    for r in 0..=rings {
        let v = r as f32 / rings as f32;
        let phi = v * std::f32::consts::PI;
        let sp = phi.sin();
        let cp = phi.cos();
        // Smooth funnel stem cavity at +Z and smaller blossom dimple at -Z.
        let top_dimple = (-((v) / 0.165).powi(2)).exp() * 0.30;
        let bot_dimple = (-((1.0 - v) / 0.135).powi(2)).exp() * 0.18;
        let shoulder = 1.0 + 0.11 * (phi - 1.02).cos() - taper * v * v;
        let crown_weight = ((v - 0.55) / 0.45).clamp(0.0, 1.0);

        for s in 0..=segs {
            let u = s as f32 / segs as f32;
            let theta = u * std::f32::consts::TAU;
            // Botanical 5-point calyx lobes (stronger toward the lower blossom crown) + subtle asymmetry.
            let lobe = 1.0
                + lobe_strength
                    * (5.0 * theta + asym_phase).cos()
                    * sp
                    * (0.45 + 0.85 * crown_weight)
                + asym_amp * (theta - asym_phase).cos() * sp;
            let rad = shoulder * lobe;
            let x = rad * sp * theta.cos();
            let y = rad * sp * theta.sin();
            let z_crown = 0.028 * crown_weight * (5.0 * theta + asym_phase).cos() * sp;
            let z = cp - top_dimple + bot_dimple - z_crown;
            positions.push([x, y, z]);
            normals.push([0.0, 0.0, 1.0]);
            uvs.push([u, v]);
        }
    }

    let stride = (segs + 1) as u32;
    for r in 0..rings as u32 {
        for s in 0..segs as u32 {
            let a = r * stride + s;
            let b = (r + 1) * stride + s;
            let c = (r + 1) * stride + s + 1;
            let d = r * stride + s + 1;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }

    let mut acc = vec![Vec3::ZERO; positions.len()];
    for tri in indices.chunks_exact(3) {
        let p0 = Vec3::from_array(positions[tri[0] as usize]);
        let p1 = Vec3::from_array(positions[tri[1] as usize]);
        let p2 = Vec3::from_array(positions[tri[2] as usize]);
        let fnrm = (p1 - p0).cross(p2 - p0);
        acc[tri[0] as usize] += fnrm;
        acc[tri[1] as usize] += fnrm;
        acc[tri[2] as usize] += fnrm;
    }
    for (n, a) in normals.iter_mut().zip(acc.iter()) {
        *n = a.normalize_or_zero().to_array();
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));
    let _ = mesh.generate_tangents();
    mesh
}

/// Slightly curved, woody tapered apple pedicel (stem) in Molla Z-up starting at z = 0.
fn build_curved_stem_mesh() -> Mesh {
    let steps = 8usize;
    let segs = 7usize;
    let mut positions = Vec::with_capacity((steps + 1) * (segs + 1));
    let mut normals = Vec::with_capacity((steps + 1) * (segs + 1));
    let mut indices = Vec::with_capacity(steps * segs * 6);

    let pt = |t: f32| {
        Vec3::new(
            0.0018 * (std::f32::consts::PI * t).sin(),
            0.0,
            APPLE_STEM_MESH_LENGTH * t,
        )
    };
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let c = pt(t);
        let tang = (pt((t + 0.05).min(1.0)) - pt((t - 0.05).max(0.0))).normalize();
        let n1 = tang.cross(Vec3::Y).normalize_or(Vec3::X);
        let n2 = tang.cross(n1).normalize();
        // Slight swelling at the branch abscission end and stem base.
        let rad = 0.0018 + 0.0009 * (t * std::f32::consts::PI).cos().abs();
        for s in 0..=segs {
            let th = std::f32::consts::TAU * s as f32 / segs as f32;
            let n = n1 * th.cos() + n2 * th.sin();
            positions.push((c + n * rad).to_array());
            normals.push(n.to_array());
        }
    }
    let stride = (segs + 1) as u32;
    for i in 0..steps as u32 {
        for s in 0..segs as u32 {
            let a = i * stride + s;
            let b = (i + 1) * stride + s;
            let c = (i + 1) * stride + s + 1;
            let d = i * stride + s + 1;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

/// 5-sepal dried blossom calyx star tucked inside the bottom basin (`-Z`).
fn build_calyx_star_mesh() -> Mesh {
    let mut positions = vec![[0.0f32, 0.0, 0.001]];
    let mut normals = vec![[0.0f32, 0.0, -1.0]];
    let mut indices = Vec::new();
    for k in 0..10u32 {
        let a = std::f32::consts::TAU * (k as f32) / 10.0;
        let r = if k % 2 == 0 { 0.0062 } else { 0.0024 };
        let z = if k % 2 == 0 { -0.0032 } else { 0.0 };
        positions.push([r * a.cos(), r * a.sin(), z]);
        normals.push([0.2 * a.cos(), 0.2 * a.sin(), -0.98]);
    }
    for k in 0..10u32 {
        let next = (k + 1) % 10;
        indices.extend_from_slice(&[0, 1 + next, 1 + k]);
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

/// Smooth 1.5-convolution industrial silicone bellows suction cup mesh in cup-local Z-up.
pub fn build_bellows_cup_mesh(collar_r: f32, lip_r: f32, height: f32) -> Mesh {
    let rings = 20usize;
    let segs = 32usize;
    let mut positions = Vec::new();
    let mut indices = Vec::new();

    for layer in 0..2 {
        let base = positions.len() as u32;
        for r in 0..=rings {
            let u = r as f32 / rings as f32;
            let z = u * height;
            let base_r = collar_r + (lip_r - collar_r) * u.powf(1.25);
            let env = (u * std::f32::consts::PI).sin() * (1.0 - 0.30 * u);
            let ripple = (u * std::f32::consts::TAU * 1.5).sin() * (0.0028 * env);
            let r_in = (base_r + ripple).max(collar_r * 0.85);
            let thick = 0.0036 + (0.0020 - 0.0036) * u;
            let rad = if layer == 0 { r_in + thick } else { r_in };
            for s in 0..=segs {
                let th = std::f32::consts::TAU * (s as f32) / (segs as f32);
                positions.push([rad * th.cos(), rad * th.sin(), z]);
            }
        }
        let stride = (segs + 1) as u32;
        for r in 0..rings as u32 {
            for s in 0..segs as u32 {
                let a = base + r * stride + s;
                let b = base + (r + 1) * stride + s;
                let c = base + (r + 1) * stride + s + 1;
                let d = base + r * stride + s + 1;
                if layer == 0 {
                    indices.extend_from_slice(&[a, b, c, a, c, d]);
                } else {
                    indices.extend_from_slice(&[a, c, b, a, d, c]);
                }
            }
        }
    }
    let stride = (segs + 1) as u32;
    let inner_base = (rings + 1) as u32 * stride;
    let top_o = rings as u32 * stride;
    let top_i = inner_base + rings as u32 * stride;
    for s in 0..segs as u32 {
        indices.extend_from_slice(&[top_o + s, top_i + s, top_i + s + 1]);
        indices.extend_from_slice(&[top_o + s, top_i + s + 1, top_o + s + 1]);
        indices.extend_from_slice(&[s, s + 1, inner_base + s + 1]);
        indices.extend_from_slice(&[s, inner_base + s + 1, inner_base + s]);
    }

    let mut acc = vec![Vec3::ZERO; positions.len()];
    for tri in indices.chunks_exact(3) {
        let p0 = Vec3::from_array(positions[tri[0] as usize]);
        let p1 = Vec3::from_array(positions[tri[1] as usize]);
        let p2 = Vec3::from_array(positions[tri[2] as usize]);
        let fnrm = (p1 - p0).cross(p2 - p0);
        acc[tri[0] as usize] += fnrm;
        acc[tri[1] as usize] += fnrm;
        acc[tri[2] as usize] += fnrm;
    }
    let normals: Vec<[f32; 3]> = acc
        .into_iter()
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

/// Curved pneumatic vacuum supply hose arching neatly along the side of the Venturi barrel.
pub fn build_curved_hose_mesh() -> Mesh {
    let steps = 18usize;
    let segs = 10usize;
    let rad = 0.0034f32;
    let mut positions = Vec::with_capacity((steps + 1) * (segs + 1));
    let mut normals = Vec::with_capacity((steps + 1) * (segs + 1));
    let mut indices = Vec::with_capacity(steps * segs * 6);

    let pt = |t: f32| -> Vec3 {
        let a = t * std::f32::consts::PI;
        Vec3::new(
            0.032 + 0.016 * a.sin(),
            0.008 * (1.0 - a.cos()),
            0.028 - 0.072 * t,
        )
    };
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let c = pt(t);
        let tangent = (pt((t + 0.02).min(1.0)) - pt((t - 0.02).max(0.0))).normalize();
        let ref_v = if tangent.y.abs() < 0.9 {
            Vec3::Y
        } else {
            Vec3::X
        };
        let n1 = tangent.cross(ref_v).normalize();
        let n2 = tangent.cross(n1).normalize();
        for s in 0..=segs {
            let th = std::f32::consts::TAU * (s as f32) / (segs as f32);
            let n = n1 * th.cos() + n2 * th.sin();
            positions.push((c + n * rad).to_array());
            normals.push(n.to_array());
        }
    }
    let stride = (segs + 1) as u32;
    for i in 0..steps as u32 {
        for s in 0..segs as u32 {
            let a = i * stride + s;
            let b = (i + 1) * stride + s;
            let c = (i + 1) * stride + s + 1;
            let d = i * stride + s + 1;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

/// Load a binary STL CAD mesh into a Bevy `Mesh` with crease-preserving smooth normals.
pub fn load_binary_stl_mesh(path: &std::path::Path) -> Mesh {
    let data = std::fs::read(path).expect("read binary STL mesh");
    assert!(data.len() >= 84, "STL too short: {}", path.display());
    let tri_count = u32::from_le_bytes(data[80..84].try_into().unwrap()) as usize;
    let mut positions = Vec::with_capacity(tri_count * 3);
    let mut face_normals = Vec::with_capacity(tri_count);
    let mut buckets: std::collections::HashMap<(i32, i32, i32), Vec<Vec3>> =
        std::collections::HashMap::with_capacity(tri_count);

    let read_f32 =
        |off: usize| -> f32 { f32::from_le_bytes(data[off..off + 4].try_into().unwrap()) };
    for t in 0..tri_count {
        let base = 84 + t * 50;
        if base + 50 > data.len() {
            break;
        }
        let v0 = Vec3::new(
            read_f32(base + 12),
            read_f32(base + 16),
            read_f32(base + 20),
        );
        let v1 = Vec3::new(
            read_f32(base + 24),
            read_f32(base + 28),
            read_f32(base + 32),
        );
        let v2 = Vec3::new(
            read_f32(base + 36),
            read_f32(base + 40),
            read_f32(base + 44),
        );
        let fnrm = (v1 - v0).cross(v2 - v0).normalize_or_zero();
        face_normals.push(fnrm);
        for v in [v0, v1, v2] {
            positions.push(v.to_array());
            let key = (
                (v.x * 1e4).round() as i32,
                (v.y * 1e4).round() as i32,
                (v.z * 1e4).round() as i32,
            );
            buckets.entry(key).or_default().push(fnrm);
        }
    }

    let mut normals = Vec::with_capacity(positions.len());
    for (i, p) in positions.iter().enumerate() {
        let fnrm = face_normals[i / 3];
        let key = (
            (p[0] * 1e4).round() as i32,
            (p[1] * 1e4).round() as i32,
            (p[2] * 1e4).round() as i32,
        );
        let mut acc = Vec3::ZERO;
        if let Some(list) = buckets.get(&key) {
            for &n in list {
                if n.dot(fnrm) > 0.62 {
                    acc += n;
                }
            }
        }
        normals.push(acc.normalize_or(fnrm).to_array());
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh
}
