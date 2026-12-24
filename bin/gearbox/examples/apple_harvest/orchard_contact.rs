use std::collections::{BTreeMap, BTreeSet, HashMap};

use molla_geometry::convex_cut::RigidCellMotion;
use molla_math::{Mat3, Quat, Real, Vec3};
use molla_solvers::strands::{Fiber, StrandModel, bond_rows};

use super::orchard_tree::{FiberVisualSpec, SceneCollider};

type WoodPair = (u64, u64);

fn pair_key(a: u64, b: u64) -> WoodPair {
    (a.min(b), a.max(b))
}

pub fn segment_witness(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> (Vec3, Vec3) {
    let u = b - a;
    let v = d - c;
    let r = a - c;
    let uu = u.dot(u);
    let vv = v.dot(v);
    let eps = 1e-14;
    if uu <= eps {
        return (a, c + v * (r.dot(v) / vv.max(eps)).clamp(0.0, 1.0));
    }
    if vv <= eps {
        return (a + u * (-r.dot(u) / uu).clamp(0.0, 1.0), c);
    }
    let uv = u.dot(v);
    let ur = u.dot(r);
    let vr = v.dot(r);
    let det = uu * vv - uv * uv;
    let s = if det > eps * uu * vv {
        ((uv * vr - vv * ur) / det).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let t = (uv * s + vr) / vv;
    let (s, t) = if !(0.0..=1.0).contains(&t) {
        let t = t.clamp(0.0, 1.0);
        (((uv * t - ur) / uu).clamp(0.0, 1.0), t)
    } else {
        (s, t)
    };
    (a + u * s, c + v * t)
}

pub fn ray_triangle(origin: Vec3, ray: Vec3, limit: Real, [a, b, c]: [Vec3; 3]) -> bool {
    let e = b - a;
    let f = c - a;
    let h = ray.cross(f);
    let det = e.dot(h);
    if det.abs() < 1e-10 {
        return false;
    }
    let s = origin - a;
    let u = s.dot(h) / det;
    let v = ray.dot(s.cross(e)) / det;
    let t = f.dot(s.cross(e)) / det;
    u >= 0.0 && v >= 0.0 && u + v <= 1.0 && (0.0..limit).contains(&t)
}

fn inv_inertia(body: &Fiber) -> Mat3 {
    if body.pin.is_some() {
        Mat3::ZERO
    } else {
        let r = Mat3::from_quat(body.motion.pose.rotation);
        r * body.mass.inertia.inverse() * r.transpose()
    }
}

fn inv_mass(body: &Fiber) -> Real {
    if body.pin.is_some() {
        0.0
    } else {
        body.mass.mass.recip()
    }
}

pub fn apply_wood_loads(
    model: &StrandModel,
    forces: &[(u64, Vec3, Vec3)],
    dt: Real,
) -> Vec<(u64, RigidCellMotion)> {
    let mut loads = BTreeMap::<u64, (Vec3, Vec3)>::new();
    for &(id, point, impulse) in forces {
        if let Some(body) = model.fiber(id).filter(|f| f.pin.is_none()) {
            let (linear, angular) = loads.entry(id).or_default();
            *linear += impulse;
            *angular += (point - body.center()).cross(impulse);
        }
    }
    let mut updates = Vec::new();
    for body in model.fibers().iter().filter(|b| b.pin.is_none()) {
        let (linear, angular) = loads.get(&body.id).copied().unwrap_or_default();
        let mut motion = body.motion;
        let dv = linear * inv_mass(body);
        let dw = inv_inertia(body) * angular;
        let scale = (0.25 / dv.length().max(0.25)).min(45.0 * dt / dw.length().max(45.0 * dt));
        motion.linear_velocity = (motion.linear_velocity + dv * scale).clamp_length_max(1.0);
        motion.angular_velocity = (motion.angular_velocity + dw * scale).clamp_length_max(5.5);
        if motion.linear_velocity != body.motion.linear_velocity
            || motion.angular_velocity != body.motion.angular_velocity
        {
            updates.push((body.id, motion));
        }
    }
    updates
}

fn displace(body: &mut Fiber, translation: Vec3, angle: Vec3) {
    let center = body.center() + translation;
    let q = Quat::from_scaled_axis(angle.clamp_length_max(0.24)) * body.motion.pose.rotation;
    body.motion.pose.rotation = q.normalize();
    body.motion.pose.position = center - body.motion.pose.rotation * body.mass.local_com;
}

fn capsule(body: &Fiber, spec: FiberVisualSpec) -> (Vec3, Vec3, Real) {
    let half = (spec.length as Real * 0.5 - spec.r0.max(spec.r1) as Real * 0.4).max(0.0);
    let offset = body.motion.pose.rotation * Vec3::Z * half;
    let mid = body.motion.pose.position;
    (
        mid - offset,
        mid + offset,
        (spec.r0 + spec.r1) as Real * 0.5,
    )
}

fn branch_pairs(
    model: &StrandModel,
    specs: &[FiberVisualSpec],
    filtered: &BTreeSet<WoodPair>,
) -> Vec<(FiberVisualSpec, FiberVisualSpec)> {
    let skin = 0.002;
    let mut bounds: Vec<_> = specs
        .iter()
        .filter_map(|&spec| {
            let body = model.fiber(spec.fiber_id)?;
            let (a, b, r) = capsule(body, spec);
            let pad = Vec3::splat(r + skin);
            Some((
                spec,
                a.min(b) - pad,
                a.max(b) + pad,
                a,
                b,
                r,
                body.pin.is_some(),
            ))
        })
        .collect();
    bounds.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    let mut pairs = Vec::new();
    for (i, &(a, amin, amax, pa, qa, ra, pinned_a)) in bounds.iter().enumerate() {
        for &(b, bmin, bmax, pb, qb, rb, pinned_b) in &bounds[i + 1..] {
            if bmin.x > amax.x {
                break;
            }
            if (pinned_a && pinned_b)
                || !amin.cmple(bmax).all()
                || !bmin.cmple(amax).all()
                || filtered.contains(&pair_key(a.fiber_id, b.fiber_id))
            {
                continue;
            }
            let (p, q) = segment_witness(pa, qa, pb, qb);
            if p.distance_squared(q) < (ra + rb + skin).powi(2) {
                pairs.push((a, b));
            }
        }
    }
    pairs
}

pub fn branch_junctions(model: &StrandModel, specs: &[FiberVisualSpec]) -> BTreeSet<WoodPair> {
    let mut neighbors = BTreeMap::<u64, Vec<u64>>::new();
    let mut excluded = BTreeSet::new();
    for bond in model.bonds().iter().filter(|b| b.intact()) {
        let [a, b] = bond.fibers;
        neighbors.entry(a).or_default().push(b);
        neighbors.entry(b).or_default().push(a);
        excluded.insert(pair_key(a, b));
    }
    for ids in neighbors.values() {
        for (i, &a) in ids.iter().enumerate() {
            for &b in &ids[i + 1..] {
                excluded.insert(pair_key(a, b));
            }
        }
    }
    excluded.extend(
        branch_pairs(model, specs, &excluded)
            .into_iter()
            .map(|(a, b)| pair_key(a.fiber_id, b.fiber_id)),
    );
    excluded
}

fn separate_branches(
    a: &mut Fiber,
    b: &mut Fiber,
    sa: FiberVisualSpec,
    sb: FiberVisualSpec,
) -> bool {
    let (a0, a1, ra) = capsule(a, sa);
    let (b0, b1, rb) = capsule(b, sb);
    let (p, q) = segment_witness(a0, a1, b0, b1);
    let delta = p - q;
    let gap = delta.length() - ra - rb;
    if gap >= 0.0 {
        return false;
    }
    let axis = (a1 - a0).normalize_or(Vec3::Z);
    let n = delta.normalize_or(
        axis.cross(b1 - b0)
            .normalize_or(axis.any_orthonormal_vector()),
    );
    let ja = (p - a.center()).cross(n);
    let jb = (q - b.center()).cross(-n);
    let wa = inv_mass(a);
    let wb = inv_mass(b);
    let da = inv_inertia(a) * ja;
    let db = inv_inertia(b) * jb;
    let weight = wa + wb + ja.dot(da) + jb.dot(db);
    if weight > 0.0 {
        let dl = (-gap * 0.52).min(0.0035) / weight;
        displace(a, n * (wa * dl), da * dl);
        displace(b, -n * (wb * dl), db * dl);
    }
    weight > 0.0
}

#[derive(Default)]
pub struct WoodProjection {
    pub motions: Vec<(u64, RigidCellMotion)>,
    pub branch_contact: bool,
}

pub fn project_wood(
    model: &StrandModel,
    specs: &[FiberVisualSpec],
    colliders: &[SceneCollider],
    junctions: Option<&BTreeSet<WoodPair>>,
    dt: Real,
) -> WoodProjection {
    if colliders.is_empty() && junctions.is_none() {
        return WoodProjection::default();
    }
    let mut pairs = Vec::new();
    let mut region = BTreeSet::new();
    let wood_pairs = junctions.map_or_else(Vec::new, |ids| branch_pairs(model, specs, ids));
    for &(a, b) in &wood_pairs {
        region.extend([a.fiber_id, b.fiber_id]);
    }
    for &spec in specs {
        let Some(body) = model.fiber(spec.fiber_id).filter(|b| b.pin.is_none()) else {
            continue;
        };
        let (a, b, rad) = capsule(body, spec);
        for (i, col) in colliders.iter().enumerate() {
            let range = col.radius + rad + spec.length as Real * 0.5 + 0.025;
            if col
                .closest_point(body.center())
                .distance_squared(body.center())
                >= range * range
            {
                continue;
            }
            let (p, q) = segment_witness(a, b, col.a, col.b);
            if p.distance(q) < rad + col.radius + 0.012 {
                region.insert(spec.fiber_id);
                pairs.push((spec, i));
            }
        }
    }
    if region.is_empty() {
        return WoodProjection::default();
    }
    let local_bonds: Vec<_> = model
        .bonds()
        .iter()
        .filter(|b| b.intact() && b.fibers.iter().any(|id| region.contains(id)))
        .collect();
    region.extend(local_bonds.iter().flat_map(|b| b.fibers));
    let mut bodies: HashMap<_, _> = region
        .into_iter()
        .map(|id| (id, model.fiber(id).unwrap().clone()))
        .collect();
    let mut bond_lambda = vec![[0.0; 6]; local_bonds.len()];
    let mut normals = BTreeMap::<u64, (Vec3, Vec3)>::new();
    let mut branch_contact = false;

    for _ in 0..8 {
        for (bond, lambdas) in local_bonds.iter().zip(&mut bond_lambda) {
            let [ia, ib] = bond.fibers;
            let [Some(a), Some(b)] = bodies.get_disjoint_mut([&ia, &ib]) else {
                unreachable!()
            };
            let rows = bond_rows(bond, a, b);
            let inv = [inv_mass(a), inv_mass(b)];
            let inertia = [inv_inertia(a), inv_inertia(b)];
            for (row, lambda) in rows.iter().zip(lambdas) {
                let ra = inertia[0] * row.angular[0];
                let rb = inertia[1] * row.angular[1];
                let w = inv[0] * row.linear[0].length_squared()
                    + inv[1] * row.linear[1].length_squared()
                    + row.angular[0].dot(ra)
                    + row.angular[1].dot(rb);
                let alpha = row.compliance / (dt * dt);
                let dl = (-row.value - alpha * *lambda) / (w + alpha) * 0.45;
                *lambda += dl;
                displace(a, row.linear[0] * (inv[0] * dl), ra * dl);
                displace(b, row.linear[1] * (inv[1] * dl), rb * dl);
            }
        }
        for &(sa, sb) in &wood_pairs {
            let [Some(a), Some(b)] = bodies.get_disjoint_mut([&sa.fiber_id, &sb.fiber_id]) else {
                unreachable!()
            };
            branch_contact |= separate_branches(a, b, sa, sb);
        }
        for &(spec, i) in &pairs {
            let body = bodies.get_mut(&spec.fiber_id).unwrap();
            let col = colliders[i];
            let (a, b, rad) = capsule(body, spec);
            let (p, q) = segment_witness(a, b, col.a, col.b);
            let delta = p - q;
            let gap = delta.length() - rad - col.radius;
            if gap >= 0.0 {
                continue;
            }
            let normal = delta.normalize_or((b - a).normalize_or(Vec3::Z).any_orthonormal_vector());
            let arm = (p - body.center()).cross(normal);
            let angular = inv_inertia(body) * arm;
            let w = inv_mass(body);
            let dl = (-gap).min(0.025) / (w + arm.dot(angular));
            displace(body, normal * (w * dl), angular * dl);
            normals.insert(body.id, (normal, col.vel));
        }
    }

    let motions = bodies
        .into_iter()
        .filter_map(|(id, mut body)| {
            let old = model.fiber(id).unwrap();
            if old.motion.pose == body.motion.pose {
                return None;
            }
            body.motion.linear_velocity +=
                ((body.center() - old.center()) * (0.18 / dt)).clamp_length_max(0.65);
            if let Some((n, v)) = normals.get(&id) {
                body.motion.linear_velocity -=
                    *n * (body.motion.linear_velocity - v).dot(*n).min(0.0);
            }
            Some((id, body.motion))
        })
        .collect();
    WoodProjection {
        motions,
        branch_contact,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use molla_geometry::convex_cut::ConvexCell;
    use molla_math::Transform;
    use molla_solvers::strands::{Bond, BondMaterial, Pin, StepConfig, step_cpu};

    #[test]
    fn capsule_witness_finds_crossings_parallel_ends_and_spheres() {
        let (p, q) = segment_witness(-Vec3::X, Vec3::X, -2.0 * Vec3::Y, Vec3::Y);
        assert!(p.distance(q) < 1e-12);
        let (p, q) = segment_witness(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Y + Vec3::X);
        assert!((p.distance(q) - 1.0).abs() < 1e-12);
        let (p, q) = segment_witness(Vec3::ZERO, Vec3::X, 2.0 * Vec3::X, 2.0 * Vec3::X);
        assert_eq!(p, Vec3::X);
        assert_eq!(q, 2.0 * Vec3::X);
    }

    #[test]
    fn branch_moves_off_an_obstacle_and_springs_back() {
        let shape = ConvexCell::prism(0.018, 0.18, 8).unwrap();
        let mut root = Fiber::new(0, shape.clone(), 650.0, Transform::IDENTITY).unwrap();
        root.pin = Some(Pin {
            local_point: Vec3::ZERO,
            pose: root.rest,
        });
        let twig =
            Fiber::new(1, shape, 650.0, Transform::from_translation(Vec3::Z * 0.18)).unwrap();
        let rest = twig.center();
        let material = BondMaterial {
            translation: Vec3::splat(1e-7),
            rotation: Vec3::splat(0.008),
            force_limit: Vec3::splat(1e5),
            torque_limit: Vec3::splat(1e5),
            damage_rate: 0.0,
            damping: 7.3,
        };
        let bond = Bond::new(
            1,
            [&root, &twig],
            [Vec3::Z * 0.089, -Vec3::Z * 0.089],
            material,
        )
        .unwrap();
        let mut model = StrandModel::new(vec![root, twig], vec![bond]).unwrap();
        let spec = FiberVisualSpec {
            fiber_id: 1,
            r0: 0.018,
            r1: 0.018,
            length: 0.18,
            bark_layer: 1,
        };
        let obstacle = SceneCollider::sphere(Vec3::new(0.034, 0.0, 0.235), 0.032, Vec3::ZERO);
        for (id, motion) in project_wood(&model, &[spec], &[obstacle], None, 1.0 / 60.0).motions {
            model.set_motion(id, motion).unwrap();
        }
        let bent = model.fiber(1).unwrap();
        let (a, b, r) = capsule(bent, spec);
        let (p, q) = segment_witness(a, b, obstacle.a, obstacle.b);
        assert!(p.distance(q) >= r + obstacle.radius - 0.001);
        let bend = bent.center().distance(rest);
        assert!(bend > 0.005);

        let cfg = StepConfig {
            gravity: Vec3::ZERO,
            ground_height: None,
            air_damping: 3.0,
            ..Default::default()
        };
        for _ in 0..1440 {
            step_cpu(&mut model, cfg).unwrap();
        }
        assert!(model.bonds()[0].intact());
        let residual = model.fiber(1).unwrap().center().distance(rest);
        assert!(
            residual < bend * 0.25,
            "peak bend={bend:.5}, residual={residual:.5}"
        );
    }

    #[test]
    fn approaching_branches_share_the_contact_correction() {
        let shape = ConvexCell::prism(0.018, 0.18, 8).unwrap();
        let a = Fiber::new(
            0,
            shape.clone(),
            650.0,
            Transform::from_translation(-0.027 * Vec3::X),
        )
        .unwrap();
        let b = Fiber::new(
            1,
            shape,
            650.0,
            Transform::from_translation(0.027 * Vec3::X),
        )
        .unwrap();
        let mut model = StrandModel::new(vec![a, b], vec![]).unwrap();
        let spec = |fiber_id| FiberVisualSpec {
            fiber_id,
            r0: 0.018,
            r1: 0.018,
            length: 0.18,
            bark_layer: 1,
        };
        let specs = [spec(0), spec(1)];
        let excluded = branch_junctions(&model, &specs);
        assert!(excluded.is_empty());
        for id in 0..2 {
            let mut contact = model.fiber(id).unwrap().motion;
            contact.pose.position.x *= 0.48;
            model.set_motion(id, contact).unwrap();
        }
        assert!(branch_junctions(&model, &specs).contains(&(0, 1)));
        let projected = project_wood(&model, &specs, &[], Some(&excluded), 1.0 / 60.0);
        assert!(projected.branch_contact);
        for (id, motion) in projected.motions {
            model.set_motion(id, motion).unwrap();
        }
        let a = model.fiber(0).unwrap().center();
        let b = model.fiber(1).unwrap().center();
        assert!(a.x < -0.015 && b.x > 0.015);
        assert!(((a + b) * 0.5).length() < 1e-10);
    }
}
