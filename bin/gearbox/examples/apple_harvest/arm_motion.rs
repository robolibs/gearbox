use std::path::Path;

use molla_geometry::gjk::{GjkResult, gjk_with_hulls};
use molla_math::{Quat, Real, Transform, Vec3};
use molla_sim::ShapeGeometry;
use molla_solvers::{IkSphereObstacle, IkTarget};

use super::{ARM_BASE_Z, DOFS, GEN3_SPECS, HOME_Q, JointKind, MAX_JOINT_VEL, TCP_OFFSET_Z};

const LINK_COUNT: usize = 9;
const CLEARANCE: Real = 0.003;
const NEAR: Real = 0.047;
const DECK: usize = LINK_COUNT;
const MAST: usize = LINK_COUNT + 1;
pub const IK_PERIOD: u64 = 4;
pub type JointPose = [Real; DOFS];
pub type LinkPoses = [Transform; LINK_COUNT];

pub fn fk(q: &JointPose) -> LinkPoses {
    let mut poses = [Transform::IDENTITY; LINK_COUNT];
    for (i, spec) in GEN3_SPECS.iter().enumerate() {
        let [w, x, y, z] = spec.quat_wxyz;
        let fixed = Transform::new(Vec3::from_array(spec.pos), Quat::from_xyzw(x, y, z, w));
        let motion = match spec.joint {
            JointKind::PrismaticZ => Transform::new(Vec3::Z * q[i], Quat::IDENTITY),
            JointKind::RevoluteZ => Transform::new(Vec3::ZERO, Quat::from_rotation_z(q[i])),
            JointKind::Fixed => Transform::IDENTITY,
        };
        let local = fixed.compose(&motion);
        poses[i] = spec.parent.map_or(local, |p| poses[p].compose(&local));
    }
    poses
}

#[derive(Clone, Copy)]
struct Solid {
    geometry: ShapeGeometry,
    center: Vec3,
    half: Vec3,
}

impl Solid {
    fn cuboid(half: Vec3) -> Self {
        Self {
            geometry: ShapeGeometry::Box { half_extents: half },
            center: Vec3::ZERO,
            half,
        }
    }

    fn bounds(self, pose: Transform) -> (Vec3, Vec3) {
        let half = (pose.rotation * Vec3::X).abs() * self.half.x
            + (pose.rotation * Vec3::Y).abs() * self.half.y
            + (pose.rotation * Vec3::Z).abs() * self.half.z;
        let center = pose.transform_point(self.center);
        (center - half, center + half)
    }
}

pub struct ArmCollision {
    hulls: Vec<Vec<Vec3>>,
    solids: Vec<Solid>,
    pairs: Vec<(usize, usize)>,
}

impl ArmCollision {
    pub fn from_cad(directory: &Path) -> Self {
        let mut hulls = Vec::new();
        let mut solids = Vec::new();
        for spec in GEN3_SPECS.iter().take(DOFS) {
            let bytes = std::fs::read(directory.join(spec.stl.unwrap())).expect("load Gen3 CAD");
            let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
            let mut points = Vec::with_capacity(3 * count);
            for triangle in bytes[84..].chunks_exact(50).take(count) {
                for point in triangle[12..48].chunks_exact(12) {
                    let coord =
                        |off| f32::from_le_bytes(point[off..off + 4].try_into().unwrap()) as Real;
                    points.push(Vec3::new(coord(0), coord(4), coord(8)));
                }
            }
            let hull = molla_geometry::convex_hull(&points);
            assert!(!hull.is_empty(), "empty Gen3 collision hull");
            let lo = points
                .iter()
                .fold(Vec3::splat(Real::INFINITY), |a, b| a.min(*b));
            let hi = points
                .iter()
                .fold(Vec3::splat(Real::NEG_INFINITY), |a, b| a.max(*b));
            solids.push(Solid {
                geometry: ShapeGeometry::ConvexHull {
                    hull_id: hulls.len() as u32,
                },
                center: 0.5 * (hi + lo),
                half: 0.5 * (hi - lo),
            });
            hulls.push(hull.vertices);
        }
        let head_radius = 0.041;
        solids.push(Solid {
            geometry: ShapeGeometry::Cylinder {
                radius: head_radius,
                half_height: TCP_OFFSET_Z * 0.5,
            },
            center: Vec3::ZERO,
            half: Vec3::new(head_radius, TCP_OFFSET_Z * 0.5, head_radius),
        });
        solids.push(Solid::cuboid(Vec3::new(0.315, 0.458, 0.082)));
        solids.push(Solid::cuboid(Vec3::new(
            0.086,
            0.086,
            (ARM_BASE_Z - 0.39) * 0.5,
        )));
        let mut pairs = Vec::new();
        for i in 0..LINK_COUNT {
            pairs.extend((i + 2..LINK_COUNT).map(|j| (i, j)));
            pairs.push((i, DECK));
            if i != 0 {
                pairs.push((i, MAST));
            }
        }
        Self {
            hulls,
            solids,
            pairs,
        }
    }

    fn near(
        &self,
        links: &LinkPoses,
        range: Real,
        mut visit: impl FnMut(usize, usize, Real, Vec3, Vec3) -> bool,
    ) {
        let geometry_pose = |i| match i {
            8 => links[8].compose(&Transform::new(
                Vec3::Z * (TCP_OFFSET_Z * 0.5),
                Quat::from_rotation_x(std::f64::consts::FRAC_PI_2),
            )),
            DECK => Transform::new(Vec3::new(0.0, 0.10, 0.308), Quat::IDENTITY),
            MAST => Transform::new(Vec3::Z * ((ARM_BASE_Z + 0.39) * 0.5), Quat::IDENTITY),
            _ => links[i],
        };
        let poses: [_; LINK_COUNT + 2] = std::array::from_fn(geometry_pose);
        let bounds: [_; LINK_COUNT + 2] = std::array::from_fn(|i| self.solids[i].bounds(poses[i]));
        for &(i, j) in &self.pairs {
            let (lo_a, hi_a) = bounds[i];
            let (lo_b, hi_b) = bounds[j];
            if (lo_a - hi_b)
                .max(lo_b - hi_a)
                .max(Vec3::ZERO)
                .length_squared()
                > range * range
            {
                continue;
            }
            let (gap, a, b) = match gjk_with_hulls(
                self.solids[i].geometry,
                &poses[i],
                self.solids[j].geometry,
                &poses[j],
                &self.hulls,
            ) {
                GjkResult::Disjoint(g) => (g.distance, g.point_a, g.point_b),
                GjkResult::Overlap(_) => (-CLEARANCE, poses[i].position, poses[j].position),
            };
            if gap <= range && !visit(i, j, gap, a, b) {
                break;
            }
        }
    }

    pub fn clearance(&self, links: &LinkPoses, cap: Real) -> Real {
        let mut closest = cap;
        self.near(links, cap, |_, _, gap, _, _| {
            closest = closest.min(gap);
            true
        });
        closest
    }

    pub fn obstacles(&self, q: &JointPose) -> Vec<IkSphereObstacle> {
        let links = fk(q);
        let mut spheres = Vec::new();
        self.near(&links, NEAR, |i, j, gap, a, b| {
            let n =
                (a - b).normalize_or((links[i].position - links[0].position).normalize_or(Vec3::X));
            let mut add = |body: usize, p: Vec3, other: Vec3, normal: Vec3| {
                let link_index = body.min(DOFS - 1);
                let pose = if link_index == DOFS - 1 {
                    links[8]
                } else {
                    links[link_index]
                };
                spheres.push((
                    gap,
                    IkSphereObstacle {
                        link_index,
                        point_local: pose.rotation.conjugate() * (p - pose.position),
                        center: other - normal * 0.032,
                        radius: 0.032,
                        margin: 0.023,
                    },
                ));
            };
            add(i, a, b, n);
            if j < LINK_COUNT {
                add(j, b, a, -n);
            }
            true
        });
        spheres.sort_by(|a, b| a.0.total_cmp(&b.0));
        spheres
            .into_iter()
            .take(6)
            .map(|(_, sphere)| sphere)
            .collect()
    }

    pub fn accepts_step(&self, from: &JointPose, to: &JointPose) -> bool {
        if !to.iter().all(|q| q.is_finite()) {
            return false;
        }
        let travel = [1.0, 1.35, 1.18, 0.99, 0.78, 0.57, 0.45, 0.34]
            .into_iter()
            .enumerate()
            .map(|(i, lever)| (to[i] - from[i]).abs() * lever)
            .sum::<Real>();
        if travel == 0.0 {
            return true;
        }
        let segments = (travel / (0.5 * CLEARANCE)).ceil() as usize;
        if segments > 48 {
            return false;
        }
        let safe_gap = |q: &JointPose| self.clearance(&fk(q), 2.0 * CLEARANCE) >= CLEARANCE;
        (1..=segments).all(|i| safe_gap(&lerp(from, to, i as Real / segments as Real)))
    }
}

fn lerp(from: &JointPose, to: &JointPose, t: Real) -> JointPose {
    std::array::from_fn(|i| from[i] + t * (to[i] - from[i]))
}

pub fn drive_joints(
    q: &mut JointPose,
    qd: &mut JointPose,
    goal: &JointPose,
    dt: Real,
    collision: &ArmCollision,
) -> bool {
    let old = *q;
    let mut next = old;
    for i in 0..DOFS {
        let [lo, hi] = GEN3_SPECS[i].limit;
        let delta = goal[i].clamp(lo, hi) - q[i];
        let accel = if i == 0 { 1.2 } else { 6.0 };
        let magnitude = (delta.abs() / dt)
            .min((2.0 * accel * delta.abs()).sqrt())
            .min(MAX_JOINT_VEL[i]);
        let want = magnitude.copysign(delta);
        qd[i] += (want - qd[i]).clamp(-accel * dt, accel * dt);
        next[i] = (old[i] + qd[i] * dt).clamp(lo, hi);
    }
    for factor in [1.0, 0.5, 0.25] {
        let probe = lerp(&old, &next, factor);
        if collision.accepts_step(&old, &probe) {
            *q = probe;
            *qd = std::array::from_fn(|i| (q[i] - old[i]) / dt);
            return factor == 1.0;
        }
    }
    qd.fill(0.0);
    false
}

pub struct FieldHusky {
    pub base: Transform,
    pub q: JointPose,
    qd: JointPose,
    pub goal: JointPose,
    last_target: Transform,
    pub tracking_samples: u32,
    pub span: Real,
    pub min_gap: Real,
}

fn tcp(links: &LinkPoses) -> Transform {
    links[8].compose(&Transform::new(Vec3::Z * TCP_OFFSET_Z, Quat::IDENTITY))
}

impl FieldHusky {
    pub fn stations(right_row: Real) -> Vec<Self> {
        let home = tcp(&fk(&HOME_Q));
        super::fleet_layout::harvester_sites(right_row)
            .map(|(x, z, right)| Self {
                base: Transform::new(
                    Vec3::new(x, -z, 0.0),
                    Quat::from_rotation_z(if right { 0.0 } else { std::f64::consts::PI }),
                ),
                q: HOME_Q,
                qd: [0.0; DOFS],
                goal: HOME_Q,
                last_target: home,
                tracking_samples: 0,
                span: 0.0,
                min_gap: 0.05,
            })
            .collect()
    }

    pub fn target(&mut self, index: usize, seconds: Real, collision: &ArmCollision) -> IkTarget {
        let phase = seconds * (0.44 + 0.018 * (index % 5) as Real) + index as Real * 1.57;
        let reach = (0.5 - 0.5 * phase.cos()) * (1.0 - (-seconds * 0.8).exp());
        let home = tcp(&fk(&HOME_Q));
        let point = home.position + reach * Vec3::new(0.25, 0.13 * (phase * 0.42).sin(), 0.17);
        self.last_target = Transform::new(point, home.rotation);
        IkTarget::pose(point, home.rotation)
            .with_point_local(Vec3::Z * TCP_OFFSET_Z)
            .with_weights(1.0, 0.45)
            .with_spheres(collision.obstacles(&self.q))
    }

    pub fn advance(&mut self, dt: Real, collision: &ArmCollision) {
        drive_joints(&mut self.q, &mut self.qd, &self.goal, dt, collision);
    }

    pub fn sample(&mut self, collision: &ArmCollision) {
        let links = fk(&self.q);
        let achieved = tcp(&links);
        self.min_gap = self.min_gap.min(collision.clearance(&links, 0.05));
        self.span = self
            .span
            .max(achieved.position.distance(tcp(&fk(&HOME_Q)).position));
        if achieved.position.distance(self.last_target.position) < 0.017 {
            self.tracking_samples += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cad_guard_accepts_home_but_rejects_a_folded_link_collision() {
        let collision = ArmCollision::from_cad(&super::super::gen3_dir());
        assert!(collision.clearance(&fk(&HOME_Q), 0.05) > 0.035);
        let mut witnessed = None;
        'poses: for shoulder in [-2.1, -1.6, -1.1, 0.0, 1.1, 1.6, 2.1] {
            for elbow in [-2.57, -2.35, 2.35, 2.57] {
                for wrist in [-2.09, -1.75, 1.75, 2.09] {
                    let mut q = HOME_Q;
                    q[2] = shoulder;
                    q[4] = elbow;
                    q[6] = wrist;
                    collision.near(&fk(&q), CLEARANCE, |i, j, gap, _, _| {
                        if gap < 0.0 && j < LINK_COUNT && j > i + 1 {
                            witnessed = Some(q);
                        }
                        true
                    });
                    if witnessed.is_some() {
                        break 'poses;
                    }
                }
            }
        }
        let q = witnessed.expect("one tested pose intersects a non-adjacent CAD hull");
        let steps = 600;
        let mut last = HOME_Q;
        for i in 1..=steps {
            let next = lerp(&HOME_Q, &q, i as Real / steps as Real);
            if !collision.accepts_step(&last, &next) {
                assert!(collision.clearance(&fk(&last), 0.05) >= CLEARANCE);
                assert!(!collision.obstacles(&last).is_empty());
                return;
            }
            last = next;
        }
        panic!("guard admitted a path ending in a folded-link overlap");
    }
}
