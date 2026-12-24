use std::fmt;

use anyhow::{Result, ensure};
use glam::{DMat3, DQuat, DVec3, EulerRot};
use molla_core::BodyId;
use molla_math::{Mat3, Quat, Real, SpatialInertia, Transform, Vec3};
use molla_sim::{BodyParams, ModelBuilder};
use molla_solvers::{BatchIkConfig, BatchIkSolver, IkTarget};

use super::{DOCK_DRIVE_M, Frame, LINK_M, LINK_ROLL_M, WRIST_M};

const AXES: [DVec3; 7] = [
    DVec3::Y,
    DVec3::X,
    DVec3::Y,
    DVec3::Z,
    DVec3::Y,
    DVec3::X,
    DVec3::Y,
];
const OFFSETS: [f64; 7] = [
    DOCK_DRIVE_M,
    WRIST_M - DOCK_DRIVE_M,
    LINK_ROLL_M,
    LINK_M - LINK_ROLL_M,
    LINK_M - LINK_ROLL_M,
    LINK_ROLL_M,
    WRIST_M - DOCK_DRIVE_M,
];
const LIMIT: [f64; 7] = [6.24, 2.85, 6.24, 3.10, 6.24, 2.85, 6.24];
const POS_TOL: f64 = 0.00080;
const ROT_TOL: f64 = 0.0025;

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Joints {
    pub base: usize,
    pub q: [f64; 7],
}

impl Joints {
    pub fn from_base(self, base: usize) -> [f64; 7] {
        let [a, b, c, d, e, f, g] = self.q;
        if self.base == base {
            self.q
        } else {
            [g, -f, e, d, c, -b, a]
        }
    }

    pub fn blend(self, next: Self, t: f64) -> Self {
        debug_assert_eq!(self.base, next.base);
        Self {
            base: self.base,
            q: std::array::from_fn(|i| self.q[i] + (next.q[i] - self.q[i]) * t),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Geometry {
    pub heads: [Frame; 2],
    pub joints: [Frame; 3],
    pub links: [Frame; 2],
    pub necks: [Frame; 2],
    pub pitch: [Frame; 2],
}

fn flip() -> DQuat {
    DQuat::from_rotation_x(std::f64::consts::PI)
}

pub(super) fn forward(base: Frame, angles: [f64; 7]) -> ([Frame; 7], Frame) {
    let mut at = base;
    let steps = std::array::from_fn(|i| {
        at.p += at.q * DVec3::Y * OFFSETS[i];
        at.q *= DQuat::from_axis_angle(AXES[i], angles[i]);
        at
    });
    (
        steps,
        Frame {
            p: at.p + at.q * DVec3::Y * DOCK_DRIVE_M,
            q: at.q * flip(),
        },
    )
}

impl Geometry {
    pub fn new(base: Frame, j: Joints) -> Self {
        let a = if j.base == 0 {
            base
        } else {
            forward(base, j.q).1
        };
        let (s, b) = forward(a, j.from_base(0));
        Self {
            heads: [a, b],
            joints: [s[1], s[3], s[5]],
            necks: [
                s[0],
                Frame {
                    p: s[6].p,
                    q: s[5].q * flip(),
                },
            ],
            pitch: [
                s[1],
                Frame {
                    p: s[5].p,
                    q: s[4].q * flip(),
                },
            ],
            links: [
                Frame {
                    p: s[1].p,
                    q: s[2].q,
                },
                Frame {
                    p: s[5].p,
                    q: s[3].q * flip(),
                },
            ],
        }
    }
}

pub(super) struct Solver(BatchIkSolver);

impl fmt::Debug for Solver {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Ares Molla HJCD-LM")
    }
}

fn vec(v: DVec3) -> Vec3 {
    Vec3::new(v.x as Real, v.y as Real, v.z as Real)
}
fn quat(q: DQuat) -> Quat {
    Quat::from_xyzw(q.x as Real, q.y as Real, q.z as Real, q.w as Real)
}
fn transform(f: Frame) -> Transform {
    Transform::new(vec(f.p), quat(f.q))
}

fn build_chain() -> Result<(molla_sim::Model, usize)> {
    let mut builder = ModelBuilder::new();
    builder.begin_articulation();
    let mut parent = BodyId::NONE;
    let mut tip = BodyId::NONE;
    for (i, axis) in AXES.into_iter().enumerate() {
        tip = builder.add_body(BodyParams::new().with_spatial_inertia(SpatialInertia {
            mass: 2.0,
            com: Vec3::ZERO,
            inertia: Mat3::from_diagonal(Vec3::splat(0.06)),
        }));
        let id = builder.add_joint_revolute(
            parent,
            tip,
            Transform::from_translation(Vec3::Y * OFFSETS[i] as Real),
            Transform::IDENTITY,
            vec(axis),
        )?;
        builder.set_joint_limits(id, &[-(LIMIT[i] as Real)], &[LIMIT[i] as Real])?;
        parent = tip;
    }
    let head = builder.add_body(BodyParams::new().with_spatial_inertia(SpatialInertia {
        mass: 1.0,
        com: Vec3::ZERO,
        inertia: Mat3::from_diagonal(Vec3::splat(0.03)),
    }));
    builder.add_joint_fixed(
        tip,
        head,
        Transform::new(Vec3::Y * DOCK_DRIVE_M as Real, quat(flip())),
        Transform::IDENTITY,
    )?;
    Ok((builder.build()?, head.index()))
}

impl Solver {
    pub fn new() -> Result<Self> {
        let (model, head) = build_chain()?;
        let config = BatchIkConfig {
            max_iter: 28,
            hjcd_sweeps: 0,
            pos_tol: 0.00003,
            rot_tol: 0.00015,
            posture_weight: 0.0,
            ..BatchIkConfig::realtime_rl()
        };
        Ok(Self(
            BatchIkSolver::new(&model, 0, head)?.with_config(config),
        ))
    }

    pub fn solve(&self, base: Frame, tip: Frame, seeds: &[[f64; 7]]) -> Result<Vec<[f64; 7]>> {
        let target = IkTarget::pose(vec(tip.p), quat(tip.q)).with_base_pose(transform(base));
        let targets = vec![target; seeds.len()];
        let input: Vec<[Real; 7]> = seeds.iter().map(|seed| seed.map(|q| q as Real)).collect();
        let solved = self.0.solve_batch_cpu(&targets, &input)?;
        let mut accepted = Vec::new();
        for item in solved {
            let q: [Real; 7] = item
                .q
                .try_into()
                .map_err(|_| anyhow::anyhow!("expected seven Molla joints"))?;
            let q = q.map(|q| q as f64);
            if q.iter()
                .zip(LIMIT)
                .any(|(q, m)| !q.is_finite() || q.abs() > m + 1.0e-6)
            {
                continue;
            }
            let actual = forward(base, q).1;
            if actual.p.distance(tip.p) < 0.00007
                && actual.q.dot(tip.q).abs() > (0.00012 / 2.0_f64).cos()
            {
                accepted.push(q);
            }
        }
        Ok(accepted)
    }
}

pub(super) fn check_tip(actual: Frame, requested: Frame) -> Result<()> {
    let p = actual.p.distance(requested.p);
    let r = 2.0 * actual.q.dot(requested.q).abs().min(1.0).acos();
    ensure!(
        p < POS_TOL && r < ROT_TOL,
        "dock IK residual {:.2} mm / {:.3} deg",
        p * 1000.0,
        r.to_degrees()
    );
    Ok(())
}

fn wrapped(x: f64, near: f64, limit: f64) -> f64 {
    [-1.0, 0.0, 1.0]
        .into_iter()
        .map(|w| x + w * std::f64::consts::TAU)
        .filter(|x| x.abs() <= limit)
        .min_by(|a, b| (*a - near).abs().total_cmp(&(*b - near).abs()))
        .unwrap_or(x.clamp(-limit, limit))
}

pub(super) fn elbow_seeds(base: Frame, tip: Frame, guide: DVec3, near: [f64; 7]) -> [[f64; 7]; 2] {
    let a = base.p + base.normal() * WRIST_M;
    let b = tip.p + tip.normal() * WRIST_M;
    let first = (guide - a).normalize_or(DVec3::Y);
    let last = (b - guide).normalize_or(DVec3::Y);
    let axis = first.cross(last).normalize_or(DVec3::Z);
    let euler = |rot: DQuat, order: EulerRot, index: usize| {
        let (a, b, c) = rot.to_euler(order);
        let pi = std::f64::consts::PI;
        [[a, b, c], [a + pi, -b, c + pi]]
            .into_iter()
            .map(|each| {
                std::array::from_fn(|j| wrapped(each[j], near[index + j], LIMIT[index + j]))
            })
            .filter(|&[a, b, c]| DQuat::from_euler(order, a, b, c).dot(rot).abs() > 0.999999)
            .min_by(|p, q| {
                let score = |x: &[f64; 3]| {
                    (0..3)
                        .map(|j| (x[j] - near[index + j]).powi(2))
                        .sum::<f64>()
                };
                score(p).total_cmp(&score(q))
            })
            .unwrap_or([a, b, c])
    };
    let mut seeds = [-1.0, 1.0].map(|sign| {
        let z = axis * sign;
        let poly = DQuat::from_mat3(&DMat3::from_cols(first.cross(z), first, z));
        let h = first.angle_between(last) * sign;
        let s = euler(base.q.conjugate() * poly, EulerRot::YXY, 0);
        let w = euler(
            (poly * DQuat::from_rotation_z(h)).conjugate() * tip.q * flip(),
            EulerRot::YXY,
            4,
        );
        [s[0], s[1], s[2], h, w[0], w[1], w[2]]
    });
    seeds.sort_by(|p, q| {
        let score = |x: &[f64; 7]| {
            x.iter()
                .zip(near)
                .map(|(x, n)| (x - n).powi(2))
                .sum::<f64>()
        };
        score(p).total_cmp(&score(q))
    });
    seeds
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn molla_solves_a_perturbed_seven_axis_pose_and_the_other_end_can_take_over() {
        let base = Frame {
            p: DVec3::new(0.3, 4.0, -0.5),
            q: DQuat::from_rotation_x(2.2),
        };
        let solution = [0.2, -0.4, 0.55, 1.2, -0.7, 0.4, -0.2];
        let target = forward(base, solution).1;
        let seed = solution.map(|q| q + 0.11);
        let solutions = Solver::new().unwrap().solve(base, target, &[seed]).unwrap();
        let angles = solutions[0];
        assert!(angles.iter().zip(seed).any(|(a, b)| (a - b).abs() > 0.05));
        let rev = Joints { base: 0, q: angles }.from_base(1);
        check_tip(forward(target, rev).1, base).unwrap();
        let a = Geometry::new(base, Joints { base: 0, q: angles });
        let b = Geometry::new(target, Joints { base: 1, q: rev });
        for i in 0..2 {
            assert!(a.links[i].p.distance(b.links[i].p) < 0.0008);
            assert!(a.links[i].q.dot(b.links[i].q).abs() > 0.99999);
            assert!(a.necks[i].p.distance(b.necks[i].p) < 0.0008);
            assert!(a.necks[i].q.dot(b.necks[i].q).abs() > 0.99999);
            assert!(a.pitch[i].p.distance(b.pitch[i].p) < 0.0008);
            assert!(a.pitch[i].q.dot(b.pitch[i].q).abs() > 0.99999);
        }
        for i in 0..3 {
            assert!(a.joints[i].p.distance(b.joints[i].p) < 0.0008);
            assert!(a.joints[i].q.dot(b.joints[i].q).abs() > 0.99999);
        }
    }

    #[test]
    fn pitch_and_elbow_rotors_keep_their_authored_running_gaps() {
        use openusd::{sdf, usd::Stage, vt::Value};

        let stage = Stage::open(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/examples/mars_greenhouse/assets/rail_arm.usda"
        ))
        .unwrap();
        let read = |group: &str, part: &str| {
            let path = sdf::Path::new(&format!("/AresInchworm/{group}/{part}")).unwrap();
            let mesh = stage.prim(path).unwrap();
            let get = |name| mesh.attribute(name).get::<Value>().unwrap().unwrap();
            let Value::Vec3fVec(points) = get("points") else {
                panic!("{part}: missing points")
            };
            let Value::Vec3d(p) = get("xformOp:translate") else {
                panic!("{part}: missing translation")
            };
            let Value::Quatd(q) = get("xformOp:orient") else {
                panic!("{part}: missing rotation")
            };
            let shift = DVec3::new(p.x, p.y, p.z);
            let rotation = DQuat::from_xyzw(q.x, q.y, q.z, q.w).normalize();
            points
                .iter()
                .map(|p| shift + rotation * DVec3::new(p.x as f64, p.y as f64, p.z as f64))
                .collect::<Vec<_>>()
        };
        let base = Frame {
            p: DVec3::ZERO,
            q: DQuat::IDENTITY,
        };
        for (i, side) in ["A", "B"].into_iter().enumerate() {
            let incoming = read(&format!("Neck_{side}"), "PitchInputRotor");
            let outgoing = read(&format!("Pitch_{side}"), "PitchOutputRotor");
            let elbow_rotor = read(&format!("Link_{side}"), "ElbowSplitRotor");
            for n in 0..=124 {
                let angle = -2.85 + n as f64 * 5.70 / 124.0;
                let q = [0.75, angle, 0.83, 1.05 * angle, 0.22, -angle, -0.82];
                let at = Geometry::new(base, Joints { base: 0, q });
                let [neck, pitch] = [at.necks[i], at.pitch[i]];
                let axis = pitch.q * DVec3::X;
                let dot = |f: Frame, p: DVec3| (f.p + f.q * p - pitch.p).dot(axis);
                let a = incoming
                    .iter()
                    .map(|&p| dot(neck, p))
                    .fold(f64::NEG_INFINITY, f64::max);
                let b = outgoing
                    .iter()
                    .map(|&p| dot(pitch, p))
                    .fold(f64::INFINITY, f64::min);
                assert!(b - a >= 0.049, "{side} pitch running gap {n}: {} m", b - a);
                let elbow = at.joints[1];
                let normal = elbow.q * DVec3::Z * if i == 0 { 1.0 } else { -1.0 };
                let link = at.links[i];
                let gap = elbow_rotor
                    .iter()
                    .map(|p| (link.p + link.q * *p - elbow.p).dot(normal))
                    .fold(f64::INFINITY, f64::min);
                assert!(
                    gap >= 0.021,
                    "{side} elbow sample {n}: {gap} m from split plane"
                );
            }
        }
    }

    #[test]
    #[ignore = "requires a Vulkan device"]
    fn ares_gpu_batch_solves_eight_reversible_arm_targets() {
        let engine = molla_compute::Engine::new_gpu().unwrap();
        let (model, tip) = build_chain().unwrap();
        let mut solver = BatchIkSolver::new_gpu(&engine, &model, 0, tip)
            .unwrap()
            .with_config(BatchIkConfig::realtime_rl());
        let base = Frame {
            p: DVec3::new(0.0, 4.05, 0.0),
            q: flip(),
        };
        let joints: [[Real; 7]; 8] =
            std::array::from_fn(|i| [0.2, -0.5 + i as Real * 0.1, 0.3, 1.0, 0.1, -0.65, 0.2]);
        let poses = joints.map(|q| forward(base, q.map(|q| q as f64)).1);
        let targets =
            poses.map(|p| IkTarget::pose(vec(p.p), quat(p.q)).with_base_pose(transform(base)));
        let seeds = joints.map(|q| q.map(|q| q + 0.042));
        let solved = solver.solve_batch_gpu(&targets, &seeds).unwrap();
        for (result, target) in solved.into_iter().zip(poses) {
            let q: [Real; 7] = result.q.try_into().unwrap();
            check_tip(forward(base, q.map(|q| q as f64)).1, target).unwrap();
        }
    }
}
