use anyhow::{Result, ensure};
use bevy::prelude::{Quat, Resource, Transform, Vec3};
use molla_core::BodyId;
use molla_math::{Mat3, Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{BodyParams, Model, ModelBuilder, State, eval_fk};
use molla_solvers::{BatchIkConfig, BatchIkSolver, IkTarget};

#[allow(dead_code)]
#[path = "../../../../crates/molla-arm-demos/src/sharpa_model.rs"]
mod model;

use model::{FINGERTIP_NAMES, SHARPA_LINKS, TIP_LOCAL_OFFSETS};

pub const LINKS: usize = 23;
const DOFS: usize = 22;
const CENTER: MVec3 = MVec3::new(0.058, 0.026, 0.110);
const PINCH_AXIS: MVec3 = MVec3::new(0.0, -0.180, 0.984);
const WIDTHS: [Real; 4] = [0.016, 0.027, 0.039, 0.048];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Grasp {
    Seed,
    #[default]
    Stem,
    Produce,
}

pub fn link_index(name: &str) -> Option<usize> {
    SHARPA_LINKS.iter().position(|link| link.name == name)
}

pub fn tip_link(name: &str) -> Option<usize> {
    let stem = name.strip_suffix("_elastomer")?;
    FINGERTIP_NAMES
        .iter()
        .find(|tip| tip.strip_suffix("_DP") == Some(stem))
        .and_then(|tip| link_index(tip))
}

#[derive(Resource)]
pub struct WaveHand {
    model: Model,
    state: State,
    open: [Real; DOFS],
    pinch: [[Real; DOFS]; 3],
}

impl WaveHand {
    pub fn new() -> Result<Self> {
        let mut builder = ModelBuilder::new();
        builder.begin_articulation();
        let mut ids = Vec::with_capacity(LINKS);
        for spec in SHARPA_LINKS {
            let id = builder.add_body(
                BodyParams::new()
                    .with_mass(spec.mass)
                    .with_com(MVec3::from_array(spec.com))
                    .with_inertia(Mat3::from_diagonal(MVec3::from_array(spec.diag_inertia))),
            );
            let [w, x, y, z] = spec.quat_wxyz;
            let at = MTransform::new(
                MVec3::from_array(spec.pos),
                MQuat::from_xyzw(x, y, z, w).normalize(),
            );
            if let Some(parent) = spec.parent {
                let i = link_index(parent).expect("Sharpa parent");
                let joint =
                    builder.add_joint_revolute(ids[i], id, at, MTransform::IDENTITY, MVec3::Z)?;
                let [lo, hi] = spec.limit.expect("Sharpa joint limits");
                builder.set_joint_limits(joint, &[lo], &[hi])?;
                builder.set_joint_armature(joint, &[spec.armature])?;
            } else {
                builder.add_joint_fixed(BodyId::NONE, id, at, MTransform::IDENTITY)?;
            }
            ids.push(id);
        }
        let model = builder.build()?;
        let state = model.state()?;
        let open = [
            0.38, -0.02, 0.09, 0.06, 0.14, 0.10, 0.03, 0.15, 0.10, 0.17, 0.0, 0.21, 0.12, 0.25,
            0.0, 0.29, 0.17, 0.02, 0.29, -0.02, 0.31, 0.19,
        ];
        let mut poses = [open; 4];
        for (pose, width) in poses.iter_mut().zip(WIDTHS) {
            pose[9..].copy_from_slice(&[
                0.63, 0.02, 0.72, 0.53, 0.73, 0.0, 0.87, 0.61, 0.13, 0.80, -0.03, 0.94, 0.66,
            ]);
            for finger in 0..2 {
                let at = link_index(FINGERTIP_NAMES[finger]).unwrap();
                let solver =
                    BatchIkSolver::new(&model, 0, ids[at].index())?.with_config(BatchIkConfig {
                        max_iter: 72,
                        posture_weight: 0.003,
                        pos_tol: 0.0004,
                        ..BatchIkConfig::realtime_rl()
                    });
                let dofs = &solver.chain.dof_indices;
                let point = CENTER + PINCH_AXIS * width * if finger == 0 { -0.5 } else { 0.5 };
                let mut goal = IkTarget::position(point);
                goal.point_local = TIP_LOCAL_OFFSETS[finger];
                let seeds = [
                    dofs.iter().map(|&i| open[i]).collect::<Vec<_>>(),
                    if finger == 0 {
                        vec![0.9, 0.0, 0.6, 0.04, 0.65]
                    } else {
                        vec![0.45, 0.02, 0.69, 0.42]
                    },
                ];
                let targets = [goal.clone(), goal];
                let results = solver.solve_batch_cpu(&targets, &seeds)?;
                let best = results
                    .iter()
                    .min_by(|a, b| a.residual.total_cmp(&b.residual))
                    .expect("two attempted fingertip solves");
                ensure!(
                    best.residual < 0.005,
                    "Sharpa pinch {} residual {:.2} mm",
                    FINGERTIP_NAMES[finger],
                    best.residual * 1000.0
                );
                for (&i, &q) in dofs.iter().zip(&best.q) {
                    pose[i] = q;
                }
            }
        }
        let [seed, stem, produce, open] = poses;
        Ok(Self {
            model,
            state,
            open,
            pinch: [seed, stem, produce],
        })
    }

    pub fn frames(&mut self, grip: Grasp, travel: f32) -> Result<[Transform; LINKS]> {
        let u = Real::from(travel.clamp(0.0, 1.0));
        let t = u * u * (3.0 - 2.0 * u);
        for ((joint, &open), &pinch) in self
            .state
            .joint_q
            .host_mut()?
            .iter_mut()
            .zip(&self.open)
            .zip(&self.pinch[grip as usize])
        {
            *joint = open + t * (pinch - open);
        }
        eval_fk(&self.model, &mut self.state)?;
        let tf = self.state.body_q.host()?;
        Ok(std::array::from_fn(|i| {
            let p = tf[i].position;
            let q = tf[i].rotation;
            Transform::from_translation(Vec3::new(p.x as f32, p.y as f32, p.z as f32))
                .with_rotation(Quat::from_xyzw(
                    q.x as f32, q.y as f32, q.z as f32, q.w as f32,
                ))
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibrated_sharpa_tips_close_around_its_declared_tcp() {
        let mut hand = WaveHand::new().unwrap();
        let open = hand.frames(Grasp::Stem, 0.0).unwrap();
        for grip in [Grasp::Seed, Grasp::Stem, Grasp::Produce] {
            let closed = hand.frames(grip, 1.0).unwrap();
            let tips = [0, 1].map(|i| {
                let tf = closed[link_index(FINGERTIP_NAMES[i]).unwrap()];
                tf.transform_point(Vec3::new(0.024, 0.0, 0.0))
            });
            let mid = (tips[0] + tips[1]) * 0.5;
            assert!(
                mid.distance(Vec3::new(CENTER.x as f32, CENTER.y as f32, CENTER.z as f32)) < 0.004
            );
            assert!((tips[0].distance(tips[1]) - WIDTHS[grip as usize] as f32).abs() < 0.008);
            assert_eq!(open[0], closed[0]);
            assert!(open[5].translation.distance(closed[5].translation) > 0.003);
        }
    }
}
