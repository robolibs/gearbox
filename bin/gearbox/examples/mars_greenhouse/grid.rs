use std::f64::consts::FRAC_PI_2;

use anyhow::{Result, ensure};
use glam::DVec3;

use super::super::design::{Design, Side};
use super::{Hold, Pose};

const TOL: f64 = 1e-6;
const SWITCH_CLEARANCE: f64 = 0.435;

impl Pose {
    pub fn roof_mount(&self, design: &Design, trolley: usize) -> DVec3 {
        DVec3::new(
            design.rails[trolley] + self.roof_x[trolley],
            design.rail_y,
            self.carriages[trolley],
        )
    }

    pub fn wall_mount(&self, design: &Design, trolley: usize) -> DVec3 {
        design.wall_rails[trolley].point(self.wall_carriages[trolley])
            + DVec3::Y * self.wall_y[trolley]
    }

    pub fn lateral_rider(&self) -> Option<(usize, usize)> {
        self.arms.iter().enumerate().find_map(|(arm, heads)| {
            heads.iter().find_map(|head| match head.hold {
                Hold::Rail(i) if self.roof_yaw[i] > 0.01 || self.roof_x[i].abs() > 0.01 => {
                    Some((arm, i))
                }
                _ => None,
            })
        })
    }

    pub(super) fn inspect_switches(&self, design: &Design) -> Result<()> {
        if self.switch_yaw.iter().all(|a| *a == 0.0)
            && self.roof_x.iter().chain(&self.roof_yaw).all(|a| *a == 0.0)
            && self.wall_y.iter().chain(&self.wall_yaw).all(|a| *a == 0.0)
        {
            return Ok(());
        }

        let aligned = |side: Option<Side>, p: DVec3, yaw: f64| {
            let mut centered = false;
            for (i, node) in design
                .switches
                .iter()
                .enumerate()
                .filter(|(_, s)| s.side == side)
            {
                let gap = node.center().distance(p);
                if gap < SWITCH_CLEARANCE {
                    ensure!(
                        (self.switch_yaw[i] - yaw).abs() < TOL,
                        "trolley encounters unaligned switch {} during {}",
                        i + 1,
                        self.phase
                    );
                    centered |= gap < TOL;
                }
            }
            ensure!(
                yaw.abs() < TOL || (yaw - FRAC_PI_2).abs() < TOL || centered,
                "trolley yaws outside a switch during {}",
                self.phase
            );
            Ok(())
        };
        let roof_lane = |v: f64| design.rails.iter().any(|&a| (a - v).abs() < TOL);
        for i in 0..self.roof_x.len() {
            let p = self.roof_mount(design, i);
            let yaw = self.roof_yaw[i];
            ensure!(
                if yaw.abs() < TOL {
                    roof_lane(p.x) && p.z.abs() <= design.rail_limit + TOL
                } else {
                    roof_lane(p.z)
                        && p.x >= design.rails[0] - TOL
                        && p.x <= design.rails[design.rails.len() - 1] + TOL
                },
                "roof trolley off its grid axis"
            );
            aligned(None, p, yaw)?;
        }
        for (i, rail) in design.wall_rails.iter().enumerate() {
            let p = self.wall_mount(design, i);
            let yaw = self.wall_yaw[i];
            let along = self.wall_carriages[i];
            let tiers = &design.wall_rails[rail.side.index() * 3..][..3];
            ensure!(
                if yaw.abs() < TOL {
                    tiers.iter().any(|r| (r.origin[1] - p.y).abs() < TOL)
                        && along.abs() <= rail.travel + TOL
                } else {
                    let column = (along / design.grid_pitch).round();
                    (along - column * design.grid_pitch).abs() < TOL
                        && along.abs() <= rail.travel - 0.24 + TOL
                        && p.y >= tiers[2].origin[1] - TOL
                        && p.y <= tiers[0].origin[1] + TOL
                },
                "wall trolley off its grid axis"
            );
            aligned(Some(rail.side), p, yaw)?;
        }
        Ok(())
    }
}
