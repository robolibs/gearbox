use molla_math::Real;

use super::{husky_drive::HuskyDrive, orchard_tree::orchard_row_x};

pub const ROW_SPACING: Real = 3.55;
const CAB_OFFSET: Real = 0.94;
const HARVESTER_SITES: [(i32, Real, bool); 16] = [
    (-6, -46.5, false),
    (-6, 8.5, true),
    (-5, -19.2, true),
    (-4, -56.0, false),
    (-4, -4.0, true),
    (-3, -34.5, true),
    (-2, 17.0, false),
    (0, -29.4, false),
    (1, -51.8, true),
    (1, 9.3, true),
    (2, -11.2, false),
    (3, -43.0, true),
    (4, 4.0, false),
    (5, -23.3, true),
    (6, -53.3, true),
    (6, 14.4, false),
];

pub const FIELD_HUSKYS: usize = HARVESTER_SITES.len();

pub fn harvester_sites(right_row: Real) -> impl Iterator<Item = (Real, Real, bool)> {
    HARVESTER_SITES.into_iter().map(move |(lane, z, right)| {
        let x = if right {
            orchard_row_x(right_row, lane + 1) - CAB_OFFSET
        } else {
            orchard_row_x(right_row, lane) + CAB_OFFSET
        };
        (x, z, right)
    })
}

const TRANSPORT_RUNS: [(i32, Real, Real, Real, Real); 10] = [
    (-6, -57.0, -28.0, 0.22, 0.79),
    (-5, -4.0, 21.0, 0.70, 0.55),
    (-4, -43.0, -21.0, 0.76, 0.73),
    (-3, -28.0, 2.0, 0.30, 0.68),
    (-2, -55.5, -33.0, 0.57, 0.83),
    (0, 5.0, 21.0, 0.62, 0.63),
    (1, -30.0, -6.0, 0.15, 0.70),
    (3, -56.0, -19.0, 0.48, 0.80),
    (4, -21.0, 10.5, 0.55, 0.58),
    (6, -43.0, -6.0, 0.34, 0.76),
];

pub struct FieldTransport {
    pub drive: HuskyDrive,
    pub loaded: bool,
    ends: [Real; 2],
    next: usize,
    dwell: Real,
    elapsed: Real,
}

impl FieldTransport {
    pub fn routes(right_row: Real) -> Vec<Self> {
        TRANSPORT_RUNS
            .iter()
            .enumerate()
            .map(|(i, &(lane, lo, hi, start, speed))| {
                let x = 0.5 * (orchard_row_x(right_row, lane) + orchard_row_x(right_row, lane + 1));
                let loaded = i % 3 != 1;
                let drive = HuskyDrive::new(
                    x,
                    lo + start * (hi - lo),
                    speed,
                    if loaded { 16.0 } else { 9.0 },
                );
                let delay = 0.33 * (i % 5) as Real;
                Self {
                    drive,
                    loaded,
                    ends: [lo, hi],
                    next: i % 2,
                    dwell: 0.8 + delay,
                    elapsed: 0.8,
                }
            })
            .collect()
    }

    pub fn step(&mut self, dt: Real) {
        if self.drive.arrived() {
            self.elapsed += dt;
            if self.elapsed >= self.dwell {
                self.drive.target_z_yup = self.ends[self.next];
                self.next ^= 1;
                self.elapsed = 0.0;
            }
        }
        self.drive.step(dt);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{SIM_DT, orchard_tree::orchard_background_sites};

    #[test]
    fn fleet_spans_the_orchard_and_leaves_playable_transport_lanes() {
        let trees = orchard_background_sites(1.08);
        let sites: Vec<_> = harvester_sites(1.08).collect();
        let mut routes = FieldTransport::routes(1.08);
        let left = sites
            .iter()
            .map(|&(x, _, _)| x)
            .fold(Real::INFINITY, Real::min);
        let right = sites
            .iter()
            .map(|&(x, _, _)| x)
            .fold(Real::NEG_INFINITY, Real::max);
        let far = sites
            .iter()
            .map(|&(_, z, _)| z)
            .fold(Real::INFINITY, Real::min);
        let near = sites
            .iter()
            .map(|&(_, z, _)| z)
            .fold(Real::NEG_INFINITY, Real::max);
        assert!(right - left > 40.0 && near - far > 68.0);
        for &(x, z, _) in &sites {
            assert!(x < -2.20 || x > 1.08);
            assert!(trees.iter().all(|(p, _)| (p.x - x).hypot(p.z - z) > 0.82));
            for shuttle in &routes {
                assert!((shuttle.drive.x_yup - x).abs() >= 0.82);
            }
        }
        for (i, a) in routes.iter().enumerate() {
            assert!(a.drive.x_yup < -2.20 || a.drive.x_yup > 1.08);
            assert!(
                routes[i + 1..]
                    .iter()
                    .all(|b| (a.drive.x_yup - b.drive.x_yup).abs() > 3.5)
            );
        }
        for _ in 0..(120.0 / SIM_DT) as u32 {
            for shuttle in &mut routes {
                shuttle.step(SIM_DT);
                assert!(
                    (shuttle.ends[0] - 0.06..=shuttle.ends[1] + 0.06)
                        .contains(&shuttle.drive.z_yup)
                );
            }
        }
        assert!(routes.iter().all(|r| r.drive.travelled_m > 40.0));
    }
}
