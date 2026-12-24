use bevy::prelude::*;

const MAX_KEYS: usize = 64;

#[derive(Clone, Copy)]
struct Sample {
    at: f64,
    xyz: Vec3,
    yaw: f32,
}

pub(super) struct Motion {
    keys: Vec<Sample>,
    phase_zero: f64,
    correction: (Vec3, f32),
    handoff_at: f64,
    handoff_seconds: f64,
}

fn yaw_delta(a: f32, b: f32) -> f32 {
    (b - a + 180.).rem_euclid(360.) - 180.
}

impl Motion {
    pub(super) fn parse(text: &str, phase_zero: f64) -> Option<Self> {
        let samples: Vec<[f64; 5]> = serde_json::from_str(text).ok()?;
        if !phase_zero.is_finite() || !(2..=MAX_KEYS).contains(&samples.len()) {
            return None;
        }
        let keys: Vec<_> = samples
            .into_iter()
            .map(|[at, x, y, z, yaw]| Sample {
                at,
                xyz: Vec3::new(x as f32, y as f32, z as f32),
                yaw: yaw as f32,
            })
            .collect();
        if keys.iter().any(|k| !k.at.is_finite() || !k.xyz.is_finite() || !k.yaw.is_finite())
            || keys.windows(2).any(|w| w[0].at >= w[1].at)
        {
            return None;
        }
        Some(Self {
            keys,
            phase_zero,
            correction: (Vec3::ZERO, 0.),
            handoff_at: 0.,
            handoff_seconds: 1.,
        })
    }

    fn raw_pose(&self, now: f64) -> (Vec3, f32) {
        let i = self.keys.partition_point(|k| k.at <= now);
        if i == 0 {
            return (self.keys[0].xyz, self.keys[0].yaw);
        }
        let a = self.keys[i - 1];
        let Some(b) = self.keys.get(i) else { return (a.xyz, a.yaw) };
        let u = ((now - a.at) / (b.at - a.at)) as f32;
        (a.xyz.lerp(b.xyz, u), a.yaw + u * yaw_delta(a.yaw, b.yaw))
    }

    pub(super) fn pose(&self, now: f64) -> (Vec3, f32) {
        let (xyz, yaw) = self.raw_pose(now);
        let u = ((now - self.handoff_at) / self.handoff_seconds).clamp(0., 1.) as f32;
        let weight = 1. - u * u * (3. - 2. * u);
        (xyz + self.correction.0 * weight, yaw + self.correction.1 * weight)
    }

    pub(super) fn handoff(&mut self, now: f64, previous: Option<&Self>, transform: &Transform) {
        let (before, facing) = previous.map_or_else(
            || (transform.translation, transform.rotation.to_euler(EulerRot::YXZ).0.to_degrees()),
            |old| old.pose(now),
        );
        let (position, yaw) = self.raw_pose(now);
        self.correction = (before - position, yaw_delta(yaw, facing));
        self.handoff_at = now;
        self.handoff_seconds = if previous.is_some() { 0.45 } else { 1.5 };
    }

    pub(super) fn time_code(&self, now: f64) -> f64 {
        ((now - self.phase_zero) * 24.).rem_euclid(48.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prop_motion_uses_sim_midpoints_and_shortest_heading() {
        let m = Motion::parse("[[10,0,2,0,179],[12,4,4,6,-179]]", 10.).unwrap();
        assert_eq!(m.pose(11.), (Vec3::new(2., 3., 3.), 180.));
        assert_eq!(m.time_code(11.), 24.);
        assert_eq!(m.pose(15.).0, Vec3::new(4., 4., 6.));
        assert!(Motion::parse("[[10,0,0,0,0],[10,1,1,1,0]]", 0.).is_none());
    }

    #[test]
    fn prop_motion_handoff_does_not_snap_to_updated_path() {
        let old = Motion::parse("[[0,0,2,0,0],[2,4,2,0,0]]", 0.).unwrap();
        let mut new = Motion::parse("[[0,0,3,0,30],[2,4,3,0,30]]", 0.).unwrap();
        new.handoff(1., Some(&old), &Transform::default());
        assert_eq!(new.pose(1.), old.pose(1.));
        assert!((2. < new.pose(1.2).0.y) && (new.pose(1.2).0.y < 3.));
        assert_eq!(new.pose(1.5).0.y, 3.);
    }
}
