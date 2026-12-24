use molla_math::{Quat, Real, Vec3};

use super::{
    BIN_LOCAL_X, CRATE_CENTER, HUSKY_TRACK_HALF, HUSKY_WHEEL_INERTIA, HUSKY_WHEEL_RADIUS,
    HUSKY_WHEELBASE_HALF,
};

#[derive(Clone, Copy, Debug)]
pub struct HuskyDrive {
    pub x_yup: Real,
    pub z_yup: Real,
    pub vx_yup: Real,
    pub vz_yup: Real,
    pub target_x_yup: Real,
    pub target_z_yup: Real,
    pub yaw: Real,
    yaw_rate: Real,
    max_speed: Real,
    payload_mass_kg: Real,
    omega: [Real; 4],
    pub spin: [Real; 4],
    pub wheel_slip: [Real; 4],
    pub pitch_rad: Real,
    pitch_vel: Real,
    pub travelled_m: Real,
}

fn wrapped(theta: Real) -> Real {
    theta.sin().atan2(theta.cos())
}

impl HuskyDrive {
    pub fn new(x_yup: Real, z_yup: Real, max_speed: Real, payload_mass_kg: Real) -> Self {
        Self {
            x_yup,
            z_yup,
            vx_yup: 0.0,
            vz_yup: 0.0,
            target_x_yup: x_yup,
            target_z_yup: z_yup,
            yaw: 0.0,
            yaw_rate: 0.0,
            max_speed,
            payload_mass_kg,
            omega: [0.0; 4],
            spin: [0.0; 4],
            wheel_slip: [0.0; 4],
            pitch_rad: 0.0,
            pitch_vel: 0.0,
            travelled_m: 0.0,
        }
    }

    pub fn position_zup(&self) -> Vec3 {
        Vec3::new(self.x_yup, -self.z_yup, 0.0)
    }
    pub fn velocity_zup(&self) -> Vec3 {
        Vec3::new(self.vx_yup, -self.vz_yup, 0.0)
    }
    pub fn attitude(&self) -> Quat {
        Quat::from_rotation_z(self.yaw) * Quat::from_rotation_x(self.pitch_rad)
    }
    pub fn angular_velocity_zup(&self) -> Vec3 {
        Vec3::Z * self.yaw_rate + Quat::from_rotation_z(self.yaw) * Vec3::X * self.pitch_vel
    }
    pub fn bin_center_zup(&self) -> Vec3 {
        self.position_zup() + self.attitude() * Vec3::new(BIN_LOCAL_X, 0.0, CRATE_CENTER[2])
    }
    pub fn bin_vel_zup(&self) -> Vec3 {
        self.velocity_zup()
            + self
                .angular_velocity_zup()
                .cross(self.bin_center_zup() - self.position_zup())
    }
    pub fn wheel_angle(&self) -> Real {
        self.spin.iter().sum::<Real>() * 0.25
    }

    pub fn arrived(&self) -> bool {
        (self.x_yup - self.target_x_yup).hypot(self.z_yup - self.target_z_yup) < 0.034
            && self.vx_yup.hypot(self.vz_yup) < 0.029
            && self.yaw.abs() < 0.045
            && self.yaw_rate.abs() < 0.08
    }

    pub fn step(&mut self, dt: Real) {
        let mass = 46.0 + 4.0 * 2.637 + self.payload_mass_kg;
        let normal = mass * 9.81 / 4.0;
        let dx = self.target_x_yup - self.x_yup;
        let dz = self.target_z_yup - self.z_yup;
        let distance = dx.hypot(dz);
        let (sin, cos) = self.yaw.sin_cos();
        let forward = sin * self.vx_yup + cos * self.vz_yup;
        let side = cos * self.vx_yup - sin * self.vz_yup;
        let mut heading = wrapped(dx.atan2(dz) - self.yaw);
        let mut direction = 1.0;
        if heading.abs() > std::f64::consts::FRAC_PI_2 {
            heading = wrapped(heading + std::f64::consts::PI);
            direction = -1.0;
        }
        let (v_cmd, w_cmd) = if distance > 0.023 {
            let speed = (0.85 * distance).sqrt().min(self.max_speed);
            (
                direction * speed * heading.cos().max(0.0).powi(3),
                (3.4 * heading).clamp(-1.1, 1.1),
            )
        } else {
            (0.0, (-4.2 * self.yaw).clamp(-1.1, 1.1))
        };

        let mut force_forward = 0.0;
        let mut force_side = 0.0;
        let mut moment = 0.0;
        for i in 0..4 {
            let ox = if i % 2 == 0 { 1.0 } else { -1.0 } * HUSKY_TRACK_HALF as Real;
            let oz = if i < 2 { 1.0 } else { -1.0 } * HUSKY_WHEELBASE_HALF as Real;
            let vx = side + self.yaw_rate * oz;
            let vz = forward - self.yaw_rate * ox;
            let desired = (v_cmd - w_cmd * ox) / HUSKY_WHEEL_RADIUS;
            let motor = (12.0 * (desired - self.omega[i])).clamp(-18.0, 18.0);
            let slip = self.omega[i] * HUSKY_WHEEL_RADIUS - vz;
            let (mut fx, mut fz) = (-160.0 * vx, 220.0 * slip);
            let traction = fx.hypot(fz);
            let cap = 0.72 * normal;
            if traction > cap {
                fx *= cap / traction;
                fz *= cap / traction;
            }
            self.omega[i] +=
                (motor - fz * HUSKY_WHEEL_RADIUS - 0.14 * self.omega[i]) * dt / HUSKY_WHEEL_INERTIA;
            self.spin[i] += self.omega[i] * dt;
            self.wheel_slip[i] = (slip.hypot(vx) / vz.abs().max(0.15)).clamp(0.0, 1.0);
            force_side += fx;
            force_forward += fz;
            moment += oz * fx - ox * fz;
        }
        let drag = 0.04 * mass * 9.81 * (forward / 0.05).clamp(-1.0, 1.0);
        let acceleration = (force_forward - drag - 4.0 * forward) / mass;
        self.vx_yup += (cos * force_side / mass + sin * acceleration) * dt;
        self.vz_yup += (-sin * force_side / mass + cos * acceleration) * dt;
        self.yaw_rate += moment * dt / (0.13 * mass);
        self.yaw = wrapped(self.yaw + self.yaw_rate * dt);
        self.x_yup += self.vx_yup * dt;
        self.z_yup += self.vz_yup * dt;
        self.travelled_m += self.vx_yup.hypot(self.vz_yup) * dt;
        let pitch_acc = -0.055 * acceleration - 46.0 * self.pitch_rad - 10.5 * self.pitch_vel;
        self.pitch_vel += pitch_acc * dt;
        self.pitch_rad = (self.pitch_rad + self.pitch_vel * dt).clamp(-0.045, 0.045);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn differential_traction_steers_then_stops_at_dock() {
        let mut robot = HuskyDrive::new(0.0, 0.0, 0.68, 9.0);
        robot.target_x_yup = 0.55;
        robot.target_z_yup = -2.5;
        let mut yaw: Real = 0.0;
        for _ in 0..4800 {
            robot.step(1.0 / 240.0);
            yaw = yaw.max(robot.yaw.abs());
        }
        assert!(yaw > 0.10 && robot.arrived(), "{robot:?}");
        assert!(robot.spin[0].abs() > 5.0 && robot.spin[1].abs() > 5.0);
    }
}
