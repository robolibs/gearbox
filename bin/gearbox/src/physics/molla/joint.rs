use super::*;

pub(super) struct JointAccess {
    pub shared: Shared,
    pub handle: rt::JointHandle,
    pub bodies: (Option<BodyId>, BodyId),
    pub wake_on_change: bool,
    pub last_error: Option<String>,
}

impl JointAccess {
    fn record(&mut self, result: molla_core::Result<()>) {
        match result {
            Ok(()) => self.last_error = None,
            Err(error) => {
                bevy::log::error!("molla: edit rejected: {error}");
                self.last_error = Some(error.to_string());
            }
        }
    }

    fn edit_motor(&mut self, axis: JointAxis, change: impl FnOnce(&mut jc::JointMotor)) {
        let result = {
            let mut world = self.shared.world();
            let axis = convert::axis(axis);
            world
                .scene
                .joint_axis_settings(self.handle, axis)
                .and_then(|setting| {
                    let mut motor = setting.motor.unwrap_or(jc::JointMotor {
                        model: jc::MotorModel::Acceleration,
                        ..Default::default()
                    });
                    change(&mut motor);
                    world.scene.set_joint_motor_with_wake(self.handle, axis, motor, self.wake_on_change)
                })
        };
        self.record(result);
    }
}

impl Joint for JointAccess {
    fn motor_position(&self, axis: JointAxis) -> Option<f64> {
        let world = self.shared.world();
        let index = world.scene.joint_index(self.handle)?.index();
        let kind = world.scene.model().joint_type.host().ok()?[index];
        if !((kind == sim::JointType::Revolute as u32 && axis == JointAxis::AngX)
            || (kind == sim::JointType::Prismatic as u32 && axis == JointAxis::LinX))
        {
            return None;
        }
        let offset = world.scene.model().joint_coord_offset.host().ok()?[index] as usize;
        world
            .scene
            .state()
            .joint_q
            .host()
            .ok()?
            .get(offset)
            .copied()
            .filter(|v| v.is_finite())
    }
    fn frame1(&self) -> Pose {
        convert::pose(
            self.shared
                .world()
                .scene
                .joint(self.handle)
                .expect("joint handle")
                .frame_parent,
        )
    }
    fn frame2(&self) -> Pose {
        convert::pose(
            self.shared
                .world()
                .scene
                .joint(self.handle)
                .expect("joint handle")
                .frame_child,
        )
    }
    fn locked_axes(&self) -> JointAxes {
        JointAxes(
            self.shared
                .world()
                .scene
                .joint_locked_axes(self.handle)
                .expect("joint handle")
                .0,
        )
    }
    fn limits(&self, axis: JointAxis) -> Option<[f64; 2]> {
        self.shared
            .world()
            .scene
            .joint_axis_settings(self.handle, convert::axis(axis))
            .ok()?
            .limits
    }
    fn distance_limits(&self) -> Result<DistanceLimits, String> {
        self.shared
            .world()
            .scene
            .distance_limits(self.handle)
            .map(convert::distance_limits_back)
            .map_err(|e| e.to_string())
    }
    fn cone_limits(&self) -> Result<ConeLimits, String> {
        self.shared
            .world()
            .scene
            .cone_limits(self.handle)
            .map(convert::cone_limits_back)
            .map_err(|e| e.to_string())
    }
    fn break_limits(&self) -> Result<BreakLimits, String> {
        self.shared
            .world()
            .scene
            .joint_break_limits(self.handle)
            .map(convert::break_limits_back)
            .map_err(|e| e.to_string())
    }
    fn is_broken(&self) -> Result<bool, String> {
        self.shared
            .world()
            .scene
            .joint_broken(self.handle)
            .map_err(|e| e.to_string())
    }
    fn motor(&self, axis: JointAxis) -> Option<Motor> {
        let motor = self
            .shared
            .world()
            .scene
            .joint_axis_settings(self.handle, convert::axis(axis))
            .ok()?
            .motor?;
        if motor.mode == sim::JointTargetMode::None {
            return None;
        }
        Some(Motor {
            target_position: motor.target_position,
            target_velocity: motor.target_velocity,
            stiffness: motor.stiffness,
            damping: motor.damping,
            max_force: motor.max_force,
            model: match motor.model {
                jc::MotorModel::Force => MotorModel::Force,
                jc::MotorModel::Acceleration => MotorModel::Acceleration,
            },
        })
    }
    fn contacts_enabled(&self) -> bool {
        self.shared
            .world()
            .scene
            .joint_settings(self.handle)
            .expect("joint handle")
            .contacts_enabled
    }
    fn is_enabled(&self) -> bool {
        self.shared
            .world()
            .scene
            .joint_settings(self.handle)
            .expect("joint handle")
            .enabled
    }
}

impl JointMut for JointAccess {
    fn set_frame1(&mut self, frame: Pose) {
        let result = {
            let mut world = self.shared.world();
            match world.scene.joint(self.handle) {
                Some(joint) => {
                    let other = joint.frame_child;
                    world.scene.set_joint_frames(self.handle, convert::transform(frame), other)
                }
                None => Err(molla_core::Error::Build("unknown runtime joint handle".into())),
            }
        };
        self.record(result);
    }
    fn set_frame2(&mut self, frame: Pose) {
        let result = {
            let mut world = self.shared.world();
            match world.scene.joint(self.handle) {
                Some(joint) => {
                    let other = joint.frame_parent;
                    world.scene.set_joint_frames(self.handle, other, convert::transform(frame))
                }
                None => Err(molla_core::Error::Build("unknown runtime joint handle".into())),
            }
        };
        self.record(result);
    }
    fn set_limits(&mut self, axis: JointAxis, limits: Option<[f64; 2]>) -> Result<(), String> {
        self.shared
            .world()
            .scene
            .set_joint_limits(self.handle, convert::axis(axis), limits)
            .map_err(|e| e.to_string())
    }
    fn set_distance_limits(&mut self, limits: DistanceLimits) -> Result<(), String> {
        self.shared
            .world()
            .scene
            .set_distance_limits(self.handle, convert::distance_limits(limits))
            .map_err(|e| e.to_string())
    }
    fn set_cone_limits(&mut self, limits: ConeLimits) -> Result<(), String> {
        self.shared
            .world()
            .scene
            .set_cone_limits(self.handle, convert::cone_limits(limits))
            .map_err(|e| e.to_string())
    }
    fn set_break_limits(&mut self, limits: BreakLimits) -> Result<(), String> {
        self.shared
            .world()
            .scene
            .set_joint_break_limits(self.handle, convert::break_limits(limits))
            .map_err(|e| e.to_string())
    }
    fn repair(&mut self) -> Result<(), String> {
        self.shared
            .world()
            .scene
            .repair_joint(self.handle)
            .map_err(|e| e.to_string())
    }
    fn take_last_error(&mut self) -> Option<String> {
        self.last_error.take()
    }
    fn set_motor_model(&mut self, axis: JointAxis, model: MotorModel) {
        self.edit_motor(axis, |m| {
            m.model = match model {
                MotorModel::Force => jc::MotorModel::Force,
                MotorModel::Acceleration => jc::MotorModel::Acceleration,
            }
        });
    }
    fn set_motor_velocity(&mut self, axis: JointAxis, target: f64, damping: f64) {
        self.edit_motor(axis, |m| {
            m.mode = sim::JointTargetMode::Velocity;
            m.target_velocity = target;
            m.stiffness = 0.0;
            m.damping = damping;
        });
    }
    fn set_motor_position(&mut self, axis: JointAxis, target: f64, stiffness: f64, damping: f64) {
        self.edit_motor(axis, |m| {
            m.mode = sim::JointTargetMode::Position;
            m.target_position = target;
            m.target_velocity = 0.0;
            m.stiffness = stiffness;
            m.damping = damping;
        });
    }
    fn set_motor(
        &mut self,
        axis: JointAxis,
        target_position: f64,
        target_velocity: f64,
        stiffness: f64,
        damping: f64,
    ) {
        self.edit_motor(axis, |m| {
            m.mode = sim::JointTargetMode::PositionVelocity;
            m.target_position = target_position;
            m.target_velocity = target_velocity;
            m.stiffness = stiffness;
            m.damping = damping;
        });
    }
    fn set_motor_max_force(&mut self, axis: JointAxis, max_force: f64) {
        self.edit_motor(axis, |m| m.max_force = max_force);
    }
    fn set_motor_effort(&mut self, axis: JointAxis, effort: f64, max_force: f64) {
        self.edit_motor(axis, |m| {
            m.mode = sim::JointTargetMode::Effort;
            m.model = jc::MotorModel::Force;
            m.target_position = effort.clamp(-max_force, max_force);
            m.target_velocity = 0.0;
            m.stiffness = 0.0;
            m.damping = 0.0;
            m.max_force = max_force;
        });
    }
    fn clear_motor(&mut self, axis: JointAxis) {
        self.edit_motor(axis, |m| {
            m.mode = sim::JointTargetMode::None;
            m.stiffness = 0.0;
            m.damping = 0.0;
            m.max_force = 0.0;
        });
    }
    fn set_softness(&mut self, natural_frequency: f64, damping_ratio: f64) {
        let result = self.shared.world().scene.set_joint_softness(
            self.handle,
            Some(jc::JointSoftness {
                natural_frequency,
                damping_ratio,
            }),
        );
        self.record(result);
    }
    fn set_rigid(&mut self) {
        let result = self.shared.world().scene.set_joint_softness(self.handle, None);
        self.record(result);
    }
    fn set_contacts_enabled(&mut self, enabled: bool) {
        let result = {
            let mut world = self.shared.world();
            match world.scene.joint_settings(self.handle) {
                Some(mut settings) => {
                    settings.contacts_enabled = enabled;
                    world.scene.set_joint_settings(self.handle, settings)
                }
                None => Err(molla_core::Error::Build("unknown runtime joint handle".into())),
            }
        };
        self.record(result);
    }
}
