//! CPU Featherstone backend with stable-handle accessors.

mod body;
mod collider;
mod convert;
mod device;
mod joint;
#[cfg(test)]
mod tests;
mod wheel;
mod track;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use bevy::prelude::Entity;
use molla_math::{SpatialVector, Transform};
use molla_sim::{self as sim, joint_control as jc, runtime as rt};
use molla_solvers::rigid_world::RigidWorld;

use super::backend::*;
use body::BodyAccess;
use collider::ColliderAccess;
use joint::JointAccess;

#[derive(Clone)]
struct Shared(Arc<Mutex<RigidWorld>>);

impl Shared {
    fn world(&self) -> MutexGuard<'_, RigidWorld> {
        self.0.lock().expect("Molla world lock poisoned")
    }
}

fn apply(result: molla_core::Result<()>) {
    if let Err(error) = result {
        bevy::log::error!("molla: edit rejected: {error}");
    }
}

pub struct MollaBackend {
    shared: Shared,
    gpu: bool,
    bodies: BTreeMap<BodyId, BodyAccess>,
    colliders: BTreeMap<ColliderId, ColliderAccess>,
    joints: BTreeMap<JointId, JointAccess>,
    settings: SolverSettings,
    wheels: BTreeMap<BodyId, (JointId, f64)>,
    wheel_step_dt: f64,
    devices: BTreeMap<DeviceId, device::MollaDevice>,
    next_device: u64,
    /// Joints with break limits that have not broken yet.
    breakable: BTreeSet<JointId>,
    contacts: Mutex<Option<ContactCache>>,
}

/// The world's contact manifolds, for the scene and step they were read at.
struct ContactCache {
    scene: rt::SceneStamp,
    steps: u64,
    manifolds: Arc<Vec<ContactManifold>>,
}

/// A body falls asleep after a second under 5 mm/s and 0.01 rad/s with
/// nothing driving it, Box2D's tolerances.
const SLEEP: molla_solvers::rigid_world::SleepSettings =
    molla_solvers::rigid_world::SleepSettings { linear_speed: 5e-3, angular_speed: 1e-2, quiet_time: 1.0 };

impl Default for MollaBackend {
    fn default() -> Self {
        let mut backend = Self::new_cpu().expect("Molla CPU world initialization");
        // Legacy gearbox default keeps penalty contacts with regularized friction,
        // no impact arrest at onset, and no momentum transport re-solve.
        backend.set_solver_modes(false, false);
        backend
    }
}

/// Default GPU broad-phase pair and per-island contact capacities for real
/// Gearbox scenes; `GEARBOX_GPU_CONTACT_PAIRS` and
/// `GEARBOX_GPU_CONTACTS_PER_ISLAND` override them.
const DEFAULT_GPU_CONTACT_PAIRS: u32 = 512;
const DEFAULT_GPU_CONTACTS_PER_ISLAND: u32 = 128;

fn gpu_contact_capacity_from_env() -> molla_solvers::rigid_world::GpuContactCapacity {
    let pairs = std::env::var("GEARBOX_GPU_CONTACT_PAIRS")
        .ok()
        .and_then(|v| v.parse::<u32>().ok())
        .filter(|&v| v > 0)
        .unwrap_or(DEFAULT_GPU_CONTACT_PAIRS);
    let contacts_per_island = std::env::var("GEARBOX_GPU_CONTACTS_PER_ISLAND")
        .ok()
        .and_then(|v| v.parse::<u32>().ok())
        .filter(|&v| v > 0)
        .unwrap_or(DEFAULT_GPU_CONTACTS_PER_ISLAND);
    molla_solvers::rigid_world::GpuContactCapacity { pairs, contacts_per_island }
}

fn env_flag(name: &str) -> Option<bool> {
    match std::env::var(name).ok()?.trim().to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" | "on" => Some(true),
        "0" | "false" | "no" | "off" => Some(false),
        _ => None,
    }
}

/// Explicitly select CPU or GPU Molla physics from `GEARBOX_PHYSICS_BACKEND`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicsBackendMode {
    Cpu,
    Gpu,
    Auto,
}

impl PhysicsBackendMode {
    pub fn from_env() -> Self {
        match std::env::var("GEARBOX_PHYSICS_BACKEND")
            .ok()
            .map(|v| v.trim().to_ascii_lowercase())
            .as_deref()
        {
            Some("gpu") => Self::Gpu,
            Some("auto") | None | Some("") => Self::Auto,
            Some("cpu") => Self::Cpu,
            Some(other) => {
                bevy::log::warn!(
                    "gearbox-physics: unknown GEARBOX_PHYSICS_BACKEND={other:?}; using auto (GPU default)"
                );
                Self::Auto
            }
        }
    }
}

fn shared_gpu_engine() -> Result<Arc<molla_compute::Engine>, String> {
    static ENGINE: std::sync::OnceLock<Result<Arc<molla_compute::Engine>, String>> =
        std::sync::OnceLock::new();
    ENGINE
        .get_or_init(|| {
            molla_compute::Engine::new_gpu()
                .map(Arc::new)
                .map_err(|e| e.to_string())
        })
        .clone()
}

impl MollaBackend {
    fn from_world(world: RigidWorld, gpu: bool) -> Self {
        Self {
            shared: Shared(Arc::new(Mutex::new(world))),
            gpu,
            bodies: BTreeMap::new(),
            colliders: BTreeMap::new(),
            joints: BTreeMap::new(),
            wheels: BTreeMap::new(),
            wheel_step_dt: 1.0 / 120.0,
            devices: BTreeMap::new(),
            next_device: 0,
            breakable: BTreeSet::new(),
            contacts: Mutex::new(None),
            settings: SolverSettings {
                dt: 1.0 / 120.0,
                solver_iterations: 16,
                internal_iterations: 4,
            },
        }
    }

    /// Explicitly construct a CPU `RigidWorld` via `RigidWorld::from_scene`.
    pub fn new_cpu() -> Result<Self, String> {
        let scene = rt::RigidScene::new().map_err(|e| e.to_string())?;
        let mut world = RigidWorld::from_scene(scene).map_err(|e| e.to_string())?;
        world.solver.regularized_friction = true;
        world
            .set_sleep_settings(Some(SLEEP))
            .map_err(|e| e.to_string())?;
        Ok(Self::from_world(world, false))
    }

    /// Explicitly construct a GPU `RigidWorld` sharing immutable programs via `engine`.
    /// Never falls back implicitly to CPU on GPU rejection.
    pub fn new_gpu(engine: Arc<molla_compute::Engine>) -> Result<Self, String> {
        Self::new_gpu_with_capacity(engine, gpu_contact_capacity_from_env())
    }

    /// Explicitly construct a GPU `RigidWorld` with custom broad-phase / island capacities.
    /// Uses `FeatherstoneExecution::FlatScratch` (`featherstone_wide.wgsl`) for fast <1s
    /// pipeline compilation and 1–64 joint articulation support.
    pub fn new_gpu_with_capacity(
        engine: Arc<molla_compute::Engine>,
        capacity: molla_solvers::rigid_world::GpuContactCapacity,
    ) -> Result<Self, String> {
        let scene = rt::RigidScene::new().map_err(|e| e.to_string())?;
        let mut world = RigidWorld::from_scene_gpu_with_machine_options(
            scene,
            engine,
            capacity,
            molla_solvers::kernels::FeatherstoneRounding::Storage,
            molla_solvers::kernels::FeatherstoneExecution::FlatScratch,
        )
        .map_err(|e| e.to_string())?;
        world
            .set_sleep_settings(Some(SLEEP))
            .map_err(|e| e.to_string())?;
        Ok(Self::from_world(world, true))
    }

    /// Construct a GPU `RigidWorld` on a shared independent `molla_compute::Engine` so the
    /// physics thread never contends with the renderer's swapchain queue and reuses compiled
    /// pipelines across scene reloads.
    pub fn new_gpu_default() -> Result<Self, String> {
        Self::new_gpu(shared_gpu_engine()?)
    }

    /// Construct the physics backend selected by `GEARBOX_PHYSICS_BACKEND` (`auto` | `gpu` | `cpu`,
    /// defaulting to GPU via `auto`) and optional `GEARBOX_CONTACT_IMPACTS` /
    /// `GEARBOX_MOMENTUM_TRANSPORT` solver mode flags.
    pub fn from_env() -> Self {
        let backend = match PhysicsBackendMode::from_env() {
            PhysicsBackendMode::Cpu => Self::default(),
            PhysicsBackendMode::Gpu => Self::new_gpu_default()
                .expect("GEARBOX_PHYSICS_BACKEND=gpu requested but GPU Molla backend failed to initialize"),
            PhysicsBackendMode::Auto => match Self::new_gpu_default() {
                Ok(gpu) => gpu,
                Err(error) => {
                    bevy::log::warn!(
                        "gearbox-physics: GEARBOX_PHYSICS_BACKEND=auto GPU init failed ({error}); falling back to CPU"
                    );
                    Self::default()
                }
            },
        };
        let impacts = env_flag("GEARBOX_CONTACT_IMPACTS");
        let momentum = env_flag("GEARBOX_MOMENTUM_TRANSPORT");
        if impacts.is_some() || momentum.is_some() {
            let mut world = backend.shared.world();
            if let Some(enabled) = impacts {
                world.solver.contact_impacts = enabled;
            }
            if let Some(enabled) = momentum {
                world.solver.momentum_transport = enabled;
            }
        }
        backend
    }

    pub fn is_gpu(&self) -> bool {
        self.gpu
    }

    /// Configure contact impact arrest and momentum transport on the underlying solver.
    pub fn set_solver_modes(&mut self, contact_impacts: bool, momentum_transport: bool) {
        let mut world = self.shared.world();
        world.solver.contact_impacts = contact_impacts;
        world.solver.momentum_transport = momentum_transport;
    }

    /// The runtime collider `desc` describes, or `None` for a shape that
    /// cannot be built or a parent body that is gone.
    fn molla_collider(&self, desc: ColliderDesc) -> Option<rt::ColliderDesc> {
        let mut collider = rt::ColliderDesc::new(convert::geometry(desc.shape).ok()?);
        collider.parent = match desc.parent {
            Some(id) => Some(self.bodies.get(&id)?.handle),
            None => None,
        };
        collider.pose = convert::transform(desc.pose);
        collider.friction = desc.friction.unwrap_or(0.5);
        collider.contact_material.friction = desc
            .friction_coefficients
            .map(convert::friction_coefficients);
        collider.restitution = desc.restitution.unwrap_or(0.0);
        collider.mass = sim::ColliderMass::Density(desc.density.unwrap_or(1.0));
        collider.contact_material.friction_combine =
            convert::combine(desc.friction_combine.unwrap_or(CombineRule::Average));
        let groups = desc.groups.unwrap_or(CollisionGroups::ALL);
        collider.memberships = groups.memberships;
        collider.filter = groups.filter;
        collider.user_tag = desc.entity.map_or(0, Entity::to_bits);
        collider.enabled = desc.enabled;
        Some(collider)
    }

    /// Takes a runtime collider into the backend's table under a new id.
    fn adopt_collider(&mut self, handle: rt::ColliderHandle, entity: Option<Entity>) -> ColliderId {
        let id = ColliderId(handle.to_bits());
        self.colliders.insert(id, ColliderAccess { shared: self.shared.clone(), handle, entity });
        id
    }
}

impl PhysicsBackend for MollaBackend {
    fn configure_track(&mut self, desc: TrackForceDesc) -> Result<(), String> {
        self.configure_track_force(desc)
    }

    fn set_track_speed(&mut self, sprocket: BodyId, speed: f64) -> Result<(), String> {
        let handle = self.bodies.get(&sprocket).ok_or("unknown track sprocket")?.handle;
        self.shared.world().tracks.set_speed(handle, speed).map_err(|e| e.to_string())
    }

    fn track_output(&self, sprocket: BodyId) -> Option<TrackForceOutput> {
        let handle = self.bodies.get(&sprocket)?.handle;
        let world = self.shared.world();
        let s = world.tracks.sample(&world.scene, handle)?;
        Some(TrackForceOutput {
            angular_velocity: s.angular_velocity, travel: s.travel, motor_torque: s.motor_torque,
            longitudinal_force: s.longitudinal_force, normal_load: s.normal_load, contacts: s.contacts,
        })
    }

    fn remove_track(&mut self, sprocket: BodyId) {
        if let Some(body) = self.bodies.get(&sprocket) {
            self.shared.world().tracks.remove(body.handle);
        }
    }

    fn insert_motor(&mut self, joint: JointId, limits: DeviceLimits, max_force: f64) -> Result<(), String> {
        self.device_insert_motor(joint, limits, max_force)
    }
    fn remove_motor(&mut self, joint: JointId) {
        self.device_remove_motor(joint);
    }
    fn has_motor(&self, joint: JointId) -> bool {
        self.device_has_motor(joint)
    }
    fn command_motor(&mut self, joint: JointId, command: DeviceCommand) -> Result<(), String> {
        self.device_command_motor(joint, command)
    }
    fn configure_motor(&mut self, joint: JointId, setting: DeviceSetting) -> Result<(), String> {
        self.device_configure_motor(joint, setting)
    }
    fn set_joint_brake(&mut self, joint: JointId, damping: f64) -> Result<(), String> {
        self.device_set_brake(joint, damping)
    }
    fn motor_output(&self, joint: JointId) -> Option<MotorOutput> {
        self.device_motor_output(joint)
    }
    fn insert_propeller(&mut self, desc: PropellerDesc) -> Result<DeviceId, String> {
        self.device_insert_propeller(desc)
    }
    fn set_propeller_speed(&mut self, id: DeviceId, omega: f64) -> Result<(), String> {
        self.device_set_propeller_speed(id, omega)
    }
    fn propeller_output(&self, id: DeviceId) -> Option<PropellerOutput> {
        self.device_propeller_output(id)
    }
    fn insert_belt(&mut self, desc: BeltDesc) -> Result<DeviceId, String> {
        self.device_insert_belt(desc)
    }
    fn command_belt(&mut self, id: DeviceId, command: DeviceCommand) -> Result<(), String> {
        self.device_command_belt(id, command)
    }
    fn configure_belt(&mut self, id: DeviceId, setting: DeviceSetting) -> Result<(), String> {
        self.device_configure_belt(id, setting)
    }
    fn belt_output(&self, id: DeviceId) -> Option<BeltOutput> {
        self.device_belt_output(id)
    }
    fn insert_connector(&mut self, desc: ConnectorDesc) -> Result<DeviceId, String> {
        self.device_insert_connector(desc)
    }
    fn lock_connector(&mut self, id: DeviceId, lock: bool) -> Result<(), String> {
        self.device_lock_connector(id, lock)
    }
    fn connector_output(&self, id: DeviceId) -> Option<ConnectorOutput> {
        self.device_connector_output(id)
    }
    fn insert_copter(&mut self, desc: CopterDesc) -> Result<DeviceId, String> {
        self.device_insert_copter(desc)
    }
    fn command_copter(&mut self, id: DeviceId, command: CopterCommand) -> Result<(), String> {
        self.device_command_copter(id, command)
    }
    fn copter_output(&self, id: DeviceId) -> Option<CopterOutput> {
        self.device_copter_output(id)
    }
    fn insert_drag(&mut self, desc: DragDesc) -> Result<DeviceId, String> {
        self.device_insert_drag(desc)
    }
    fn drag_output(&self, id: DeviceId) -> Option<DragOutput> {
        self.device_drag_output(id)
    }
    fn set_wind(&mut self, wind: DVec3) {
        self.device_set_wind(wind);
    }
    fn set_body_wind(&mut self, body: BodyId, wind: Option<DVec3>) {
        self.device_set_body_wind(body, wind);
    }
    fn insert_thruster(&mut self, desc: ThrusterDesc) -> Result<DeviceId, String> {
        self.device_insert_thruster(desc)
    }
    fn set_thruster_throttle(&mut self, id: DeviceId, throttle: f64) -> Result<(), String> {
        self.device_set_thruster_throttle(id, throttle)
    }
    fn fire_thruster_pulse(&mut self, id: DeviceId, throttle: f64, duration: f64) -> Result<(), String> {
        self.device_fire_thruster_pulse(id, throttle, duration)
    }
    fn thruster_output(&self, id: DeviceId) -> Option<ThrusterOutput> {
        self.device_thruster_output(id)
    }
    fn insert_reaction_wheel(&mut self, desc: ReactionWheelDesc) -> Result<DeviceId, String> {
        self.device_insert_reaction_wheel(desc)
    }
    fn command_reaction_wheel(&mut self, id: DeviceId, command: ReactionWheelCommand) -> Result<(), String> {
        self.device_command_reaction_wheel(id, command)
    }
    fn reaction_wheel_output(&self, id: DeviceId) -> Option<ReactionWheelOutput> {
        self.device_reaction_wheel_output(id)
    }
    fn insert_spacecraft(&mut self, desc: SpacecraftDesc) -> Result<DeviceId, String> {
        self.device_insert_spacecraft(desc)
    }
    fn command_spacecraft(&mut self, id: DeviceId, command: SpacecraftCommand) -> Result<(), String> {
        self.device_command_spacecraft(id, command)
    }
    fn spacecraft_output(&self, id: DeviceId) -> Option<SpacecraftOutput> {
        self.device_spacecraft_output(id)
    }
    fn set_orbital_field(&mut self, field: OrbitalFieldDesc) -> Result<(), String> {
        self.device_set_orbital_field(field)
    }
    fn orbital_output(&self, body: BodyId) -> Option<OrbitalOutput> {
        self.device_orbital_output(body)
    }
    fn remove_device(&mut self, id: DeviceId) {
        self.device_remove(id);
    }

    fn configure_wheel(&mut self, desc: WheelForceDesc) -> Result<(), String> {
        self.configure_wheel_force(desc)
    }

    fn register_wheel_ground(
        &mut self,
        collider: ColliderId,
        friction: Option<TerrainFrictionGrid>,
    ) -> Result<(), String> {
        let handle = self
            .colliders
            .get(&collider)
            .ok_or("unknown tyre terrain")?
            .handle;
        let mut world = self.shared.world();
        let RigidWorld { scene, wheels, .. } = &mut *world;
        wheels
            .register_ground(
                scene,
                handle,
                friction.map(|grid| molla_solvers::wheel_forces::FrictionGrid {
                    origin: grid.origin,
                    cell_size: grid.cell_size,
                    cols: grid.cols,
                    rows: grid.rows,
                    values: grid.values,
                }),
            )
            .map_err(|error| error.to_string())
    }

    fn wheel_output(&self, body: BodyId) -> Option<WheelForceOutput> {
        self.wheel_force_output(body)
    }

    fn set_wheel_pressures(&mut self, targets: &[(BodyId, f64)]) -> Result<(), String> {
        let targets: Result<Vec<_>, _> = targets
            .iter()
            .map(|&(body, pressure)| {
                self.bodies
                    .get(&body)
                    .map(|body| (body.handle, pressure))
                    .ok_or_else(|| "unknown tyre body".to_string())
            })
            .collect();
        let mut world = self.shared.world();
        let RigidWorld { scene, wheels, .. } = &mut *world;
        wheels
            .set_pressures(scene, &targets?)
            .map_err(|e| e.to_string())
    }

    fn wheel_drive_sign(&self, joint: JointId) -> f64 {
        self.wheels
            .values()
            .find(|(id, _)| *id == joint)
            .map_or(1.0, |(_, sign)| *sign)
    }

    fn set_body_poses(
        &mut self,
        poses: &[(BodyId, Pose)],
        reset_velocity: bool,
    ) -> Result<(), String> {
        let poses: Result<Vec<_>, _> = poses
            .iter()
            .map(|&(id, pose)| {
                self.bodies
                    .get(&id)
                    .map(|body| (body.handle, convert::transform(pose)))
                    .ok_or_else(|| "unknown body in pose batch".to_string())
            })
            .collect();
        self.shared
            .world()
            .scene
            .set_body_poses(&poses?, reset_velocity)
            .map_err(|e| e.to_string())
    }
    fn name(&self) -> &'static str {
        if self.gpu { "molla-gpu" } else { "molla" }
    }
    fn with_molla_scene(&self, f: &mut dyn FnMut(&rt::RigidScene)) {
        f(&self.shared.world().scene);
    }
    fn with_molla_world_mut(&mut self, f: &mut dyn FnMut(&mut RigidWorld)) {
        f(&mut self.shared.world());
    }
    fn molla_body_handle(&self, body: BodyId) -> Option<rt::BodyHandle> {
        self.bodies.get(&body).map(|body| body.handle)
    }
    fn gravity(&self) -> DVec3 {
        self.shared.world().scene.gravity()
    }
    fn set_gravity(&mut self, gravity: DVec3) {
        apply(self.shared.world().scene.set_gravity(gravity));
    }
    fn settings(&self) -> SolverSettings {
        self.settings
    }
    fn set_settings(&mut self, settings: SolverSettings) {
        if !settings.dt.is_finite() || settings.dt <= 0.0 {
            bevy::log::error!("molla: invalid solver dt");
            return;
        }
        self.shared.world().solver.substeps = settings.internal_iterations.clamp(1, 64) * 2;
        self.settings = settings;
    }
    fn step(&mut self, excluded: PairExcluded<'_>) -> Result<(), String> {
        self.wheel_step_dt = self.settings.dt;
        *self.contacts.get_mut().unwrap_or_else(PoisonError::into_inner) = None;
        let result = if self.gpu {
            // GPU rigid runtime uses scene collision permissions rather than host filter callbacks.
            self.shared.world().step(self.settings.dt)
        } else {
            self.shared.world().step_filtered(self.settings.dt, |a, b| {
                a.zip(b)
                    .is_some_and(|(a, b)| excluded(BodyId(a.to_bits()), BodyId(b.to_bits())))
            })
        };
        if let Err(error) = result {
            let msg = error.to_string();
            bevy::log::error!("molla: step rejected: {msg}");
            return Err(msg);
        }
        if !self.breakable.is_empty() {
            let world = self.shared.world();
            let joints = &self.joints;
            self.breakable.retain(|id| {
                let broken = joints.get(id).is_some_and(|j| world.scene.joint_broken(j.handle).unwrap_or(false));
                if broken {
                    bevy::log::warn!("molla: joint {id:?} broke past its break limits");
                }
                !broken
            });
        }
        Ok(())
    }
    fn set_body_pair_excluded(&mut self, a: BodyId, b: BodyId, excluded: bool) -> Result<(), String> {
        let a = self.bodies.get(&a).ok_or("unknown body handle")?.handle;
        let b = self.bodies.get(&b).ok_or("unknown body handle")?.handle;
        self.shared
            .world()
            .scene
            .set_body_pair_excluded(a, b, excluded)
            .map_err(|e| e.to_string())
    }
    fn set_collider_pair_excluded(
        &mut self,
        a: ColliderId,
        b: ColliderId,
        excluded: bool,
    ) -> Result<(), String> {
        let a = self.colliders.get(&a).ok_or("unknown collider handle")?.handle;
        let b = self.colliders.get(&b).ok_or("unknown collider handle")?.handle;
        self.shared
            .world()
            .scene
            .set_collider_pair_excluded(a, b, excluded)
            .map_err(|e| e.to_string())
    }
    fn set_reaction_readout(&mut self, enabled: bool) -> Result<(), String> {
        self.shared
            .world()
            .set_reaction_readout(enabled)
            .map_err(|e| e.to_string())
    }
    fn joint_reaction(&self, id: JointId) -> Option<JointReaction> {
        let handle = self.joints.get(&id)?.handle;
        let world = self.shared.world();
        world.joint_reaction(handle).map(convert::reaction_back)
    }
    fn joint_reaction_samples(&self) -> Option<Vec<JointReactionSample>> {
        let world = self.shared.world();
        world
            .joint_reaction_samples()
            .map(|samples| samples.iter().map(convert::reaction_sample_back).collect())
    }
    fn distance_reading(&self, id: JointId) -> Option<DistanceReading> {
        let handle = self.joints.get(&id)?.handle;
        let world = self.shared.world();
        world.distance_reading(handle).map(convert::distance_reading_back)
    }
    fn cone_reading(&self, id: JointId) -> Option<ConeReading> {
        let handle = self.joints.get(&id)?.handle;
        let world = self.shared.world();
        world.cone_reading(handle).map(convert::cone_reading_back)
    }
    fn joint_break_events(&self) -> Vec<JointBreakEvent> {
        let world = self.shared.world();
        world
            .joint_break_events()
            .iter()
            .map(convert::break_event_back)
            .collect()
    }
    fn drain_joint_break_events(&mut self) -> Vec<JointBreakEvent> {
        let mut world = self.shared.world();
        world
            .drain_joint_break_events()
            .iter()
            .map(convert::break_event_back)
            .collect()
    }
    fn insert_body(&mut self, desc: BodyDesc) -> BodyId {
        let entity = desc.entity;
        let sleeping = desc.sleeping;
        let mut body = rt::BodyDesc {
            kind: convert::body_kind(desc.kind),
            velocity: SpatialVector::new(desc.linvel, desc.angvel),
            linear_damping: desc.linear_damping,
            angular_damping: desc.angular_damping,
            additional_mass: Some(
                desc.additional_mass
                    .map(convert::mass)
                    .unwrap_or(sim::MassProperties::ZERO),
            ),
            user_tag: entity.map_or(0, Entity::to_bits),
            ..Default::default()
        };
        body.params.pose = convert::transform(desc.pose);
        let handle = self
            .shared
            .world()
            .scene
            .insert_body(body)
            .expect("invalid Molla body description");
        if sleeping {
            apply(self.shared.world().sleep_body(handle));
        }
        let id = BodyId(handle.to_bits());
        self.bodies.insert(
            id,
            BodyAccess {
                shared: self.shared.clone(),
                handle,
                entity,
            },
        );
        id
    }
    fn quarantined_bodies(&self) -> Vec<BodyId> {
        self.shared
            .world()
            .quarantined_bodies()
            .iter()
            .map(|body| BodyId(body.to_bits()))
            .collect()
    }
    fn remove_body(&mut self, id: BodyId) {
        if let Some(body) = self.bodies.get(&id) {
            let mut world = self.shared.world();
            if let Err(error) = world.scene.remove_body(body.handle) {
                apply(Err(error));
                return;
            }
            self.wheels.retain(|wheel, (joint, _)| {
                let handle = self.bodies[wheel].handle;
                let live = world.scene.body(handle).is_some()
                    && self.joints.get(joint).is_some_and(|j| world.scene.joint(j.handle).is_some());
                if !live { world.wheels.remove(handle); }
                live
            });
            self.bodies.remove(&id);
            self.colliders
                .retain(|_, c| world.scene.collider(c.handle).is_some());
            self.joints
                .retain(|_, j| world.scene.joint(j.handle).is_some());
        }
    }
    fn body(&self, id: BodyId) -> Option<&dyn Body> {
        self.bodies.get(&id).map(|b| b as &dyn Body)
    }
    fn body_mut(&mut self, id: BodyId) -> Option<&mut dyn BodyMut> {
        self.bodies.get_mut(&id).map(|b| b as &mut dyn BodyMut)
    }
    fn bodies(&self) -> Vec<BodyId> {
        self.bodies.keys().copied().collect()
    }
    fn recompute_mass(&mut self, id: BodyId) {
        if let Some(body) = self.bodies.get(&id) {
            apply(self.shared.world().recompute_body_mass(body.handle));
        }
    }
    fn sync_collider_positions(&mut self) {}
    fn insert_collider(&mut self, desc: ColliderDesc) -> Option<ColliderId> {
        let entity = desc.entity;
        let collider = self.molla_collider(desc)?;
        let parent = collider.parent;
        let mut world = self.shared.world();
        let handle = world.scene.insert_collider(collider).ok()?;
        if let Some(parent) = parent {
            apply(world.recompute_body_mass(parent));
        }
        drop(world);
        Some(self.adopt_collider(handle, entity))
    }
    fn edit_colliders(&mut self, descs: Vec<ColliderDesc>, gone: &[ColliderId]) -> Vec<Option<ColliderId>> {
        let mut out = vec![None; descs.len()];
        let (mut slots, mut built) = (Vec::new(), Vec::new());
        for (slot, desc) in descs.iter().enumerate() {
            if let Some(collider) = self.molla_collider(desc.clone()) {
                slots.push((slot, desc.entity));
                built.push(collider);
            }
        }
        let handles: Vec<_> = gone.iter().filter_map(|id| self.colliders.get(id).map(|c| c.handle)).collect();
        let mut world = self.shared.world();
        let mut parents: Vec<_> = handles
            .iter()
            .filter_map(|&h| world.scene.collider(h).and_then(|c| c.parent))
            .chain(built.iter().filter_map(|c| c.parent))
            .collect();
        parents.sort_unstable();
        parents.dedup();
        let made = match world.scene.edit_colliders(built, &handles) {
            Ok(made) => made,
            // A change the runtime refuses fails alone, as one at a time.
            Err(_) => {
                drop(world);
                for &id in gone {
                    self.remove_collider(id, false);
                }
                return descs.into_iter().map(|desc| self.insert_collider(desc)).collect();
            }
        };
        for parent in parents {
            if world.scene.body(parent).is_some() {
                apply(world.recompute_body_mass(parent));
            }
        }
        drop(world);
        for id in gone {
            self.colliders.remove(id);
        }
        for ((slot, entity), handle) in slots.into_iter().zip(made) {
            out[slot] = Some(self.adopt_collider(handle, entity));
        }
        out
    }
    fn remove_collider(&mut self, id: ColliderId, _wake: bool) {
        if let Some(collider) = self.colliders.get(&id) {
            let mut world = self.shared.world();
            let parent = world.scene.collider(collider.handle).and_then(|c| c.parent);
            if let Err(error) = world.scene.remove_collider(collider.handle) {
                apply(Err(error));
                return;
            }
            self.colliders.remove(&id);
            if let Some(parent) = parent {
                apply(world.recompute_body_mass(parent));
            }
        }
    }
    fn collider(&self, id: ColliderId) -> Option<&dyn Collider> {
        self.colliders.get(&id).map(|c| c as &dyn Collider)
    }
    fn collider_mut(&mut self, id: ColliderId) -> Option<&mut dyn ColliderMut> {
        self.colliders
            .get_mut(&id)
            .map(|c| c as &mut dyn ColliderMut)
    }
    fn colliders(&self) -> Vec<ColliderId> {
        self.colliders.keys().copied().collect()
    }
    fn insert_joint(&mut self, body1: Option<BodyId>, body2: BodyId, desc: JointDesc) -> Result<JointId, String> {
        let parent = match body1 {
            Some(id) => Some(self.bodies.get(&id).ok_or("unknown parent body handle")?.handle),
            None => None,
        };
        let child = self.bodies.get(&body2).ok_or("unknown child body handle")?.handle;
        let (kind, axis) = match desc.kind {
            JointKind::Revolute { axis } => (sim::JointType::Revolute, axis),
            JointKind::Prismatic { axis } => (sim::JointType::Prismatic, axis),
            JointKind::Fixed => (sim::JointType::Fixed, DVec3::X),
            JointKind::Spherical { axis } => (sim::JointType::Ball, axis),
            JointKind::Distance => (sim::JointType::Distance, DVec3::X),
            JointKind::Generic { .. } => (sim::JointType::D6, DVec3::X),
        };
        let handle = {
            let mut world = self.shared.world();
            let runtime = rt::JointDesc {
                parent,
                child,
                kind,
                axis,
                frame_parent: convert::transform(desc.frame1),
                frame_child: convert::transform(desc.frame2),
            };
            // A distance joint is always outside the tree and has no compliance.
            let handle = if desc.loop_closure && desc.kind != JointKind::Distance {
                match desc.softness {
                    Some((natural_frequency, damping_ratio)) => world.scene.insert_loop_joint(
                        runtime,
                        jc::JointSoftness {
                            natural_frequency,
                            damping_ratio,
                        },
                    ),
                    None => world.scene.insert_rigid_loop_joint(runtime),
                }
            } else {
                world.scene.insert_joint(runtime)
            }
            .map_err(|e| e.to_string())?;

            let configure = (|| -> molla_core::Result<()> {
                if let JointKind::Generic { locked } = desc.kind {
                    world
                        .scene
                        .set_joint_locked_axes(handle, jc::JointAxes(locked.0))?;
                }
                world.scene.set_joint_settings(
                    handle,
                    rt::JointSettings {
                        enabled: true,
                        contacts_enabled: desc.contacts_enabled,
                    },
                )?;
                if let Some(cone) = desc.cone_limits {
                    world.scene.set_cone_limits(handle, convert::cone_limits(cone))?;
                }
                if let Some(distance) = desc.distance_limits {
                    world
                        .scene
                        .set_distance_limits(handle, convert::distance_limits(distance))?;
                }
                if let Some(breaks) = desc.break_limits {
                    world
                        .scene
                        .set_joint_break_limits(handle, convert::break_limits(breaks))?;
                }
                for (axis, limits) in &desc.limits {
                    world
                        .scene
                        .set_joint_limits(handle, convert::axis(*axis), Some(*limits))?;
                }
                for motor in &desc.motors {
                    let axis = convert::axis(motor.axis);
                    let mut m = world
                        .scene
                        .joint_axis_settings(handle, axis)?
                        .motor
                        .unwrap_or(jc::JointMotor {
                            model: jc::MotorModel::Acceleration,
                            ..Default::default()
                        });
                    if let Some(model) = motor.model {
                        m.model = match model {
                            MotorModel::Force => jc::MotorModel::Force,
                            MotorModel::Acceleration => jc::MotorModel::Acceleration,
                        };
                    }
                    if let Some(target) = motor.target {
                        match target {
                            MotorTarget::Position {
                                target,
                                stiffness,
                                damping,
                            } => {
                                m.mode = sim::JointTargetMode::Position;
                                m.target_position = target;
                                m.target_velocity = 0.0;
                                m.stiffness = stiffness;
                                m.damping = damping;
                            }
                            MotorTarget::Velocity { target, damping } => {
                                m.mode = sim::JointTargetMode::Velocity;
                                m.target_velocity = target;
                                m.stiffness = 0.0;
                                m.damping = damping;
                            }
                        }
                    }
                    if let Some(max_force) = motor.max_force {
                        m.max_force = max_force;
                    }
                    world.scene.set_joint_motor_with_wake(handle, axis, m, true)?;
                }
                if !desc.loop_closure
                    && let Some((natural_frequency, damping_ratio)) = desc.softness
                {
                    world.scene.set_joint_softness(
                        handle,
                        Some(jc::JointSoftness {
                            natural_frequency,
                            damping_ratio,
                        }),
                    )?;
                }
                Ok(())
            })();

            if let Err(error) = configure {
                let _ = world.scene.remove_joint(handle);
                return Err(error.to_string());
            }
            handle
        };
        if desc
            .break_limits
            .is_some_and(|b| b.force.is_some() || b.torque.is_some())
        {
            self.breakable.insert(JointId(handle.to_bits()));
        }
        let id = JointId(handle.to_bits());
        let joint = JointAccess {
            shared: self.shared.clone(),
            handle,
            bodies: (body1, body2),
            wake_on_change: true,
            last_error: None,
        };
        self.joints.insert(id, joint);
        Ok(id)
    }
    fn remove_joint(&mut self, id: JointId) {
        if let Some(joint) = self.joints.get(&id) {
            let mut world = self.shared.world();
            if let Err(error) = world.scene.remove_joint(joint.handle) {
                apply(Err(error));
                return;
            }
            self.joints.remove(&id);
            self.breakable.remove(&id);
            self.wheels.retain(|body, (joint, _)| {
                if *joint == id { world.wheels.remove(self.bodies[body].handle); }
                *joint != id
            });
        }
    }
    fn joint(&self, id: JointId) -> Option<&dyn Joint> {
        self.joints.get(&id).map(|j| j as &dyn Joint)
    }
    fn joint_mut(&mut self, id: JointId, wake: bool) -> Option<&mut dyn JointMut> {
        self.joints.get_mut(&id).map(|joint| {
            joint.wake_on_change = wake;
            joint as &mut dyn JointMut
        })
    }
    fn joint_bodies(&self, id: JointId) -> Option<(Option<BodyId>, BodyId)> {
        self.joints.get(&id).map(|j| j.bodies)
    }
    fn joints_between(&self, a: BodyId, b: BodyId) -> Vec<JointId> {
        self.joints
            .iter()
            .filter(|(_, j)| j.bodies == (Some(a), b) || j.bodies == (Some(b), a))
            .map(|(&id, _)| id)
            .collect()
    }
    fn joints(&self) -> Vec<JointId> {
        self.joints.keys().copied().collect()
    }
    fn joint_is_reduced(&self, id: JointId) -> bool {
        self.joints.contains_key(&id)
    }
    fn cast_ray_filtered(
        &self,
        origin: DVec3,
        direction: DVec3,
        max_distance: f64,
        include: &dyn Fn(ColliderId) -> bool,
    ) -> Option<(ColliderId, f64)> {
        self.shared
            .world()
            .cast_ray_filtered(origin, direction, max_distance, |h| include(ColliderId(h.to_bits())))
            .ok()
            .flatten()
            .map(|h| (ColliderId(h.collider.to_bits()), h.distance))
    }
    fn contacts_with(&self, collider: ColliderId) -> Vec<ContactManifold> {
        self.manifolds()
            .iter()
            .filter(|c| c.collider1 == collider || c.collider2 == collider)
            .cloned()
            .collect()
    }
    fn contacts(&self) -> Vec<ContactManifold> {
        self.manifolds().as_ref().clone()
    }
}

impl MollaBackend {
    /// The world's contacts, read from molla once per scene and step.
    fn manifolds(&self) -> Arc<Vec<ContactManifold>> {
        let world = self.shared.world();
        let (scene, steps) = (world.scene.stamp(), world.completed_steps());
        let mut cache = self.contacts.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(cached) = cache.as_ref()
            && cached.scene == scene
            && cached.steps == steps
        {
            return cached.manifolds.clone();
        }
        let manifolds: Arc<Vec<_>> = Arc::new(
            world
                .contact_pairs()
                .into_iter()
                .flat_map(|pair| {
                    let collider1 = ColliderId(pair.colliders[0].to_bits());
                    let collider2 = ColliderId(pair.colliders[1].to_bits());
                    pair.points.into_iter().map(move |p| ContactManifold {
                        collider1,
                        collider2,
                        normal: p.normal,
                        active: p.acted,
                        points: vec![ContactPoint {
                            impulse: p.normal_impulse,
                            friction: if p.acted { p.friction } else { 0.0 },
                            solved: p.acted,
                            point: p.point,
                            dist: -p.penetration,
                        }],
                    })
                })
                .collect(),
        );
        *cache = Some(ContactCache { scene, steps, manifolds: manifolds.clone() });
        manifolds
    }
}
