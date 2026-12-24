//! Interactive Spatial Tendon Wrapping & Fixed-Tendon Finger Demo.
//!
//! Left rig: 2-DOF cable-driven arm driven by a `SpatialTendon` routed through named `Site`s
//! with analytical cylinder and sphere pulley wrapping (Garner & Pandy 2000; Delp et al. 2007),
//! rendering live 3D wrapped cable arcs via Bevy gizmos.
//! Right rig: 3-DOF articulated finger coupled by a `FixedTendon` (Tsai 1999) with length limits
//! solved by `ConvexConstraintSolver` and driven by a filtered `GeneralActuator` (Zajac 1989).
//!
//! Run:
//!   cargo run --release -p molla-arm-demos --bin tendon_pulley_demo

mod common;

use bevy::prelude::*;
use molla_actuators::{ActuatorDynamics, GeneralActuator, GeneralActuatorBank};
use molla_core::{BodyId, SiteId, WorldId};
use molla_math::{Mat3, Quat as MQuat, Real, Transform as MTransform, Vec3 as MVec3};
use molla_sim::{
    BodyParams, Contacts, Control, FixedTendon, Keyframe, Model, ModelBuilder, SpatialTendon,
    State, TendonWaypoint,
};
use molla_solvers::{
    ConvexConstraintSolver, ConvexSolverConfig, Solver, apply_tendon_forces_cpu,
};

const SIM_DT: Real = 1.0 / 120.0;

#[derive(Copy, Clone, Eq, PartialEq)]
enum DriveMode {
    SineWave,
    TightPull,
    Relaxed,
}

struct TendonLabSim {
    model: Model,
    state_a: State,
    state_b: State,
    control: Control,
    contacts: Contacts,
    solver: ConvexConstraintSolver,
    actuators: GeneralActuatorBank,
    arm_links: [BodyId; 2],
    finger_links: [BodyId; 3],
    anchor_site: SiteId,
    cyl_site: SiteId,
    mid_site: SiteId,
    sph_site: SiteId,
    tip_site: SiteId,
    cyl_radius: Real,
    sph_radius: Real,
    mode: DriveMode,
    pulley_2x: bool,
    filter_lag: bool,
    paused: bool,
    time_s: f64,
    accumulator: f64,
    spatial_len: Real,
    fixed_len: Real,
}

impl TendonLabSim {
    fn new() -> Self {
        let mut b = ModelBuilder::new();
        b.set_world_gravity(WorldId(0), MVec3::new(0.0, 0.0, -9.81));

        // Left rig (x = -0.55): 2-DOF planar arm driven by a spatial tendon wrapping cylinder + sphere.
        b.begin_articulation();
        let l1 = b.add_body(
            BodyParams::new()
                .with_world(WorldId(0))
                .with_mass(0.6)
                .with_com(MVec3::new(0.20, 0.0, 0.0))
                .with_inertia(Mat3::from_diagonal(MVec3::splat(0.012))),
        );
        let j_a1 = b
            .add_joint_revolute(
                BodyId::NONE,
                l1,
                MTransform::from_translation(MVec3::new(-0.55, 0.0, 0.65)),
                MTransform::IDENTITY,
                MVec3::Y,
            )
            .unwrap();
        b.set_joint_friction(j_a1, &[0.15]).unwrap();
        b.set_joint_limits(j_a1, &[-1.2], &[1.2]).unwrap();

        let l2 = b.add_body(
            BodyParams::new()
                .with_world(WorldId(0))
                .with_mass(0.45)
                .with_com(MVec3::new(0.18, 0.0, 0.0))
                .with_inertia(Mat3::from_diagonal(MVec3::splat(0.008))),
        );
        let j_a2 = b
            .add_joint_revolute(
                l1,
                l2,
                MTransform::from_translation(MVec3::new(0.42, 0.0, 0.0)),
                MTransform::IDENTITY,
                MVec3::Y,
            )
            .unwrap();
        b.set_joint_friction(j_a2, &[0.12]).unwrap();
        b.set_joint_limits(j_a2, &[-1.3], &[1.3]).unwrap();

        let anchor_site = b
            .add_site(
                "anchor",
                BodyId::NONE,
                MTransform::from_translation(MVec3::new(-0.88, 0.0, 0.85)),
            )
            .unwrap();
        // Cylinder pulley aligned with world Y (rotate local Z -> +Y by -90 deg around X).
        let cyl_site = b
            .add_site(
                "cyl_pulley",
                BodyId::NONE,
                MTransform::new(
                    MVec3::new(-0.55, 0.0, 0.78),
                    MQuat::from_axis_angle(MVec3::X, -std::f64::consts::FRAC_PI_2),
                ),
            )
            .unwrap();
        let mid_site = b
            .add_site(
                "mid_via",
                l1,
                MTransform::from_translation(MVec3::new(0.24, 0.0, 0.065)),
            )
            .unwrap();
        let sph_site = b
            .add_site(
                "sph_wrap",
                l1,
                MTransform::from_translation(MVec3::new(0.42, 0.0, 0.02)),
            )
            .unwrap();
        let tip_site = b
            .add_site(
                "arm_tip",
                l2,
                MTransform::from_translation(MVec3::new(0.32, 0.0, 0.05)),
            )
            .unwrap();

        let cyl_radius = 0.085;
        let sph_radius = 0.065;
        b.add_spatial_tendon(
            SpatialTendon::new(
                "arm_cable",
                vec![
                    TendonWaypoint::Site(anchor_site),
                    TendonWaypoint::WrapCylinder {
                        center_site: cyl_site,
                        radius: cyl_radius,
                        side_site: None,
                    },
                    TendonWaypoint::Site(mid_site),
                    TendonWaypoint::WrapSphere {
                        center_site: sph_site,
                        radius: sph_radius,
                        side_site: None,
                    },
                    TendonWaypoint::Site(tip_site),
                ],
                WorldId(0),
            )
            .with_spring(0.82, 45.0, 3.0),
        )
        .unwrap();

        // Right rig (x = +0.55): 3-link coupled finger with FixedTendon + GeneralActuator.
        b.begin_articulation();
        let mut f_bodies = [BodyId::NONE; 3];
        let mut f_joints = [molla_core::JointId::NONE; 3];
        let mut parent = BodyId::NONE;
        for i in 0..3 {
            let len = 0.24 - 0.03 * i as Real;
            let body = b.add_body(
                BodyParams::new()
                    .with_world(WorldId(0))
                    .with_mass(0.18 - 0.03 * i as Real)
                    .with_com(MVec3::new(0.0, 0.0, 0.5 * len))
                    .with_inertia(Mat3::from_diagonal(MVec3::splat(0.0015))),
            );
            let x_p = if i == 0 {
                MTransform::from_translation(MVec3::new(0.55, 0.0, 0.25))
            } else {
                let prev_len = 0.24 - 0.03 * (i - 1) as Real;
                MTransform::from_translation(MVec3::new(0.0, 0.0, prev_len))
            };
            let j = b
                .add_joint_revolute(parent, body, x_p, MTransform::IDENTITY, MVec3::Y)
                .unwrap();
            b.set_joint_friction(j, &[0.06]).unwrap();
            b.set_joint_armature(j, &[0.004]).unwrap();
            b.set_joint_limits(j, &[-0.25], &[1.35]).unwrap();
            f_bodies[i] = body;
            f_joints[i] = j;
            parent = body;
        }

        b.add_fixed_tendon(
            FixedTendon::new(
                "finger_flexor",
                vec![(f_joints[0], 1.0), (f_joints[1], 0.85), (f_joints[2], 0.65)],
                WorldId(0),
            )
            .with_spring(0.0, 12.0, 1.5)
            .with_limits(-0.3, 2.3),
        )
        .unwrap();

        b.add_keyframe(Keyframe::from_joint_q("rest", vec![0.35, 0.25, 0.0, 0.0, 0.0]))
            .unwrap();

        let model = b.build().unwrap();
        let mut state_a = model.state().unwrap();
        model.apply_keyframe("rest", &mut state_a).unwrap();
        let state_b = state_a.clone_host().unwrap();
        let control = model.control();

        // Filtered GeneralActuator driving the finger's base joint to illustrate Zajac lag.
        let actuators = GeneralActuatorBank::new(vec![GeneralActuator::filtered_position_servo(
            "finger_base_servo",
            f_joints[0],
            14.0,
            1.2,
            0.15,
            25.0,
        )]);

        Self {
            model,
            state_a,
            state_b,
            control,
            contacts: Contacts::with_capacity(0),
            solver: ConvexConstraintSolver::new(ConvexSolverConfig::default()),
            actuators,
            arm_links: [l1, l2],
            finger_links: f_bodies,
            anchor_site,
            cyl_site,
            mid_site,
            sph_site,
            tip_site,
            cyl_radius,
            sph_radius,
            mode: DriveMode::SineWave,
            pulley_2x: false,
            filter_lag: true,
            paused: false,
            time_s: 0.0,
            accumulator: 0.0,
            spatial_len: 0.0,
            fixed_len: 0.0,
        }
    }

    fn reset(&mut self) {
        self.time_s = 0.0;
        self.model.apply_keyframe("rest", &mut self.state_a).unwrap();
        self.actuators.actuators[0].activation = 0.0;
    }

    fn step_physics(&mut self, dt: Real) {
        self.time_s += dt;
        self.actuators.actuators[0].dynamics = if self.filter_lag {
            ActuatorDynamics::FilterExact { tau: 0.15 }
        } else {
            ActuatorDynamics::None
        };

        let (arm_pull, finger_pull, base_target) = match self.mode {
            DriveMode::SineWave => {
                let s = 0.5 - 0.5 * (self.time_s * 1.6).cos();
                (14.0 + 30.0 * s, 18.0 * s, 0.9 * s)
            }
            DriveMode::TightPull => (42.0, 22.0, 1.05),
            DriveMode::Relaxed => (2.0, 0.0, 0.0),
        };
        let eff_arm_pull = if self.pulley_2x { arm_pull * 2.0 } else { arm_pull };

        self.control.joint_force.host_mut().unwrap().fill(0.0);
        // Apply filtered GeneralActuator on finger base + spatial & fixed tendons.
        self.actuators
            .apply(&self.model, &self.state_a, &[base_target], dt, &mut self.control)
            .unwrap();
        let (f_states, s_states) = apply_tendon_forces_cpu(
            &self.model,
            &mut self.state_a,
            &[finger_pull],
            &[eff_arm_pull],
            &mut self.control,
        )
        .unwrap();
        self.fixed_len = f_states[0].length;
        self.spatial_len = s_states[0].length;

        self.solver
            .step(
                &self.model,
                &self.state_a,
                &self.control,
                &self.contacts,
                dt,
                &mut self.state_b,
            )
            .unwrap();
        std::mem::swap(&mut self.state_a, &mut self.state_b);
    }
}

#[derive(Resource)]
struct LabRes {
    sim: TendonLabSim,
    arm_e: [Entity; 2],
    finger_e: [Entity; 3],
    sph_wrap_e: Entity,
    cyl_wrap_e: Entity,
}

#[derive(Resource, Default)]
struct HudTimer(f32);

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    common::spawn_studio(
        &mut commands,
        &mut meshes,
        &mut materials,
        common::OrbitCamera {
            target: Vec3::new(0.0, 0.52, 0.0),
            yaw: 0.15,
            pitch: 0.25,
            distance: 2.1,
            min_dist: 0.6,
            max_dist: 7.0,
        },
        2.6,
    );

    let sim = TendonLabSim::new();

    let mat_dark = materials.add(StandardMaterial {
        base_color: Color::srgb(0.16, 0.19, 0.24),
        metallic: 0.65,
        perceptual_roughness: 0.35,
        ..default()
    });
    let mat_arm = materials.add(StandardMaterial {
        base_color: Color::srgb(0.88, 0.90, 0.94),
        metallic: 0.25,
        perceptual_roughness: 0.30,
        ..default()
    });
    let mat_finger = materials.add(StandardMaterial {
        base_color: Color::srgb(0.24, 0.72, 0.96),
        metallic: 0.30,
        perceptual_roughness: 0.32,
        ..default()
    });
    let mat_steel = materials.add(StandardMaterial {
        base_color: Color::srgb(0.75, 0.78, 0.82),
        metallic: 0.92,
        perceptual_roughness: 0.18,
        ..default()
    });
    let mat_brass = materials.add(StandardMaterial {
        base_color: Color::srgb(0.95, 0.74, 0.22),
        metallic: 0.88,
        perceptual_roughness: 0.22,
        ..default()
    });

    // Left pedestal + anchor post.
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.14, 0.65, 0.14))),
        MeshMaterial3d(mat_dark.clone()),
        Transform::from_xyz(-0.55, 0.325, 0.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.06, 0.85, 0.06))),
        MeshMaterial3d(mat_dark.clone()),
        Transform::from_xyz(-0.88, 0.425, 0.0),
    ));
    // Right finger base pedestal.
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.16, 0.25, 0.16))),
        MeshMaterial3d(mat_dark),
        Transform::from_xyz(0.55, 0.125, 0.0),
    ));

    // Arm links (bar offset along +X in Z-up => +X in Bevy Y-up).
    let mut spawn_bar_x = |len: f32, mat: Handle<StandardMaterial>| -> Entity {
        let root = commands.spawn((Transform::IDENTITY, Visibility::Visible)).id();
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(len, 0.055, 0.055))),
            MeshMaterial3d(mat),
            Transform::from_xyz(0.5 * len, 0.0, 0.0),
            ChildOf(root),
        ));
        root
    };
    let arm_e = [
        spawn_bar_x(0.42, mat_arm.clone()),
        spawn_bar_x(0.36, mat_arm),
    ];

    // Finger links (bar offset along +Z in Z-up => +Y in Bevy Y-up).
    let mut spawn_bar_z = |len: f32, w: f32, mat: Handle<StandardMaterial>| -> Entity {
        let root = commands.spawn((Transform::IDENTITY, Visibility::Visible)).id();
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(w, len, w))),
            MeshMaterial3d(mat),
            Transform::from_xyz(0.0, 0.5 * len, 0.0),
            ChildOf(root),
        ));
        root
    };
    let finger_e = [
        spawn_bar_z(0.24, 0.048, mat_finger.clone()),
        spawn_bar_z(0.21, 0.042, mat_finger.clone()),
        spawn_bar_z(0.18, 0.036, mat_finger),
    ];

    // Cylinder pulley (axis along world Y in Z-up => -Z in Bevy Y-up, so rotate cylinder Y -> Z).
    let cyl_wrap_e = commands
        .spawn((
            Mesh3d(meshes.add(Cylinder::new(sim.cyl_radius as f32, 0.14))),
            MeshMaterial3d(mat_steel),
            Transform::from_translation(common::z_up_to_y_up_vec(MVec3::new(-0.55, 0.0, 0.78)))
                .with_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)),
        ))
        .id();

    let sph_wrap_e = commands
        .spawn((
            Mesh3d(meshes.add(Sphere::new(sim.sph_radius as f32))),
            MeshMaterial3d(mat_brass),
            Transform::IDENTITY,
        ))
        .id();

    commands.init_resource::<HudTimer>();
    commands.insert_resource(LabRes {
        sim,
        arm_e,
        finger_e,
        sph_wrap_e,
        cyl_wrap_e,
    });
}

fn handle_input(keys: Res<ButtonInput<KeyCode>>, mut res: ResMut<LabRes>) {
    if keys.just_pressed(KeyCode::Digit1) {
        res.sim.mode = DriveMode::SineWave;
    }
    if keys.just_pressed(KeyCode::Digit2) {
        res.sim.mode = DriveMode::TightPull;
    }
    if keys.just_pressed(KeyCode::Digit3) {
        res.sim.mode = DriveMode::Relaxed;
    }
    if keys.just_pressed(KeyCode::KeyP) {
        res.sim.pulley_2x = !res.sim.pulley_2x;
    }
    if keys.just_pressed(KeyCode::KeyF) {
        res.sim.filter_lag = !res.sim.filter_lag;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        res.sim.reset();
    }
    if keys.just_pressed(KeyCode::Space) {
        res.sim.paused = !res.sim.paused;
    }
}

/// Draw a 3D wrapped tendon span over a circle of radius `r` in the XZ plane (Z-up) using Bevy gizmos.
fn draw_wrapped_cable_xz(
    gizmos: &mut Gizmos,
    a_zup: MVec3,
    b_zup: MVec3,
    c_zup: MVec3,
    r: Real,
    color: Color,
) {
    let ra = MVec3::new(a_zup.x - c_zup.x, 0.0, a_zup.z - c_zup.z);
    let rb = MVec3::new(b_zup.x - c_zup.x, 0.0, b_zup.z - c_zup.z);
    let da = ra.length();
    let db = rb.length();
    let ab = rb - ra;
    let ab_len = ab.length();
    let t_c = (-ra.dot(ab) / (ab_len * ab_len).max(1e-12)).clamp(0.0, 1.0);
    let closest = ra + ab * t_c;

    if closest.length() >= r || da <= r + 1e-4 || db <= r + 1e-4 {
        gizmos.line(
            common::z_up_to_y_up_vec(a_zup),
            common::z_up_to_y_up_vec(b_zup),
            color,
        );
        return;
    }

    let ang_a = ra.z.atan2(ra.x);
    let mut delta = rb.z.atan2(rb.x) - ang_a;
    while delta > std::f64::consts::PI {
        delta -= std::f64::consts::TAU;
    }
    while delta < -std::f64::consts::PI {
        delta += std::f64::consts::TAU;
    }
    let sign = if delta >= 0.0 { 1.0 } else { -1.0 };
    let alpha_a = (r / da).clamp(-1.0, 1.0).acos();
    let alpha_b = (r / db).clamp(-1.0, 1.0).acos();
    let arc = delta.abs() - alpha_a - alpha_b;
    if arc <= 0.0 {
        gizmos.line(
            common::z_up_to_y_up_vec(a_zup),
            common::z_up_to_y_up_vec(b_zup),
            color,
        );
        return;
    }
    let phi1 = ang_a + sign * alpha_a;
    let phi2 = ang_a + sign * (delta.abs() - alpha_b);
    let rr = r + 0.004;
    let pt_at = |phi: Real| {
        common::z_up_to_y_up_vec(MVec3::new(
            c_zup.x + rr * phi.cos(),
            c_zup.y,
            c_zup.z + rr * phi.sin(),
        ))
    };
    let t1 = pt_at(phi1);
    let t2 = pt_at(phi2);
    gizmos.line(common::z_up_to_y_up_vec(a_zup), t1, color);
    let segs = 18;
    for s in 0..segs {
        let u0 = s as Real / segs as Real;
        let u1 = (s + 1) as Real / segs as Real;
        gizmos.line(pt_at(phi1 + (phi2 - phi1) * u0), pt_at(phi1 + (phi2 - phi1) * u1), color);
    }
    gizmos.line(t2, common::z_up_to_y_up_vec(b_zup), color);
}

fn step_and_sync(
    time: Res<Time>,
    mut res: ResMut<LabRes>,
    mut hud: ResMut<HudTimer>,
    mut gizmos: Gizmos,
    mut transforms: Query<&mut Transform>,
    mut windows: Query<&mut Window>,
) {
    if !res.sim.paused {
        res.sim.accumulator = (res.sim.accumulator + time.delta_secs() as f64).min(0.05);
        while res.sim.accumulator >= SIM_DT {
            res.sim.step_physics(SIM_DT);
            res.sim.accumulator -= SIM_DT;
        }
    }

    let body_q = res.sim.state_a.body_q.host().unwrap();
    for i in 0..2 {
        if let Ok(mut tf) = transforms.get_mut(res.arm_e[i]) {
            *tf = common::z_up_to_y_up_transform(body_q[res.sim.arm_links[i].index()], Vec3::ZERO);
        }
    }
    for i in 0..3 {
        if let Ok(mut tf) = transforms.get_mut(res.finger_e[i]) {
            *tf = common::z_up_to_y_up_transform(body_q[res.sim.finger_links[i].index()], Vec3::ZERO);
        }
    }

    let p_anchor = res.sim.model.site_world_pose(res.sim.anchor_site, &res.sim.state_a).unwrap().position;
    let p_cyl = res.sim.model.site_world_pose(res.sim.cyl_site, &res.sim.state_a).unwrap().position;
    let p_mid = res.sim.model.site_world_pose(res.sim.mid_site, &res.sim.state_a).unwrap().position;
    let p_sph = res.sim.model.site_world_pose(res.sim.sph_site, &res.sim.state_a).unwrap().position;
    let p_tip = res.sim.model.site_world_pose(res.sim.tip_site, &res.sim.state_a).unwrap().position;

    if let Ok(mut tf) = transforms.get_mut(res.sph_wrap_e) {
        tf.translation = common::z_up_to_y_up_vec(p_sph);
    }
    let _ = res.cyl_wrap_e;

    // Render live wrapped spatial tendon (golden glow) + fixed tendon line along finger front.
    let gold = Color::srgb(1.0, 0.85, 0.22);
    draw_wrapped_cable_xz(&mut gizmos, p_anchor, p_mid, p_cyl, res.sim.cyl_radius, gold);
    draw_wrapped_cable_xz(&mut gizmos, p_mid, p_tip, p_sph, res.sim.sph_radius, gold);

    let cyan = Color::srgb(0.20, 0.95, 1.0);
    let mut prev_f = common::z_up_to_y_up_vec(MVec3::new(0.55, 0.0, 0.25));
    for i in 0..3 {
        let len = 0.24 - 0.03 * i as Real;
        let bq = body_q[res.sim.finger_links[i].index()];
        let tip = bq.position + bq.rotation * MVec3::new(0.032, 0.0, len);
        let tip_y = common::z_up_to_y_up_vec(tip);
        gizmos.line(prev_f, tip_y, cyan);
        prev_f = tip_y;
    }

    hud.0 += time.delta_secs();
    if hud.0 >= 0.2 {
        hud.0 = 0.0;
        let mode_s = match res.sim.mode {
            DriveMode::SineWave => "Sine",
            DriveMode::TightPull => "Pull",
            DriveMode::Relaxed => "Relax",
        };
        let pul = if res.sim.pulley_2x { "2x" } else { "1x" };
        let lag = if res.sim.filter_lag { "150ms" } else { "0ms" };
        if let Ok(mut win) = windows.single_mut() {
            win.title = format!(
                "Spatial & Fixed Tendons | Arm L={:.3}m (Pulley {pul}) | Finger L={:.3}rad (Filter {lag}) | Mode:{mode_s} [1/2/3 P:Pulley F:Lag R:Reset]",
                res.sim.spatial_len,
                res.sim.fixed_len,
            );
        }
    }
}

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Molla | Spatial Wrapping & Fixed Tendons Lab".into(),
                resolution: (1440, 900).into(),
                ..default()
            }),
            ..default()
        }))
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (handle_input, common::orbit_camera_system, step_and_sync),
        )
        .run();
}
