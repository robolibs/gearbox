use super::*;

#[path = "nonwaking_tests.rs"]
mod nonwaking;

#[path = "mass_wake_tests.rs"]
mod mass_wake;

#[path = "kind_wake_tests.rs"]
mod kind_wake;

#[path = "pose_wake_tests.rs"]
mod pose_wake;

#[path = "wheel_readout_tests.rs"]
mod wheel_readout;

fn near(a: DVec3, b: DVec3) {
    assert!((a - b).length() < 1e-8, "{a:?} != {b:?}");
}

fn dynamic() -> BodyDesc {
    let mut body = BodyDesc::dynamic();
    body.additional_mass = Some(MassProps {
        mass: 1.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(2.0)),
    });
    body
}

#[test]
fn collider_batches_change_the_world_once_and_keep_the_table() {
    let mut owned = MollaBackend::default();
    let backend: &mut dyn PhysicsBackend = &mut owned;
    let body = backend.insert_body(dynamic());
    let ball = || ColliderDesc::new(Shape::Ball { radius: 0.1 });
    let old = [backend.insert_collider(ball().parent(body)).unwrap(), backend.insert_collider(ball()).unwrap()];
    let revision = backend.molla(|scene| scene.revision());
    let new = backend.edit_colliders(vec![ball().parent(body), ball(), ball()], &old);
    assert_eq!(backend.molla(|scene| scene.revision()), revision + 1);
    assert!(old.iter().all(|id| backend.collider(*id).is_none()));
    assert!(new.iter().all(|id| id.is_some_and(|id| backend.collider(id).is_some())));
    assert_eq!(backend.colliders().len(), 3);
    let bad = ColliderDesc::new(Shape::Ball { radius: -1.0 });
    let mixed = backend.edit_colliders(vec![ball(), bad], &[new[2].unwrap()]);
    assert!(mixed[0].is_some() && mixed[1].is_none());
    assert_eq!(backend.colliders().len(), 3);
}

#[test]
fn authored_sleep_and_explicit_wake_advance_the_real_backend() {
    let mut backend = MollaBackend::default();
    let mut desc = dynamic();
    desc.sleeping = true;
    desc.linvel = DVec3::X;
    let body = backend.insert_body(desc);
    assert!(backend.body(body).unwrap().is_sleeping());
    near(backend.body(body).unwrap().linvel(), DVec3::ZERO);
    let pose = backend.body(body).unwrap().position();
    for _ in 0..20 { backend.step(&|_, _| false).unwrap(); }
    assert_eq!(backend.body(body).unwrap().position(), pose);
    backend.body_mut(body).unwrap().wake_up(true);
    assert!(!backend.body(body).unwrap().is_sleeping());
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(body).unwrap().linvel().y < 0.0);
    backend.body_mut(body).unwrap().sleep();
    assert!(backend.body(body).unwrap().is_sleeping());
    backend.body_mut(body).unwrap().add_force(DVec3::X, true);
    assert!(!backend.body(body).unwrap().is_sleeping());
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(body).unwrap().linvel().x > 0.0);
}

#[test]
fn weak_and_strong_wakes_set_sleep_eligibility() {
    check_wake_strength(&mut MollaBackend::default(), false);
    check_wake_strength(&mut MollaBackend::default(), true);
}

fn check_wake_strength(backend: &mut dyn PhysicsBackend, explicit: bool) {
    backend.set_gravity(DVec3::ZERO);
    let weak = backend.insert_body(dynamic());
    let strong = backend.insert_body(dynamic());
    let untouched = backend.insert_body(dynamic());
    backend.step(&|_, _| false).unwrap();
    if explicit {
        for body in [weak, strong, untouched] {
            backend.body_mut(body).unwrap().sleep();
        }
    } else {
        for _ in 0..480 { backend.step(&|_, _| false).unwrap(); }
    }
    for body in [weak, strong, untouched] {
        assert!(backend.body(body).unwrap().is_sleeping());
    }
    backend.body_mut(weak).unwrap().wake_up(false);
    backend.body_mut(strong).unwrap().wake_up(true);
    assert!(!backend.body(weak).unwrap().is_sleeping());
    assert!(!backend.body(strong).unwrap().is_sleeping());
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(weak).unwrap().is_sleeping(), "{} weak", backend.name());
    assert!(!backend.body(strong).unwrap().is_sleeping(), "{} strong", backend.name());
    assert!(backend.body(untouched).unwrap().is_sleeping(), "{} unrelated", backend.name());
}

#[test]
fn backend_sleep_and_motor_wake_cover_the_whole_tree() {
    let mut backend = MollaBackend::default();
    let a = backend.insert_body(dynamic());
    let b = backend.insert_body(dynamic());
    let joint = backend
        .insert_joint(
            Some(a),
            b,
            JointDesc::new(
                JointKind::Revolute { axis: DVec3::Z },
                Pose::IDENTITY,
                Pose::IDENTITY,
            ),
        )
        .unwrap();
    backend.body_mut(b).unwrap().sleep();
    assert!(backend.body(a).unwrap().is_sleeping());
    assert!(backend.body(b).unwrap().is_sleeping());
    backend.joint_mut(joint, false).unwrap().set_motor_velocity(JointAxis::AngX, 2.0, 5.0);
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(a).unwrap().is_sleeping());
    assert!(backend.body(b).unwrap().is_sleeping());
    backend.joint_mut(joint, true).unwrap().set_motor_velocity(JointAxis::AngX, 1.0, 5.0);
    assert!(!backend.body(a).unwrap().is_sleeping());
    assert!(!backend.body(b).unwrap().is_sleeping());
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(b).unwrap().angvel().length() > 0.0);
}

#[test]
fn authored_loop_closure_keeps_tree_and_joint_access() {
    let mut backend = MollaBackend::default();
    backend.set_gravity(DVec3::ZERO);
    let a = backend.insert_body(BodyDesc::fixed());
    let b = backend.insert_body(dynamic());
    let hinge = JointDesc::new(
        JointKind::Revolute { axis: DVec3::Z },
        Pose::IDENTITY,
        Pose::IDENTITY,
    );
    let tree = backend.insert_joint(Some(a), b, hinge.clone()).unwrap();
    let mut desc = hinge;
    desc.loop_closure = true;
    desc.softness = Some((30.0, 1.0));
    let closure = backend.insert_joint(Some(a), b, desc).unwrap();
    assert_ne!(tree, closure);
    assert_eq!(backend.joints_between(a, b).len(), 2);
    assert!(!backend.joint(closure).unwrap().contacts_enabled());
    backend
        .joint_mut(closure, true)
        .unwrap()
        .set_motor_velocity(JointAxis::AngX, 0.2, 5.0);
    for _ in 0..30 {
        backend.step(&|_, _| false).unwrap();
    }
    assert!(backend.body(b).unwrap().angvel().z > 0.01);
    backend.remove_joint(closure);
    assert!(backend.joint(tree).is_some());
}

#[test]
fn backend_is_send_sync_and_preserves_body_mass_and_tags() {
    fn send_sync<T: Send + Sync>() {}
    send_sync::<MollaBackend>();
    let mut backend = MollaBackend::default();
    let mut ecs = bevy::prelude::World::new();
    let entity = ecs.spawn_empty().id();
    let body = backend.insert_body(BodyDesc::dynamic().entity(entity));
    let collider = backend
        .insert_collider(
            ColliderDesc::new(Shape::Cuboid {
                half_extents: DVec3::splat(0.5),
            })
            .parent(body)
            .density(10.0)
            .entity(entity),
        )
        .unwrap();
    assert!((backend.body(body).unwrap().mass() - 10.0).abs() < 1e-10);
    assert_eq!(backend.body(body).unwrap().entity(), Some(entity));
    assert_eq!(backend.collider(collider).unwrap().entity(), Some(entity));
    assert_eq!(backend.body(body).unwrap().colliders(), vec![collider]);
    backend
        .body_mut(body)
        .unwrap()
        .apply_impulse(DVec3::X * 20.0, true);
    near(backend.body(body).unwrap().linvel(), DVec3::X * 2.0);
    backend.collider_mut(collider).unwrap().set_mass(5.0);
    assert!((backend.body(body).unwrap().mass() - 5.0).abs() < 1e-10);
    backend.body_mut(body).unwrap().set_additional_mass(
        MassProps {
            mass: 2.0,
            local_com: DVec3::ZERO,
            inertia: Inertia::Principal(DVec3::ONE),
        },
        true,
    );
    assert!((backend.body(body).unwrap().mass() - 7.0).abs() < 1e-10);
    backend.remove_collider(collider, true);
    assert!((backend.body(body).unwrap().mass() - 2.0).abs() < 1e-10);
}

#[test]
fn joints_run_reduced_motors_with_caps() {
    let mut backend = MollaBackend::default();
    backend.set_gravity(DVec3::ZERO);
    let fixed = backend.insert_body(BodyDesc::fixed());
    let moving = backend.insert_body(dynamic());
    let desc = JointDesc::new(
        JointKind::Revolute { axis: DVec3::Z },
        Pose::IDENTITY,
        Pose::IDENTITY,
    );
    let joint = backend.insert_joint(Some(fixed), moving, desc).unwrap();
    let motor = backend.joint_mut(joint, true).unwrap();
    motor.set_motor_model(JointAxis::AngX, MotorModel::Force);
    motor.set_motor_velocity(JointAxis::AngX, 5.0, 4.0);
    motor.set_motor_max_force(JointAxis::AngX, 2.0);
    for _ in 0..120 {
        backend.step(&|_, _| false).unwrap();
    }
    assert!(backend.joint_is_reduced(joint));
    near(backend.body(moving).unwrap().angvel(), DVec3::Z);
    assert!(backend.body(moving).unwrap().rotation().z > 0.0);
    assert_eq!(
        backend
            .joint(joint)
            .unwrap()
            .motor(JointAxis::AngX)
            .unwrap()
            .max_force,
        2.0
    );
}

#[test]
fn heightfield_rays_and_live_collider_queries_use_current_poses() {
    let mut backend = MollaBackend::default();
    let heightfield = backend
        .insert_collider(ColliderDesc::new(Shape::Heightfield {
            rows: 2,
            cols: 3,
            heights: vec![1.0; 6],
            scale: DVec3::new(6.0, 2.0, 4.0),
        }))
        .unwrap();
    let (hit, distance) = backend
        .cast_ray(DVec3::Y * 5.0, -DVec3::Y * 2.0, 10.0)
        .unwrap();
    assert_eq!(hit, heightfield);
    assert!((distance - 3.0).abs() < 1e-10);
    let body = backend.insert_body(BodyDesc::fixed().pose(Pose::from_translation(DVec3::X * 10.0)));
    let collider = backend
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 1.0 }).parent(body))
        .unwrap();
    backend
        .body_mut(body)
        .unwrap()
        .set_translation(DVec3::X * 20.0, true);
    backend.sync_collider_positions();
    near(
        backend.collider(collider).unwrap().position().translation,
        DVec3::X * 20.0,
    );
    near(
        backend.collider(collider).unwrap().aabb().center(),
        DVec3::X * 20.0,
    );
    assert_eq!(
        backend
            .cast_ray(DVec3::new(20.0, 5.0, 0.0), -DVec3::Y, 10.0)
            .unwrap()
            .0,
        collider
    );
    backend
        .collider_mut(collider)
        .unwrap()
        .set_shape(Shape::ConvexHull {
            points: vec![DVec3::ZERO],
        });
    assert!(matches!(
        backend.collider(collider).unwrap().shape(),
        ShapeView::Ball { .. }
    ));
}

#[test]
fn contacts_expose_impulses_material_and_per_step_pair_filter() {
    let mut backend = MollaBackend::default();
    backend.set_gravity(DVec3::ZERO);
    let ground = backend.insert_body(BodyDesc::fixed());
    backend
        .insert_collider(
            ColliderDesc::new(Shape::Cuboid {
                half_extents: DVec3::new(5.0, 0.5, 5.0),
            })
            .parent(ground)
            .friction(0.2),
        )
        .unwrap();
    let moving = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::Y * 0.9)));
    let mut desc = ColliderDesc::new(Shape::Ball { radius: 0.5 })
        .parent(moving)
        .density(0.0)
        .friction(0.9);
    desc.friction_combine = Some(CombineRule::Min);
    let ball = backend.insert_collider(desc).unwrap();
    backend.step(&|a, b| (a == ground && b == moving) || (a == moving && b == ground)).unwrap();
    assert!(backend.contacts().is_empty());
    backend.step(&|_, _| false).unwrap();
    let contacts = backend.contacts_with(ball);
    assert!(!contacts.is_empty());
    assert!(
        contacts
            .iter()
            .flat_map(|m| &m.points)
            .any(|p| p.solved && p.impulse > 0.0)
    );
    for p in contacts.iter().flat_map(|m| &m.points).filter(|p| p.solved) {
        assert_eq!(p.friction, 0.2);
        assert!(p.dist <= 0.0);
    }
    assert!(backend.body(moving).unwrap().linvel().y > 0.0);
}

#[test]
fn contacts_are_read_once_a_step_and_follow_teleports() {
    let mut backend = MollaBackend::default();
    let ground = backend.insert_body(BodyDesc::fixed());
    backend
        .insert_collider(ColliderDesc::new(Shape::Cuboid { half_extents: DVec3::new(5.0, 0.5, 5.0) }).parent(ground))
        .unwrap();
    let ball = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::Y * 1.0)));
    let shape = backend
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.5 }).parent(ball).density(0.0))
        .unwrap();
    for _ in 0..60 {
        backend.step(&|_, _| false).unwrap();
    }
    let first = backend.manifolds();
    assert!(!first.is_empty());
    assert!(Arc::ptr_eq(&first, &backend.manifolds()));
    assert_eq!(backend.contacts_with(shape).len(), first.len());
    backend.step(&|_, _| false).unwrap();
    let second = backend.manifolds();
    assert!(!Arc::ptr_eq(&first, &second) && !second.is_empty());
    backend.body_mut(ball).unwrap().set_translation(DVec3::Y * 9.0, true);
    assert!(backend.contacts_with(shape).is_empty());
    assert!(backend.contacts().is_empty());
}

#[test]
fn nonroot_fixed_transitions_and_removals_preserve_stable_ids() {
    let mut backend = MollaBackend::default();
    backend.set_gravity(DVec3::ZERO);
    let a = backend.insert_body(dynamic());
    let b = backend.insert_body(dynamic());
    let joint = backend
        .insert_joint(
            Some(a),
            b,
            JointDesc::new(
                JointKind::Revolute { axis: DVec3::Z },
                Pose::IDENTITY,
                Pose::IDENTITY,
            ),
        )
        .unwrap();
    let collider = backend
        .insert_collider(
            ColliderDesc::new(Shape::Ball { radius: 0.2 })
                .parent(a)
                .density(0.0),
        )
        .unwrap();
    backend.body_mut(b).unwrap().set_kind(BodyKind::Fixed, true);
    backend
        .body_mut(a)
        .unwrap()
        .apply_torque_impulse(DVec3::Z * 2.0, true);
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(a).unwrap().rotation().z > 0.0);
    assert_eq!(backend.joint_bodies(joint), Some((Some(a), b)));
    backend.remove_body(a);
    assert!(backend.body(a).is_none());
    assert!(backend.collider(collider).is_none());
    assert!(backend.joint(joint).is_none());
    assert!(backend.body(b).is_some());
    assert_ne!(backend.insert_body(dynamic()), a);
}

#[test]
fn generalized_corruption_is_quarantined_before_step() {
    let mut backend = MollaBackend::default();
    let body = backend.insert_body(dynamic());
    backend
        .shared
        .world()
        .scene
        .state_mut()
        .joint_qd
        .host_mut()
        .unwrap()[0] = f64::NAN;
    backend.step(&|_, _| false).unwrap();
    assert!(!backend.body(body).unwrap().is_enabled());
    assert!(backend.body(body).unwrap().linvel().is_finite());
    assert_eq!(backend.quarantined_bodies(), vec![body]);
}

#[test]
fn internal_quarantine_reaches_the_gearbox_entity_report() {
    let mut backend = MollaBackend::default();
    let mut ecs = bevy::prelude::World::new();
    let entity = ecs.spawn_empty().id();
    let body = backend.insert_body(dynamic().entity(entity));
    backend
        .shared
        .world()
        .scene
        .state_mut()
        .joint_qd
        .host_mut()
        .unwrap()[0] = f64::NAN;
    let mut world = crate::physics::PhysicsWorld::with_backend(Box::new(backend));
    world.step();
    assert!(!world.body(body).unwrap().is_enabled());
    assert_eq!(world.quarantined, vec![entity]);
}

#[test]
fn softness_and_frame_edits_produce_compliant_motion() {
    let mut backend = MollaBackend::default();
    backend.set_gravity(DVec3::ZERO);
    let fixed = backend.insert_body(BodyDesc::fixed());
    let moving = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::X * 0.1)));
    let mut desc = JointDesc::new(
        JointKind::Fixed,
        Pose::IDENTITY,
        Pose::from_translation(-DVec3::X * 0.1),
    );
    desc.softness = Some((8.0, 1.0));
    let j = backend.insert_joint(Some(fixed), moving, desc).unwrap();
    backend
        .joint_mut(j, true)
        .unwrap()
        .set_frame2(Pose::IDENTITY);
    near(
        backend.body(moving).unwrap().position().translation,
        DVec3::X * 0.1,
    );
    backend.step(&|_, _| false).unwrap();
    let body = backend.body(moving).unwrap();
    assert!(body.position().translation.x > 0.05 && body.position().translation.x < 0.1);
    assert!(body.linvel().x < 0.0);
    for _ in 0..120 {
        backend.step(&|_, _| false).unwrap();
    }
    near(
        backend.body(moving).unwrap().position().translation,
        DVec3::ZERO,
    );
    assert!(backend.quarantined_bodies().is_empty());
}

#[test]
fn physics_world_hitch_capture_uses_live_softness() {
    let backend = MollaBackend::default();
    let mut world = crate::physics::PhysicsWorld::with_backend(Box::new(backend));
    world.set_gravity(DVec3::ZERO);
    let fixed = world.insert_body(BodyDesc::fixed());
    let moving = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::X * 0.1)));
    let mut desc = JointDesc::new(
        JointKind::Generic {
            locked: JointAxes(63),
        },
        Pose::IDENTITY,
        Pose::from_translation(-DVec3::X * 0.1),
    );
    desc.softness = Some((8.0, 1.0));
    let j = world.insert_joint(Some(fixed), moving, desc).unwrap();
    world.capture_hitch(j, Pose::IDENTITY, crate::physics::HitchHold::Rigid);
    for _ in 0..240 {
        let before = world.body(moving).unwrap().position().translation;
        world.step();
        let body = world.body(moving).unwrap();
        assert!(body.is_enabled());
        assert!((body.position().translation - before).length() < 0.01);
        assert!(world.quarantined.is_empty());
    }
    near(world.joint(j).unwrap().frame2().translation, DVec3::ZERO);
    near(
        world.body(moving).unwrap().position().translation,
        DVec3::ZERO,
    );
}

fn wheel_rig(axis: DVec3) -> (MollaBackend, BodyId, BodyId, JointId, ColliderId) {
    let mut backend = MollaBackend::default();
    backend.set_gravity(DVec3::ZERO);
    let fixed = backend.insert_body(BodyDesc::fixed());
    let chassis = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::Y * 0.49)));
    let wheel = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::Y * 0.49)));
    backend
        .insert_joint(
            Some(fixed),
            chassis,
            JointDesc::new(
                JointKind::Prismatic { axis: DVec3::X },
                Pose::from_translation(DVec3::Y * 0.49),
                Pose::IDENTITY,
            ),
        )
        .unwrap();
    let joint = backend
        .insert_joint(
            Some(chassis),
            wheel,
            JointDesc::new(JointKind::Revolute { axis }, Pose::IDENTITY, Pose::IDENTITY),
        )
        .unwrap();
    backend
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.5 }).parent(wheel))
        .unwrap();
    let ground = backend
        .insert_collider(
            ColliderDesc::new(Shape::Cuboid {
                half_extents: DVec3::new(10.0, 0.1, 10.0),
            })
            .translation(-DVec3::Y * 0.1)
            .friction(0.6),
        )
        .unwrap();
    backend.register_wheel_ground(ground, None).unwrap();
    backend
        .configure_wheel(WheelForceDesc {
            body: wheel,
            joint,
            local_hub: DVec3::ZERO,
            forward: DVec3::X,
            radius: 0.5,
            supported_mass: 100.0,
            tyre: None,
        })
        .unwrap();
    (backend, chassis, wheel, joint, ground)
}

#[test]
fn sleeping_wheel_retains_pressure_visuals_and_static_support() {
    let (mut backend, chassis, wheel, joint, _) = wheel_rig(-DVec3::Z);
    backend.configure_wheel(WheelForceDesc {
        body: wheel, joint, local_hub: DVec3::ZERO, forward: DVec3::X,
        radius: 0.5, supported_mass: 100.0, tyre: Some(PressureTyreDesc::reference(0.3)),
    }).unwrap();
    backend.step(&|_, _| false).unwrap();
    let before = backend.wheel_output(wheel).unwrap();
    backend.body_mut(chassis).unwrap().sleep();
    for _ in 0..20 { backend.step(&|_, _| false).unwrap(); }
    assert!(backend.body(chassis).unwrap().is_sleeping());
    let after = backend.wheel_output(wheel).unwrap();
    assert!(after.in_contact && after.normal_force > 0.0 && after.grip_force > 0.0);
    assert!((after.normal_force - before.normal_force).abs() < 1e-8);
    assert_eq!(after.pressure.unwrap().patch_area, before.pressure.unwrap().patch_area);
    backend.set_wheel_pressures(&[(wheel, 220_000.0)]).unwrap();
    assert!(!backend.body(chassis).unwrap().is_sleeping());
    backend.step(&|_, _| false).unwrap();
    assert!(backend.wheel_output(wheel).unwrap().pressure.unwrap().pressure_pa > 180_000.0);
}

#[test]
fn tyre_readout_replaces_ground_manifolds_and_respects_material_cells() {
    let (mut backend, _, wheel, _, ground) = wheel_rig(-DVec3::Z);
    backend
        .register_wheel_ground(
            ground,
            Some(TerrainFrictionGrid {
                origin: [-10.0, -10.0],
                cell_size: [20.0, 20.0],
                cols: 1,
                rows: 1,
                values: vec![0.2],
            }),
        )
        .unwrap();
    backend.step(&|_, _| false).unwrap();
    let output = backend.wheel_output(wheel).unwrap();
    assert!(output.in_contact);
    near(output.normal, DVec3::Y);
    assert!((output.normal_force - 490.5).abs() < 1e-6);
    assert!((output.grip_force - output.normal_force * 0.2).abs() < 1e-8);
    assert!(backend.contacts_with(ground).is_empty());
    let mut settings = backend.settings();
    settings.dt *= 2.0;
    backend.set_settings(settings);
    assert_eq!(
        backend.wheel_output(wheel).unwrap().normal_force,
        output.normal_force
    );
    backend.collider_mut(ground).unwrap().set_enabled(false);
    backend.step(&|_, _| false).unwrap();
    assert!(!backend.wheel_output(wheel).unwrap().in_contact);
}

#[test]
fn unchanged_material_sync_preserves_tyre_readout_and_scene() {
    let (mut backend, _, wheel, _, ground) = wheel_rig(-DVec3::Z);
    backend.step(&|_, _| false).unwrap();
    let output = backend.wheel_output(wheel).unwrap();
    assert!(output.in_contact && output.normal_force > 0.0);
    let stamp = backend.shared.world().scene.stamp();
    let friction = backend.collider(ground).unwrap().friction();
    let restitution = backend.collider(ground).unwrap().restitution();
    for _ in 0..3 {
        let collider = backend.collider_mut(ground).unwrap();
        collider.set_friction(friction).unwrap();
        collider.set_restitution(restitution);
        collider.set_friction_combine_rule(CombineRule::Average);
        assert_eq!(backend.shared.world().scene.stamp(), stamp);
        assert_eq!(
            backend.wheel_output(wheel).unwrap().normal_force,
            output.normal_force
        );
    }
    backend
        .collider_mut(ground)
        .unwrap()
        .set_friction(friction * 0.5)
        .unwrap();
    assert_ne!(backend.shared.world().scene.stamp(), stamp);
    assert!(!backend.wheel_output(wheel).unwrap().in_contact);
    backend.step(&|_, _| false).unwrap();
    assert!(backend.wheel_output(wheel).unwrap().in_contact);
}

#[test]
fn opposite_authored_axles_use_opposite_motor_signs_for_forward_motion() {
    for axis in [-DVec3::Z, DVec3::Z] {
        let (mut backend, chassis, wheel, joint, _) = wheel_rig(axis);
        let sign = backend.wheel_drive_sign(joint);
        assert_eq!(sign, -axis.z);
        let motor = backend.joint_mut(joint, true).unwrap();
        motor.set_motor_model(JointAxis::AngX, MotorModel::Force);
        motor.set_motor_velocity(JointAxis::AngX, 2.0 * sign, 2.0);
        motor.set_motor_max_force(JointAxis::AngX, 10.0);
        for _ in 0..120 {
            backend.step(&|_, _| false).unwrap();
        }
        assert!(backend.body(chassis).unwrap().translation().x > 0.01);
        assert!(backend.wheel_output(wheel).unwrap().normal_force > 0.0);
        assert!(backend.quarantined_bodies().is_empty());
    }
}

#[test]
fn failed_wheel_registration_preserves_active_tyre_and_removal_clears_it() {
    let (mut backend, _, wheel, joint, _) = wheel_rig(-DVec3::Z);
    assert!(
        backend
            .configure_wheel(WheelForceDesc {
                body: wheel,
                joint,
                local_hub: DVec3::ZERO,
                forward: DVec3::X,
                radius: f64::NAN,
                supported_mass: 100.0,
                tyre: None,
            })
            .is_err()
    );
    backend.step(&|_, _| false).unwrap();
    assert!(backend.wheel_output(wheel).unwrap().in_contact);
    backend.remove_joint(joint);
    assert!(backend.wheel_output(wheel).is_none());
    backend.remove_body(wheel);
    assert!(backend.wheel_output(wheel).is_none());
}

#[test]
fn pressure_backend_preserves_targets_and_reports_brush_grip() {
    let (mut backend, chassis, wheel, joint, ground) = wheel_rig(-DVec3::Z);
    let desc = WheelForceDesc {
        body: wheel,
        joint,
        local_hub: DVec3::ZERO,
        forward: DVec3::X,
        radius: 0.5,
        supported_mass: 100.0,
        tyre: Some(PressureTyreDesc::reference(0.3)),
    };
    backend.configure_wheel(desc).unwrap();
    assert!(
        backend
            .set_wheel_pressures(&[(wheel, 220_000.0), (chassis, 220_000.0)])
            .is_err()
    );
    assert_eq!(
        backend
            .wheel_output(wheel)
            .unwrap()
            .pressure
            .unwrap()
            .target_pressure_pa,
        180_000.0
    );
    backend.set_wheel_pressures(&[(wheel, 220_000.0)]).unwrap();
    let before = backend.body(wheel).unwrap().translation();
    backend.step(&|_, _| false).unwrap();
    near(backend.body(wheel).unwrap().translation(), before);
    let output = backend.wheel_output(wheel).unwrap();
    let tyre = output.pressure.unwrap();
    near(tyre.hub, backend.body(wheel).unwrap().translation());
    near(tyre.forward, DVec3::X);
    assert_eq!(tyre.radius, desc.radius);
    assert_eq!(tyre.width, desc.tyre.unwrap().width);
    assert!((tyre.pressure_pa - (180_000.0 + desc.tyre.unwrap().pressure_rate_pa_s * backend.settings().dt)).abs() < 1e-6);
    assert!(output.in_contact && tyre.patch_area > 0.0 && tyre.deflection > 0.0);
    assert!(
        output.grip_force > 0.0 && output.grip_force <= 1.12 * 0.6 * output.normal_force + 1e-8,
        "{output:?}"
    );
    assert!((output.grip_force - 0.6 * output.normal_force).abs() > 1.0);
    assert!(backend.contacts_with(ground).is_empty());
    backend.configure_wheel(desc).unwrap();
    assert_eq!(
        backend
            .wheel_output(wheel)
            .unwrap()
            .pressure
            .unwrap()
            .pressure_pa,
        tyre.pressure_pa
    );
    assert_eq!(
        backend
            .wheel_output(wheel)
            .unwrap()
            .pressure
            .unwrap()
            .target_pressure_pa,
        220_000.0
    );
    let mut bad = desc;
    bad.tyre.as_mut().unwrap().width = f64::NAN;
    assert!(backend.configure_wheel(bad).is_err());
    assert_eq!(
        backend
            .wheel_output(wheel)
            .unwrap()
            .pressure
            .unwrap()
            .target_pressure_pa,
        220_000.0
    );
    backend.remove_body(wheel);
    assert!(backend.wheel_output(wheel).is_none());
}

#[test]
fn removed_wheel_or_joint_clears_registration_without_a_step() {
    for removed in ["wheel", "chassis", "joint"] {
        let (mut backend, chassis, wheel, joint, _) = wheel_rig(-DVec3::Z);
        backend.configure_wheel(WheelForceDesc {
            body: wheel, joint, local_hub: DVec3::ZERO, forward: DVec3::X,
            radius: 0.5, supported_mass: 100.0, tyre: Some(PressureTyreDesc::reference(0.3)),
        }).unwrap();
        let handle = backend.bodies[&wheel].handle;
        assert!(backend.shared.world().wheels.descriptor(handle).is_some());
        match removed {
            "wheel" => backend.remove_body(wheel),
            "chassis" => backend.remove_body(chassis),
            _ => backend.remove_joint(joint),
        }
        assert!(backend.shared.world().wheels.descriptor(handle).is_none(), "{removed}");
        assert!(backend.wheel_output(wheel).is_none(), "{removed}");
        assert!(backend.set_wheel_pressures(&[(wheel, 220_000.0)]).is_err());
    }
}

#[test]
fn inflation_lifts_supported_body_and_keeps_final_envelope_on_ground() {
    let mut backend = MollaBackend::default();
    let ground = backend.insert_collider(ColliderDesc::new(Shape::Cuboid {
        half_extents: DVec3::new(5.0, 0.1, 5.0),
    }).translation(-DVec3::Y * 0.1)).unwrap();
    backend.register_wheel_ground(ground, None).unwrap();
    let anchor = backend.insert_body(BodyDesc::fixed());
    let mut chassis_desc = dynamic().pose(Pose::from_translation(DVec3::Y * 0.48));
    chassis_desc.additional_mass.as_mut().unwrap().mass = 100.0;
    let chassis = backend.insert_body(chassis_desc);
    let wheel = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::Y * 0.48)));
    backend
        .insert_joint(
            Some(anchor),
            chassis,
            JointDesc::new(
                JointKind::Prismatic { axis: DVec3::Y },
                Pose::from_translation(DVec3::Y * 0.48),
                Pose::IDENTITY,
            ),
        )
        .unwrap();
    let joint = backend
        .insert_joint(
            Some(chassis),
            wheel,
            JointDesc::new(
                JointKind::Revolute { axis: DVec3::Z },
                Pose::IDENTITY,
                Pose::IDENTITY,
            ),
        )
        .unwrap();
    let mut tyre = PressureTyreDesc::reference(0.3);
    tyre.pressure_pa = 50_000.0;
    backend.configure_wheel(WheelForceDesc {
        body: wheel, joint, local_hub: DVec3::ZERO, forward: DVec3::X,
        radius: 0.5, supported_mass: 101.0, tyre: Some(tyre),
    }).unwrap();
    let steps = (8.0 / backend.settings().dt).ceil() as usize;
    for _ in 0..steps { backend.step(&|_, _| false).unwrap(); }
    let low = backend.body(chassis).unwrap().translation().y;
    backend.set_wheel_pressures(&[(wheel, 400_000.0)]).unwrap();
    assert_eq!(backend.body(chassis).unwrap().translation().y, low);
    let mut previous = low;
    for _ in 0..steps {
        backend.step(&|_, _| false).unwrap();
        let output = backend.wheel_output(wheel).unwrap();
        let pressure = output.pressure.unwrap();
        assert!(output.in_contact);
        let bottom = pressure.hub - output.normal * pressure.loaded_radius;
        assert!(bottom.y.abs() < 1e-8, "{output:?}");
        let height = backend.body(chassis).unwrap().translation().y;
        assert!((height - previous).abs() < 0.005);
        previous = height;
    }
    let high = backend.body(chassis).unwrap().translation().y;
    assert!(high > low + 0.005, "low={low} high={high}");
    backend.set_wheel_pressures(&[(wheel, 50_000.0)]).unwrap();
    for _ in 0..steps { backend.step(&|_, _| false).unwrap(); }
    assert!((backend.body(chassis).unwrap().translation().y - low).abs() < 1e-5);
    assert!(backend.quarantined_bodies().is_empty());
}

/// A ball whose collider is disabled falls through the ground it would
/// otherwise rest on.
#[test]
fn a_disabled_collider_does_not_collide() {
    let rest = |enabled: bool| {
        let mut backend = MollaBackend::default();
        backend
            .insert_collider(ColliderDesc::new(Shape::Cuboid { half_extents: DVec3::new(5.0, 0.5, 5.0) }).translation(-DVec3::Y * 0.5))
            .unwrap();
        let ball = backend.insert_body(dynamic().pose(Pose::from_translation(DVec3::Y * 0.5)));
        let mut collider = ColliderDesc::new(Shape::Ball { radius: 0.5 }).parent(ball);
        collider.enabled = enabled;
        backend.insert_collider(collider).unwrap();
        for _ in 0..120 {
            backend.step(&|_, _| false).unwrap();
        }
        backend.body(ball).unwrap().position().translation.y
    };
    assert!(rest(true) > 0.4, "{}", rest(true));
    assert!(rest(false) < -1.0, "{}", rest(false));
}

/// A 1 kg point-like bob hanging `length` below a fixed anchor.
fn bob(backend: &mut MollaBackend, length: f64, angvel: DVec3) -> (BodyId, BodyId) {
    let anchor = backend.insert_body(BodyDesc::fixed());
    let mut desc = BodyDesc::dynamic().pose(Pose::from_translation(-DVec3::Y * length));
    desc.angvel = angvel;
    desc.additional_mass = Some(MassProps {
        mass: 1.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(0.01)),
    });
    (anchor, backend.insert_body(desc))
}

/// A pendulum pushed to swing 0.6 rad stays inside a 0.3 rad cone.
#[test]
fn a_cone_limit_holds_a_ball_joint_inside_its_cone() {
    let swing = |cone: Option<f64>| {
        let mut backend = MollaBackend::default();
        let (anchor, bob) = bob(&mut backend, 1.0, DVec3::Z * 2.0);
        let mut desc = JointDesc::new(JointKind::Spherical { axis: DVec3::Y }, Pose::IDENTITY, Pose::from_translation(DVec3::Y));
        if cone.is_some() {
            desc.cone_limits = Some(ConeLimits { angle0: cone, angle1: cone });
        }
        backend.insert_joint(Some(anchor), bob, desc).unwrap();
        let mut widest = 0.0_f64;
        for _ in 0..240 {
            backend.step(&|_, _| false).unwrap();
            widest = widest.max(backend.body(bob).unwrap().position().rotation.angle_between(DQuat::IDENTITY));
        }
        widest
    };
    assert!(swing(None) > 0.5, "{}", swing(None));
    assert!(swing(Some(0.3)) < 0.33, "{}", swing(Some(0.3)));
}

/// A body dropped on a 1 m distance joint is caught at 1 m.
#[test]
fn a_distance_joint_catches_a_falling_body_at_its_max() {
    let fall = |max: Option<f64>| {
        let mut backend = MollaBackend::default();
        let (anchor, bob) = bob(&mut backend, 0.5, DVec3::ZERO);
        let mut desc = JointDesc::new(JointKind::Distance, Pose::IDENTITY, Pose::IDENTITY);
        if max.is_some() {
            desc.distance_limits = Some(DistanceLimits { min: None, max });
        }
        backend.insert_joint(Some(anchor), bob, desc).unwrap();
        for _ in 0..240 {
            backend.step(&|_, _| false).unwrap();
        }
        -backend.body(bob).unwrap().position().translation.y
    };
    assert!(fall(None) > 5.0, "{}", fall(None));
    assert!((fall(Some(1.0)) - 1.0).abs() < 0.02, "{}", fall(Some(1.0)));
}

/// A 1 kg bob on a fixed joint breaks free under a 5 N limit and hangs
/// on under a 50 N one.
#[test]
fn a_joint_breaks_past_its_break_force() {
    let drop = |force: f64| {
        let mut backend = MollaBackend::default();
        let (anchor, bob) = bob(&mut backend, 1.0, DVec3::ZERO);
        let mut desc = JointDesc::new(JointKind::Fixed, Pose::IDENTITY, Pose::from_translation(DVec3::Y));
        desc.break_limits = Some(BreakLimits { force: Some(force), torque: None });
        backend.insert_joint(Some(anchor), bob, desc).unwrap();
        for _ in 0..120 {
            backend.step(&|_, _| false).unwrap();
        }
        -1.0 - backend.body(bob).unwrap().position().translation.y
    };
    assert!(drop(5.0) > 1.0, "{}", drop(5.0));
    assert!(drop(50.0).abs() < 0.01, "{}", drop(50.0));
}

#[test]
fn handoff_world_anchor_readouts_break_repair_friction_pairs_and_rollback() {
    let mut backend = MollaBackend::new_cpu().unwrap();
    assert!(!backend.is_gpu());

    // 1. Optional world parent (`parent: None`) keeps child dynamic and swings.
    let mut bob_desc = BodyDesc::dynamic().pose(Pose::from_translation(-DVec3::Y));
    bob_desc.angvel = DVec3::Z * 1.0;
    bob_desc.additional_mass = Some(MassProps {
        mass: 1.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(0.05)),
    });
    let bob_id = backend.insert_body(bob_desc);
    let mut hinge = JointDesc::new(
        JointKind::Revolute { axis: DVec3::Z },
        Pose::IDENTITY,
        Pose::from_translation(DVec3::Y),
    );
    hinge.break_limits = Some(BreakLimits { force: Some(1000.0), torque: None });
    let joint = backend.insert_joint(None, bob_id, hinge).unwrap();
    assert_eq!(backend.joint_bodies(joint), Some((None, bob_id)));
    assert_eq!(backend.joint(joint).unwrap().is_broken(), Ok(false));

    // 2. Reaction readout is None while disabled, then populated after enabling + stepping.
    backend.step(&|_, _| false).unwrap();
    assert!(backend.body(bob_id).unwrap().position().translation.x.abs() > 1e-4, "world hinge keeps DOF free");
    assert!(backend.joint_reaction(joint).is_none());
    assert!(backend.joint_reaction_samples().is_none());
    backend.set_reaction_readout(true).unwrap();
    backend.step(&|_, _| false).unwrap();
    let reaction = backend.joint_reaction(joint).expect("joint reaction after step");
    assert!(reaction.peak_force > 5.0, "hanging 1 kg bob exerts ~9.8 N: {}", reaction.peak_force);
    assert!(reaction.sample_dt > 0.0);
    let samples = backend.joint_reaction_samples().expect("reaction samples");
    assert!(!samples.is_empty());
    assert!(samples.iter().all(|s| s.joint == joint));

    // 3. Lower break force -> triggers single break event; draining does not repair; explicit repair restores.
    backend
        .joint_mut(joint, true)
        .unwrap()
        .set_break_limits(BreakLimits { force: Some(1.0), torque: None })
        .unwrap();
    assert_eq!(
        backend.joint(joint).unwrap().break_limits().unwrap(),
        BreakLimits { force: Some(1.0), torque: None }
    );
    backend.step(&|_, _| false).unwrap();
    assert_eq!(backend.joint(joint).unwrap().is_broken(), Ok(true));
    let events = backend.joint_break_events();
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].joint, joint);
    assert_eq!(events[0].parent, None);
    assert_eq!(events[0].child, bob_id);
    assert_eq!(events[0].trigger, JointBreakTrigger::Force);
    assert_eq!(backend.drain_joint_break_events().len(), 1);
    assert!(backend.joint_break_events().is_empty());
    assert_eq!(backend.joint(joint).unwrap().is_broken(), Ok(true));
    backend.joint_mut(joint, true).unwrap().repair().unwrap();
    assert_eq!(backend.joint(joint).unwrap().is_broken(), Ok(false));

    // 4. Atomic rollback on rejected joint settings (no leaked live joint).
    let before_joints = backend.joints().len();
    let mut bad_joint = JointDesc::new(JointKind::Fixed, Pose::IDENTITY, Pose::IDENTITY);
    bad_joint.cone_limits = Some(ConeLimits { angle0: Some(0.5), angle1: Some(0.5) });
    assert!(backend.insert_joint(None, bob_id, bad_joint).is_err());
    assert_eq!(backend.joints().len(), before_joints);
    assert!(backend.insert_joint(Some(BodyId(999_999)), bob_id, JointDesc::new(JointKind::Fixed, Pose::IDENTITY, Pose::IDENTITY)).is_err());
    assert_eq!(backend.joints().len(), before_joints);

    // 5. Distance & cone readouts.
    let d_bob = backend.insert_body(dynamic().pose(Pose::from_translation(-DVec3::Y * 1.2)));
    let mut dist = JointDesc::new(JointKind::Distance, Pose::IDENTITY, Pose::IDENTITY);
    dist.distance_limits = Some(DistanceLimits { min: None, max: Some(1.0) });
    let d_joint = backend.insert_joint(None, d_bob, dist).unwrap();
    assert_eq!(
        backend.joint(d_joint).unwrap().distance_limits().unwrap(),
        DistanceLimits { min: None, max: Some(1.0) }
    );
    backend.step(&|_, _| false).unwrap();
    let d_read = backend.distance_reading(d_joint).expect("distance reading");
    assert!(d_read.separation > 0.0 && d_read.sample_dt > 0.0);

    let c_bob = backend.insert_body(dynamic().pose(Pose::from_translation(-DVec3::Y)));
    let mut cone = JointDesc::new(
        JointKind::Spherical { axis: DVec3::Y },
        Pose::IDENTITY,
        Pose::from_translation(DVec3::Y),
    );
    cone.cone_limits = Some(ConeLimits { angle0: Some(0.3), angle1: Some(0.3) });
    let c_joint = backend.insert_joint(None, c_bob, cone).unwrap();
    assert_eq!(
        backend.joint(c_joint).unwrap().cone_limits().unwrap(),
        ConeLimits { angle0: Some(0.3), angle1: Some(0.3) }
    );
    backend.step(&|_, _| false).unwrap();
    let c_read = backend.cone_reading(c_joint).expect("cone reading");
    assert!(c_read.sample_dt > 0.0);

    // 6. Static/dynamic friction pair contract: legacy set_friction clears explicit pair even on same scalar.
    let col = backend
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 }).friction(0.5))
        .unwrap();
    assert_eq!(backend.collider(col).unwrap().friction_coefficients(), None);
    let pair = FrictionCoefficients { mu_static: 0.9, mu_dynamic: 0.5 };
    backend.collider_mut(col).unwrap().set_friction_coefficients(Some(pair)).unwrap();
    assert_eq!(backend.collider(col).unwrap().friction_coefficients(), Some(pair));
    assert!(backend.collider_mut(col).unwrap().set_friction_coefficients(Some(FrictionCoefficients { mu_static: 0.2, mu_dynamic: 0.8 })).is_err());
    // Writing same scalar 0.5 MUST still clear the explicit pair!
    backend.collider_mut(col).unwrap().set_friction(0.5).unwrap();
    assert_eq!(backend.collider(col).unwrap().friction_coefficients(), None);
    assert_eq!(backend.collider(col).unwrap().friction(), 0.5);

    // 7. Body & collider pair exclusions.
    let col2 = backend.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 })).unwrap();
    backend.set_body_pair_excluded(bob_id, d_bob, true).unwrap();
    backend.set_collider_pair_excluded(col, col2, true).unwrap();
}

#[test]
fn space_devices_thrusters_reaction_wheels_gnc_and_orbital_field_step_through_backend() {
    let mut backend = MollaBackend::new_cpu().unwrap();
    backend.set_gravity(DVec3::ZERO);

    let mut sat_desc = BodyDesc::dynamic().pose(Pose::from_translation(DVec3::new(0.0, 10.0, 0.0)));
    sat_desc.additional_mass = Some(MassProps {
        mass: 50.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(10.0)),
    });
    let sat = backend.insert_body(sat_desc);

    // 1. Reaction wheel spins up and exchanges angular momentum with the spacecraft body.
    let wheel = backend
        .insert_reaction_wheel(ReactionWheelDesc {
            body: sat,
            axis: DVec3::Z,
            inertia: 0.5,
            max_torque: 5.0,
            max_speed: 200.0,
            initial_speed: 0.0,
            gimbal: None,
        })
        .unwrap();
    backend
        .command_reaction_wheel(wheel, ReactionWheelCommand::Torque(2.0))
        .unwrap();

    // 2. Thruster pushes along +X.
    let thruster = backend
        .insert_thruster(ThrusterDesc::ideal(sat, Pose::IDENTITY, 100.0))
        .unwrap();
    backend.set_thruster_throttle(thruster, 0.5).unwrap();

    // 3. Clohessy-Wiltshire orbital field exerts radial tidal force at y = 10 m.
    backend
        .set_orbital_field(OrbitalFieldDesc::ClohessyWiltshire {
            mean_motion: 0.00113,
            radial_axis: DVec3::Y,
            along_track_axis: DVec3::X,
            origin: DVec3::ZERO,
            gravity_gradient: true,
        })
        .unwrap();

    for _ in 0..30 {
        backend.step(&|_, _| false).unwrap();
    }
    let body = backend.body(sat).unwrap();
    assert!(body.linvel().x > 0.1, "thruster accelerated spacecraft: {:?}", body.linvel());
    assert!(body.angvel().z < -0.01, "reaction wheel counter-torqued body: {:?}", body.angvel());
    let t_out = backend.thruster_output(thruster).unwrap();
    assert!((t_out.thrust - 50.0).abs() < 1e-6);
    let rw_out = backend.reaction_wheel_output(wheel).unwrap();
    assert!(rw_out.speed > 0.1 && rw_out.momentum > 0.0);
    let orb_out = backend.orbital_output(sat).unwrap();
    assert!(orb_out.force.length() > 0.0);

    // 4. 6-DOF spacecraft GNC RateHold arrests the angular velocity using the reaction wheel.
    backend.set_thruster_throttle(thruster, 0.0).unwrap();
    let gnc = backend
        .insert_spacecraft(SpacecraftDesc {
            body: sat,
            frame: Pose::IDENTITY,
            thrusters: vec![thruster],
            reaction_wheels: vec![wheel],
            limits: SpacecraftLimits::default(),
        })
        .unwrap();
    backend
        .command_spacecraft(
            gnc,
            SpacecraftCommand::RateHold {
                linear_velocity: DVec3::ZERO,
                angular_velocity: DVec3::ZERO,
            },
        )
        .unwrap();
    let spin_before = backend.body(sat).unwrap().angvel().z.abs();
    for _ in 0..120 {
        backend.step(&|_, _| false).unwrap();
    }
    let spin_after = backend.body(sat).unwrap().angvel().z.abs();
    assert!(spin_after < spin_before * 0.5, "GNC damped spin: {spin_before} -> {spin_after}");
    assert!(backend.spacecraft_output(gnc).is_some());

    backend.remove_device(gnc);
    backend.remove_device(wheel);
    backend.remove_device(thruster);
}

#[test]
fn attachment_pair_exclusions_preserve_authored_filters_and_sync_to_scene() {
    let mut world = crate::physics::PhysicsWorld::default();
    let a = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(0.0, 2.0, 0.0))));
    let b = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(0.0, 2.1, 0.0))));
    let c = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(0.0, 2.2, 0.0))));
    world.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 }).parent(a)).unwrap();
    world.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 }).parent(b)).unwrap();
    world.insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 }).parent(c)).unwrap();

    world.filter_pair(a, b);
    world.set_attachment_pair_excluded(a, b, true);
    world.set_attachment_pair_excluded(a, c, true);
    assert!(world.attachment_filtered_pairs.contains(&(a, b)));
    assert!(world.attachment_filtered_pairs.contains(&(a, c)));

    // Detaching removes the attachment exclusion for (a, c) while keeping authored (a, b).
    world.set_attachment_pair_excluded(a, b, false);
    world.set_attachment_pair_excluded(a, c, false);
    assert!(!world.attachment_filtered_pairs.contains(&(a, b)));
    assert!(!world.attachment_filtered_pairs.contains(&(a, c)));
    assert!(world.filtered_pairs.contains(&(a, b)));
}

#[test]
#[ignore = "requires GPU adapter"]
fn gpu_backend_steps_contacts_exclusions_devices_wheels_tracks_and_breakage() {
    // 1. Contacts + attachment pair exclusions + devices + breakage in PhysicsWorld on GPU.
    let backend = MollaBackend::new_gpu_default().expect("GPU MollaBackend");
    assert!(backend.is_gpu());
    assert_eq!(backend.name(), "molla-gpu");
    let mut world = crate::physics::PhysicsWorld::with_backend(Box::new(backend));
    world.set_settings(SolverSettings {
        dt: 1.0 / 120.0,
        solver_iterations: 16,
        internal_iterations: 2,
    });

    let ground_body = world.insert_body(BodyDesc::fixed());
    let ground_col = world
        .insert_collider(
            ColliderDesc::new(Shape::Cuboid { half_extents: DVec3::new(30.0, 0.1, 30.0) })
                .translation(DVec3::new(0.0, -0.1, 0.0))
                .friction(0.85)
                .parent(ground_body),
        )
        .unwrap();

    // Landed ball collides with ground; ghost ball is attachment-excluded from ground and falls through.
    let landed = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(-4.0, 0.35, 0.0))));
    world
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 }).parent(landed))
        .unwrap();
    let ghost = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(-6.0, 0.35, 0.0))));
    world
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.2 }).parent(ghost))
        .unwrap();
    world.set_attachment_pair_excluded(ghost, ground_body, true);

    // Thruster + reaction wheel on a free body high above ground.
    let sat = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(10.0, 10.0, 0.0))));
    let thruster = world
        .insert_thruster(ThrusterDesc::ideal(sat, Pose::IDENTITY, 40.0))
        .unwrap();
    world.set_thruster_throttle(thruster, 1.0).unwrap();
    let rw = world
        .insert_reaction_wheel(ReactionWheelDesc {
            body: sat,
            axis: DVec3::Z,
            inertia: 0.5,
            max_torque: 5.0,
            max_speed: 200.0,
            initial_speed: 0.0,
            gimbal: None,
        })
        .unwrap();
    world
        .command_reaction_wheel(rw, ReactionWheelCommand::Torque(2.0))
        .unwrap();

    // Breakable joint supporting a heavy weight.
    let anchor = world.insert_body(BodyDesc::fixed().pose(Pose::from_translation(DVec3::new(0.0, 6.0, -5.0))));
    let mut weight_desc = BodyDesc::dynamic().pose(Pose::from_translation(DVec3::new(0.0, 5.0, -5.0)));
    weight_desc.additional_mass = Some(MassProps {
        mass: 50.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(2.0)),
    });
    let weight = world.insert_body(weight_desc);
    let mut break_joint = JointDesc::new(
        JointKind::Fixed,
        Pose::IDENTITY,
        Pose::from_translation(DVec3::Y),
    );
    break_joint.break_limits = Some(BreakLimits { force: Some(50.0), torque: None });
    let fragile = world.insert_joint(Some(anchor), weight, break_joint).unwrap();

    // Wheeled chassis on ground_col (excluded from geometric contact via register_wheel_ground).
    world.register_wheel_ground(ground_col, None).unwrap();
    let mut chassis_desc = BodyDesc::dynamic().pose(Pose::from_translation(DVec3::new(0.0, 0.49, 4.0)));
    chassis_desc.additional_mass = Some(MassProps {
        mass: 80.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(10.0)),
    });
    let chassis = world.insert_body(chassis_desc);
    let chassis_rail = JointDesc::new(
        JointKind::Prismatic { axis: DVec3::X },
        Pose::from_translation(DVec3::new(0.0, 0.49, 4.0)),
        Pose::IDENTITY,
    );
    world.insert_joint(None, chassis, chassis_rail).unwrap();
    let mut wheel_desc = BodyDesc::dynamic().pose(Pose::from_translation(DVec3::new(0.0, 0.49, 4.0)));
    wheel_desc.additional_mass = Some(MassProps {
        mass: 10.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(1.0)),
    });
    let wheel = world.insert_body(wheel_desc);
    world
        .insert_collider(ColliderDesc::new(Shape::Ball { radius: 0.5 }).parent(wheel))
        .unwrap();
    let mut spin_desc = JointDesc::new(
        JointKind::Revolute { axis: -DVec3::Z },
        Pose::IDENTITY,
        Pose::IDENTITY,
    );
    spin_desc.motors.push(MotorDesc {
        axis: JointAxis::AngX,
        model: Some(MotorModel::Force),
        target: Some(MotorTarget::Velocity { target: 6.0, damping: 40.0 }),
        max_force: Some(250.0),
    });
    let spin = world.insert_joint(Some(chassis), wheel, spin_desc).unwrap();
    world
        .configure_wheel(WheelForceDesc {
            body: wheel,
            joint: spin,
            local_hub: DVec3::ZERO,
            forward: DVec3::X,
            radius: 0.5,
            supported_mass: 90.0,
            tyre: None,
        })
        .unwrap();

    for _ in 0..60 {
        world.step();
    }

    assert!(
        world.body(landed).unwrap().position().translation.y > 0.1,
        "landed ball should rest on GPU ground: {:?}",
        world.body(landed).unwrap().position().translation
    );
    assert!(
        world.body(ghost).unwrap().position().translation.y < -0.5,
        "attachment-excluded ghost ball should pass through GPU ground: {:?}",
        world.body(ghost).unwrap().position().translation
    );
    assert!(
        world.body(sat).unwrap().linvel().x > 1.0 && world.body(sat).unwrap().angvel().z < -0.05,
        "GPU thruster and reaction wheel should drive free body"
    );
    let broken = world.drain_joint_break_events();
    assert!(
        broken.iter().any(|e| e.joint == fragile),
        "fragile joint should break on GPU"
    );
    assert!(
        world.body(chassis).unwrap().position().translation.x > 0.1,
        "GPU wheel should drive chassis forward: {:?}",
        world.body(chassis).unwrap().position().translation
    );
    let w_out = world.wheel_output(wheel).expect("GPU wheel output");
    assert!(w_out.in_contact && w_out.normal_force > 100.0, "{w_out:?}");

    // 2. Continuous track on a separate GPU PhysicsWorld.
    let track_backend = MollaBackend::new_gpu_default().expect("GPU track MollaBackend");
    let mut track_world = crate::physics::PhysicsWorld::with_backend(Box::new(track_backend));
    track_world.set_settings(SolverSettings {
        dt: 1.0 / 120.0,
        solver_iterations: 16,
        internal_iterations: 2,
    });
    track_world
        .insert_collider(
            ColliderDesc::new(Shape::Cuboid { half_extents: DVec3::new(20.0, 0.1, 20.0) })
                .translation(DVec3::new(0.0, -0.1, 0.0))
                .friction(0.85),
        )
        .unwrap();
    let mut carrier_desc = BodyDesc::dynamic().pose(Pose::from_translation(DVec3::Y * 0.2));
    carrier_desc.additional_mass = Some(MassProps {
        mass: 500.0,
        local_com: DVec3::ZERO,
        inertia: Inertia::Principal(DVec3::splat(80.0)),
    });
    let carrier = track_world.insert_body(carrier_desc);
    let mut sprockets = Vec::new();
    for side in [-1.0, 1.0] {
        let contact = track_world
            .insert_collider(
                ColliderDesc::new(Shape::Cuboid { half_extents: DVec3::new(0.09, 0.06, 0.54) })
                    .translation(DVec3::new(side * 0.41, -0.08, 0.0))
                    .friction(0.0)
                    .parent(carrier),
            )
            .unwrap();
        let offset = DVec3::new(side * 0.41, 0.28, -0.4);
        let mut s_desc = BodyDesc::dynamic().pose(Pose::from_translation(DVec3::Y * 0.2 + offset));
        s_desc.additional_mass = Some(MassProps {
            mass: 8.0,
            local_com: DVec3::ZERO,
            inertia: Inertia::Principal(DVec3::splat(0.3)),
        });
        let sprocket = track_world.insert_body(s_desc);
        let joint = track_world
            .insert_joint(
                Some(carrier),
                sprocket,
                JointDesc::new(
                    JointKind::Revolute { axis: DVec3::X },
                    Pose::from_translation(offset),
                    Pose::IDENTITY,
                ),
            )
            .unwrap();
        track_world
            .configure_track(TrackForceDesc {
                carrier,
                sprocket,
                joint,
                contact_colliders: vec![contact],
                local_axle: DVec3::X,
                local_forward: DVec3::Z,
                pitch_radius: 0.111,
                longitudinal_friction: 1.0,
                lateral_friction: 0.9,
                slip_damping: 20_000.0,
                max_torque: 500.0,
                max_power: 4_000.0,
                speed_gain: 80.0,
            })
            .unwrap();
        sprockets.push(sprocket);
    }
    for step_idx in 0..30 {
        track_world.backend.step(&|_, _| false).unwrap_or_else(|e| panic!("settle step {step_idx} failed: {e}"));
    }
    let start_z = track_world.body(carrier).unwrap().position().translation.z;
    for &s in &sprockets {
        track_world.set_track_speed(s, 0.5).unwrap();
    }
    for step_idx in 0..90 {
        track_world.backend.step(&|_, _| false).unwrap_or_else(|e| panic!("drive step {step_idx} failed: {e}"));
    }
    let delta_z = track_world.body(carrier).unwrap().position().translation.z - start_z;
    let t_out = track_world.track_output(sprockets[0]).expect("GPU track output");
    assert!(
        delta_z > 0.1,
        "GPU Gearbox tracks should advance carrier: delta_z={delta_z} pos={:?} vel={:?} t_out={t_out:?} contacts={}",
        track_world.body(carrier).unwrap().position().translation,
        track_world.body(carrier).unwrap().linvel(),
        track_world.contacts().len(),
    );
    assert!(t_out.contacts > 0 && t_out.travel > 0.1, "{t_out:?}");
}

#[test]
#[ignore = "requires GPU adapter"]
fn default_env_backend_runs_gpu_on_heightfield_trimesh_convex_hull_and_round_cylinder() {
    // Default `from_env()` must pick GPU when a GPU adapter is present.
    let mut world = crate::physics::PhysicsWorld::from_env();
    assert_eq!(world.name(), "molla-gpu", "Gearbox physics should default to GPU");

    // 1. Heightfield terrain at y = 0.
    let hf = world
        .insert_collider(
            ColliderDesc::new(Shape::Heightfield {
                heights: vec![0.0; 9],
                rows: 3,
                cols: 3,
                scale: DVec3::new(40.0, 1.0, 40.0),
            })
            .friction(0.8),
        )
        .unwrap();

    // 2. Static TriMesh rock slab sitting above y = 0 at x = 4.
    let rock_verts = vec![
        DVec3::new(-1.0, 0.0, -1.0),
        DVec3::new(1.0, 0.0, -1.0),
        DVec3::new(1.0, 0.0, 1.0),
        DVec3::new(-1.0, 0.0, 1.0),
        DVec3::new(-1.0, 0.5, -1.0),
        DVec3::new(1.0, 0.5, -1.0),
        DVec3::new(1.0, 0.5, 1.0),
        DVec3::new(-1.0, 0.5, 1.0),
    ];
    let rock_idx = vec![
        [4, 6, 5], [4, 7, 6], // top face (+Y)
        [0, 1, 2], [0, 2, 3],
        [0, 4, 5], [0, 5, 1],
        [2, 6, 7], [2, 7, 3],
        [1, 5, 6], [1, 6, 2],
        [3, 7, 4], [3, 4, 0],
    ];
    world
        .insert_collider(
            ColliderDesc::new(Shape::TriMesh { vertices: rock_verts, indices: rock_idx })
                .translation(DVec3::new(4.0, 0.0, 0.0))
                .friction(0.7),
        )
        .unwrap();

    // 3. Dynamic ConvexHull body dropped onto the Heightfield terrain.
    let hull_pts = vec![
        DVec3::new(-0.3, -0.3, -0.3),
        DVec3::new(0.3, -0.3, -0.3),
        DVec3::new(0.3, -0.3, 0.3),
        DVec3::new(-0.3, -0.3, 0.3),
        DVec3::new(-0.3, 0.3, -0.3),
        DVec3::new(0.3, 0.3, -0.3),
        DVec3::new(0.3, 0.3, 0.3),
        DVec3::new(-0.3, 0.3, 0.3),
    ];
    let hull_body = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(0.0, 0.6, 0.0))));
    world
        .insert_collider(ColliderDesc::new(Shape::ConvexHull { points: hull_pts }).parent(hull_body))
        .unwrap();

    // 4. Dynamic RoundCylinder body dropped onto the TriMesh rock slab.
    let cyl_body = world.insert_body(dynamic().pose(Pose::from_translation(DVec3::new(4.0, 1.0, 0.0))));
    world
        .insert_collider(
            ColliderDesc::new(Shape::RoundCylinder {
                half_height: 0.25,
                radius: 0.2,
                border_radius: 0.03,
            })
            .parent(cyl_body),
        )
        .unwrap();

    // 5. Also verify registered wheel ground exclusion coexists with non-wheel Heightfield contacts.
    world.register_wheel_ground(hf, None).unwrap();

    for _ in 0..90 {
        world.step();
    }

    let hull_y = world.body(hull_body).unwrap().position().translation.y;
    let cyl_y = world.body(cyl_body).unwrap().position().translation.y;
    assert!(
        hull_y > 0.2 && hull_y < 0.55,
        "ConvexHull should rest on Heightfield on GPU: y={hull_y}"
    );
    assert!(
        cyl_y > 0.65 && cyl_y < 1.0,
        "RoundCylinder should rest on TriMesh rock slab on GPU: y={cyl_y}"
    );
}
