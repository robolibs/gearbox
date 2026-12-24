use bevy::prelude::*;

use super::{PhysicsWorld, backend::Pose, convert::{quat_to_d, vec3_to_d}, markers::UsdRigidBody};

pub(super) fn sync_kinematic_transforms(
    mut physics: ResMut<PhysicsWorld>,
    bodies: Query<(Entity, &UsdRigidBody)>,
    transforms: Query<&Transform>,
    parents: Query<&ChildOf>,
    sites: Query<&crate::globe::Site>,
) {
    let poses: Vec<_> = bodies.iter().filter_map(|(entity, body)| {
        if !body.enabled || !body.kinematic { return None; }
        let handle = *physics.entity_to_body.get(&entity)?;
        let transform = crate::globe::transform_in_site(entity, &parents, &transforms, &sites).compute_transform();
        let region = gearbox_globe::physics_offset(crate::globe::site_of(entity, &parents, &sites));
        let mut translation = vec3_to_d(transform.translation);
        translation.x += region.x;
        let pose = Pose { translation, rotation: quat_to_d(transform.rotation) };
        (physics.body(handle)?.position() != pose).then_some((handle, pose))
    }).collect();
    if !poses.is_empty() {
        match physics.set_body_poses(&poses, true) {
            Ok(()) => physics.sync_collider_positions(),
            Err(error) => warn!("gearbox-physics: kinematic poses rejected: {error}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::ecs::system::RunSystemOnce;
    use crate::physics::backend::{BodyDesc, BodyKind, DVec3};

    #[test]
    fn bird_package_parses_and_samples_with_native_usd_reader() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/animals/lapwing/lapwing.usdz");
        let stage = openusd::usd::Stage::builder()
            .schema_registry(openusd_schemas::schema_registry()).open(path.to_str().unwrap()).unwrap();
        for (motion, mesh) in [("idle", "Continuous_body_neck_head"), ("walk", "Scaled_leg_and_toes_L"),
            ("peck", "Bill_eyes_and_crest"), ("flap", "Spread_wing_L")] {
            usd_bevy::authoring::set_variant(&stage, "/bird", "motion", motion).unwrap();
            let mesh = openusd::sdf::path(&format!("/bird/geometry/{mesh}")).unwrap();
            let a = usd_bevy::read::skel::skinned_points_at(&stage, &mesh, Some(0.)).unwrap().unwrap();
            let b = usd_bevy::read::skel::skinned_points_at(&stage, &mesh, Some(3.)).unwrap().unwrap();
            assert_eq!(a.len(), b.len());
            assert_ne!(a, b, "{motion} must animate with the native reader");
            assert!(b.iter().flatten().all(|v| v.is_finite()));
            usd_bevy::read::skel::gpu_skin_sample(&stage, &mesh, Some(3.)).unwrap();
        }
    }

    #[test]
    fn moving_root_carries_kinematic_body_without_moving_dynamic_body() {
        let mut world = World::new();
        let root = world.spawn(Transform::from_xyz(8., 2., 3.)).id();
        let child = world.spawn((Transform::from_xyz(1., 0., 0.), ChildOf(root),
            UsdRigidBody { enabled: true, kinematic: true, ..default() })).id();
        let dynamic = world.spawn((Transform::from_xyz(20., 0., 0.),
            UsdRigidBody { enabled: true, kinematic: false, ..default() })).id();
        let mut physics = PhysicsWorld::from_env();
        let mut desc = BodyDesc::fixed();
        desc.kind = BodyKind::Kinematic;
        let body = physics.insert_body(desc);
        let free = physics.insert_body(BodyDesc::dynamic());
        physics.entity_to_body.insert(child, body);
        physics.entity_to_body.insert(dynamic, free);
        world.insert_resource(physics);
        world.run_system_once(sync_kinematic_transforms).unwrap();
        let physics = world.resource::<PhysicsWorld>();
        assert!((physics.body(body).unwrap().position().translation-DVec3::new(9.,2.,3.)).length() < 1e-6);
        assert_eq!(physics.body(free).unwrap().position().translation, DVec3::ZERO);
    }
}
