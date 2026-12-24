//! Shared Bevy PBR studio scene, orbit camera, and Molla-to-USD transform sync.

use std::collections::HashMap;
use std::path::Path;

use bevy::input::mouse::MouseWheel;
use bevy::prelude::*;
use molla_math::{Quat as MQuat, Transform as MTransform, Vec3 as MVec3};
use usd_bevy::{UsdScene, UsdSceneRoot};

/// Convert Molla Z-up position to Bevy Y-up position (`+90 deg` about X? `-90 deg` about X:
/// `(x, y, z) -> (x, z, -y)` matching OpenUSD `upAxis = "Z"` projection).
#[inline]
pub fn z_up_to_y_up_vec(p: MVec3) -> Vec3 {
    Vec3::new(p.x as f32, p.z as f32, -p.y as f32)
}

/// Convert Molla Z-up quaternion to Bevy Y-up quaternion.
#[inline]
pub fn z_up_to_y_up_quat(q: MQuat) -> Quat {
    let basis = Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    let q_z = Quat::from_xyzw(q.x as f32, q.y as f32, q.z as f32, q.w as f32);
    (basis * q_z).normalize()
}

/// Convert Molla Z-up transform to Bevy Y-up transform (plus optional world offset).
#[inline]
pub fn z_up_to_y_up_transform(tf: MTransform, world_offset: Vec3) -> Transform {
    Transform {
        translation: world_offset + z_up_to_y_up_vec(tf.position),
        rotation: z_up_to_y_up_quat(tf.rotation),
        scale: Vec3::ONE,
    }
}

/// Spawn a USD/USDA file via `usd_bevy` at `root_transform`.
#[allow(dead_code)]
pub fn spawn_usd_stage(
    commands: &mut Commands,
    scenes: &mut Assets<UsdScene>,
    path: &Path,
    root_transform: Transform,
) -> Result<Entity, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let source = usd_bevy::UsdSource::new(path, bytes)
        .map_err(|e| format!("UsdSource {}: {e}", path.display()))?;
    let handle = scenes.add(UsdScene {
        source,
        textures: default(),
    });
    Ok(commands
        .spawn((
            root_transform,
            Visibility::default(),
            UsdSceneRoot(handle),
        ))
        .id())
}

/// Orbit/pan/zoom camera component.
#[derive(Component)]
pub struct OrbitCamera {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub min_dist: f32,
    pub max_dist: f32,
}

impl OrbitCamera {
    pub fn transform(&self) -> Transform {
        let dir = Vec3::new(
            self.yaw.sin() * self.pitch.cos(),
            self.pitch.sin(),
            self.yaw.cos() * self.pitch.cos(),
        );
        let eye = self.target + dir * self.distance;
        Transform::from_translation(eye).looking_at(self.target, Vec3::Y)
    }
}

/// Spawn a clean 3-point PBR studio (floor, key/fill/rim lights, orbit camera).
pub fn spawn_studio(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    cam: OrbitCamera,
    floor_radius: f32,
) {
    commands.insert_resource(ClearColor(Color::srgb(0.055, 0.068, 0.092)));
    commands.insert_resource(GlobalAmbientLight {
        color: Color::srgb(0.82, 0.88, 1.0),
        brightness: 420.0,
        ..default()
    });

    // Camera.
    let tf = cam.transform();
    commands.spawn((Camera3d::default(), tf, cam));

    // Studio floor disc.
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(floor_radius, 0.02))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.11, 0.13, 0.17),
            perceptual_roughness: 0.62,
            metallic: 0.08,
            ..default()
        })),
        Transform::from_xyz(0.0, -0.011, 0.0),
    ));

    // Key light with shadows.
    commands.spawn((
        DirectionalLight {
            illuminance: 14_000.0,
            shadow_maps_enabled: true,
            color: Color::srgb(1.0, 0.98, 0.94),
            ..default()
        },
        Transform::from_xyz(2.5, 4.5, 3.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // Cool fill light.
    commands.spawn((
        DirectionalLight {
            illuminance: 4_500.0,
            shadow_maps_enabled: false,
            color: Color::srgb(0.72, 0.85, 1.0),
            ..default()
        },
        Transform::from_xyz(-3.0, 2.5, -2.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // Warm rim light.
    commands.spawn((
        PointLight {
            intensity: 120_000.0,
            range: 25.0,
            color: Color::srgb(1.0, 0.86, 0.72),
            ..default()
        },
        Transform::from_xyz(-1.5, 2.2, 2.8),
    ));
}

pub fn orbit_camera_system(
    time: Res<Time>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    windows: Query<&Window>,
    mut wheel: MessageReader<MouseWheel>,
    mut last_cursor: Local<Option<Vec2>>,
    mut query: Query<(&mut OrbitCamera, &mut Transform)>,
) {
    let cur = windows.single().ok().and_then(|w| w.cursor_position());
    let delta = match (cur, *last_cursor) {
        (Some(c), Some(prev)) => c - prev,
        _ => Vec2::ZERO,
    };
    *last_cursor = cur;

    let mut scroll = 0.0_f32;
    for ev in wheel.read() {
        scroll += ev.y;
    }

    let dt = time.delta_secs();
    for (mut cam, mut tf) in &mut query {
        // Mouse orbit (left-drag) and pan (right or middle drag), Wayland-safe via cursor_position.
        if buttons.pressed(MouseButton::Left) && delta != Vec2::ZERO {
            cam.yaw -= delta.x * 0.0075;
            cam.pitch = (cam.pitch + delta.y * 0.0075).clamp(-1.25, 1.48);
        }
        if (buttons.pressed(MouseButton::Right) || buttons.pressed(MouseButton::Middle))
            && delta != Vec2::ZERO
        {
            let right = tf.right().as_vec3();
            let up = tf.up().as_vec3();
            let s = cam.distance * 0.0018;
            cam.target -= right * (delta.x * s);
            cam.target += up * (delta.y * s);
        }
        if scroll.abs() > 0.0 {
            cam.distance = (cam.distance * (-scroll * 0.12).exp()).clamp(cam.min_dist, cam.max_dist);
        }

        // Keyboard orbit/zoom fallback (Arrow keys / WASD + Q/E).
        let rot_speed = 1.6 * dt;
        if keys.pressed(KeyCode::ArrowLeft) || keys.pressed(KeyCode::KeyA) {
            cam.yaw -= rot_speed;
        }
        if keys.pressed(KeyCode::ArrowRight) || keys.pressed(KeyCode::KeyD) {
            cam.yaw += rot_speed;
        }
        if keys.pressed(KeyCode::ArrowUp) || keys.pressed(KeyCode::KeyW) {
            cam.pitch = (cam.pitch + rot_speed).clamp(-1.25, 1.48);
        }
        if keys.pressed(KeyCode::ArrowDown) || keys.pressed(KeyCode::KeyS) {
            cam.pitch = (cam.pitch - rot_speed).clamp(-1.25, 1.48);
        }
        if keys.pressed(KeyCode::KeyQ) || keys.pressed(KeyCode::Minus) {
            cam.distance = (cam.distance * (1.0 + 1.2 * dt)).clamp(cam.min_dist, cam.max_dist);
        }
        if keys.pressed(KeyCode::KeyE) || keys.pressed(KeyCode::Equal) {
            cam.distance = (cam.distance * (1.0 - 1.2 * dt)).clamp(cam.min_dist, cam.max_dist);
        }
        *tf = cam.transform();
    }
}

/// Write Molla Z-up body world poses into Bevy USD link entities (handles both
/// flat and nested USD prim hierarchies cleanly, ancestors before descendants).
#[allow(dead_code)]
pub fn sync_molla_bodies_to_entities<F: bevy::ecs::query::QueryFilter>(
    body_q: &[MTransform],
    mapping: &[(usize, Entity)],
    world_offset: Vec3,
    parents: &Query<&ChildOf>,
    transforms: &mut Query<&mut Transform, F>,
) {
    // Compute world poses in Bevy Y-up for every mapped entity first.
    let mut desired_world: HashMap<Entity, Transform> = HashMap::with_capacity(mapping.len());
    for &(body_idx, entity) in mapping {
        desired_world.insert(entity, z_up_to_y_up_transform(body_q[body_idx], world_offset));
    }

    // Sort ancestors before descendants so parent transforms are up-to-date.
    let mut ordered: Vec<(usize, Entity)> = mapping.to_vec();
    ordered.sort_by_key(|&(_, e)| parents.iter_ancestors(e).count());

    let mut resolved_global: HashMap<Entity, Transform> = HashMap::with_capacity(mapping.len());
    for (_, entity) in ordered {
        let target_world = desired_world[&entity];
        let parent_world = compute_parent_world(entity, parents, &resolved_global, transforms);
        let inv_rot = parent_world.rotation.inverse();
        let local_rot = (inv_rot * target_world.rotation).normalize();
        let local_pos = inv_rot * (target_world.translation - parent_world.translation);
        if let Ok(mut tf) = transforms.get_mut(entity) {
            tf.translation = local_pos;
            tf.rotation = local_rot;
        }
        resolved_global.insert(entity, target_world);
    }
}

fn compute_parent_world<F: bevy::ecs::query::QueryFilter>(
    entity: Entity,
    parents: &Query<&ChildOf>,
    resolved: &HashMap<Entity, Transform>,
    transforms: &Query<&mut Transform, F>,
) -> Transform {
    let Ok(parent) = parents.get(entity) else {
        return Transform::IDENTITY;
    };
    let p = parent.parent();
    if let Some(&w) = resolved.get(&p) {
        return w;
    }
    let grand = compute_parent_world(p, parents, resolved, transforms);
    let local = transforms.get(p).map(|t| *t).unwrap_or(Transform::IDENTITY);
    Transform {
        translation: grand.translation + grand.rotation * (grand.scale * local.translation),
        rotation: (grand.rotation * local.rotation).normalize(),
        scale: grand.scale * local.scale,
    }
}
