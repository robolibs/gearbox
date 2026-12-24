//! USD loads over the bus. Machine loads are queued for the binary's
//! machine loader; every other category is spawned here.

use std::collections::HashMap;

use bevy::ecs::entity::Entities;
use bevy::prelude::*;

use super::{GearboxBus, SimResetRequest, UsdAssetRoot};
use crate::wire::*;

mod motion;
use motion::Motion;

/// Machine-category loads waiting for the binary's loader, which also
/// registers controller metadata.
#[derive(Resource, Default)]
pub struct MachineLoadQueue(pub Vec<UsdLoad>);

/// Ids of machines to unload, drained by the binary's loader; a delete
/// that names nothing loaded here is assumed to name a machine.
#[derive(Resource, Default)]
pub struct MachineDeleteQueue(pub Vec<String>);

/// Pending scene-load handle for a non-machine USD.
#[derive(Component)]
pub struct PendingLoadedUsd {
    pub handle: Handle<usd_bevy::UsdScene>,
    pub load_id: String,
}

struct LoadedUsdEntry {
    entity: Entity,
    signature: (String, Vec<(String, String, String)>),
    motion: Option<Motion>,
}

#[derive(Resource, Default)]
struct LoaderState {
    entities: HashMap<String, LoadedUsdEntry>,
    tombstones: HashMap<String, String>,
}

pub struct UsdLoaderPlugin;

#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ApplyUsdMotion;

impl Plugin for UsdLoaderPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<MachineLoadQueue>()
            .init_resource::<MachineDeleteQueue>()
            .init_resource::<LoaderState>()
            .add_systems(
                Update,
                (
                    serve_usd_loads,
                    instantiate_pending,
                    clear_on_reset,
                ),
            )
            .add_systems(
                PostUpdate,
                (
                    apply_motion.in_set(ApplyUsdMotion).before(bevy::transform::TransformSystems::Propagate),
                    refresh_props.after(bevy::transform::TransformSystems::Propagate),
                ),
            );
    }
}

fn refresh_props(
    state: Res<LoaderState>,
    mut objects: ResMut<super::SceneObjects>,
    transforms: Query<(&GlobalTransform, &Name)>,
) {
    let mut out: Vec<SceneObject> = state
        .entities
        .iter()
        .filter_map(|(id, entry)| {
            let (transform, name) = transforms.get(entry.entity).ok()?;
            let t = transform.translation();
            let (_, yaw, _) = transform.rotation().to_euler(EulerRot::YXZ);
            let kind = if name.as_str().starts_with("UsdWorld[") {
                object_kind::TERRAIN
            } else {
                object_kind::PROP
            };
            Some(SceneObject {
                x: t.x,
                y: t.y,
                z: t.z,
                yaw_deg: yaw.to_degrees(),
                kind,
                props: Props::from_pairs(&[
                    ("id", id.as_str()),
                    ("path", &entry.signature.0),
                    ("link", "base_link"),
                ])
                .into_bytes(),
            })
        })
        .collect();
    out.sort_by_key(|o| o.props().get("id"));
    objects.props = out;
}

fn apply_motion(
    state: Res<LoaderState>,
    clock: Option<Res<super::DrawClock>>,
    mut roots: Query<(&mut Transform, &mut usd_bevy::instance::UsdInstanceTime)>,
) {
    let Some(now) = clock.and_then(|clock| clock.0) else { return };
    for entry in state.entities.values() {
        let Some(motion) = &entry.motion else { continue };
        let Ok((mut transform, mut animation)) = roots.get_mut(entry.entity) else { continue };
        let (xyz, yaw) = motion.pose(now);
        transform.translation = xyz;
        transform.rotation = Quat::from_rotation_y(yaw.to_radians());
        animation.current = motion.time_code(now);
    }
}

fn serve_usd_loads(
    mut commands: Commands,
    bus: Option<ResMut<GearboxBus>>,
    mut state: ResMut<LoaderState>,
    mut machine_queue: ResMut<MachineLoadQueue>,
    mut machine_deletes: ResMut<MachineDeleteQueue>,
    asset_server: Res<AssetServer>,
    asset_root: Option<Res<UsdAssetRoot>>,
    live: &Entities,
    mut transforms: Query<&mut Transform>,
    clock: Option<Res<super::DrawClock>>,
) {
    let Some(mut bus) = bus else { return };
    let state = state.as_mut();
    let mut events = Vec::new();
    bus.host.serve_usd_delete(|req| {
        let id = req.id();
        match state.entities.remove(&id) {
            Some(entry) => {
                commands.entity(entry.entity).try_despawn();
                events.push(SceneEvent::new(event_kind::REMOVED, &id));
            }
            None => machine_deletes.0.push(id.clone()),
        }
        state.tombstones.insert(id.clone(), String::new());
        Status::ok()
    });
    bus.host.serve_usd_load(|req| {
        if req.is_machine() {
            if req.remove() || req.delete() {
                machine_deletes.0.push(req.id());
            } else {
                machine_queue.0.push(req);
            }
            return Status::ok();
        }
        let id = req.id();
        if id.is_empty() {
            return Status::err(code::USAGE, "load needs an `id`");
        }
        if state
            .entities
            .get(&id)
            .is_some_and(|entry| !live.contains(entry.entity))
        {
            state.entities.remove(&id);
        }
        if req.remove() || req.delete() {
            if let Some(entry) = state.entities.remove(&id) {
                commands.entity(entry.entity).try_despawn();
            }
            if req.delete() {
                state.tombstones.insert(id.clone(), String::new());
            } else if !req.nonce().is_empty() {
                state.tombstones.insert(id.clone(), req.nonce());
            }
            events.push(SceneEvent::new(event_kind::REMOVED, &id));
            return Status::ok();
        }
        if state.tombstones.get(&id).is_some_and(|n| n.is_empty()) {
            return Status::err(code::REFUSED, "id was deleted; pick a new id");
        }
        let nonce = req.nonce();
        if !nonce.is_empty() {
            if state.tombstones.get(&id).is_some_and(|n| n == &nonce) {
                return Status::err(code::REFUSED, "stale load for a removed nonce");
            }
            state.tombstones.remove(&id);
        }
        let Some(path) = req.path() else {
            return Status::err(code::USAGE, "load needs a `path`");
        };
        let signature = (path.clone(), req.variants());
        let animation_time = req.props().get("animation_time");
        let animation_time = match animation_time.as_deref().map(str::parse::<f64>).transpose() {
            Ok(value) if value.is_none_or(f64::is_finite) => value,
            _ => return Status::err(code::USAGE, "animation_time must be finite"),
        };
        let motion_request = req.props().get("motion_path");
        let mut motion = match motion_request {
            None => None,
            Some(text) => {
                let phase = req.props().get("motion_phase_zero").and_then(|v| v.parse::<f64>().ok());
                match phase.and_then(|phase| Motion::parse(&text, phase)) {
                    Some(motion) if clock.as_ref().is_some_and(|clock| clock.0.is_some()) => Some(motion),
                    _ => return Status::err(code::USAGE, "motion_path needs ordered finite keys, motion_phase_zero and a sim clock"),
                }
            }
        };
        if let Some(entry) = state.entities.get_mut(&id).filter(|entry| entry.signature == signature
            || (motion.is_some() && entry.signature.0 == signature.0))
        {
            let entity = entry.entity;
            if entry.signature != signature {
                commands.entity(entity).insert(usd_bevy::instance::UsdInstanceOverrides {
                    variants: signature.1.clone(),
                    attributes: Vec::new(),
                });
                entry.signature = signature;
            }
            if let (Some(motion), Ok(transform), Some(now)) =
                (motion.as_mut(), transforms.get(entity), clock.as_ref().and_then(|c| c.0))
            {
                motion.handoff(now, entry.motion.as_ref(), transform);
            } else if let Ok(mut transform) = transforms.get_mut(entity) {
                transform.translation.x = req.x;
                transform.translation.z = req.z;
                if req.props().get("update_height").as_deref() == Some("true") {
                    transform.translation.y = req.y;
                }
                transform.rotation = Quat::from_rotation_y(req.yaw_deg.to_radians());
            }
            if entry.motion.is_none() && motion.is_some() {
                commands.entity(entity).insert(usd_bevy::instance::UsdInstanceTime { current: animation_time.unwrap_or(0.) });
            } else if let Some(current) = animation_time.filter(|_| motion.is_none()) {
                commands.entity(entity).insert(usd_bevy::instance::UsdInstanceTime { current });
            }
            entry.motion = motion;
            return Status::ok();
        }
        if let Some(entry) = state.entities.remove(&id) {
            commands.entity(entry.entity).try_despawn();
        }
        let Some(root) = asset_root.as_deref() else {
            return Status::err(code::ERROR, "no asset root registered");
        };
        let asset_file = if std::path::Path::new(&path).is_absolute() {
            std::path::PathBuf::from(&path)
        } else {
            root.0.join(&path)
        };
        let overrides = usd_bevy::instance::UsdInstanceOverrides {
            variants: req.variants(),
            attributes: Vec::new(),
        };
        // The asset root is `/`, and usd_bevy wants source-relative paths.
        let handle: Handle<usd_bevy::UsdScene> = asset_server.load(
            asset_file
                .to_string_lossy()
                .trim_start_matches('/')
                .to_string(),
        );
        let is_world = matches!(req.category, category::WORLD | category::TERRAIN);
        let name = if is_world {
            format!("UsdWorld[{id}]::pending")
        } else {
            format!("UsdLoad[{id}]::pending")
        };
        info!(
            "gearbox-api: load `{id}` category={} USD `{path}`",
            category::name(req.category)
        );
        let entity = commands
            .spawn((
                Name::new(name),
                Transform {
                    translation: Vec3::new(req.x, req.y, req.z),
                    rotation: Quat::from_rotation_y(req.yaw_deg.to_radians()),
                    ..default()
                },
                Visibility::default(),
                usd_bevy::UsdSceneRoot(handle.clone()),
                overrides,
                PendingLoadedUsd {
                    handle,
                    load_id: id.clone(),
                },
            ))
            .id();
        if let Some(current) = animation_time.or_else(|| motion.as_ref().map(|_| 0.)) {
            commands.entity(entity).insert(usd_bevy::instance::UsdInstanceTime { current });
        }
        state
            .entities
            .insert(id, LoadedUsdEntry { entity, signature, motion });
        Status::ok()
    });
    for ev in events {
        bus.publish_event(ev);
    }
}

/// usd_bevy projects a `UsdSceneRoot` itself; this only reports when it is
/// ready or failed.
fn instantiate_pending(
    mut commands: Commands,
    bus: Option<ResMut<GearboxBus>>,
    pending: Query<(
        Entity,
        &PendingLoadedUsd,
        &Transform,
        Option<&usd_bevy::UsdSceneState>,
    )>,
) {
    let mut bus = bus;
    for (entity, pend, transform, state) in pending.iter() {
        match state {
            Some(usd_bevy::UsdSceneState::Ready) => {
                info!("gearbox-api: instantiated USD load `{}`", pend.load_id);
                commands.entity(entity).remove::<PendingLoadedUsd>();
                if let Some(bus) = bus.as_deref_mut() {
                    let t = transform.translation;
                    bus.publish_event(
                        SceneEvent::new(event_kind::LOADED, &pend.load_id).at(t.x, t.y, t.z),
                    );
                }
            }
            Some(usd_bevy::UsdSceneState::Failed(err)) => {
                error!("gearbox-api: USD load FAILED for `{}`: {err}", pend.load_id);
                commands.entity(entity).remove::<PendingLoadedUsd>();
            }
            _ => {}
        }
    }
}

fn clear_on_reset(
    mut messages: MessageReader<SimResetRequest>,
    mut commands: Commands,
    mut state: ResMut<LoaderState>,
) {
    let scopes: Vec<u32> = messages.read().map(|m| m.scope).collect();
    if scopes.is_empty() {
        return;
    }
    if !scopes
        .iter()
        .any(|s| matches!(*s, clear_scope::ALL | clear_scope::PROPS))
    {
        return;
    }
    state.tombstones.clear();
    for (_id, entry) in state.entities.drain() {
        commands.entity(entry.entity).try_despawn();
    }
}
