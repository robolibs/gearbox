use bevy::prelude::*;
use big_space::prelude::CellCoord;
use gearbox_globe::{Body, Geodetic};

#[path = "../examples/mars_greenhouse/scenario.rs"]
mod scenario;

pub(crate) use scenario::design::AccessTour;
pub(crate) use scenario::view::{Action, dispatch, status};

#[derive(Resource, Default)]
pub(crate) struct AresState {
    pub error: Option<String>,
}

pub(crate) struct AresPlugin {
    pub launch: bool,
}

impl Plugin for AresPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<AresState>();
        scenario::view::configure_shared(app);
        if self.launch {
            app.add_systems(PostStartup, begin);
        }
    }
}

pub(crate) fn begin(world: &mut World) {
    if Body::active() != Body::Mars || status(world).is_some() {
        return;
    }
    let sites = world.resource::<crate::globe::Sites>();
    let y = sites.height(0, 0.0, 0.0);
    let home = sites.home().entity;
    let root = world
        .spawn((
            Name::new("Ares Greenhouse"),
            Transform::from_xyz(0.0, y, 0.0),
            CellCoord::default(),
            Visibility::default(),
            ChildOf(home),
        ))
        .id();
    if let Err(error) = scenario::view::begin_shared(world, root) {
        world.despawn(root);
        let message = format!("{error:#}");
        tracing::error!("Ares greenhouse did not load: {message}");
        world.resource_mut::<AresState>().error = Some(message);
        return;
    }
    world.resource_mut::<AresState>().error = None;
    world.resource_mut::<gearbox_api::PhysicsActive>().0 = true;
    focus(world);
    tracing::info!("Ares greenhouse installed in the Gearbox viewport");
}

pub(crate) fn focus(world: &mut World) {
    let home = world.resource::<crate::globe::Sites>().home().frame;
    let mut view = world.resource_mut::<crate::viewer::camera::View>();
    view.at = Geodetic::new(home.latitude, home.longitude, 3.1);
    view.bearing_deg = 139.0;
    view.pitch_deg = 27.0;
    view.distance_m = 30.0;
}

#[cfg(test)]
mod tests {
    use super::*;
    use usd_bevy::{UsdScene, UsdSceneRoot};

    #[test]
    fn ares_reuses_the_existing_camera_and_sites_its_usds_under_one_root() {
        let mut app = App::new();
        scenario::view::configure_shared(&mut app);
        let world = app.world_mut();
        world.init_resource::<Assets<Mesh>>();
        world.init_resource::<Assets<StandardMaterial>>();
        world.init_resource::<Assets<Image>>();
        world.init_resource::<Assets<UsdScene>>();
        let camera = world.spawn(Camera3d::default()).id();
        let root = world.spawn((Transform::default(), Visibility::default())).id();

        scenario::view::begin_shared(world, root).unwrap();
        assert_eq!(world.query_filtered::<Entity, With<Camera3d>>().single(world).unwrap(), camera);
        let mut roots = world.query_filtered::<&ChildOf, With<UsdSceneRoot>>();
        assert_eq!(roots.iter(world).count(), 30);
        assert!(roots.iter(world).all(|node| node.parent() == root));
        dispatch(world, Action::Cutaway);
        assert!(status(world).unwrap().cutaway);
    }
}
