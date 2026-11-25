//! The planet's own frame and the sites on it.
//!
//! The root grid is fixed to the planet, its origin at the planet's centre.
//! A site is a grid tangent to the surface with its own Y up: machines, ground
//! and grass live in a site's coordinates, so nothing in a site knows it is on
//! a globe. The camera is the floating origin inside the site it looks at, and
//! the planet and every other site are placed around it in high precision.
//! All sites share one physics world, each in its own region of it.

use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;
use big_space::prelude::*;
use gearbox_globe::{Datum, Geodetic, Terrain};

/// Edge of the planet frame's cells.
const PLANET_CELL_M: f32 = 10_000.0;
/// A site is one cell, wide enough to hold the view out to orbit: inside it
/// the view's frame and the site's are the same.
const SITE_CELL_M: f32 = 1.0e9;

pub struct GlobePlugin;

impl Plugin for GlobePlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((BigSpaceDefaultPlugins, crate::propagation::DirtyPropagationPlugin))
            .init_resource::<Goto>()
            .add_systems(PreStartup, spawn_globe)
            .add_systems(PreUpdate, adopt_loaded_roots)
            .add_systems(
                Update,
                (
                    reanchor_machines,
                    join_watched_site,
                    travel,
                    orient_sky,
                    seat_planet,
                    tell_planet_where_we_are,
                    publish_view_place,
                    take_fields_layout,
                )
                    .chain()
                    .before(crate::terrain::TerrainUpdates),
            );
    }
}

/// Marks a site's grid; `0` indexes [`Sites`].
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Site(pub usize);

#[derive(Clone, Debug)]
pub struct SiteEntry {
    pub entity: Entity,
    pub name: String,
    pub frame: Datum,
}

/// Every site on the planet; the first is home and the view is in `current`.
#[derive(Resource)]
pub struct Sites {
    pub root: Entity,
    pub list: Vec<SiteEntry>,
    pub current: usize,
    pub land: Terrain,
    /// Frames the view left with nothing in them, oldest first, to be used again.
    pub spare: Vec<usize>,
}

impl Sites {
    pub fn home(&self) -> &SiteEntry {
        &self.list[0]
    }

    pub fn current(&self) -> &SiteEntry {
        &self.list[self.current]
    }

    /// Height of the land in site `index`'s frame.
    pub fn height(&self, index: usize, x: f32, z: f32) -> f32 {
        self.land.local_height(&self.list[index].frame, x as f64, z as f64)
    }

    /// A place in the current site's frame, said as a place on the planet with
    /// its height measured from the ground rather than the ellipsoid.
    pub fn place_of(&self, local: Vec3) -> Geodetic {
        let mut place = self.current().frame.geodetic(local.as_dvec3());
        place.altitude = (local.y - self.height(self.current, local.x, local.z)).max(0.0) as f64;
        place
    }
}

/// The components that stand a site's grid on the planet.
pub fn site_bundle(index: usize, name: &str, frame: &Datum, root: Entity) -> impl Bundle {
    let (cell, local) = Grid::new(PLANET_CELL_M, 0.0).translation_to_grid(frame.origin);
    (
        Name::new(format!("Site {name}")),
        Site(index),
        BigGridBundle {
            transform: Transform::from_translation(local).with_rotation(frame.rotation.as_quat()),
            cell,
            grid: Grid::new(SITE_CELL_M, 0.0),
            ..default()
        },
        ChildOf(root),
    )
}

/// Where on Earth the world starts: `GEARBOX_DATUM="lat,lon"` in degrees, else
/// the field outside Amsterdam the GNSS has always reported.
pub(crate) fn home_datum() -> Datum {
    let given = std::env::var("GEARBOX_DATUM").ok().and_then(|value| {
        let (lat, lon) = value.split_once(',')?;
        Some((lat.trim().parse::<f64>().ok()?, lon.trim().parse::<f64>().ok()?))
    });
    let (latitude, longitude) = given.unwrap_or(gearbox_globe::Body::active().home());
    Datum::at(latitude, longitude)
}

fn spawn_globe(mut commands: Commands) {
    let root = commands
        .spawn((
            Name::new("Planet frame"),
            BigSpaceRootBundle { grid: Grid::new(PLANET_CELL_M, 0.0), ..default() },
        ))
        .id();
    let frame = home_datum();
    gearbox_api::set_home_place(frame.latitude, frame.longitude);
    let entity = commands.spawn(site_bundle(0, "home", &frame, root)).id();
    let sites = Sites {
        root,
        list: vec![SiteEntry { entity, name: "home".into(), frame }],
        current: 0,
        land: Terrain::new(&frame),
        spare: Vec::new(),
    };
    publish_frames(&sites);
    // The globe renderer refines its quadtree against the grid the sites hang
    // in, and its selector reads this whether or not a planet is drawn.
    commands.insert_resource(gearbox_planet::planet::RootGrid(root));
    commands.insert_resource(sites);
}

static CURRENT_SITE: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// The site the view is in, for code with no access to [`Sites`].
pub fn current_site() -> usize {
    CURRENT_SITE.load(std::sync::atomic::Ordering::Relaxed)
}

pub(crate) fn set_current_site(index: usize) {
    CURRENT_SITE.store(index, std::sync::atomic::Ordering::Relaxed);
}

/// A physics position as its site sees it: the site, and the place in it.
pub fn site_local(x: f64, y: f64, z: f64) -> (usize, [f64; 3]) {
    let site = gearbox_globe::region_of_physics(x);
    (site, [x - gearbox_globe::physics_offset(site).x, y, z])
}

/// The site an entity stands in: the nearest [`Site`] above it, home if none.
pub fn site_of(entity: Entity, parents: &Query<&ChildOf>, sites: &Query<&Site>) -> usize {
    std::iter::once(entity)
        .chain(parents.iter_ancestors(entity))
        .find_map(|e| sites.get(e).ok())
        .map_or(0, |site| site.0)
}

/// An entity's transform in its site's frame: its chain of local transforms
/// up to, and not including, the site's grid.
pub fn transform_in_site(
    entity: Entity,
    parents: &Query<&ChildOf>,
    transforms: &Query<&Transform>,
    sites: &Query<&Site>,
) -> GlobalTransform {
    let mut chain = GlobalTransform::from(transforms.get(entity).copied().unwrap_or_default());
    for ancestor in parents.iter_ancestors(entity) {
        if sites.contains(ancestor) {
            break;
        }
        chain = GlobalTransform::from(transforms.get(ancestor).copied().unwrap_or_default()) * chain;
    }
    chain
}

/// Tells the globe renderer where the camera is, in the planet's own frame.
///
/// The camera lives inside a site's grid, whose cells are 1e9 m, while the
/// planet frame's are 10 km. Read against the planet frame the camera's own
/// cell means something else entirely, and the globe put itself a hundred
/// thousand radii away and switched off as too far to draw. A site knows its
/// own place on Earth, so the answer is exact rather than inferred: the
/// camera's place in the site, carried out to ECEF, which is the planet
/// frame's origin and axes.
fn tell_planet_where_we_are(
    mut commands: Commands,
    sites: Res<Sites>,
    camera: Query<(&Transform, &CellCoord, &ChildOf), With<Camera3d>>,
    site_of: Query<&Site>,
) {
    let Ok((transform, cell, parent)) = camera.single() else {
        return;
    };
    let Ok(site) = site_of.get(parent.parent()) else {
        return;
    };
    let Some(entry) = sites.list.get(site.0) else {
        return;
    };
    let local = DVec3::new(
        cell.x as f64 * f64::from(SITE_CELL_M) + f64::from(transform.translation.x),
        cell.y as f64 * f64::from(SITE_CELL_M) + f64::from(transform.translation.y),
        cell.z as f64 * f64::from(SITE_CELL_M) + f64::from(transform.translation.z),
    );
    commands.insert_resource(gearbox_planet::planet::CameraAt {
        position: entry.frame.to_ecef(local),
        rotation: (entry.frame.rotation * transform.rotation.as_dquat()).as_quat(),
    });
}

/// A loaded root joins the datum it was placed in, or the one in view if it was
/// placed nowhere in particular. A root the tool API loaded joins home.
fn adopt_loaded_roots(
    mut commands: Commands,
    sites: Res<Sites>,
    roots: Query<(Entity, Option<&InDatum>), (Added<crate::load::LoadedAsset>, Without<ChildOf>)>,
    api_roots: Query<Entity, (Added<gearbox_api::plugin::PendingLoadedUsd>, Without<ChildOf>)>,
) {
    for (root, placed) in &roots {
        let datum = placed.map_or(sites.current, |placed| placed.0.min(sites.list.len() - 1));
        commands.entity(root).insert(ChildOf(sites.list[datum].entity));
    }
    for root in &api_roots {
        commands.entity(root).insert(ChildOf(sites.list[0].entity));
    }
}

/// A site is left for another once the view rests this far from where it
/// touches the planet, and an existing site is taken if it touches this near.
/// `GEARBOX_DATUM_REACH_M` shrinks a datum's reach, to watch re-anchoring happen.
fn reach() -> f64 {
    static REACH: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *REACH.get_or_init(|| {
        std::env::var("GEARBOX_DATUM_REACH_M")
            .ok()
            .and_then(|value| value.parse::<f64>().ok())
            .filter(|value| *value > 100.0)
            .unwrap_or(gearbox_globe::DATUM_REACH_M)
    })
}

impl Sites {
    fn nearest(&self, up: DVec3) -> Option<usize> {
        // `up` is an ECEF place on the ground.

        (0..self.list.len())
            .map(|index| (index, self.list[index].frame.ground_distance(up)))
            .filter(|(_, distance)| *distance < (0.6 * reach()))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(index, _)| index)
    }
}

/// A place the view is asked to go: latitude and longitude in degrees, and how
/// far above the ground to stand once there. No height keeps the one it had.
#[derive(Resource, Default)]
pub struct Goto(pub Option<Jump>);

/// Where the view is told to jump to.
#[derive(Clone, Copy, Debug)]
pub struct Jump {
    pub latitude: f64,
    pub longitude: f64,
    pub height_m: Option<f64>,
}

/// Says where the view is, in latitude and longitude, once a frame, so that
/// `/gearbox/info` — and through it `gearbox instance camera where` — can
/// answer without reaching into the ECS.
fn publish_view_place(view: Res<crate::viewer::camera::View>) {
    gearbox_api::set_view_place(gearbox_api::ViewPlace {
        latitude: view.at.latitude,
        longitude: view.at.longitude,
        height_m: view.eye_height_m(),
        distance_m: view.distance_m,
    });
}

/// `GEARBOX_CAMERA_LLA="lat,lon"`: where a scripted view starts.
fn scripted_site() -> Option<Jump> {
    let value = std::env::var("GEARBOX_CAMERA_LLA").ok()?;
    let mut parts = value.split(',').map(str::trim);
    Some(Jump {
        latitude: parts.next()?.parse().ok()?,
        longitude: parts.next()?.parse().ok()?,
        height_m: parts.next().and_then(|height| height.parse().ok()),
    })
}

/// Keeps the ground anchored under the view. The view itself is a place on the
/// planet and never moves because of anything here: this only decides which
/// datum serves it, founding one or reusing a spare when the view has wandered
/// past what the current one can hold flat. A jump asked for over the wire is
/// applied to the view first, and then the datum follows it like any other
/// move.
fn travel(
    mut commands: Commands,
    mut sites: ResMut<Sites>,
    physics: Res<crate::physics::PhysicsWorld>,
    cameras: Query<Entity, With<mara::ui::modules::bevy::ChaseCamera>>,
    layout: Res<gearbox_fields::FieldLayout>,
    mut view: ResMut<crate::viewer::camera::View>,
    mut goto: ResMut<Goto>,
    mut started: Local<bool>,
) {
    let Ok(camera) = cameras.single() else {
        return;
    };
    let asked = goto.0.take().or_else(|| if *started { None } else { scripted_site() });
    *started = true;
    if let Some(jump) = asked {
        view.at = Geodetic::new(jump.latitude, jump.longitude, 0.0);
        if let Some(height) = jump.height_m {
            view.set_eye_height_m(height);
        }
    }
    let here = sites.current;
    let under = Geodetic::new(view.at.latitude, view.at.longitude, 0.0).ecef();
    // While the view is still within reach of the datum it has, nothing to do:
    // founding a new one every time it drifts a metre would rebuild the ground
    // for nothing.
    if asked.is_none() && sites.list[here].frame.ground_distance(under) <= 0.8 * reach() {
        return;
    }
    let occupied = physics.bodies().into_iter().any(|id| {
        physics.body(id).is_some_and(|body| {
            body.is_dynamic() && gearbox_globe::region_of_physics(body.translation().x) == here
        })
    });
    let to = sites.datum_for(&mut commands, under);
    if to == here {
        return;
    }
    if here != 0 && !occupied && !sites.spare.contains(&here) {
        sites.spare.push(here);
    }
    enter_site(&mut commands, &mut sites, &layout, camera, to);
}

static FRAMES: std::sync::RwLock<Vec<Datum>> = std::sync::RwLock::new(Vec::new());
static LAND: std::sync::OnceLock<Terrain> = std::sync::OnceLock::new();

fn publish_frames(sites: &Sites) {
    let _ = LAND.set(sites.land);
    if let Ok(mut frames) = FRAMES.write() {
        *frames = sites.list.iter().map(|site| site.frame).collect();
    }
}

#[cfg(test)]
pub fn set_site_frames(frames: Vec<Datum>) {
    if let Ok(mut current) = FRAMES.write() {
        *current = frames;
    }
}

/// The datum of the site a physics position stands in, and the place in it.
pub fn physics_site(position: DVec3) -> Option<(Datum, DVec3)> {
    let (site, local) = site_local(position.x, position.y, position.z);
    let frame = FRAMES.read().ok()?.get(site).copied()?;
    Some((frame, DVec3::from_array(local)))
}

/// Height of the ground under a place in the physics world, in its own site's
/// frame: the drawn ground where the view is, the land itself anywhere else.
pub fn ground_height_at_physics(x: f64, z: f64) -> f64 {
    let (site, local) = site_local(x, 0.0, z);
    if site == current_site() {
        return crate::world::terrain_height_m(local[0] as f32, local[2] as f32) as f64;
    }
    let frame = FRAMES.read().ok().and_then(|frames| frames.get(site).copied());
    match (frame, LAND.get()) {
        (Some(frame), Some(land)) => land.local_height(&frame, local[0], local[2]) as f64,
        _ => 0.0,
    }
}

/// The fields laid out at home; every other site is open land of the same cover.
#[derive(Resource, Clone)]
struct HomeLayout(gearbox_fields::FieldLayout);

/// A field layout sent over the wire takes over at home, the last of a frame's
/// requests winning; a site away from home keeps only its default cover. One
/// that does not parse or validate is refused with a warning and changes nothing.
fn take_fields_layout(
    mut commands: Commands,
    mut requests: MessageReader<gearbox_api::FieldsLayoutRequest>,
    sites: Res<Sites>,
    profiles: Res<gearbox_fields::FieldProfiles>,
) {
    let Some(request) = requests.read().last() else {
        return;
    };
    let layout: gearbox_fields::FieldLayout = match serde_json::from_str(&request.0) {
        Ok(layout) => layout,
        Err(error) => {
            warn!("fields: layout refused, it does not parse: {error}");
            return;
        }
    };
    let anywhere = gearbox_fields::FieldBounds { min: Vec2::splat(-1.0e7), max: Vec2::splat(1.0e7) };
    if let Err(error) = layout.validate(&profiles, anywhere) {
        warn!("fields: layout refused: {error}");
        return;
    }
    info!(
        "fields: new layout at home, default {}, {} fields, {} ways, {} relief",
        layout.default,
        layout.fields.len(),
        layout.ways.len(),
        layout.relief.len()
    );
    commands.insert_resource(HomeLayout(layout.clone()));
    if sites.current == 0 {
        commands.insert_resource(layout);
    } else {
        commands.insert_resource(gearbox_fields::FieldLayout {
            fields: Vec::new(),
            ways: Vec::new(),
            relief: Vec::new(),
            ..layout
        });
    }
}

fn enter_site(
    commands: &mut Commands,
    sites: &mut Sites,
    layout: &gearbox_fields::FieldLayout,
    camera: Entity,
    to: usize,
) {
    if sites.current == 0 {
        commands.insert_resource(HomeLayout(layout.clone()));
    }
    sites.current = to;
    set_current_site(to);
    publish_frames(sites);
    commands.entity(camera).insert((ChildOf(sites.list[to].entity), CellCoord::default()));
    commands.queue(move |world: &mut World| {
        let Some(home) = world.get_resource::<HomeLayout>().cloned() else {
            return;
        };
        // Only the home site is laid out; elsewhere the default cover stands
        // alone, so its roads have nothing to cross either.
        let (fields, ways, relief) = if to == 0 {
            (home.0.fields.clone(), home.0.ways.clone(), home.0.relief.clone())
        } else {
            (Vec::new(), Vec::new(), Vec::new())
        };
        world.insert_resource(gearbox_fields::FieldLayout {
            default: home.0.default,
            default_friction: home.0.default_friction,
            default_moisture: home.0.default_moisture,
            fields,
            ways,
            relief,
        });
    });
    info!("globe: view now in site `{}` ({} sites)", sites.list[to].name, sites.list.len());
}

/// Flying to a machine, or following one, takes the view to the machine's site.
fn join_watched_site(
    mut commands: Commands,
    mut sites: ResMut<Sites>,
    layout: Res<gearbox_fields::FieldLayout>,
    follow: Res<crate::viewer::state::FollowTarget>,
    mut fly: ResMut<crate::viewer::state::ChaseCameraFly>,
    mut view: ResMut<crate::viewer::camera::View>,
    cameras: Query<Entity, With<mara::ui::modules::bevy::ChaseCamera>>,
    parents: Query<&ChildOf>,
    transforms: Query<&Transform>,
    grids: Query<&Site>,
) {
    let followed = follow.machine.as_ref().map(|machine| machine.scene_root);
    let Some(watched) = fly.target.as_ref().map(|target| target.body).or(followed) else {
        return;
    };
    let to = site_of(watched, &parents, &grids);
    let Ok(camera) = cameras.single() else {
        return;
    };
    if to == sites.current || to >= sites.list.len() {
        return;
    }
    // Across the planet there is no path worth flying: the view cuts over.
    fly.target = None;
    let here = transform_in_site(watched, &parents, &transforms, &grids).translation();
    let on_earth = sites.list[to].frame.geodetic(here.as_dvec3());
    view.at.latitude = on_earth.latitude;
    view.at.longitude = on_earth.longitude;
    view.at.altitude = (here.y - sites.height(to, here.x, here.z)).max(0.0) as f64;
    enter_site(&mut commands, &mut sites, &layout, camera, to);
}

/// The sun and the weather are the planet's: the sky of a site is theirs as
/// seen from where it stands.
fn orient_sky(sites: Res<Sites>, mut weather: ResMut<bevy_weather::WeatherSettings>) {
    // The sun is set for home's sky, so home's frame stands for the planet's.
    let rotation = (sites.home().frame.rotation.inverse() * sites.current().frame.rotation).as_quat();
    if weather.planet_from_site != rotation {
        weather.planet_from_site = rotation;
    }
}

/// The sphere drawn for the planet.
#[derive(Component)]
pub struct PlanetBall;

/// The Earth is an ellipsoid and the drawn planet a sphere, so the sphere is
/// seated to touch the ground under the datum in view, where it is looked at.
fn seat_planet(
    sites: Res<Sites>,
    mut balls: Query<(&mut Transform, &mut CellCoord), With<PlanetBall>>,
    mut seated: Local<Option<DVec3>>,
) {
    let datum = sites.current().frame;
    if *seated == Some(datum.origin) {
        return;
    }
    let centre = datum.origin - datum.up() * datum.body.radius_m();
    for (mut transform, mut cell) in &mut balls {
        let (new_cell, local) = Grid::new(PLANET_CELL_M, 0.0).translation_to_grid(centre);
        *cell = new_cell;
        transform.translation = local;
        transform.rotation = datum.rotation.as_quat();
        *seated = Some(datum.origin);
    }
}

/// Where on Earth a place in datum `region`'s frame is: its latitude,
/// longitude and altitude, the same in ECEF, and the datum's own anchor.
pub struct EarthPlace {
    pub geodetic: Geodetic,
    pub ecef: DVec3,
    pub datum: Datum,
}

pub fn earth_place(region: usize, local: [f64; 3]) -> Option<EarthPlace> {
    let datum = FRAMES.read().ok()?.get(region).copied()?;
    let ecef = datum.to_ecef(DVec3::from_array(local));
    Some(EarthPlace { geodetic: Geodetic::of_ecef(ecef), ecef, datum })
}

/// Put on a loaded root: the datum it was placed in.
#[derive(Component, Clone, Copy)]
pub struct InDatum(pub usize);

impl Sites {
    /// The datum that serves an ECEF place on the ground: the nearest one in
    /// reach, else a new one anchored there.
    pub fn datum_for(&mut self, commands: &mut Commands, ground: DVec3) -> usize {
        if let Some(index) = self.nearest(ground) {
            self.spare.retain(|spare| *spare != index);
            return index;
        }
        let frame = Datum::under(ground);
        // The oldest spare frame is moved here, once a newer spare shows that
        // nothing of it is still being drawn.
        if self.spare.len() >= 2 {
            let index = self.spare.remove(0);
            let (cell, local) = Grid::new(PLANET_CELL_M, 0.0).translation_to_grid(frame.origin);
            commands.entity(self.list[index].entity).insert((
                cell,
                Transform::from_translation(local).with_rotation(frame.rotation.as_quat()),
            ));
            self.list[index].frame = frame;
            publish_frames(self);
            return index;
        }
        let index = self.list.len();
        let name = format!("datum-{index}");
        let entity = commands.spawn(site_bundle(index, &name, &frame, self.root)).id();
        self.list.push(SiteEntry { entity, name, frame });
        publish_frames(self);
        index
    }

    /// Where a request lands: `lla` if given, else `at` as metres north, up
    /// and east of home. Returns the datum and the place in its frame; a
    /// height of zero means on the ground.
    pub fn place(
        &mut self,
        commands: &mut Commands,
        lla: Option<Geodetic>,
        at: Vec3,
    ) -> (usize, Vec3, Geodetic) {
        let asked = lla.unwrap_or_else(|| {
            let mut there = self.home().frame.geodetic(at.as_dvec3());
            there.altitude = at.y as f64;
            there
        });
        let ground = Geodetic::new(asked.latitude, asked.longitude, 0.0).ecef();
        let region = self.datum_for(commands, ground);
        let local = self.list[region].frame.from_ecef(ground);
        let (x, z) = (local.x as f32, local.z as f32);
        let y = if asked.altitude.abs() < 0.001 { self.height(region, x, z) } else { asked.altitude as f32 };
        (region, Vec3::new(x, y, z), asked)
    }
}

/// A machine that has gone far from its datum is given a new one where it is,
/// so it can go on forever: its bodies, and whatever is hitched to it, are
/// re-expressed in the new datum through ECEF, velocities and all. Nothing
/// about where it is on Earth changes.
fn reanchor_machines(
    mut commands: Commands,
    mut sites: ResMut<Sites>,
    mut physics: ResMut<crate::physics::PhysicsWorld>,
    parents: Query<&ChildOf>,
    loaded: Query<(), With<crate::load::LoadedAsset>>,
    mut transforms: Query<&mut Transform>,
) {
    const TOGETHER_M: f64 = 1_000.0;
    let strayed = physics.bodies().into_iter().find_map(|id| {
        let body = physics.body(id)?;
        let at = body.translation();
        let (region, local) = site_local(at.x, at.y, at.z);
        (body.is_dynamic() && region < sites.list.len() && local[0].hypot(local[2]) > 0.8 * reach())
            .then_some((region, DVec3::from_array(local)))
    });
    let Some((from_region, trigger)) = strayed else {
        return;
    };
    let from = sites.list[from_region].frame;
    let under = from.geodetic(trigger);
    let ground = Geodetic::new(under.latitude, under.longitude, 0.0).ecef();
    let to_region = sites.datum_for(&mut commands, ground);
    if to_region == from_region {
        return;
    }
    let into = sites.list[to_region].frame;
    let turn = into.rotation.inverse() * from.rotation;
    let (from_x, to_x) = (
        gearbox_globe::physics_offset(from_region).x,
        gearbox_globe::physics_offset(to_region).x,
    );
    let physics = physics.as_mut();
    let carried_here: Vec<(Entity, crate::physics::backend::BodyId)> = physics
        .entity_to_body
        .iter()
        .filter(|(_, handle)| {
            physics.body(**handle).is_some_and(|body| {
                let at = body.translation();
                let (region, local) = site_local(at.x, at.y, at.z);
                region == from_region && (DVec3::from_array(local) - trigger).length() < TOGETHER_M
            })
        })
        .map(|(entity, handle)| (*entity, *handle))
        .collect();
    let moved: Vec<Entity> = carried_here.iter().map(|(entity, _)| *entity).collect();
    // A machine is an articulation, so its bodies move as one batch: carried
    // over one at a time, each move drags the joints of the ones not yet moved.
    let mut poses = Vec::with_capacity(carried_here.len());
    let mut spun = Vec::with_capacity(carried_here.len());
    for (_, handle) in &carried_here {
        let Some(body) = physics.body(*handle) else {
            continue;
        };
        let pose = body.position();
        let local = DVec3::new(pose.translation.x - from_x, pose.translation.y, pose.translation.z);
        let carried = into.from_ecef(from.to_ecef(local));
        let spin = |v: crate::physics::backend::DVec3| {
            let turned = turn * DVec3::new(v.x, v.y, v.z);
            crate::physics::backend::DVec3::new(turned.x, turned.y, turned.z)
        };
        let q = turn * DQuat::from_xyzw(pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w);
        poses.push((
            *handle,
            crate::physics::backend::Pose::new(
                crate::physics::backend::DVec3::new(carried.x + to_x, carried.y, carried.z),
                crate::physics::backend::DQuat::from_xyzw(q.x, q.y, q.z, q.w),
            ),
        ));
        spun.push((*handle, spin(body.linvel()), spin(body.angvel())));
    }
    if let Err(error) = physics.set_body_poses(&poses, false) {
        warn!("gearbox-globe: carrying bodies to the new datum was rejected: {error}");
        return;
    }
    for (handle, linvel, angvel) in spun {
        if let Some(body) = physics.body_mut(handle) {
            body.set_linvel(linvel, true);
            body.set_angvel(angvel, true);
        }
    }
    // The roots the bodies hang from change datum with them.
    let mut roots: Vec<Entity> = moved
        .iter()
        .filter_map(|entity| {
            std::iter::once(*entity).chain(parents.iter_ancestors(*entity)).find(|e| loaded.contains(*e))
        })
        .collect();
    roots.sort();
    roots.dedup();
    for root in roots {
        if let Ok(mut transform) = transforms.get_mut(root) {
            let carried = into.from_ecef(from.to_ecef(transform.translation.as_dvec3()));
            transform.translation = carried.as_vec3();
            transform.rotation = turn.as_quat() * transform.rotation;
        }
        commands.entity(root).insert((ChildOf(sites.list[to_region].entity), InDatum(to_region)));
    }
    info!(
        "globe: {} bodies re-anchored to datum {:.5}, {:.5}",
        moved.len(),
        into.latitude,
        into.longitude
    );
}

static MACHINE_DATUMS: std::sync::RwLock<Option<std::collections::HashMap<String, Datum>>> =
    std::sync::RwLock::new(None);

/// A machine's own datum: the fixed anchor its reported x, y, z are measured
/// from, north, up and east. It is where the machine was put down unless the
/// request named another, and it never moves; the frames the simulation
/// works in are a separate matter and never show.
pub fn set_machine_datum(machine: &str, datum: Datum) {
    if let Ok(mut datums) = MACHINE_DATUMS.write() {
        datums.get_or_insert_with(Default::default).insert(machine.to_string(), datum);
    }
}

pub fn machine_datum(machine: &str) -> Option<Datum> {
    MACHINE_DATUMS.read().ok()?.as_ref()?.get(machine).copied()
}
