//! Per-field materials, track textures, surface assignment, and vegetation streaming.

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replacement_preserves_surface_parts_of_retiring_terrain() {
        let mut world = World::new();
        let old_root = world.spawn_empty().id();
        let new_root = world.spawn_empty().id();
        let old_tile = world.spawn(ChildOf(old_root)).id();
        let new_tile = world.spawn(ChildOf(new_root)).id();
        let old_part = world.spawn(ChildOf(old_tile)).id();
        let new_part = world.spawn(ChildOf(new_tile)).id();
        world.entity_mut(old_tile).insert(SurfaceParts(vec![old_part]));
        world.entity_mut(new_tile).insert(SurfaceParts(vec![new_part]));
        invalidate_surface_parts(&mut world, new_root);
        assert!(world.get_entity(old_part).is_ok());
        assert_eq!(world.get::<SurfaceParts>(old_tile).unwrap().0, vec![old_part]);
        assert!(world.get_entity(new_part).is_err());
        assert!(world.get::<SurfaceParts>(new_tile).is_none());
        world.entity_mut(old_root).despawn();
        assert!(world.get_entity(old_part).is_err());
    }

    fn plot(name: &str, profile: &str, min: [f32; 2], max: [f32; 2]) -> FieldSpec {
        FieldSpec {
            name: name.into(),
            profile: profile.into(),
            min,
            max,
            wear: None,
            way: Vec::new(),
            way_width: None,
            tyre: None,
            friction: None,
            moisture: None,
            yaw: 0.0,
        }
    }

    fn road(name: &str, points: Vec<[f32; 2]>, wear: f32) -> crate::layout::WaySpec {
        crate::layout::WaySpec { name: name.into(), points, width: 6.0, wear, tyre: None }
    }

    // Which line wears a field is settled in one expression, and it has three
    // jobs at once: a field's own way, a road laid over the layout, and both
    // together where a road crosses a lane.
    #[test]
    fn a_field_takes_its_own_way_and_any_road_that_crosses_it() {
        let profiles = bevy::platform::collections::HashMap::default();
        let plain = plot("plain", "grassland", [0.0, 0.0], [100.0, 100.0]);
        let mut laned = plain.clone();
        laned.way = vec![[10.0, 0.0], [10.0, 100.0]];
        laned.way_width = Some(5.0);
        laned.wear = Some(0.9);
        let across = road("across", vec![[0.0, 50.0], [100.0, 50.0]], 0.4);
        let far = road("far", vec![[0.0, 900.0], [100.0, 900.0]], 0.4);

        // Nothing named and nothing crossing: nothing wears it at all.
        let bare = placed_of(&[plain.clone()], &profiles, &[], &plain);
        assert_eq!(bare.way.points(), 0);
        assert!(!bare.worn());

        // A road crossing a plain field lends it both its line and its wear.
        let crossed = placed_of(&[plain.clone()], &profiles, &[across.clone()], &plain);
        assert_eq!(crossed.way.points(), 2);
        assert_eq!(crossed.tread().z, 0.4);

        // A road that misses it leaves it alone.
        let missed = placed_of(&[plain.clone()], &profiles, &[far], &plain);
        assert_eq!(missed.way.points(), 0);
        assert!(!missed.worn());

        // Its own way comes first and the road joins as the second line, each
        // still worn its own amount: a faint track crossing a made road is two
        // roads meeting, not one road that cannot make up its mind.
        let both = placed_of(&[laned.clone()], &profiles, &[across], &laned);
        assert_eq!(both.way.points(), 4);
        assert_eq!(both.way.packed().2.y, 2.5, "its own half width leads");
        assert_eq!((both.tread().z, both.tread().w), (0.9, 0.4));
    }

    // A field that says it is worn but bends no line through itself is worn all
    // over — a yard, a gateway. One that bends a line is worn along that line
    // only, so its own `wear` must not also wash the whole rectangle.
    #[test]
    fn a_field_wear_without_a_line_wears_the_whole_field() {
        let profiles = bevy::platform::collections::HashMap::default();
        let mut yard = plot("yard", "grassland", [0.0, 0.0], [40.0, 40.0]);
        yard.wear = Some(0.7);
        let all_over = placed_of(&[yard.clone()], &profiles, &[], &yard);
        assert_eq!(all_over.way.points(), 0);
        assert_eq!(all_over.tread().z, 0.7);

        let mut lane = yard.clone();
        lane.way = vec![[20.0, 0.0], [20.0, 40.0]];
        let along = placed_of(&[lane.clone()], &profiles, &[], &lane);
        assert_eq!(along.wear, None, "the line carries it now");
        assert_eq!(along.tread().z, 0.7);
    }

    // The wash exists to hide the join between two different covers. Applied to
    // a join between two of the same it does the opposite: both sides flatten
    // their last metre towards one colour and the seam becomes visible. The
    // background is cut into regions round every field, so this is the common
    // case, not the rare one.
    #[test]
    fn the_same_cover_either_side_washes_nothing() {
        let cover = |name: &str| match name {
            "grassland" => Some((Vec4::new(0.1, 0.2, 0.05, 1.0), 1.3)),
            "track" => Some((Vec4::new(0.11, 0.07, 0.04, 1.0), 0.8)),
            _ => None,
        };
        let west = plot("west", "grassland", [-100.0, -50.0], [0.0, 50.0]);
        let middle = plot("middle", "grassland", [0.0, -50.0], [40.0, 50.0]);
        let east = plot("east", "track", [40.0, -50.0], [46.0, 50.0]);
        let specs = [west, middle.clone(), east];

        let (tint, reach) = neighbours_of(&specs, &middle, cover);
        // West is more of the same meadow: nothing to blend towards.
        assert_eq!(tint[0], Vec4::ZERO);
        assert_eq!(reach[0], 0.0);
        // East is a track, so that side washes by the softer of the two borders.
        assert_eq!(tint[1], cover("track").unwrap().0);
        assert_eq!(reach[1], 0.8);
        // Nothing north or south of it at all.
        assert_eq!((reach[2], reach[3]), (0.0, 0.0));
    }

    #[test]
    fn a_corner_touch_is_not_a_shared_side() {
        let cover = |_: &str| Some((Vec4::ONE, 1.0));
        let mine = plot("mine", "grassland", [0.0, 0.0], [10.0, 10.0]);
        let corner = plot("corner", "track", [10.0, 10.0], [20.0, 20.0]);
        let (_, reach) = neighbours_of(&[mine.clone(), corner], &mine, cover);
        assert_eq!(reach, [0.0; 4]);
    }

    const START: f32 = 4.0;
    const END: f32 = 32.0;
    fn density(distance: f32) -> f32 {
        let radial = ((END - distance) / (END - START)).clamp(0.0, 1.0);
        let projected = START / distance.max(START);
        (radial * projected).powi(2)
    }
    fn budget(capacity: f32, distance: f32) -> u32 {
        instance_budget(capacity, distance, START, END, true)
    }
    fn chunk_nearest_distance(x: i32, z: i32, eye: Vec2) -> f32 {
        let min = Vec2::new(x as f32, z as f32) * CHUNK_M;
        FieldBounds {
            min,
            max: min + Vec2::splat(CHUNK_M),
        }
        .nearest_distance(eye)
    }
    #[test]
    fn grass_density_decreases_to_zero_at_the_outer_radius() {
        assert_eq!(density(0.0), 1.0);
        assert_eq!(density(START), 1.0);
        assert_eq!(density(END), 0.0);
        assert_eq!(density(END + CHUNK_M), 0.0);
        let midpoint = (START + END) * 0.5;
        assert!((density(midpoint) - 0.25 * (START / midpoint).powi(2)).abs() < 1e-6);
        let mut previous = 1.0;
        for step in 0..=100 {
            let distance = END * step as f32 / 100.0;
            let density = density(distance);
            assert!(density <= previous);
            previous = density;
        }
    }

    #[test]
    fn grass_instance_budget_covers_every_blade_fade_radius() {
        let blades = 1024.0;
        for step in 0..=240 {
            let distance = END * step as f32 / 240.0;
            let budget = budget(blades, distance);
            assert!(budget <= blades as u32);
            for index in budget..blades as u32 {
                let rank = index as f32 / blades;
                let blade_end = START * END / (START + (END - START) * rank.sqrt());
                assert!(distance + 1e-5 >= blade_end);
            }
        }
        assert_eq!(budget(blades, 0.0), blades as u32);
        assert_eq!(budget(blades, END), 0);
        assert_eq!(budget(0.0, 0.0), 0);
    }

    #[test]
    fn secondary_plants_keep_the_gentle_distance_budget() {
        assert_eq!(instance_budget(1024.0, 8.0, 8.0, 24.0, false), 1024);
        assert_eq!(instance_budget(1024.0, 16.0, 8.0, 24.0, false), 256);
        assert_eq!(instance_budget(1024.0, 24.0, 8.0, 24.0, false), 0);
        assert_eq!(instance_budget(1024.0, 16.0, 8.0, 24.0, true), 64);
    }

    fn far_blades() -> VegetationLayer {
        VegetationLayer {
            shader: "",
            template: || Mesh::new(bevy::mesh::PrimitiveTopology::TriangleList, RenderAssetUsages::default()),
            density: 4500.0,
            fade_start: 8.0,
            fade_end: 128.0,
            inverse_square_thinning: true,
            albedo: None,
            lod_band: [32.0, 1.0e9],
            follow_grass: 0.0,
            cutout: false,
            way_only: false,
            worked_only: false,
            blade: None,
            sieve: None,
        }
    }

    #[test]
    fn a_chunk_inside_a_band_issues_only_what_the_band_draws() {
        let layer = far_blades();
        let capacity = 16.0 * 16.0 * layer.density;
        let inside = band_budget(capacity, 0.0, &layer);
        assert_eq!(inside, band_budget(capacity, 32.0 - BAND_MARGIN_M, &layer));
        assert!(inside * 20 < budget_of(capacity, 0.0));
        for step in 0..=400 {
            let distance = 32.0 - BAND_MARGIN_M + step as f32 * 0.25;
            assert!(inside >= budget_of(capacity, distance), "drops blades drawn at {distance} m");
        }
        assert_eq!(band_budget(capacity, 50.0, &layer), budget_of(capacity, 50.0));
    }

    #[test]
    fn a_range_scales_the_fade_and_the_band_but_not_an_open_band_edge() {
        let mut layer = far_blades();
        layer.scale_range(0.5);
        assert_eq!((layer.fade_start, layer.fade_end), (4.0, 64.0));
        assert_eq!(layer.lod_band[0], 16.0);
        let mut open = far_blades();
        open.lod_band = [0.0, f32::MAX];
        open.scale_range(0.5);
        assert_eq!(open.lod_band, [0.0, f32::MAX]);
    }

    fn budget_of(capacity: f32, distance: f32) -> u32 {
        instance_budget(capacity, distance, 8.0, 128.0, true)
    }

    #[test]
    fn chunk_budget_distance_is_conservative_across_boundaries_and_heights() {
        for eye in [
            Vec3::new(-0.1, 0.2, -0.1),
            Vec3::new(0.1, 0.2, 0.1),
            Vec3::new(CHUNK_M - 0.1, 2.0, CHUNK_M),
            Vec3::new(CHUNK_M + 0.1, 2.0, CHUNK_M),
            Vec3::new(0.0, END + 5.0, 0.0),
        ] {
            for cz in -2..=2 {
                for cx in -2..=2 {
                    let nearest = chunk_nearest_distance(cx, cz, Vec2::new(eye.x, eye.z));
                    for (x, z) in [(0.0, 0.0), (0.3, 0.7), (0.5, 0.5), (1.0, 1.0)] {
                        for height in [-8.0, 0.0, 15.0] {
                            let blade = Vec3::new(
                                (cx as f32 + x) * CHUNK_M,
                                height,
                                (cz as f32 + z) * CHUNK_M,
                            );
                            let distance = eye.distance(blade);
                            assert!(nearest <= distance + 1e-5);
                            assert!(budget(1024.0, nearest) >= budget(1024.0, distance));
                        }
                    }
                }
            }
        }
    }
}

use super::geometry::{clip_mesh, mesh_bounds};
use super::layout::{FieldBounds, FieldLayout, FieldSpec};
use super::profile::{FieldProfile, FieldProfiles, GroundSurface, VegetationLayer, WheelMapParams};
use super::render::{FieldGpu, NoVegetation, RenderFields, VegetationChunk, VegetationParams};
use crate::heights::HeightGrid;
use crate::host::{CoverBackdrop, CoverHeights, CoverSurfaceMesh, CoverTerrain, HeightSource};
use bevy::asset::RenderAssetUsages;
use bevy::camera::primitives::{Aabb, Frustum};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
use std::sync::Arc;

const CHUNK_M: f32 = 16.0;
const TRACK_TEXELS_PER_M: f32 = 8.0;
/// The widest wheel-map texture asked of a device, in texels a side. Eight
/// thousand is what the weakest target guarantees.
const MOST_TRACK_TEXELS: u32 = 8192;

pub struct RuntimeField {
    pub entity: Entity,
    pub name: String,
    pub bounds: FieldBounds,
    pub profile: Arc<FieldProfile>,
    pub ground: Arc<dyn GroundSurface>,
    /// How this field is worn, which the layout may set per field rather than
    /// leaving it to the profile. What stands in the ground reads this, so the
    /// grass stops where the ground material says the soil starts.
    pub tread: Vec4,
    /// The line the wheels follow through it, so what stands in the ground
    /// thins along the same curve the ground material wears along.
    pub way: crate::layout::Way,
}

#[derive(Resource)]
pub struct ActiveFields {
    pub terrain: Entity,
    pub space: u64,
    pub fields: Vec<RuntimeField>,
    pub background: Arc<dyn GroundSurface>,
}

#[derive(Resource, Default)]
pub struct VegetationChunks(HashMap<(Entity, usize, i32, i32), Entity>);

#[derive(Component)]
pub struct SurfaceParts(Vec<Entity>);

// Two channels for a wheel map, four where the cover prints tyre tread. The
// map lives on the GPU alone, which hands it over zeroed: filled and uploaded
// from here, its hundred-odd megabytes would stall the frame they are made in.
fn track_image(width: u32, height: u32, tread: bool) -> Image {
    let format = if tread { TextureFormat::Rgba16Uint } else { TextureFormat::Rg16Uint };
    let mut image = Image::new_uninit(
        Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        format,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_descriptor.usage =
        TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST | TextureUsages::COPY_SRC;
    image
}

// A work map: the tool, its heading and depth, where across it a texel lay,
// then how far inside the strip's edge. On the GPU alone and handed over
// zeroed, which reads as unworked.
fn work_image(width: u32, height: u32) -> Image {
    let mut image = Image::new_uninit(
        Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        TextureFormat::Rgba16Uint,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_descriptor.usage = TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST;
    image
}

/// The terrain as the cover shaders read it: height and normal per grid point.
/// A host may build it ahead, off the main thread, and hand it over with the terrain.
pub fn heightmap_image(grid: &HeightGrid) -> Image {
    let mut texels = Vec::<f32>::with_capacity(grid.cols * grid.rows * 4);
    for i in 0..grid.rows {
        for j in 0..grid.cols {
            let normal = grid.normal_at_index(i, j);
            texels.extend_from_slice(&[grid.at(i, j), normal.x, normal.z, 0.0]);
        }
    }
    Image::new(
        Extent3d {
            width: grid.cols as u32,
            height: grid.rows as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        bytemuck::cast_slice(&texels).to_vec(),
        TextureFormat::Rgba32Float,
        RenderAssetUsages::RENDER_WORLD,
    )
}

pub fn ensure_fields(world: &mut World) {
    let terrain = world
        .get_resource::<CoverTerrain>()
        .map(|terrain| (terrain.entity, terrain.grid.clone(), terrain.space));
    let Some((root, grid, space)) = terrain else {
        if world.remove_resource::<ActiveFields>().is_some() {
            world.resource_mut::<RenderFields>().0.clear();
            world.resource_mut::<VegetationChunks>().0.clear();
        }
        return;
    };
    if world
        .get_resource::<ActiveFields>()
        .is_some_and(|fields| fields.terrain == root)
    {
        forget_despawned_fields(world);
        return;
    }
    forget_despawned_fields(world);
    let same_space = world
        .get_resource::<ActiveFields>()
        .is_some_and(|fields| fields.space == space);
    // The fields of the ground being replaced stay as they are: the host keeps
    // that ground drawn until this one is ready, and they go when it goes.
    let mut render = world.resource_mut::<RenderFields>();
    let retired: Vec<_> = render.0.values().cloned().collect();
    render.1 = super::render::RetiredFields {
        fields: if same_space { retired } else { Vec::new() },
        frames_left: 240,
    };
    world.resource_mut::<VegetationChunks>().0.clear();
    let domain = FieldBounds {
        min: Vec2::new(grid.min_x, grid.min_z),
        max: Vec2::new(grid.min_x, grid.min_z) + Vec2::splat(grid.half_size() * 2.0),
    };
    let layout = world.resource::<FieldLayout>().clone();
    layout
        .validate(world.resource::<FieldProfiles>(), domain)
        .expect("valid field layout");
    let profiles = world.resource::<FieldProfiles>().0.clone();
    let ready = world.resource_mut::<CoverTerrain>().heightmap.take();
    let heightmap = world
        .resource_mut::<Assets<Image>>()
        .add(ready.unwrap_or_else(|| heightmap_image(&grid)));
    let surface_geometry = super::profile::SurfaceGeometry {
        heightmap: heightmap.clone(),
        params: super::profile::SurfaceGeometryParams {
            origin: Vec2::new(grid.min_x, grid.min_z),
            texels_per_metre: 1.0 / grid.cell,
            texel_count: grid.cols as f32,
        },
    };
    let mut fields = Vec::new();
    // Ground no tool can work shares one empty map, so every cover and every
    // vegetation draw has a work map bound and reads it as unworked.
    let unworked = world.resource_mut::<Assets<Image>>().add(work_image(2, 2));
    let specs = layout.regions(domain);
    for spec in specs.clone() {
        let bounds = spec.bounds();
        let profile = profiles[&spec.profile].clone();
        let size = bounds.max - bounds.min;
        // A wheel map is a texture and no device will make one wider than its
        // limit, so a field too broad for eight texels to the metre gets fewer
        // of them rather than no map at all. At the present 800 m of terrain
        // this never bites; it is here so that widening the terrain coarsens
        // the marks instead of failing to make the texture.
        let across = size.x.max(size.y).max(1.0);
        let per_metre = TRACK_TEXELS_PER_M.min((MOST_TRACK_TEXELS - 1) as f32 / across);
        if per_metre < TRACK_TEXELS_PER_M {
            warn!(
                "field {} is {across:.0} m across, too broad for {TRACK_TEXELS_PER_M} texels \
                 to the metre: its wheel map is coarsened to {per_metre:.2}",
                spec.name
            );
        }
        // Clamped as well as scaled: the scale alone lands exactly on the limit,
        // and a rounding a hair the wrong way would put it one texel over.
        let width = ((size.x * per_metre).ceil() as u32 + 1).min(MOST_TRACK_TEXELS);
        let height = ((size.y * per_metre).ceil() as u32 + 1).min(MOST_TRACK_TEXELS);
        let trample = world
            .resource_mut::<Assets<Image>>()
            .add(track_image(width, height, profile.wheel_response.tread));
        let response = profile.wheel_response;
        // Past the stamp clock a mark wraps and reads as a fresh one, so a
        // recovery longer than it never finishes: the mark would come back.
        if response.recovery_seconds >= super::contacts::TRAMPLE_CLOCK_S {
            warn!(
                "{} recovers over {}s, longer than the {}s stamp clock; its wheel marks \
                 will come back instead of fading",
                profile.name, response.recovery_seconds, super::contacts::TRAMPLE_CLOCK_S
            );
        }
        let wheels = WheelMapParams {
            origin: bounds.min,
            texels_per_metre: per_metre,
            width: width as f32,
            height: height as f32,
            recovery_seconds: response.recovery_seconds,
            bend: response.bend,
            darkening: response.darkening,
            // Whatever drives a field is taken to be shod like whatever drives
            // its ways, so a tractor crossing open ground leaves the tread it
            // would leave on the track. The field's own way names the tyre when
            // it has one; otherwise the default, which is an ag lug.
            bar: placed_of(&specs, &profiles, &layout.ways, &spec).bars().0,
        };
        let placed = placed_of(&specs, &profiles, &layout.ways, &spec);
        // Worked texels sit on the wheel map's own grid, so the two are read
        // with the same numbers.
        let work = if profile.workable {
            world.resource_mut::<Assets<Image>>().add(work_image(width, height))
        } else {
            unworked.clone()
        };
        let ground = (profile.ground)(
            world,
            trample.clone(),
            wheels,
            surface_geometry.clone(),
            placed,
            work.clone(),
        );
        let entity = world
            .spawn((
                Name::new(format!("Field {} ({})", spec.name, profile.name)),
                ChildOf(root),
                Transform::IDENTITY,
                Visibility::default(),
            ))
            .id();
        world.resource_mut::<RenderFields>().0.insert(
            entity,
            FieldGpu {
                heightmap: heightmap.clone(),
                trample,
                work,
                workable: profile.workable,
                tread: response.tread,
                params: VegetationParams {
                    origin: Vec2::new(grid.min_x, grid.min_z),
                    texels_per_metre: 1.0 / grid.cell,
                    chunk_size: CHUNK_M,
                    texel_count: grid.cols as f32,
                    bounds: Vec4::new(bounds.min.x, bounds.min.y, bounds.max.x, bounds.max.y),
                    wheels,
                    yaw: spec.yaw.to_radians(),
                    ..default()
                },
            },
        );
        info!(
            "field {}: {} [{:?}..{:?}], independent {}x{} wheel map ({:.0} MB), way of {} points",
            spec.name, profile.name, bounds.min, bounds.max, width, height,
            (width as f64 * height as f64 * if response.tread { 8.0 } else { 4.0 }) / 1.0e6,
            placed.way.points()
        );
        // `placed` already settled what wears this field — the lines crossing
        // it, each with its own wear, or its own `wear` all over.
        let tread = match placed.worn() {
            true => placed.tread(),
            false => profile.tread,
        };
        fields.push(RuntimeField {
            entity,
            name: spec.name,
            bounds,
            profile,
            ground,
            tread,
            way: placed.way,
        });
    }
    // The backdrop is one mesh running from the ground square to the horizon,
    // with nothing across any of its edges. A cover cuts itself on its own edge
    // so a neighbour can keep what it drops; scenery has no neighbour, so the
    // cut only opens a hole. Held to the square, the ground was textured on it
    // and bare everywhere past it. Bounds are all this reaches: nothing is worn
    // or washed on a backdrop, so no other rule reads them.
    let background_track = world.resource_mut::<Assets<Image>>().add(track_image(2, 2, false));
    let background = (profiles[&layout.default].ground)(
        world,
        background_track,
        WheelMapParams {
            origin: Vec2::splat(1_000_000.0),
            width: 2.0,
            height: 2.0,
            texels_per_metre: 1.0,
            recovery_seconds: 300.0,
            bar: crate::layout::TyreTread::default().packed(),
            ..default()
        },
        surface_geometry,
        crate::profile::Placed { bounds: domain.grown(BACKDROP_REACH_M), ..default() },
        unworked,
    );
    world.insert_resource(ActiveFields {
        terrain: root,
        space,
        fields,
        background,
    });
    invalidate_surface_parts(world, root);
}

fn invalidate_surface_parts(world: &mut World, root: Entity) {
    let mut matched = world.query::<(Entity, &SurfaceParts, &ChildOf)>();
    let stale: Vec<(Entity, Vec<Entity>)> = matched
        .iter(world)
        .filter(|(_, _, parent)| parent.parent() == root)
        .map(|(entity, parts, _)| (entity, parts.0.clone()))
        .collect();
    for (entity, parts) in stale {
        for part in parts {
            if let Ok(part) = world.get_entity_mut(part) {
                part.despawn();
            }
        }
        world.entity_mut(entity).remove::<SurfaceParts>();
    }
}

/// How far past the ground square the horizon backdrop is taken to reach. Past
/// the last ring of that mesh, so no part of it falls outside its own bounds
/// and gets cut away — short of it, the cover stops before the mesh does and
/// the ground goes untextured from there out.
const BACKDROP_REACH_M: f32 = 500_000.0;

/// Seconds a frame may spend matching surface meshes to fields.
const SURFACE_BUDGET_S: f32 = 0.004;

/// How many surface meshes of the active ground still wait for their cover.
#[derive(Resource, Default)]
pub struct CoverPending(pub usize);


pub fn assign_surfaces(
    mut commands: Commands,
    active: Option<Res<ActiveFields>>,
    parents: Query<&ChildOf>,
    mut pending: ResMut<CoverPending>,
    mut meshes: ResMut<Assets<Mesh>>,
    sources: Query<
        (
            Entity,
            &Mesh3d,
            Option<&CoverBackdrop>,
            Option<&SurfaceParts>,
        ),
        (
            With<CoverSurfaceMesh>,
            Or<(Changed<Mesh3d>, Without<SurfaceParts>)>,
        ),
    >,
) {
    let Some(active) = active else {
        return;
    };
    // Clipping a ground's worth of meshes in one frame would stall it: a few
    // milliseconds' worth are matched a frame, and the host is told how many wait.
    let started = std::time::Instant::now();
    let mut waiting = 0usize;
    for (entity, source, backdrop, previous) in &sources {
        // Surfaces of ground that is not the active one belong to fields that are gone or not yet made.
        if parents.get(entity).is_ok_and(|parent| parent.parent() != active.terrain) {
            continue;
        }
        if started.elapsed().as_secs_f32() > SURFACE_BUDGET_S {
            waiting += 1;
            continue;
        }
        if backdrop.is_some() {
            active.background.apply(&mut commands, entity);
            commands.entity(entity).insert(SurfaceParts(Vec::new()));
            continue;
        }
        let Some(mesh) = meshes.get(&source.0) else {
            continue;
        };
        let Some(bounds) = mesh_bounds(mesh) else {
            continue;
        };
        let mut parts = Vec::new();
        let mut new_meshes = Vec::new();
        for field in &active.fields {
            // Each field is given ground a little past its own edge, because
            // that edge is not where it was authored: it strays within the
            // margin and the material cuts it there. Clipped to the line
            // instead, the *texture* changes on that line however the colour
            // over it is blended — a field's ground is its own mesh, so the
            // ruled edge of the clip is a ruled edge in the picture. Neighbours
            // now overlap by the margin and each discards what the other keeps.
            // A cover that meets its neighbours on a ruled line — a concrete
            // yard — is not given the margin, because its edge never strays.
            let soft = field.profile.soft_border > 0.0;
            let held = field.bounds.grown(if soft { crate::layout::EDGE_MARGIN_M } else { 0.0 });
            if !held.overlaps(bounds) {
                continue;
            }
            if held.contains(bounds.min) && held.contains(bounds.max) {
                new_meshes.push((field, None));
            } else if let Some(clipped) = clip_mesh(mesh, held) {
                new_meshes.push((field, Some(clipped)));
            }
        }
        if let Some(previous) = previous {
            for &part in &previous.0 {
                commands.entity(part).despawn();
            }
        }
        for (field, clipped) in new_meshes {
            let handle = clipped
                .map(|mesh| meshes.add(mesh))
                .unwrap_or_else(|| source.0.clone());
            let part = commands
                .spawn((
                    Name::new(format!("{} surface", field.name)),
                    ChildOf(entity),
                    Transform::IDENTITY,
                    Mesh3d(handle),
                    bevy::light::NotShadowCaster,
                ))
                .id();
            field.ground.apply(&mut commands, part);
            parts.push(part);
        }
        commands.entity(entity).insert(SurfaceParts(parts));
    }
    pending.0 = waiting;
}

pub fn instance_budget(
    capacity: f32,
    distance: f32,
    start: f32,
    end: f32,
    inverse_square: bool,
) -> u32 {
    let fade = ((end - distance) / (end - start)).clamp(0.0, 1.0);
    let projected = if inverse_square {
        start / distance.max(start)
    } else {
        1.0
    };
    (capacity * (fade * projected).powi(2)).ceil() as u32
}

/// The field's wear as a chunk sees it: none where no way line reaches the chunk,
/// so `worn` returns on its first line for every plant in it.
fn chunk_tread(field: &RuntimeField, corner: Vec2, size: f32) -> Vec4 {
    let reached = field.way.points() < 2
        || field.way.reaches(FieldBounds { min: corner, max: corner + size });
    if reached { field.tread } else { Vec4::ZERO }
}

/// Slack on a detail band's edges, wider than the shaders' per-blade band jitter.
const BAND_MARGIN_M: f32 = 2.0;

/// Instances a chunk issues for a layer, counted from the nearer of the chunk's
/// nearest point and the inner edge of the layer's band.
fn band_budget(capacity: f32, nearest: f32, layer: &VegetationLayer) -> u32 {
    instance_budget(
        capacity,
        nearest.max(layer.lod_band[0] - BAND_MARGIN_M),
        layer.fade_start,
        layer.fade_end,
        layer.inverse_square_thinning,
    )
}

/// Chunk side for a layer: detail levels near the camera stream in small
/// chunks so their density follows distance instead of the whole chunk.
fn chunk_m(layer: &VegetationLayer) -> f32 {
    (layer.lod_band[1] / 8.0).clamp(4.0, CHUNK_M)
}

fn farthest_distance(bounds: &FieldBounds, point: Vec2) -> f32 {
    let far = Vec2::new(
        (point.x - bounds.min.x).abs().max((point.x - bounds.max.x).abs()),
        (point.y - bounds.min.y).abs().max((point.y - bounds.max.y).abs()),
    );
    far.length()
}

/// Terrain height span of a chunk, with room for vegetation above it.
fn chunk_height_span(corner: Vec2, size: f32, ground: &dyn HeightSource) -> (f32, f32) {
    let samples = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, 0.5)]
        .map(|(u, v)| ground.height(corner.x + u * size, corner.y + v * size));
    let low = samples.iter().copied().fold(f32::INFINITY, f32::min);
    let high = samples.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    (low - 2.0, high + 2.0)
}

/// Maximum vegetation streaming distance for offscreen sensor cameras (`order < 0`).
/// Beyond this distance, blades at sensor resolutions are sub-pixel and fade into
/// the ground material anyway.
const SENSOR_VEGETATION_REACH_M: f32 = 48.0;

pub fn stream_vegetation(
    mut commands: Commands,
    active: Option<Res<ActiveFields>>,
    cameras: Query<(&GlobalTransform, &Frustum, &Camera), (With<Camera3d>, Without<NoVegetation>)>,
    mut chunks: ResMut<VegetationChunks>,
    mut meshes: ResMut<Assets<Mesh>>,
    assets: Res<AssetServer>,
    mut draws: Query<&mut VegetationChunk>,
    mut layer_meshes: Local<HashMap<(&'static str, usize), (Handle<Mesh>, Vec<std::ops::Range<u32>>)>>,
    mut heights: Local<HashMap<(i32, i32, u32), (f32, f32)>>,
    mut measured_in: Local<u64>,
    ground: Option<Res<CoverHeights>>,
    terrain: Option<Res<CoverTerrain>>,
    worked: Option<Res<crate::tillage::WorkedCells>>,
) {
    let Some(active) = active else {
        return;
    };
    let Some(ground) = ground else {
        return;
    };
    // The height spans below are remembered by chunk, and a chunk is named by
    // where it sits in its own site. Travel to another site and those names
    // come round again over different ground, so the spans have to go with the
    // site that measured them. A stale span misplaces a chunk against its
    // detail band and the blades never sow — which only ever showed on the
    // dense layers, since a clump's band is wide open and cannot reject one.
    let space = terrain.as_ref().map_or(0, |terrain| terrain.space);
    if *measured_in != space {
        *measured_in = space;
        heights.clear();
    }
    let views: Vec<_> = cameras.iter().collect();
    if views.is_empty() {
        return;
    }
    let only: Option<Vec<usize>> = std::env::var("GEARBOX_VEG_LAYERS")
        .ok()
        .map(|list| list.split(',').filter_map(|index| index.trim().parse().ok()).collect());
    let mut wanted: HashMap<_, _> = HashMap::default();
    for &(camera, frustum, cam) in &views {
        let eye = camera.translation().xz();
        let eye_y = camera.translation().y;
        let is_offscreen = cam.order < 0;
        for field in &active.fields {
            for (layer_index, layer) in field.profile.layers.iter().enumerate() {
                if only.as_ref().is_some_and(|only| !only.contains(&layer_index)) {
                    continue;
                }
                let reach = if is_offscreen {
                    layer.fade_end.min(SENSOR_VEGETATION_REACH_M)
                } else {
                    layer.fade_end
                };
                if layer.density <= 0.0 || field.bounds.nearest_distance(eye) >= reach {
                    continue;
                }
                let size = chunk_m(layer);
                let min = (eye - Vec2::splat(reach)).max(field.bounds.min);
                let max = (eye + Vec2::splat(reach)).min(field.bounds.max);
                for z in (min.y / size).floor() as i32..=(max.y / size).floor() as i32 {
                    for x in (min.x / size).floor() as i32..=(max.x / size).floor() as i32 {
                        let corner = Vec2::new(x as f32, z as f32) * size;
                        let bounds = FieldBounds {
                            min: corner.max(field.bounds.min),
                            max: (corner + Vec2::splat(size)).min(field.bounds.max),
                        };
                        if !bounds.min.cmplt(bounds.max).all() {
                            continue;
                        }
                        let (low, high) = *heights
                            .entry((x, z, size.to_bits()))
                            .or_insert_with(|| chunk_height_span(corner, size, ground.0.as_ref()));
                        // Blades fade by distance to the eye, so height above them counts.
                        let lift = (eye_y - high).max(low - eye_y).max(0.0);
                        let nearest = bounds.nearest_distance(eye).hypot(lift);
                        if nearest >= reach {
                            continue;
                        }
                        let farthest = farthest_distance(&bounds, eye)
                            .hypot((eye_y - low).abs().max((eye_y - high).abs()));
                        // Beyond this detail level's band the next mesh takes over.
                        if nearest > layer.lod_band[1] + BAND_MARGIN_M
                            || farthest < layer.lod_band[0] - BAND_MARGIN_M
                        {
                            continue;
                        }
                        if layer.way_only && chunk_tread(field, corner, size) == Vec4::ZERO {
                            continue;
                        }
                        if layer.worked_only
                            && !worked.as_ref().is_some_and(|cells| cells.touches(bounds))
                        {
                            continue;
                        }
                        let capacity = size * size * layer.density;
                        let instances = band_budget(capacity, nearest, layer);
                        if instances == 0 {
                            continue;
                        }
                        // Chunks outside every view keep their slot but draw nothing.
                        let extent = Aabb::from_min_max(
                            Vec3::new(corner.x, low, corner.y),
                            Vec3::new(corner.x + size, high, corner.y + size),
                        );
                        let instances = if frustum.intersects_obb_identity(&extent) {
                            instances
                        } else {
                            0
                        };
                        let key = (field.entity, layer_index, x, z);
                        wanted
                            .entry(key)
                            .and_modify(|(_, _, _, _, _, prev): &mut (_, _, _, _, _, u32)| {
                                *prev = (*prev).max(instances);
                            })
                            .or_insert((field, layer, size, Vec2::new(low, high), capacity, instances));
                    }
                }
            }
        }
    }
    chunks.0.retain(|key, entity| {
        if wanted.contains_key(key) {
            true
        } else {
            commands.entity(*entity).despawn();
            false
        }
    });
    for (key, (field, layer, size, height_span, capacity, instances)) in wanted {
        if let Some(&entity) = chunks.0.get(&key) {
            if let Ok(mut draw) = draws.get_mut(entity) {
                draw.instances = instances;
                draw.height_span = height_span;
            }
            continue;
        }
        let corner = Vec2::new(key.2 as f32, key.3 as f32) * size;
        // One mesh per layer, built once: chunks only place its instances.
        let (mesh, variants) = layer_meshes
            .entry((field.profile.name, key.1))
            .or_insert_with(|| {
                let mesh = (layer.template)();
                let variants = super::clumps::variant_ranges(&mesh);
                (meshes.add(mesh), variants)
            })
            .clone();
        let entity = commands
            .spawn((
                Name::new(format!(
                    "{} vegetation {} [{},{}]",
                    field.name, key.1, key.2, key.3
                )),
                ChildOf(field.entity),
                VegetationChunk {
                    corner,
                    size,
                    height_span,
                    instances,
                    capacity,
                    field_id: field.entity,
                    shader: assets.load(layer.shader),
                    mesh,
                    fade_start: layer.fade_start,
                    fade_end: layer.fade_end,
                    inverse_square_thinning: layer.inverse_square_thinning,
                    follow_grass: layer.follow_grass,
                    cutout: layer.cutout,
                    band: Vec2::from_array(layer.lod_band),
                    blade: layer.blade,
                    sieve: layer.sieve.map(|path| assets.load(path)),
                    tread: chunk_tread(field, corner, size),
                    soft_border: field.profile.soft_border,
                    way: field.way,
                    albedo: layer.albedo.map(|path| assets.load(path)),
                    variants,
                },
            ))
            .id();
        chunks.0.insert(key, entity);
    }
}

/// A surface worn evenly all over rather than along a line — a yard, a gateway,
/// a profile that is a made track from edge to edge. Kept here rather than in
/// the bare profile because the layout may set it for any field, and both the
/// ground and what stands in it have to agree on it.
pub fn plain_tread(worn: f32) -> Vec4 {
    crate::layout::Way::straight().tread(Some(worn))
}

/// What lies across each of a field's four sides: west, east, south, north.
/// A side is a neighbour's only if the two actually share a length of edge,
/// and the two wash into one another by the softer of their two borders.
fn placed_of(
    specs: &[FieldSpec],
    profiles: &bevy::platform::collections::HashMap<String, Arc<FieldProfile>>,
    ways: &[crate::layout::WaySpec],
    self_spec: &FieldSpec,
) -> crate::profile::Placed {
    let mine = self_spec.bounds();
    // A road laid over the whole layout wears every field it crosses; a way the
    // field names for itself is its own business and comes first. Where two of
    // them cross the same field, both wear it and the harder wins.
    let crossing: Vec<_> = ways.iter().filter_map(|way| Some((way, way.across(mine)?))).collect();
    let mut roads = self_spec
        .way()
        .points()
        .ge(&2)
        .then(|| self_spec.way())
        .into_iter()
        .chain(crossing.iter().map(|(_, line)| *line));
    let mut near = crate::profile::Placed {
        bounds: mine,
        // Each line carries its own wear, so this is only for a field that has
        // no line at all: one that says it is worn is worn all over.
        wear: self_spec.wear.filter(|_| self_spec.way.len() < 2),
        way: roads.next().map_or_else(crate::layout::Way::straight, |first| {
            roads.fold(first, crate::layout::Way::crossing)
        }),
        yaw: self_spec.yaw.to_radians(),
        ..default()
    };
    (near.tint, near.reach) = neighbours_of(specs, self_spec, |name| {
        profiles.get(name).map(|p| (p.surface_tint, p.soft_border))
    });
    near
}

/// What lies across each of a field's four sides, as that neighbour's distant
/// colour and how far the two wash together: west, east, south, north. `cover`
/// answers for a profile by name, which is all of one this needs.
fn neighbours_of(
    specs: &[FieldSpec],
    self_spec: &FieldSpec,
    cover: impl Fn(&str) -> Option<(Vec4, f32)>,
) -> ([Vec4; 4], [f32; 4]) {
    let (mut tint, mut reach) = ([Vec4::ZERO; 4], [0.0; 4]);
    let mine = self_spec.bounds();
    let Some((_, own_border)) = cover(&self_spec.profile) else {
        return (tint, reach);
    };
    for other in specs {
        if other.name == self_spec.name {
            continue;
        }
        let theirs = other.bounds();
        // Sides must overlap along their length, not merely touch at a corner.
        let overlaps_z = theirs.min.y < mine.max.y && mine.min.y < theirs.max.y;
        let overlaps_x = theirs.min.x < mine.max.x && mine.min.x < theirs.max.x;
        let touch = 0.05;
        let side = if overlaps_z && (theirs.max.x - mine.min.x).abs() < touch {
            0
        } else if overlaps_z && (theirs.min.x - mine.max.x).abs() < touch {
            1
        } else if overlaps_x && (theirs.max.y - mine.min.y).abs() < touch {
            2
        } else if overlaps_x && (theirs.min.y - mine.max.y).abs() < touch {
            3
        } else {
            continue;
        };
        // Nothing to wash towards where the same cover lies both sides: the
        // blend flattens the last metre of each towards one colour, so between
        // two stretches of the same meadow it draws a seam instead of hiding
        // one. The background is cut into regions round every field, so most
        // boundaries in a layout are of this kind.
        if other.profile == self_spec.profile {
            continue;
        }
        let Some((their_tint, their_border)) = cover(&other.profile) else {
            continue;
        };
        tint[side] = their_tint;
        reach[side] = own_border.min(their_border);
    }
    (tint, reach)
}

/// Fields whose ground is gone stop being drawn and stamped; retired fields
/// are held only until the new ones have taken their tracks.
fn forget_despawned_fields(world: &mut World) {
    let gone: Vec<Entity> = world
        .resource::<RenderFields>()
        .0
        .keys()
        .copied()
        .filter(|entity| world.get_entity(*entity).is_err())
        .collect();
    // Untouched, so the render world keeps its chunk uniforms.
    if gone.is_empty() && world.resource::<RenderFields>().1.frames_left == 0 {
        return;
    }
    let mut render = world.resource_mut::<RenderFields>();
    for entity in gone {
        render.0.remove(&entity);
    }
    render.1.frames_left = render.1.frames_left.saturating_sub(1);
    if render.1.frames_left == 0 && !render.1.fields.is_empty() {
        render.1.fields.clear();
    }
}
