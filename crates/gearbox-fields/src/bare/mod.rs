//! Bare ground: soil with nothing standing in it.
//!
//! One ground serves sand, dirt and ploughed earth alike; they differ in
//! their colour, how coarse their clods are and whether the wind has combed
//! ripples into them. The soil itself is made in the shader rather than read
//! from a photograph, and so are the stones, the crumbs of earth and the tufts
//! of grass standing in it. The weeds are not: those are scanned plants, drawn
//! from the packed clumps, because there are few enough of them in view to
//! afford it.

use std::sync::Arc;

use bevy::pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin};
use bevy::prelude::*;
use bevy::render::render_resource::{AsBindGroup, ShaderType};
use bevy::shader::ShaderRef;

use bevy::asset::RenderAssetUsages;
use bevy::mesh::PrimitiveTopology;

use crate::profile::{
    FieldProfile, FieldProfiles, GroundFactory, GroundSurface, MaterialSurface, SurfaceGeometry,
    SurfaceGeometryParams, VegetationLayer, WheelMapParams, WheelResponse,
};

/// A stone, as a lump with `rings` bands of `around` faces, pushed in and out
/// so no two of its faces lie flat. The top and bottom rings close to a single
/// point, or the stone is a tube and the ground shows through the hole.
fn pebble() -> Mesh {
    lump_mesh(STONE, 0.0, 9, 5)
}

/// The same stone, marked in its second channel as one the sun and the sand
/// have bleached: no flint, and nothing darker than the ground it lies on.
fn bleached_pebble() -> Mesh {
    lump_mesh(STONE, 1.0, 9, 5)
}

/// A crumb of the ground's own earth, not a stone. The second channel says
/// which soil it was broken off, so the shader can colour it to match.
/// Coarse on purpose: a crumb is a centimetre across and there are thousands
/// of them, so it gets a fifth of a stone's triangles and none of them show.
fn turned_clod() -> Mesh {
    lump_mesh(CLOD, 0.0, 5, 3)
}

fn worn_clod() -> Mesh {
    lump_mesh(CLOD, 0.25, 5, 3)
}

fn blown_clod() -> Mesh {
    lump_mesh(CLOD, 0.5, 5, 3)
}

/// Road metal: the chippings and grit that lie loose on a worn way, which no
/// field grows and no amount of recolouring the ground stands in for. Marked in
/// the second channel so the shader keeps it *only* where a way has worn, which
/// is what lets a meadow or a stubble field carry it without it appearing all
/// over the rest of them.
fn way_grit_stone() -> Mesh {
    lump_mesh(STONE, WAY_GRIT, 9, 5)
}

/// The rest of what lies on a used track and is not stone: crumbs knocked off
/// the ridges, dried clods carried out of the field on a tyre and dropped,
/// what the hedge has shed. A road is not gravel on nothing, and a track that
/// carries only stones reads as gravel spread over a lawn.
fn way_grit_clod() -> Mesh {
    lump_mesh(CLOD, WAY_GRIT, 5, 3)
}

/// What the first channel of a lump's texture coordinate marks it as. A tuft
/// carries one; a stone's own coordinates run the whole way round it, so they
/// cannot be used to say.
const STONE: f32 = 0.0;
const CLOD: f32 = 0.35;
/// Second channel past this and the lump lies only on a worn way.
pub const WAY_GRIT: f32 = 2.0;

/// Chippings for a cover that is not a way itself but may have one crossing it.
/// Everywhere the way has not worn, every one of these is culled before it
/// costs anything, so the density buys detail on the road alone.
pub fn way_grit(density: f32) -> VegetationLayer {
    way_lying(way_grit_stone, density)
}

/// The crumbs and clods that lie on a way beside its stone, on the same terms:
/// only where the way has worn, and gone before they cost anything elsewhere.
pub fn way_litter(density: f32) -> VegetationLayer {
    way_lying(way_grit_clod, density)
}

fn way_lying(template: fn() -> Mesh, density: f32) -> VegetationLayer {
    VegetationLayer {
        shader: "embedded://gearbox_fields/bare/shaders/vegetation.wesl",
        template,
        density,
        fade_start: 5.0,
        fade_end: 38.0,
        inverse_square_thinning: true,
        follow_grass: 0.0,
        cutout: false,
        way_only: true,
        worked_only: false,
        blade: None,
        sieve: Some("embedded://gearbox_fields/bare/shaders/grit_sieve.wesl"),
        albedo: None,
        lod_band: [0.0, f32::MAX],
    }
}

fn lump_mesh(kind: f32, mark: f32, around: u32, rings: u32) -> Mesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();
    // A hash, not a sine: one sine of `step` turns the same amount every face
    // and dents the stone in and out by turns, which carves it into a starfish.
    let dent = |ring: u32, step: u32| {
        let mut h = ring.wrapping_mul(0x9E37_79B9) ^ step.wrapping_mul(0x85EB_CA6B);
        h ^= h >> 15;
        h = h.wrapping_mul(0x2C1B_3C6D);
        h ^= h >> 12;
        0.76 + 0.24 * (h as f32 / u32::MAX as f32)
    };
    for ring in 0..=rings {
        let v = ring as f32 / rings as f32;
        let pole = ring == 0 || ring == rings;
        let lift = (v * std::f32::consts::PI).cos();
        let round = if pole { 0.0 } else { (v * std::f32::consts::PI).sin() };
        for step in 0..around {
            let u = step as f32 / around as f32 * std::f32::consts::TAU;
            // Every vertex of a closing ring takes the same radius, so they
            // land on one another and the cap has no seam.
            let radius = dent(ring, if pole { 0 } else { step });
            let point = Vec3::new(u.cos() * round * radius, lift * radius, u.sin() * round * radius);
            positions.push(point.to_array());
            normals.push(if pole {
                [0.0, lift.signum(), 0.0]
            } else {
                point.normalize().to_array()
            });
        }
    }
    for ring in 0..rings {
        for step in 0..around {
            let next = (step + 1) % around;
            let a = ring * around + step;
            let b = ring * around + next;
            let c = (ring + 1) * around + step;
            let d = (ring + 1) * around + next;
            indices.extend_from_slice(&[a, c, b, b, c, d]);
        }
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals.clone())
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, vec![[kind, mark]; normals.len()])
        .with_inserted_indices(bevy::mesh::Indices::U32(indices))
}

/// A tuft of three leaves, each a strip two quads tall.
fn tuft() -> Mesh {
    leaf_mesh(TUFT, 3, 3)
}

const TUFT: f32 = 1.0;

fn leaf_mesh(kind: f32, leaves: u32, steps: u32) -> Mesh {
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    for leaf in 0..leaves {
        let start = positions.len() as u32;
        for step in 0..=steps {
            let t = step as f32 / steps as f32;
            positions.push([-1.0, t, leaf as f32]);
            positions.push([1.0, t, leaf as f32]);
        }
        for step in 0..steps {
            let row = start + step * 2;
            indices.extend_from_slice(&[row, row + 2, row + 1, row + 1, row + 2, row + 3]);
        }
    }
    let count = positions.len();
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 1.0, 0.0]; count])
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, vec![[kind, 0.0]; count])
        .with_inserted_indices(bevy::mesh::Indices::U32(indices))
}

/// What stands in a bare ground: stones, crumbs of its own earth, and the
/// tufts of grass that take it back. Sand carries no tufts; a worn track
/// carries all three.
fn standing(
    stones: f32,
    clods: f32,
    tufts: f32,
    weeds: f32,
    soil: fn() -> Mesh,
    stone: fn() -> Mesh,
) -> Vec<VegetationLayer> {
    use super::clumps;
    let shader = "embedded://gearbox_fields/bare/shaders/vegetation.wesl";
    let mut layers = vec![
        VegetationLayer {
            shader,
            template: stone,
            density: stones,
            fade_start: 6.0,
            fade_end: 42.0,
            inverse_square_thinning: true,
            follow_grass: 0.0,
            cutout: false,
            way_only: false,
            worked_only: false,
            blade: None,
            sieve: None,
            albedo: None,
            lod_band: [0.0, f32::MAX],
        },
        // Crumbs are smaller than stones and far more of them, so they are not
        // worth carrying anything like as far — but the fade has to be long, or
        // the ground ends in a ring of coarse texture with smooth beyond it.
        VegetationLayer {
            shader,
            template: soil,
            density: clods,
            fade_start: 6.0,
            fade_end: 26.0,
            inverse_square_thinning: true,
            follow_grass: 0.0,
            cutout: false,
            way_only: false,
            worked_only: false,
            blade: None,
            sieve: None,
            albedo: None,
            lod_band: [0.0, f32::MAX],
        },
    ];
    if tufts > 0.0 {
        layers.push(VegetationLayer {
            shader,
            template: tuft,
            density: tufts,
            fade_start: 6.0,
            fade_end: 34.0,
            inverse_square_thinning: true,
            follow_grass: 0.0,
            cutout: true,
            way_only: false,
            worked_only: false,
            blade: None,
            sieve: None,
            albedo: None,
            lod_band: [0.0, f32::MAX],
        });
    }
    // The weeds themselves are scanned plants, not shapes made in a shader:
    // there are only ever a few dozen of them in view, so they can carry the
    // triangles and the alpha maps the grass never could.
    if weeds > 0.0 {
        layers.push(clumps::flat_weeds(weeds * 0.5, 34.0).following(0.06));
        layers.push(clumps::dandelion(weeds * 0.3, 34.0).following(0.1));
        layers.push(clumps::nettle(weeds * 0.12, 30.0).following(0.03));
        layers.push(clumps::celandine(weeds * 0.2, 30.0).following(0.05));
    }
    layers
}

/// The hardcore a *laid* way is worn down to — grey and gritty, and the same
/// under every cover that chooses it, so the heart of a road does not change
/// colour where it crosses from a meadow onto stubble.
///
/// It is offered, never imposed. A cover says what its own way comes to, in its
/// own `stony`, because only the cover knows: a lane across a ploughed field is
/// that field's soil rolled flat, and grey chippings on it are a road somebody
/// laid where nobody laid one. Nothing here fills a cover's answer in for it.
pub const WAY_HARDCORE: Vec4 = Vec4::new(0.126, 0.106, 0.082, 1.0);

/// A soil rolled flat, given the loose surface it was rolled from: darker and
/// duller, because what a wheel leaves is the same earth with the crumb pressed
/// out of it and the air gone. The cover that has no stone of its own says
/// this, and says how far, in the last of its own `stony`.
pub fn compacted(loose: Vec4) -> Vec4 {
    // Pressed earth is duller than the tilth it was pressed from — a little of
    // the colour goes out of it — and darker, because the crumb that was
    // catching the light from every angle has been squeezed flat. Adding grey
    // *to* it instead of mixing grey *into* it lightens a dark soil, and a pale
    // lane over dark plough is the hazy veil that reads as paint.
    let grey = (loose.x + loose.y + loose.z) / 3.0;
    let dull = 0.35;
    let press = 0.82;
    Vec4::new(
        (loose.x * (1.0 - dull) + grey * dull) * press,
        (loose.y * (1.0 - dull) + grey * dull) * press,
        (loose.z * (1.0 - dull) + grey * dull) * press,
        1.0,
    )
}

/// The subsoil under a made track — what a lane's own surface wears through.
pub const WAY_SOIL: Vec4 = Vec4::new(0.108, 0.068, 0.038, 1.0);

type BareMaterial = ExtendedMaterial<StandardMaterial, BareExtension>;

#[derive(Resource, Default)]
pub struct PlanetSurfaceFrame(pub Mat4);

#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PlanetSurfaceUpdates;

fn carry_planet_frame(
    frame: Res<PlanetSurfaceFrame>,
    mut materials: ResMut<Assets<BareMaterial>>,
) {
    let changed: Vec<_> = materials.iter().filter_map(|(id, material)| {
        let ground = &material.extension.ground;
        (ground.planet.x != 0.0 && ground.world_to_planet != frame.0).then_some(id)
    }).collect();
    for id in changed {
        materials.get_mut(id).unwrap().extension.ground.world_to_planet = frame.0;
    }
}

#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
struct BareExtension {
    #[texture(105, sample_type = "u_int")]
    trample: Handle<Image>,
    #[uniform(106)]
    trample_params: WheelMapParams,
    #[texture(107, sample_type = "float", filterable = false)]
    heightmap: Handle<Image>,
    #[uniform(108)]
    geometry: SurfaceGeometryParams,
    #[uniform(109)]
    ground: BareGround,
    #[uniform(110)]
    trail: DrivenTrail,
}

/// The lines the wheels have actually driven, for the cover to print the tread
/// from. A line and not a raster: see `contacts::TrailPoint` for why.
#[derive(ShaderType, Reflect, Debug, Clone, Copy)]
pub struct DrivenTrail {
    /// The tyre printing them — pitch, lean, duty, depth.
    pub bar: Vec4,
    /// How many points are in use, in `.x`; the rest is spare.
    pub count: Vec4,
    /// Each point: where the wheel's middle was, metres of line before it, and
    /// half the tyre's width — negative where a run begins.
    pub points: [Vec4; crate::contacts::TRAIL_POINTS],
    /// How hard the tyre bore on the ground at each point, in kilopascals,
    /// then how much of its mark is left: two points to a column, the even
    /// one in `.xy` and the odd in `.zw`.
    pub hard: [Vec4; crate::contacts::TRAIL_POINTS / 2],
    /// Each block of `TRAIL_CHUNK` points: the box (min xy, max xy) its
    /// segments and their reach lie in; empty blocks hold an inside-out box.
    pub boxes: [Vec4; crate::contacts::TRAIL_POINTS / crate::contacts::TRAIL_CHUNK],
}

impl Default for DrivenTrail {
    fn default() -> Self {
        Self {
            bar: crate::layout::TyreTread::default().packed(),
            count: Vec4::ZERO,
            points: [Vec4::ZERO; crate::contacts::TRAIL_POINTS],
            hard: [Vec4::ZERO; crate::contacts::TRAIL_POINTS / 2],
            boxes: [Vec4::new(1.0, 1.0, -1.0, -1.0); crate::contacts::TRAIL_POINTS / crate::contacts::TRAIL_CHUNK],
        }
    }
}

impl DrivenTrail {
    pub fn of(trails: &crate::contacts::WheelTrails) -> Self {
        use crate::contacts::{TRAIL_CHUNK, TRAIL_POINTS};
        let mut out = Self { bar: trails.bar, ..Default::default() };
        let points = &trails.points[..trails.points.len().min(TRAIL_POINTS)];
        for (slot, point) in out.points.iter_mut().zip(points) {
            *slot = Vec4::new(point.at.x, point.at.y, point.along, point.half_width);
        }
        for (slot, point) in points.iter().enumerate() {
            let column = &mut out.hard[slot / 2];
            if slot % 2 == 0 {
                (column.x, column.y) = (point.ground_kpa, point.fade);
            } else {
                (column.z, column.w) = (point.ground_kpa, point.fade);
            }
        }
        // A segment ends at its point and starts at the one before; a cover
        // reads it up to three half widths off its line.
        for (block, bounds) in out.boxes.iter_mut().enumerate() {
            let first = (block * TRAIL_CHUNK).max(1);
            let last = ((block + 1) * TRAIL_CHUNK).min(points.len());
            if first >= last {
                continue;
            }
            let ends = &points[first - 1..last];
            let reach = ends.iter().map(|point| point.half_width.abs()).fold(0.0, f32::max) * 3.0;
            let low = ends.iter().map(|point| point.at).reduce(Vec2::min).unwrap() - reach;
            let high = ends.iter().map(|point| point.at).reduce(Vec2::max).unwrap() + reach;
            *bounds = Vec4::new(low.x, low.y, high.x, high.y);
        }
        out.count.x = points.len() as f32;
        out
    }
}

/// What kind of bare ground this is. Everything a profile cannot know — where
/// its field runs, what it abuts, the way through it — is left at its default
/// here and filled in by `ground` from the field's `Placed`.
#[derive(ShaderType, Reflect, Debug, Clone, Copy, Default)]
pub struct BareGround {
    /// Surface kind in x: zero terrestrial, one Mars, two Moon.
    pub planet: Vec4,
    pub world_to_planet: Mat4,
    /// Multiplies the soil's own colour.
    pub tint: Vec4,
    /// Metres across the clods, how deep they sit, how much the wind has
    /// combed it into ripples, and how far apart those ripples run.
    pub grain: Vec4,
    /// The colour of the grass that grows through it, and how much of the
    /// ground it takes: nought is barren.
    pub grass: Vec4,
    /// The field's own rectangle, so a surface that wears unevenly knows which
    /// way it runs: a road's ruts follow its length.
    pub extent: Vec4,
    /// How the wheels have worn it: half the gauge between the ruts, half the
    /// width of one rut, how bare the rut is, and how bare the rest of it is.
    /// All nought and the surface wears evenly, as a field does.
    pub tread: Vec4,
    /// What the ground wears to where it is driven: the fines go and the stone
    /// under them comes up, so a way is a surface of its own and not simply
    /// its field with the grass taken off. The last of it says how far it goes.
    pub stony: Vec4,
    /// What lies across each side, as that neighbour's own surface colour,
    /// and how far along each side the two wash into one another.
    pub west: Vec4,
    pub east: Vec4,
    pub south: Vec4,
    pub north: Vec4,
    pub reach: Vec4,
    /// The line the wheels follow, as eight points two to a column, with
    /// (how many, half the worn width) beside it. Fewer than two points and the
    /// wear runs down the field's own long axis, which is every straight way.
    pub way: Mat4,
    pub way_more: Mat4,
    pub way_shape: Vec4,
    /// The tyre that prints each of the two lines: pitch, lean, duty, depth.
    /// It belongs to whatever drives the way, not to the ground under it.
    pub bar: Vec4,
    pub bar_more: Vec4,
}

impl MaterialExtension for BareExtension {
    fn fragment_shader() -> ShaderRef {
        "embedded://gearbox_fields/bare/shaders/material.wesl".into()
    }

    fn deferred_fragment_shader() -> ShaderRef {
        "embedded://gearbox_fields/bare/shaders/material.wesl".into()
    }
}

/// Hands every bare ground the lines the wheels have driven. The trail is one
/// thing for the whole world but a material's bindings are its own, so it is
/// written into each of them — a couple of kilobytes a field, once a frame, and
/// only when there is anything to say.
fn carry_trail_to_grounds(
    trails: Res<crate::contacts::WheelTrails>,
    mut materials: ResMut<Assets<BareMaterial>>,
) {
    if !trails.is_changed() {
        return;
    }
    let laid = DrivenTrail::of(&trails);
    for (_, material) in materials.iter_mut() {
        material.extension.trail = laid;
    }
}

pub(super) struct BarePlugin;

impl Plugin for BarePlugin {
    fn build(&self, app: &mut App) {
        if !app.is_plugin_added::<gearbox_globe::surface::PlanetSurfaceShaderPlugin>() {
            app.add_plugins(gearbox_globe::surface::PlanetSurfaceShaderPlugin);
        }
        bevy::shader::load_shader_library!(app, "shaders/cover.wesl");
        bevy::shader::load_shader_library!(app, "shaders/material.wesl");
        bevy::shader::load_shader_library!(app, "shaders/vegetation.wesl");
        bevy::shader::load_shader_library!(app, "shaders/grit_sieve.wesl");
        app.add_plugins(MaterialPlugin::<BareMaterial>::default());
        app.init_resource::<PlanetSurfaceFrame>()
            .add_systems(PostUpdate, carry_planet_frame.in_set(PlanetSurfaceUpdates));
        app.add_systems(Update, carry_trail_to_grounds);
        // A worn track recovers slowly and marks deeply; sand holds a wheel
        // mark just as long but hardly darkens where it has been pressed.
        let response = WheelResponse {
            recovery_seconds: 330.0,
            bend: 0.9,
            darkening: 0.3,
            footprint_length: 0.3,
            tread: true,
        };
        let mut profiles = app.world_mut().resource_mut::<FieldProfiles>();
        profiles.register(FieldProfile {
            name: "ploughed",
            surface_tint: Vec4::new(0.060, 0.034, 0.018, 1.0),
            wheel_response: response,
            layers: standing(30.0, 2400.0, 440.0, 3.0, turned_clod, pebble),
            ground: ploughed_ground,
            tread: Vec4::ZERO,
            soft_border: 0.8,
            workable: false,
        });
        profiles.register(FieldProfile {
            name: "dirt",
            surface_tint: Vec4::new(0.115, 0.070, 0.038, 1.0),
            wheel_response: response,
            layers: standing(130.0, 1600.0, 1900.0, 6.0, worn_clod, pebble),
            ground: dirt_ground,
            tread: Vec4::ZERO,
            soft_border: 0.8,
            workable: false,
        });
        for (name, ground, worn) in [
            ("green-lane", green_lane as GroundFactory, 0.3),
            ("track", worn_track as GroundFactory, 0.6),
            ("road", bare_road as GroundFactory, 1.0),
        ] {
            profiles.register(FieldProfile {
                name,
                surface_tint: Vec4::new(0.108, 0.068, 0.038, 1.0),
                wheel_response: response,
                layers: standing(90.0, 900.0, 1400.0, 5.0, worn_clod, pebble),
                ground,
                tread: crate::runtime::plain_tread(worn),
                soft_border: 0.8,
                workable: false,
            });
        }
        profiles.register(FieldProfile {
            name: "sand",
            surface_tint: Vec4::new(0.245, 0.182, 0.098, 1.0),
            wheel_response: WheelResponse { darkening: 0.16, ..response },
            layers: standing(22.0, 120.0, 0.0, 0.8, blown_clod, bleached_pebble),
            ground: sand_ground,
            tread: Vec4::ZERO,
            soft_border: 0.8,
            workable: false,
        });
        for (name, tint, factory) in [
            ("mars", Vec4::new(0.24, 0.105, 0.047, 1.0), mars_ground as GroundFactory),
            ("moon", Vec4::new(0.115, 0.112, 0.108, 1.0), moon_ground as GroundFactory),
        ] {
            profiles.register(FieldProfile {
                name, surface_tint: tint,
                wheel_response: WheelResponse { recovery_seconds: 1_800.0, darkening: 0.18, ..response },
                layers: standing(32.0, 0.0, 0.0, 0.0, blown_clod, pebble),
                ground: factory, tread: Vec4::ZERO, soft_border: 0.0, workable: false,
            });
        }
    }
}

fn mars_ground(world: &mut World, tracks: Handle<Image>, wheels: WheelMapParams,
    geometry: SurfaceGeometry, placed: crate::profile::Placed, _work: Handle<Image>) -> Arc<dyn GroundSurface> {
    ground(world, tracks, wheels, geometry, placed, BareGround {
        planet: Vec4::X,
        tint: Vec4::new(0.24, 0.105, 0.047, 1.0),
        grain: Vec4::new(0.08, 0.18, 0.0, 0.35), grass: Vec4::ZERO, ..default()
    }, 0.95)
}

fn moon_ground(world: &mut World, tracks: Handle<Image>, wheels: WheelMapParams,
    geometry: SurfaceGeometry, placed: crate::profile::Placed, _work: Handle<Image>) -> Arc<dyn GroundSurface> {
    ground(world, tracks, wheels, geometry, placed, BareGround {
        planet: Vec4::new(2.0, 0.0, 0.0, 0.0),
        tint: Vec4::new(0.115, 0.112, 0.108, 1.0),
        grain: Vec4::new(0.045, 0.14, 0.0, 0.3), grass: Vec4::ZERO, ..default()
    }, 1.0)
}

/// Turned earth: dark, coarse and clodded, with the plough's own combing.
fn ploughed_ground(
    world: &mut World,
    trample: Handle<Image>,
    trample_params: WheelMapParams,
    geometry: SurfaceGeometry,
    placed: crate::profile::Placed,
    _work: Handle<Image>,
) -> Arc<dyn GroundSurface> {
    ground(
        world,
        trample,
        trample_params,
        geometry,
        placed,
        BareGround {
            tint: Vec4::new(0.060, 0.034, 0.018, 1.0),
            grain: Vec4::new(0.34, 1.0, 1.0, 1.25),
            grass: Vec4::new(0.033, 0.068, 0.023, 0.55),
            // A lane over a ploughed field is that field, rolled. Nobody carted
            // stone onto it, so it keeps its own dark tilth and only loses the
            // crumb; grey chippings here read as a road painted across a field.
            stony: compacted(Vec4::new(0.060, 0.034, 0.018, 1.0)).with_w(0.9),
            ..default()
        },
        0.93,
    )
}

/// A worn track or yard: paler, packed flat, barely combed.
fn dirt_ground(
    world: &mut World,
    trample: Handle<Image>,
    trample_params: WheelMapParams,
    geometry: SurfaceGeometry,
    placed: crate::profile::Placed,
    _work: Handle<Image>,
) -> Arc<dyn GroundSurface> {
    ground(
        world,
        trample,
        trample_params,
        geometry,
        placed,
        BareGround {
            tint: Vec4::new(0.115, 0.070, 0.038, 1.0),
            grain: Vec4::new(0.3, 0.40, 0.0, 1.6),
            grass: Vec4::new(0.033, 0.068, 0.023, 0.9),
            // Dirt is already packed; a way over it is the same dirt, harder.
            stony: compacted(Vec4::new(0.115, 0.070, 0.038, 1.0)).with_w(0.75),
            ..default()
        },
        0.88,
    )
}

/// A way across a field, worn by whatever drives it. How hard is the whole
/// dial: a green lane barely marked, two bare ruts with grass still holding
/// between them, or a road worn bare from side to side.
fn green_lane(w: &mut World, t: Handle<Image>, p: WheelMapParams, g: SurfaceGeometry,
    placed: crate::profile::Placed, _work: Handle<Image>) -> Arc<dyn GroundSurface> {
    // The layout may name a wear of its own; this is only the default.
    track(w, t, p, g, placed, placed.wear.unwrap_or(0.3))
}

fn worn_track(w: &mut World, t: Handle<Image>, p: WheelMapParams, g: SurfaceGeometry,
    placed: crate::profile::Placed, _work: Handle<Image>) -> Arc<dyn GroundSurface> {
    // The layout may name a wear of its own; this is only the default.
    track(w, t, p, g, placed, placed.wear.unwrap_or(0.6))
}

fn bare_road(w: &mut World, t: Handle<Image>, p: WheelMapParams, g: SurfaceGeometry,
    placed: crate::profile::Placed, _work: Handle<Image>) -> Arc<dyn GroundSurface> {
    // The layout may name a wear of its own; this is only the default.
    track(w, t, p, g, placed, placed.wear.unwrap_or(1.0))
}

fn track(
    world: &mut World,
    trample: Handle<Image>,
    trample_params: WheelMapParams,
    geometry: SurfaceGeometry,
    placed: crate::profile::Placed,
    worn: f32,
) -> Arc<dyn GroundSurface> {
    let tread = crate::runtime::plain_tread(worn);
    ground(
        world,
        trample,
        trample_params,
        geometry,
        placed,
        BareGround {
            tint: WAY_SOIL,
            grain: Vec4::new(0.28, 0.42, 0.0, 1.6),
            grass: Vec4::new(0.033, 0.068, 0.023, 1.0),
            tread,
            stony: WAY_HARDCORE,
            ..default()
        },
        0.9,
    )
}

/// Sand: pale, fine-grained, and combed into ripples by the wind.
fn sand_ground(
    world: &mut World,
    trample: Handle<Image>,
    trample_params: WheelMapParams,
    geometry: SurfaceGeometry,
    placed: crate::profile::Placed,
    _work: Handle<Image>,
) -> Arc<dyn GroundSurface> {
    ground(
        world,
        trample,
        trample_params,
        geometry,
        placed,
        BareGround {
            tint: Vec4::new(0.245, 0.182, 0.098, 1.0),
            grain: Vec4::new(0.16, 0.30, 1.0, 0.22),
            grass: Vec4::new(0.06, 0.08, 0.03, 0.0),
            // Damp sand packs hard under a wheel and darkens doing it, which is
            // the one place a way over sand can be told from the sand.
            stony: compacted(Vec4::new(0.245, 0.182, 0.098, 1.0)).with_w(0.8),
            ..default()
        },
        0.82,
    )
}

fn ground(
    world: &mut World,
    trample: Handle<Image>,
    trample_params: WheelMapParams,
    geometry: SurfaceGeometry,
    placed: crate::profile::Placed,
    mut bare: BareGround,
    roughness: f32,
) -> Arc<dyn GroundSurface> {
    // Every bare ground needs to know its own rectangle, not just the worn
    // ones: without it there is no telling how near an edge a pixel is.
    let bounds = placed.bounds;
    bare.extent = Vec4::new(bounds.min.x, bounds.min.y, bounds.max.x, bounds.max.y);
    // What lies across each side, so the ground washes into its neighbours
    // rather than stopping on a line.
    bare.west = placed.tint[0];
    bare.east = placed.tint[1];
    bare.south = placed.tint[2];
    bare.north = placed.tint[3];
    bare.reach = Vec4::from_array(placed.reach);
    (bare.way, bare.way_more, bare.way_shape) = placed.way.packed();
    (bare.bar, bare.bar_more) = placed.bars();
    // A road laid across the layout wears whatever it crosses, so a ploughed or
    // sandy field is worn along it too — not only the profiles that are ways in
    // themselves and set a tread of their own.
    if placed.worn() {
        bare.tread = placed.tread();
        // What it wears down to is the cover's own answer and is not filled in
        // here. Filling it in is how every ploughed and sandy field came to
        // have a grey stone lane across it: the way told the ground what colour
        // to be, when only the ground knows what is under it.
        debug_assert!(
            bare.stony.w > 0.0,
            "a bare cover that can be worn must say what its way comes to",
        );
    }
    let extension = BareExtension {
        trample,
        trample_params,
        heightmap: geometry.heightmap,
        geometry: geometry.params,
        ground: bare,
        trail: DrivenTrail::default(),
    };
    let material = world
        .resource_mut::<Assets<BareMaterial>>()
        .add(ExtendedMaterial {
            base: StandardMaterial {
                fog_enabled: bare.planet.x == 0.0,
                perceptual_roughness: roughness,
                metallic: 0.0,
                opaque_render_method: if (placed.bounds.max.x - placed.bounds.min.x) > 100_000.0 {
                    bevy::material::OpaqueRendererMethod::Forward
                } else {
                    bevy::material::OpaqueRendererMethod::Auto
                },
                ..default()
            },
            extension,
        });
    Arc::new(MaterialSurface(material))
}
