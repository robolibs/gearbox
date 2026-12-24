import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::alpha_discard,
};
@if(PREPASS_PIPELINE)
import bevy_pbr::{
    prepass::io::{VertexOutput, FragmentOutput},
    deferred::functions::deferred_output,
};
@else
import bevy_pbr::render::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};
import gearbox_fields::shaders::interaction::{WheelMapParams, sample_wheels, wheel_scar};
import gearbox_fields::harvested_wheat::shaders::patches::{regrowth, row_drift, row_wobble, plant_jog};
import gearbox_fields::shaders::surface_detail::{surface_footprint, filtered_clumps, fiber_stamp};
import gearbox_fields::shaders::surface_detail::{SurfaceGeometryParams, surface_geometry_normal, surface_relief};
@if(!PREPASS_PIPELINE)
import gearbox_fields::shaders::surface_detail::surface_lighting;
import gearbox_fields::tillage::shaders::work::{work_at, soil_relief, soil_colour, ridge_slope};
import gearbox_fields::bare::shaders::cover::{TRAIL_CHUNK, worn, washed_into, height_blend, settled, verge_damp, inside_field, rut_of, earth_mottle, way_read, tyre_bars, DrivenTrail, TREAD_SHOW, UNDER_SHOW, SEPARATE_M, TREAD_DEBUG, tread_checker, lattice};




@group(constants::MATERIAL_BIND_GROUP) @binding(111) var surface_heightmap: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(112) var<uniform> geometry: SurfaceGeometryParams;

@group(constants::MATERIAL_BIND_GROUP) @binding(109) var tracks: texture_2d<u32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(110) var<uniform> wheels: WheelMapParams;
// Where a tool has worked the stubble into soil, on the wheel map's grid.
@group(constants::MATERIAL_BIND_GROUP) @binding(115) var work_map: texture_2d<u32>;

struct WornStubble {
    extent: vec4<f32>,
    west: vec4<f32>,
    east: vec4<f32>,
    south: vec4<f32>,
    north: vec4<f32>,
    reach: vec4<f32>,
    tread: vec4<f32>,
    way: mat4x4<f32>,
    way_more: mat4x4<f32>,
    way_shape: vec4<f32>,
    bar: vec4<f32>,
    bar_more: vec4<f32>,
    soil: vec4<f32>,
    stony: vec4<f32>,
};
@group(constants::MATERIAL_BIND_GROUP) @binding(113) var<uniform> worn_ground: WornStubble;





// The same wear the bare grounds and the meadow read, so a road crossing from
// one field to the next does not change shape or colour on the boundary.

@group(constants::MATERIAL_BIND_GROUP) @binding(114) var<uniform> driven: DrivenTrail;

// How deep a wheel presses the ground it rolls over, at its worst. Shading and
// not geometry, for the same reason the authored ways' ruts are.
const RUT_DEEP_M: f32 = 0.022;

// The ground pressure a rut of `RUT_DEEP_M` belongs to: what a field tyre at
// working pressure bears, about a bar. Heavier or narrower than that and the
// wheel digs in further; lighter or wider and it hardly marks.
const RUT_AT_KPA: f32 = 100.0;

// What a wheel left here: the tyre's bars, and the trough it pressed the
// ground into. Both come off one walk of the line it drove.
struct Driven {
    // How much of a bar's print, its relief's slope in world x and z, and the
    // shading of the bar's own edges.
    bars: vec4<f32>,
    // How deep the trough is here — nought outside it — and the slope of its
    // sides in world x and z. A wheel does not paint a stripe, it presses a
    // hollow and pushes what it displaces up into a shoulder either side, and
    // without that the mark reads as a dark band laid on flat ground however
    // well the tread on it is drawn.
    rut: vec3<f32>,
    // How much of the tyre's width covers this point, straight off the line:
    // one under the middle of it, nought past its shoulder, and softened by
    // no more than the pixel can see. The map cannot answer this without a
    // staircase — it is a grid, and a wheel goes where it likes.
    cover: f32,
    // Whether a line runs near enough here for its word to stand over the
    // wheel map's. Inside this the map is not consulted at all: its stamp is
    // a rectangle of whole texels that overruns the tyre, and taken together
    // with the line by whichever is the greater, that overrun survives as a
    // blocky fringe outside the clean edge the line drew.
    near: f32,
}

// The print of a tyre on the line it drove, found by walking that line rather
// than by reading a raster. Each point holds where the wheel's middle was, how
// far along the line it lies, and half the tyre's width — negative where a run
// begins, so a wheel set down somewhere new is not joined to where it was.
//
// This is what the whole tread rests on. Against a line, where a point stands
// is exact: the nearest place on it gives the distance across, and that place's
// own distance along gives the phase. Neither has a grid to step on, neither
// needs four neighbours blended, and a turn is no different from a straight —
// the line simply curves. What it replaced could do none of that.
//
// Walked here and not in the shared cover file: naga_oil cannot carry a pointer
// into a uniform across a module boundary, and declaring the binding in the
// shared file would force it on every shader that imports it — blades and
// clumps included, which have no such binding.
fn trail_print(place: vec2<f32>, footprint: f32, pressed: f32) -> Driven {
    // Only ground a wheel has actually been over pays for the walk, which is
    // what lets the line be long enough to be worth keeping.
    if (pressed <= 0.0) {
        return Driven(vec4<f32>(0.0), vec3<f32>(0.0), 0.0, 0.0);
    }
    let count = i32(driven.count.x);
    var best_gap = 1e30;
    var best_across = 0.0;
    var best_along = 0.0;
    var best_half = 0.0;
    var best_heading = vec2<f32>(1.0, 0.0);
    var best_hard = 0.0;
    var best_fade = 1.0;
    // The nearest line that *crosses* the nearest one, kept apart from it so
    // that where two sets of wheelings meet both are drawn — the older pressed
    // over rather than wiped out.
    var under_gap = 1e30;
    var under_across = 0.0;
    var under_along = 0.0;
    var under_half = 0.0;
    var under_heading = vec2<f32>(1.0, 0.0);
    for (var i = 1; i < count; i = i + 1) {
        // A whole block of the line goes by when this point is outside its box.
        let block = i / TRAIL_CHUNK;
        let bounds = driven.boxes[block];
        if (any(place < bounds.xy) || any(place > bounds.zw)) {
            i = (block + 1) * TRAIL_CHUNK - 1;
            continue;
        }
        let to = driven.points[i];
        // A run's first point begins a line rather than continuing one.
        if (to.w < 0.0) {
            continue;
        }
        let back = driven.points[i - 1];
        let leg = to.xy - back.xy;
        let length_of = max(length(leg), 1e-4);
        let heading = leg / length_of;
        let at = clamp(dot(place - back.xy, heading), 0.0, length_of);
        let near = back.xy + heading * at;
        let gap = distance(place, near);
        let across = dot(place - near, vec2<f32>(-heading.y, heading.x));
        let along = abs(back.z) + at;
        // A different pass, told apart by how far along its own run it is.
        let crosses = abs(along - best_along) > SEPARATE_M;
        if (gap < best_gap) {
            // What was nearest drops underneath, if it runs across this one.
            if (crosses && best_gap < under_gap) {
                under_gap = best_gap;
                under_across = best_across;
                under_along = best_along;
                under_half = best_half;
                under_heading = best_heading;
            }
            best_gap = gap;
            best_across = across;
            best_along = along;
            best_half = abs(to.w);
            best_heading = heading;
            let column = driven.hard[i / 2];
            let load = select(column.xy, column.zw, (i & 1) == 1);
            best_hard = load.x;
            best_fade = load.y;
        } else if (crosses && gap < under_gap) {
            under_gap = gap;
            under_across = across;
            under_along = along;
            under_half = abs(to.w);
            under_heading = heading;
        }
    }
    if (best_half <= 0.0 || best_gap > best_half * 3.0) {
        return Driven(vec4<f32>(0.0), vec3<f32>(0.0), 0.0, 0.0);
    }
    // Near enough to speak for this ground, even where it says the tyre did
    // not reach: that nought is an answer, and a better one than the map's.
    if (best_gap > best_half * 1.8) {
        return Driven(vec4<f32>(0.0), vec3<f32>(0.0), 0.0, 1.0);
    }
    // Fading by how far out of the tyre's own width the point lies, so the
    // print ends where the tyre did and not where any grid happened to fall.
    let within = 1.0 - smoothstep(0.80, 1.0, abs(best_across) / best_half);
    var top = tyre_bars(best_along, best_across, best_heading,
        vec2<f32>(-best_heading.y, best_heading.x), driven.bar, within, footprint);
    if (TREAD_DEBUG) {
        top = vec4<f32>(tread_checker(best_along, best_across) * within, 0.0, 0.0, 0.0);
    }
    // The line already here keeps its share of the print, and what the new
    // lugs do not cover of it still shows through. Driving over a track does
    // not sweep it away.
    var bars = top * best_fade;
    var under_rut = 0.0;
    if (under_half > 0.0 && under_gap <= under_half * 1.8) {
        let under_within = 1.0 - smoothstep(0.80, 1.0, abs(under_across) / under_half);
        var older = tyre_bars(under_along, under_across, under_heading,
            vec2<f32>(-under_heading.y, under_heading.x), driven.bar, under_within, footprint);
        if (TREAD_DEBUG) {
            older = vec4<f32>(tread_checker(under_along + 0.11, under_across + 0.11) * under_within, 0.0, 0.0, 0.0);
        }
        bars = top + older * UNDER_SHOW * (1.0 - top.x);
        under_rut = UNDER_SHOW;
    }

    // The trough, across the tyre: a rounded floor out to the shoulder, then
    // the spoil standing proud just outside it. How deep goes with how hard the
    // ground was worked here, so a wheel that merely passed leaves a crease and
    // one that has been over a dozen times leaves a rut.
    let axle = vec2<f32>(-best_heading.y, best_heading.x);
    let share = best_across / best_half;
    // How deep the wheel pressed goes with how hard it bore on the ground —
    // the load it carried over the patch it carried it on — and not with how
    // lately it came past, which is what `pressed` is and says nothing about
    // weight. A laden trailer on narrow tyres cuts in where an empty tractor
    // on flotation tyres barely marks. `RUT_AT_KPA` is what a field tyre at
    // working pressure does, so that case is unchanged and everything heavier
    // or narrower now tells itself apart from it.
    let bearing = clamp(best_hard / RUT_AT_KPA, 0.0, 2.5);
    let deep = RUT_DEEP_M * clamp(pressed, 0.0, 1.0) * bearing;
    let floor_of = 1.0 - smoothstep(0.0, 1.0, abs(share));
    let shoulder = (1.0 - smoothstep(0.0, 0.55, abs(abs(share) - 1.22))) * 0.42;
    let depth = -deep * floor_of + deep * shoulder;
    // The slope of that profile, taken in closed form and laid straight into
    // the normal: the trough is a hand's breadth across and the terrain carries
    // a metre to the cell, so it can never be dug into the mesh.
    let falls = deep * 1.9 * share * (1.0 - smoothstep(0.7, 1.35, abs(share)));
    var rut = vec3<f32>(depth, falls * axle.x / best_half, falls * axle.y / best_half);
    // The crossing line's trough is pressed in as well, so ground driven over
    // twice is dug a little deeper rather than having one of its ruts filled
    // back in.
    if (under_rut > 0.0) {
        let under_axle = vec2<f32>(-under_heading.y, under_heading.x);
        let under_share = under_across / under_half;
        let under_floor = 1.0 - smoothstep(0.0, 1.0, abs(under_share));
        let under_shoulder = (1.0 - smoothstep(0.0, 0.55, abs(abs(under_share) - 1.22))) * 0.42;
        let under_depth = -deep * under_floor + deep * under_shoulder;
        let under_falls = deep * 1.9 * under_share * (1.0 - smoothstep(0.7, 1.35, abs(under_share)));
        rut += vec3<f32>(under_depth,
            under_falls * under_axle.x / under_half,
            under_falls * under_axle.y / under_half) * under_rut;
    }
    // Soft by a pixel's width, so the edge is smooth however close the eye
    // gets and however the track lies against the world's axes.
    let soft = clamp(footprint / max(best_half, 0.01), 0.02, 0.5);
    let cover = (1.0 - smoothstep(1.0 - soft, 1.0 + soft, abs(best_across) / best_half))
        * clamp(bearing, 0.35, 1.0) * best_fade;
    return Driven(bars, rut, cover, 1.0);
}


fn stubble_worn(place: vec2<f32>) -> f32 {
    return worn(place, worn_ground.extent, worn_ground.tread,
        worn_ground.way, worn_ground.way_more, worn_ground.way_shape);
}

// A stubble field meets its neighbours from its own side too. Without this the
// blend was one-sided: the meadow next door washed towards the stubble's colour
// and the stubble washed towards nothing, so the join fell on a line.
fn washed(place: vec2<f32>, colour: vec3<f32>) -> vec3<f32> {
    return washed_into(place, colour, worn_ground.extent,
        mat4x4<f32>(worn_ground.west, worn_ground.east, worn_ground.south, worn_ground.north),
        worn_ground.reach);
}

@group(constants::MATERIAL_BIND_GROUP) @binding(100)
var terrain_albedo: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(101)
var terrain_albedo_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(102)
var terrain_height: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(104)
var terrain_detail_albedo: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(106)
var terrain_detail_height: texture_2d<f32>;
// rgb multiplies the field colour, a scales the cut-hay rows.
@group(constants::MATERIAL_BIND_GROUP) @binding(108)
var<uniform> terrain_tint: vec4<f32>;

fn smooth01(v: f32) -> f32 {
    let t = saturate(v);
    return t * t * (3.0 - 2.0 * t);
}

fn smooth2(v: vec2<f32>) -> vec2<f32> {
    return v * v * (vec2<f32>(3.0) - 2.0 * v);
}

fn hash21(p: vec2<f32>) -> f32 {
    return fract(sin(dot(p, vec2<f32>(127.1, 311.7))) * 43758.5453123);
}

fn noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = smooth2(fract(p));
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

fn fbm(p: vec2<f32>) -> f32 {
    var sum = 0.0;
    var amp = 0.5;
    var freq = 1.0;
    var norm = 0.0;
    for (var i = 0; i < 5; i = i + 1) {
        sum = sum + amp * noise(p * freq);
        norm = norm + amp;
        amp = amp * 0.5;
        freq = freq * 2.03;
    }
    return sum / norm;
}

fn sample_variant(
    tex: texture_2d<f32>,
    smp: sampler,
    uv: vec2<f32>,
    cell: vec2<f32>,
    seed: f32,
) -> vec4<f32> {
    let r = hash21(cell + vec2<f32>(seed, seed * 1.37));
    let local = fract(uv);
    var p = local;
    var dx = dpdx(uv);
    var dy = dpdy(uv);
    if (r < 0.25) {
        p = local;
    } else if (r < 0.5) {
        p = vec2<f32>(local.y, 1.0 - local.x);
        dx = vec2<f32>(dx.y, -dx.x);
        dy = vec2<f32>(dy.y, -dy.x);
    } else if (r < 0.75) {
        p = vec2<f32>(1.0 - local.x, 1.0 - local.y);
        dx = -dx;
        dy = -dy;
    } else {
        p = vec2<f32>(1.0 - local.y, local.x);
        dx = vec2<f32>(-dx.y, dx.x);
        dy = vec2<f32>(-dy.y, dy.x);
    }
    if (hash21(cell + vec2<f32>(seed * 2.1, 19.7)) > 0.5) {
        p.x = 1.0 - p.x;
        dx.x = -dx.x;
        dy.x = -dy.x;
    }
    let offset = vec2<f32>(
        hash21(cell + vec2<f32>(41.3 + seed, 7.1)),
        hash21(cell + vec2<f32>(13.9, 67.7 + seed))
    );
    return textureSampleGrad(tex, smp, fract(p + offset), dx, dy);
}

fn scatter_sample(tex: texture_2d<f32>, smp: sampler, uv: vec2<f32>, seed: f32) -> vec4<f32> {
    let cell = floor(uv);
    let local = fract(uv);
    let f = smooth2(local);
    let c00 = sample_variant(tex, smp, uv, cell, seed);
    let c10 = sample_variant(tex, smp, uv, cell + vec2<f32>(1.0, 0.0), seed);
    let c01 = sample_variant(tex, smp, uv, cell + vec2<f32>(0.0, 1.0), seed);
    let c11 = sample_variant(tex, smp, uv, cell + vec2<f32>(1.0, 1.0), seed);
    return mix(mix(c00, c10, f.x), mix(c01, c11, f.x), f.y);
}

const HARVEST_PASS_WIDTH_M: f32 = 4.0;
const HARVEST_RESIDUE_WIDTH_M: f32 = 1.0;
const HARVEST_EDGE_BLEND_M: f32 = 0.4;

fn cut_hay_mask(world_xz: vec2<f32>) -> f32 {
    let spacing = HARVEST_PASS_WIDTH_M;
    let waviness = sin(world_xz.x * 0.030 + 3.0 * fbm(world_xz * 0.010)) * 1.4;
    let row = fract((world_xz.y + waviness + 1000.0) / spacing) * spacing;
    let dist = abs(row - spacing * 0.5);
    let half_width = HARVEST_RESIDUE_WIDTH_M * 0.5;
    let half_blend = HARVEST_EDGE_BLEND_M * 0.5;
    let core = 1.0 - smoothstep(half_width - half_blend, half_width + half_blend, dist);
    let clumps = fbm(world_xz * vec2<f32>(0.055, 0.035) + vec2<f32>(17.0, -23.0));
    let broken = smooth01((clumps - 0.22) / 0.78);
    let flecks = pow(fbm(world_xz * vec2<f32>(0.35, 0.22) + vec2<f32>(-8.0, 14.0)), 5.0) * 0.28;
    return saturate(core * (0.45 + 0.55 * broken) + flecks * sqrt(core));
}

fn terrain_color(world_xz: vec2<f32>) -> vec4<f32> {
    // Layer ground textures at coarse and fine world-space scales.
    let base = scatter_sample(terrain_albedo, terrain_albedo_sampler, world_xz / 3.6, 11.0);
    let base_h = scatter_sample(terrain_height, terrain_albedo_sampler, world_xz / 3.6 + vec2<f32>(3.1, -1.7), 23.0).r;
    let base_micro = scatter_sample(terrain_albedo, terrain_albedo_sampler, world_xz / 1.25 + vec2<f32>(61.0, -37.0), 59.0);
    let base_micro_h = scatter_sample(terrain_height, terrain_albedo_sampler, world_xz / 1.25 + vec2<f32>(7.7, -5.3), 61.0).r;
    let detail = scatter_sample(terrain_detail_albedo, terrain_albedo_sampler, world_xz / 2.2 + vec2<f32>(19.3, -7.1), 37.0);
    let detail_h = scatter_sample(terrain_detail_height, terrain_albedo_sampler, world_xz / 2.2 + vec2<f32>(-2.9, 4.7), 41.0).r;
    let detail_micro = scatter_sample(terrain_detail_albedo, terrain_albedo_sampler, world_xz / 0.85 + vec2<f32>(-43.0, 91.0), 83.0);
    let detail_micro_h = scatter_sample(terrain_detail_height, terrain_albedo_sampler, world_xz / 0.85 + vec2<f32>(12.0, 31.0), 89.0).r;

    var c = mix(base, base_micro, 0.22);
    let macro_n = fbm(world_xz * 0.0018 + vec2<f32>(5.0, -11.0));
    let straw_n = fbm(world_xz * 0.0045 + vec2<f32>(-31.0, 19.0));
    let luma = saturate(dot(c.rgb, vec3<f32>(0.30, 0.59, 0.11)));
    let cut_wheat = vec4<f32>(
        0.68 + luma * 0.24,
        0.55 + luma * 0.22,
        0.29 + luma * 0.16,
        1.0
    );
    c = mix(c, cut_wheat, 0.72);
    let shade = 0.90 + macro_n * 0.18 + straw_n * 0.04;
    c = vec4<f32>(
        clamp(c.rgb * vec3<f32>(1.06, 1.00, 0.82) * shade, vec3<f32>(0.0), vec3<f32>(1.0)),
        c.a
    );

    // Three independent patch scales: broad field color zones, middle
    // dirt/stubble patches, and very fine chopped-straw/soil speckle.
    let broad_noise = fbm(world_xz * 0.0018 + vec2<f32>(71.0, -113.0));
    let mid_noise = fbm(world_xz * 0.010 + vec2<f32>(-31.0, 57.0));
    let fine_noise = fbm(world_xz * 0.18 + vec2<f32>(129.0, -203.0));
    // Continuous high-frequency grain.
    let fine_grain = fbm(world_xz * 1.35 + vec2<f32>(401.0, -277.0));
    let broad_mask = smooth01((broad_noise - 0.16) / 0.62);
    let mid_mask = smooth01((mid_noise - 0.12) / 0.52);
    let fine_mask = saturate(
        smooth01((fine_noise - 0.18) / 0.36) * 0.44
        + smooth01((fine_grain - 0.46) / 0.48) * 0.30
    );
    let patch_mask = saturate(broad_mask * 0.48 + mid_mask * 0.70);
    let detail_mix = mix(detail, detail_micro, 0.35);
    let detail_luma = saturate(dot(detail_mix.rgb, vec3<f32>(0.30, 0.59, 0.11)));
    let detail_height_mix = saturate(detail_h * 0.68 + detail_micro_h * 0.32);
    let broad_field = vec4<f32>(
        0.48 + detail_luma * 0.30 + detail_height_mix * 0.10,
        0.37 + detail_luma * 0.25 + detail_height_mix * 0.06,
        0.16 + detail_luma * 0.14 + detail_height_mix * 0.03,
        1.0
    );
    let mid_brown = vec4<f32>(
        0.25 + detail_luma * 0.46 + detail_height_mix * 0.22,
        0.18 + detail_luma * 0.33 + detail_height_mix * 0.12,
        0.07 + detail_luma * 0.19 + detail_height_mix * 0.04,
        1.0
    );
    let height_shade = 0.66 + (base_h * 0.25 + base_micro_h * 0.20 + detail_height_mix * 0.55) * 0.62;
    c = mix(c, broad_field, broad_mask * 0.10);
    c = mix(c, mid_brown, mid_mask * 0.16);
    c = vec4<f32>(
        clamp(c.rgb * vec3<f32>(height_shade, height_shade, height_shade * 0.90), vec3<f32>(0.0), vec3<f32>(1.0)),
        c.a
    );

    let hard_noise = fbm(world_xz * vec2<f32>(0.026, 0.021) + vec2<f32>(-137.0, 53.0));
    let hard_mask = saturate(
        smooth01((hard_noise - 0.22) / 0.44) * (0.34 + detail_height_mix * 0.48)
        + fine_mask * 0.46
    );
    let hard_detail = vec4<f32>(
        0.18 + detail_luma * 0.60 + detail_height_mix * 0.16,
        0.12 + detail_luma * 0.42 + detail_height_mix * 0.09,
        0.045 + detail_luma * 0.22 + detail_height_mix * 0.03,
        1.0
    );
    c = mix(c, hard_detail, hard_mask * 0.14);

    let fine_stubble = vec4<f32>(
        0.40 + detail_luma * 0.38,
        0.27 + detail_luma * 0.28,
        0.085 + detail_luma * 0.14,
        1.0
    );
    let fine_bright_straw = vec4<f32>(0.92, 0.74, 0.32, 1.0);
    let fine_dark_stubble = vec4<f32>(0.13, 0.085, 0.035, 1.0);
    c = mix(c, fine_stubble, fine_mask * 0.26);
    c = mix(c, fine_bright_straw, fine_mask * smooth01((fine_grain - 0.70) / 0.20) * 0.26);
    c = mix(c, fine_dark_stubble, fine_mask * smooth01((0.24 - fine_grain) / 0.24) * 0.32);

    // Modulate fine-pattern contrast.
    let fine_contrast = 0.84 + fine_mask * (0.18 + fine_grain * 0.14);
    c = vec4<f32>(
        clamp(c.rgb * vec3<f32>(fine_contrast * 1.04, fine_contrast, fine_contrast * 0.90), vec3<f32>(0.0), vec3<f32>(1.0)),
        c.a
    );

    // Final close-up stubble/grain pass: visible only as small-scale
    // contrast, not as a broad color patch.
    let micro_luma = saturate(dot(base_micro.rgb * 0.45 + detail_micro.rgb * 0.55, vec3<f32>(0.30, 0.59, 0.11)));
    let micro_shade = 0.82 + micro_luma * 0.24 + (base_micro_h * 0.4 + detail_micro_h * 0.6) * 0.16;
    c = vec4<f32>(
        clamp(c.rgb * vec3<f32>(micro_shade * 1.03, micro_shade, micro_shade * 0.92), vec3<f32>(0.0), vec3<f32>(1.0)),
        c.a
    );
    let footprint = surface_footprint(world_xz);
    let clumps = filtered_clumps(world_xz, 0.65, footprint, 71.3);
    let litter = filtered_clumps(world_xz, 1.9, footprint, 23.7);
    let chopped = fiber_stamp(world_xz, 0.14, 0.028, footprint, 31.4);
    let straw = fiber_stamp(world_xz, 0.28, 0.035, footprint, 57.8);
    let mat = fiber_stamp(world_xz, 0.32, 0.018, footprint, 91.2);
    let straw_color = mix(vec3<f32>(0.43, 0.28, 0.095), vec3<f32>(0.67, 0.47, 0.20), litter);
    let broken_soil = c.rgb * mix(0.72, 1.12, clumps);
    c = vec4<f32>(mix(broken_soil, straw_color, clamp(chopped * 0.75 + straw * 0.65 + mat * 0.40, 0.0, 0.9)), c.a);
    // Drill rows of cut stubs, a pale top per plant and soil between; rows
    // settle to their average once one spans only a few pixels.
    let row_y = world_xz.y - row_drift(world_xz);
    let row_index = floor(row_y / 0.125);
    let plant_cell = floor(world_xz.x / 0.05);
    let row_d = abs(row_y - (row_index + 0.5) * 0.125 - row_wobble(row_index, world_xz.x)
        - plant_jog(row_index, plant_cell));
    let plant_x = (plant_cell + 0.5 + (hash21(vec2<f32>(plant_cell, row_index)) - 0.5) * 0.6) * 0.05;
    let gap = step(0.12, hash21(vec2<f32>(plant_cell + 0.5, row_index * 1.7)));
    let stubs = (1.0 - smoothstep(0.012, 0.03 + footprint, row_d))
        * mix(0.55, 1.0, noise(vec2<f32>(world_xz.x * 1.5, row_index * 3.1)));
    let dots = stubs * gap * (1.0 - smoothstep(0.008, 0.016 + footprint, abs(world_xz.x - plant_x)));
    let resolved_rows = 1.0 - smoothstep(0.03, 0.08, footprint);
    let rows = mix(0.35, stubs, resolved_rows);
    let tops = mix(0.12, dots, resolved_rows);
    c = vec4<f32>(mix(c.rgb * mix(0.85, 1.0, rows), vec3<f32>(0.50, 0.38, 0.17), rows * 0.45), 1.0);
    c = vec4<f32>(mix(c.rgb, vec3<f32>(0.78, 0.64, 0.34), tops * 0.5), 1.0);
    // Alternate combine passes lean their stubble opposite ways.
    let cut_pass = floor((world_xz.y + 2.0 * sin(world_xz.x * 0.03)) / 4.0);
    c = vec4<f32>(c.rgb * select(0.94, 1.05, fract(cut_pass * 0.5) < 0.25), 1.0);
    // Regrowth patches: olive-green cover over the straw.
    let green_luma = saturate(dot(c.rgb, vec3<f32>(0.30, 0.59, 0.11)));
    let regrowth_color = vec3<f32>(0.20, 0.29, 0.075) * (0.75 + green_luma * 0.6) * mix(0.9, 1.1, litter);
    c = vec4<f32>(mix(c.rgb, regrowth_color, regrowth(world_xz) * 0.6), c.a);
    let residue = cut_hay_mask(world_xz) * terrain_tint.a;
    let residue_tint = mix(vec3<f32>(1.0), vec3<f32>(0.94, 0.925, 0.91), residue);
    return vec4<f32>(clamp(c.rgb * residue_tint * terrain_tint.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
}

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    if (inside_field(in.world_position.xz, worn_ground.extent, worn_ground.reach) < 0.0) {
        discard;
    }
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    let normal = surface_geometry_normal(surface_heightmap, geometry, in.world_position.xz, in.world_normal);
    // The print of the tyre bars, tilting the normal rather than tinting the
    // ground: a chevron is a shape, and a shape wants the sun to find it.
    // Only a wheel that has rolled here leaves one. A way the layout laid out
    // is ground worn down by years of traffic, not one tyre's chevron held in it.
    let footprint_here = surface_footprint(in.world_position.xz);
    // The tread comes off the line the wheel drove, not out of the wheel map:
    // a lug is finer than a texel, so the raster could never hold it steady.
    let drove = trail_print(in.world_position.xz, footprint_here,
        wheel_scar(tracks, wheels, in.world_position.xz));
    // The map holds what the line has let go of, and the line holds what is
    // freshest. Neither cancels the other: the fresher print goes on top and
    // the other shows through wherever it leaves the ground uncovered.
    // The tread is the line's alone. The wheel map can hold that a wheel was
    // here and how hard, but it cannot hold a lug: it is a grid of an eighth
    // of a metre and a lug is a fifth of one. Drawn from it anyway, the trail
    // behind a machine did not fade as the line let go of it — it *changed*,
    // from the walked drawing to a coarse one, somewhere back down the field.
    // Now the line eases its own tread out along its oldest stretch and there
    // is nothing waiting to take it over.
    let fresh = drove.bars;
    let older = vec4<f32>(0.0);
    let print = fresh * TREAD_SHOW;
    // The same composite, undimmed, for the debug view: black is ground no
    // wheel has touched, and every pass is its own checkerboard over it.
    // Coverage, not the tread: how much of the tyre's width is on this point.
    // Black is ground no wheel has touched. This is the thing to look at for
    // borders, seams and stairsteps; the lugs fade with distance by design and
    // hide all of it.
    let shown = clamp(drove.cover, 0.0, 1.0);
    pbr_input.N = normalize(
        surface_relief(in.world_position.xz, normal, surface_footprint(in.world_position.xz))
        + vec3<f32>(print.y, 0.0, print.z));
    pbr_input.world_normal = normal;
    var color = terrain_color(in.world_position.xz);
    // One drawing of a trail and one only: the line the wheel drove. The
    // wheel map is not consulted for it at all. Two drawings of the same mark
    // means a handoff, and a handoff means the trail behind a machine stops
    // being what it was and becomes something coarser, somewhere back down the
    // field. It eases out with the line that holds it and then it is gone.
    let pressed = drove.cover;
    color = vec4<f32>(color.rgb * (1.0 - wheels.darkening * pressed), 1.0);
    // A way worn across the stubble: the rows go and the earth under them shows.
    // One walk of the way for the wear and the rut both.
    let read = way_read(in.world_position.xz, worn_ground.extent, worn_ground.tread,
        worn_ground.way, worn_ground.way_more, worn_ground.way_shape);
    let bared = max(read.x, drove.cover * 0.6);
    let grit = fbm(in.world_position.xz * 1.6);
    let pool = vec3<f32>(read.y, read.z * smoothstep(0.46, 0.86, lattice(in.world_position.xz, 7.5) * 0.62 + lattice(in.world_position.xz + 29.0, 1.9) * 0.38), read.w);
    let earth = mix(worn_ground.soil.rgb, worn_ground.stony.rgb, settled(read.x)) * (0.8 + grit * 0.5)
        * earth_mottle(in.world_position.xz, surface_footprint(in.world_position.xz)) * mix(1.0, 0.58, pool.y)
        * mix(1.0, pool.z, 1.0 - smoothstep(0.02, 0.10, surface_footprint(in.world_position.xz)));
    // The taller of the two takes the pixel rather than the two being faded
    // together: the earth rises through the stubble's own hollows instead of
    // being washed over it, which is the difference between worn and painted.
    // The stubble stands level, not as tall as its drill rows are bright: cut
    // on the rows, a way crossing them at a slant ended a row at a time.
    let met = height_blend(color.rgb, 0.5, 1.0 - bared, earth, grit, bared);
    color = vec4<f32>(washed(in.world_position.xz,
        met.rgb * mix(1.0, 0.74, verge_damp(bared)) * mix(1.0, 0.40, print.x) * clamp(1.0 + print.w * 0.85, 0.25, 1.85)), 1.0);
    @if((VERTEX_COLORS))
    color = color * in.color;
    // Where a tool has worked the stubble it is soil, cut and ridged. Near to
    // the relief layer stands over this as geometry; further off this is all
    // that is seen of it, in the same colour and with the ridges in its light.
    let soil_uv = in.world_position.xz / 1.5;
    let soil_base = mix(
        textureSample(terrain_albedo, terrain_albedo_sampler, soil_uv).rgb,
        textureSample(terrain_albedo, terrain_albedo_sampler, vec2<f32>(-soil_uv.y, soil_uv.x) * 0.61 + 0.37).rgb,
        0.4);
    let work = work_at(work_map, wheels, in.world_position.xz);
    let worked = smoothstep(0.0, 0.6, work.amount);
    if (work.amount > 0.0) {
        let xz = in.world_position.xz;
        let relief = soil_relief(work, xz);
        color = vec4<f32>(mix(color.rgb, soil_colour(soil_base, work, xz, relief), worked), 1.0);
        let slope = ridge_slope(work);
        pbr_input.N = normalize(mix(pbr_input.N, normalize(normal + vec3<f32>(-slope.x, 0.0, -slope.y)), worked));
    }
    pbr_input.material.base_color = alpha_discard(pbr_input.material.flags, pbr_input.material.alpha_cutoff, color);
    pbr_input.material.perceptual_roughness = 0.98;
    pbr_input.material.reflectance = vec3<f32>(0.04);
    pbr_input.specular_occlusion = 0.0;
    pbr_input.material.metallic = 0.0;

@if(PREPASS_PIPELINE)
    return deferred_output(in, pbr_input);
@else {
    var out: FragmentOutput;
    // Worked soil has no straw canopy left to catch the light.
    out.color = surface_lighting(pbr_input, 0.45 * (1.0 - pressed) * (1.0 - worked));
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    if (TREAD_DEBUG) {
        out.color = vec4<f32>(vec3<f32>(shown), 1.0);
    }
    return out;
}
}
