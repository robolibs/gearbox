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
    mesh_view_bindings::lights,
};
import gearbox_fields::shaders::surface_detail::{SurfaceGeometryParams, surface_geometry_normal};
import gearbox_fields::shaders::interaction::{WheelMapParams, sample_wheel_mark};
import gearbox_fields::concrete::shaders::yard::{SLAB_M, JOINT_M, slab_rand, yard_noise, slab_cell, joint_distances, yard_weedy, yard_place, yard_to_world};

// Cast concrete yard: 3 m slabs of scanned concrete (Poly Haven, CC0).
// Every slab is its own pour — the scan is turned and shifted per slab and
// the seams fall in the joints — and mossy concrete creeps in from the
// joints where the yard has gone to seed.




@group(constants::MATERIAL_BIND_GROUP) @binding(100) var clean_albedo: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var yard_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(102) var clean_normal: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(103) var clean_arm: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(104) var trample: texture_2d<u32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(105) var<uniform> trample_params: WheelMapParams;
@group(constants::MATERIAL_BIND_GROUP) @binding(106) var surface_heightmap: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(107) var<uniform> geometry: SurfaceGeometryParams;
@group(constants::MATERIAL_BIND_GROUP) @binding(108) var moss_albedo: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(109) var moss_normal: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(110) var moss_arm: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(111) var<uniform> yard_turn: vec4<f32>;

// Ground the scans cover: the clean floor is 3 m across, the mossy one 2 m.
const CLEAN_M: f32 = 3.0;
const MOSS_M: f32 = 2.0;

// A vector turned by `quarter` right angles.
fn turn(v: vec2<f32>, quarter: u32) -> vec2<f32> {
    switch (quarter & 3u) {
        case 1u: { return vec2<f32>(-v.y, v.x); }
        case 2u: { return -v; }
        case 3u: { return vec2<f32>(v.y, -v.x); }
        default: { return v; }
    }
}

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    let world_xz = in.world_position.xz;
    let yard_xz = yard_place(world_xz, yard_turn.x);
    let ground = surface_geometry_normal(surface_heightmap, geometry, world_xz, in.world_normal);

    // This slab's pour: the scan turned and shifted, gradients kept
    // continuous so mips do not seam at the slab edge.
    let cell = slab_cell(yard_xz);
    let quarter = u32(slab_rand(cell, 1u) * 4.0);
    let shift = vec2<f32>(slab_rand(cell, 2u), slab_rand(cell, 3u));
    let local = turn(yard_xz - (vec2<f32>(cell) + vec2<f32>(0.5)) * SLAB_M, quarter);
    // Once a pixel spans several texels, read one mip coarser and flatten the
    // relief: sub-pixel bumps lit by a raking sun are grain, not texture.
    let footprint = max(length(dpdx(yard_xz)), length(dpdy(yard_xz)));
    let coarse = smoothstep(0.003, 0.012, footprint);
    let ddx = turn(dpdx(yard_xz), quarter) * mix(1.0, 1.8, coarse);
    let ddy = turn(dpdy(yard_xz), quarter) * mix(1.0, 1.8, coarse);
    var sun_height = 0.7;
@if(!PREPASS_PIPELINE)
    if (lights.n_directional_lights > 0u) {
        sun_height = max(lights.directional_lights[0].direction_to_light.y, 0.0);
    }
    let relief_strength = mix(1.0, 0.3, smoothstep(0.003, 0.02, footprint))
        * mix(0.45, 1.0, smoothstep(0.1, 0.6, sun_height));
    let uv = local / CLEAN_M + shift;
    // A second, larger reading of the same scan breaks the repeat inside
    // one slab.
    let uv_wide = local / (CLEAN_M * 2.3) + shift.yx;
    let wide = smoothstep(0.3, 0.7, yard_noise(yard_xz * 0.45));
    var albedo = mix(textureSampleGrad(clean_albedo, yard_sampler, uv, ddx / CLEAN_M, ddy / CLEAN_M).rgb,
        textureSampleGrad(clean_albedo, yard_sampler, uv_wide, ddx / (CLEAN_M * 2.3), ddy / (CLEAN_M * 2.3)).rgb, wide * 0.6);
    var bump = textureSampleGrad(clean_normal, yard_sampler, uv, ddx / CLEAN_M, ddy / CLEAN_M).xyz * 2.0 - 1.0;
    var arm = textureSampleGrad(clean_arm, yard_sampler, uv, ddx / CLEAN_M, ddy / CLEAN_M).rgb;

    // Joints: the open gap, and how near this point is to one.
    let reach = joint_distances(yard_xz);
    let to_joint = min(reach.x, reach.y);
    let soft = max(fwidth(to_joint), 0.001);
    let gap = 1.0 - smoothstep(JOINT_M * 0.5 - soft, JOINT_M * 0.5 + soft, to_joint);

    // Moss and staining where the yard is weedy: patches on the slab,
    // thickest along the joints it spreads from.
    let weedy = yard_weedy(yard_xz);
    let patches = smoothstep(0.45, 0.75, yard_noise(yard_xz * 0.6 + vec2<f32>(5.0, 11.0)));
    let creep = (1.0 - smoothstep(0.0, 0.5, to_joint)) * smoothstep(0.25, 0.6, yard_noise(yard_xz * 1.7));
    let moss = clamp(weedy * max(patches * 0.8, creep), 0.0, 1.0);
    if (moss > 0.004) {
        let uv_moss = local / MOSS_M + shift.yx * 3.0;
        albedo = mix(albedo, textureSampleGrad(moss_albedo, yard_sampler, uv_moss, ddx / MOSS_M, ddy / MOSS_M).rgb, moss);
        bump = mix(bump, textureSampleGrad(moss_normal, yard_sampler, uv_moss, ddx / MOSS_M, ddy / MOSS_M).xyz * 2.0 - 1.0, moss);
        arm = mix(arm, textureSampleGrad(moss_arm, yard_sampler, uv_moss, ddx / MOSS_M, ddy / MOSS_M).rgb, moss);
    }

    // No two pours cure to the same grey, and dirt gathers along an edge.
    let pour = slab_rand(cell, 4u);
    albedo *= mix(0.86, 1.06, pour) * mix(vec3<f32>(1.0, 0.99, 0.965), vec3<f32>(0.975, 0.99, 1.0), slab_rand(cell, 5u));
    albedo *= 1.0 - (1.0 - smoothstep(0.0, 0.12, to_joint)) * mix(0.08, 0.22, weedy);

    // The gap itself: dark sealant where kept, soil where weeds root.
    let fill = mix(vec3<f32>(0.035, 0.035, 0.036), vec3<f32>(0.075, 0.058, 0.04), weedy)
        * mix(0.7, 1.2, yard_noise(yard_xz * 23.0));
    albedo = mix(albedo, fill, gap);

    // Tyres print their tread in rubber and dust: barely rolling straight,
    // clearly where they scrubbed through a turn. Lug bars slant back from
    // the centreline, the two sides half a pitch apart, as on a tractor tyre;
    // too far to resolve, the bars settle to their average.
    let mark = sample_wheel_mark(trample, trample_params, world_xz);
    let bar = fract(mark.along + abs(mark.across) * 1.1 + select(0.0, 0.5, mark.across > 0.0));
    let lug = smoothstep(0.0, 0.08, bar) * (1.0 - smoothstep(0.42, 0.5, bar))
        * smoothstep(0.05, 0.14, abs(mark.across)) * (1.0 - smoothstep(0.85, 1.0, abs(mark.across)));
    let tread = mix(lug, 0.4, smoothstep(0.015, 0.06, footprint));
    albedo *= 1.0 - trample_params.darkening * mark.press * mark.scrub * mix(0.2, 1.0, tread);

    // Scan relief back in world space, each slab settled a touch out of
    // level, its edge chamfered into the joint.
    let tangent = normalize(vec3<f32>(1.0, 0.0, 0.0) - ground * ground.x);
    let bitangent = cross(tangent, ground);
    let relief = turn(bump.xy, (4u - (quarter & 3u)) & 3u);
    let settle = (vec2<f32>(slab_rand(cell, 8u), slab_rand(cell, 9u)) - vec2<f32>(0.5)) * 0.02;
    let toward = select(vec2<f32>(0.0, 1.0), vec2<f32>(1.0, 0.0), reach.x < reach.y)
        * sign(fract(yard_xz / SLAB_M) - vec2<f32>(0.5));
    let chamfer = (1.0 - smoothstep(JOINT_M * 0.5, JOINT_M * 0.5 + 0.012, to_joint)) * (1.0 - gap);
    let lean = yard_to_world((relief * relief_strength + settle) * (1.0 - gap) + toward * chamfer * 0.7, yard_turn.x);
    let normal = normalize(tangent * lean.x + bitangent * lean.y + ground * max(bump.z, 0.2));

    pbr_input.material.base_color = alpha_discard(pbr_input.material.flags, pbr_input.material.alpha_cutoff, vec4<f32>(albedo, 1.0));
    pbr_input.material.perceptual_roughness = mix(clamp(arm.g, 0.3, 1.0), 0.97, gap);
    pbr_input.material.metallic = 0.0;
    pbr_input.material.reflectance = vec3<f32>(0.04);
    pbr_input.diffuse_occlusion = vec3<f32>(mix(arm.r, 0.45, gap));
    pbr_input.specular_occlusion = mix(arm.r, 0.2, gap);
    pbr_input.N = normal;
    pbr_input.world_normal = ground;

@if(PREPASS_PIPELINE)
    return deferred_output(in, pbr_input);
@else {
    var out: FragmentOutput;
    out.color = apply_pbr_lighting(pbr_input);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
}
