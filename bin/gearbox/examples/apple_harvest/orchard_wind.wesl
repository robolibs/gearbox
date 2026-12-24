import bevy_pbr::render::{
    forward_io::{Vertex, VertexOutput, decompress_vertex},
    mesh_functions::{get_world_from_local, mesh_position_local_to_world,
        mesh_normal_local_to_world, mesh_tangent_local_to_world},
    view_transformations::position_world_to_clip,
};

struct LeafWind {
    air: vec4f,
    center: vec2f,
};

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> breeze: LeafWind;

@vertex
fn vertex(input: Vertex) -> VertexOutput {
    let v = decompress_vertex(input, input.instance_index);
    let model = get_world_from_local(input.instance_index);
    var world = mesh_position_local_to_world(model, vec4f(v.position, 1.0));
    let n = mesh_normal_local_to_world(v.normal, input.instance_index);
    let tangent = mesh_tangent_local_to_world(model, v.tangent, input.instance_index);
    let strength = max(0.0, breeze.air.z);
    let t = breeze.air.w;
    let h = smoothstep(0.25, 1.0, v.position.y);
    let near = 1.0 - smoothstep(13.0, 17.0, distance(model[3].xz, breeze.center));
    let front = sin(dot(world.xyz, vec3f(1.11, 0.83, -0.91)) - t * 1.32);
    let swell = 0.68 + front * 0.32;
    let phase = v.uv_b.y * 6.2831853 + dot(model[3].xz, vec2f(0.65, 1.22));
    let flutter = sin(t * (6.2 + 0.8 * strength) + phase);
    let bend = strength * near * h * v.uv_b.x * (0.008 * swell + 0.006 * flutter);
    let flow = vec3f(breeze.air.x, 0.0, breeze.air.y);
    world = vec4f(world.xyz + flow * bend + n * (0.43 * bend * flutter), 1.0);

    var out: VertexOutput;
    out.world_position = world;
    out.position = position_world_to_clip(world.xyz);
    out.world_normal = normalize(n - flow * bend * flutter * 9.0);
    out.world_tangent = tangent;
    out.uv = v.uv;
    out.uv_b = v.uv_b;
    out.color = v.color;
    @if(VERTEX_OUTPUT_INSTANCE_INDEX)
    out.instance_index = input.instance_index;
    @if(VISIBILITY_RANGE_DITHER)
    out.visibility_range_dither = bevy_pbr::render::mesh_functions::get_visibility_range_dither_level(input.instance_index, model[3]);
    return out;
}
