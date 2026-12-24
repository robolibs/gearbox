//! Shared instanced vegetation renderer and per-field wheel-map uploads.

use bevy::core_pipeline::core_3d::{Transparent3d, TransparentSortingInfo3d};
use bevy::ecs::query::QueryItem;
use bevy::ecs::system::{SystemParamItem, lifetimeless::*};
use bevy::mesh::MeshVertexBufferLayoutRef;
use bevy::pbr::{
    MeshPipeline, MeshPipelineKey, MeshPipelineSystems, SetMeshViewBindGroup,
    SetMeshViewBindingArrayBindGroup, ViewKeyCache,
};
use bevy::prelude::*;
use bevy::render::camera::ExtractedCamera;
use bevy::render::extract_component::{ExtractComponent, ExtractComponentPlugin};
use bevy::render::extract_resource::{ExtractResource, ExtractResourcePlugin};
use bevy::render::mesh::allocator::MeshAllocator;
use bevy::render::mesh::{RenderMesh, RenderMeshBufferInfo};
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_phase::{
    AddRenderCommand, DrawFunctions, PhaseItem, PhaseItemExtraIndex, RenderCommand,
    RenderCommandResult, SetItemPipeline, TrackedRenderPass, ViewSortedRenderPhases,
};
use bevy::render::render_resource::binding_types::{sampler, texture_2d, uniform_buffer};
use bevy::render::render_resource::*;
use bevy::render::renderer::{RenderDevice, RenderQueue};
use bevy::render::sync_component::SyncComponent;
use bevy::render::sync_world::MainEntity;
use bevy::render::texture::{FallbackImage, GpuImage};
use bevy::render::view::ExtractedView;
use bevy::render::{Render, RenderApp, RenderStartup, RenderSystems};

use super::contacts::{EDGE_REACH_TEXELS, WheelContacts, trample_texel, tread_texel};
use super::trample::{self, TrampleMirrors, merged};
use super::profile::WheelMapParams;
use bevy::platform::collections::HashMap;
use std::ops::Range;

/// Per-chunk draw: the chunk corner and how many blade instances this frame.
#[derive(Component, Clone)]
pub struct VegetationChunk {
    pub corner: Vec2,
    /// Chunk side in metres.
    pub size: f32,
    /// Terrain height bounds (low, high) in metres for per-view frustum culling.
    pub height_span: Vec2,
    pub instances: u32,
    pub capacity: f32,
    pub field_id: Entity,
    pub shader: Handle<Shader>,
    /// The layer's mesh, shared by all its chunks; chunks are not mesh
    /// instances, so Bevy uploads no per-chunk mesh data every frame.
    pub mesh: Handle<Mesh>,
    pub fade_start: f32,
    pub fade_end: f32,
    pub inverse_square_thinning: bool,
    /// Share of this layer allowed outside the ground's grass patches; nought
    /// scatters it by its own reckoning instead.
    pub follow_grass: f32,
    /// Drawn by the cut-out pipeline (alpha-to-coverage, may discard).
    pub cutout: bool,
    /// Camera distance band this layer draws in.
    pub band: Vec2,
    /// Sown into blade records by a compute pass rather than drawn per chunk.
    pub blade: Option<crate::profile::BladeLayer>,
    /// Compute shader that sieves this chunk's candidates before its draw.
    pub sieve: Option<Handle<Shader>>,
    /// The wear of this field's surface, as `BareGround::tread`.
    pub tread: Vec4,
    /// How far this field's plants carry past its own edge, in metres.
    pub soft_border: f32,
    /// The line the wheels follow through this field.
    pub way: crate::layout::Way,
    /// Albedo of an asset clump layer; procedural layers bind the fallback.
    pub albedo: Option<Handle<Image>>,
    /// Index ranges of a clump mesh's variants, one draw each; empty draws it whole.
    pub variants: Vec<Range<u32>>,
}

impl SyncComponent<bevy::render::RenderApp> for VegetationChunk {
    type Target = Self;
}

impl ExtractComponent<bevy::render::RenderApp> for VegetationChunk {
    type QueryData = &'static VegetationChunk;
    type QueryFilter = ();
    type Out = Self;

    fn extract_component(item: QueryItem<'_, '_, Self::QueryData>) -> Option<Self> {
        Some(item.clone())
    }
}

/// Keeps vegetation out of a camera's view, e.g. a lean sensor camera.
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct NoVegetation;

impl SyncComponent<bevy::render::RenderApp> for NoVegetation {
    type Target = Self;
}

impl ExtractComponent<bevy::render::RenderApp> for NoVegetation {
    type QueryData = &'static NoVegetation;
    type QueryFilter = ();
    type Out = Self;

    fn extract_component(_: QueryItem<'_, '_, Self::QueryData>) -> Option<Self> {
        Some(NoVegetation)
    }
}

/// The terrain heightmap (RGBA32F: height, normal x, normal z), the trample
/// map wheels write into (RG16Uint: press time, roll direction), and the
/// numbers the shader needs to place blades on them.
#[derive(Clone)]
pub struct FieldGpu {
    pub heightmap: Handle<Image>,
    pub trample: Handle<Image>,
    /// Where tools have worked the ground (RG16Uint), on the wheel map's grid.
    pub work: Handle<Image>,
    /// Whether a tool can work this field; others share an empty work map.
    pub workable: bool,
    pub params: VegetationParams,
    /// The wheel map carries tread coordinates in two more channels.
    pub tread: bool,
}

#[derive(Resource, ExtractResource, Clone, Default)]
#[extract_app(bevy::render::RenderApp)]
pub struct RenderFields(pub HashMap<Entity, FieldGpu>, pub RetiredFields);

/// The fields of the ground that was just replaced, kept a moment so the new
/// fields can take over the wheel tracks where they overlap.
#[derive(Clone, Default)]
pub struct RetiredFields {
    pub fields: Vec<FieldGpu>,
    pub frames_left: u32,
}

#[derive(ShaderType, Clone, Copy, Debug, Default)]
pub struct VegetationParams {
    /// World XZ of the chunk corner; filled in per chunk.
    pub corner: Vec2,
    /// World XZ of texel (0, 0).
    pub origin: Vec2,
    /// Texels per metre.
    pub texels_per_metre: f32,
    /// Chunk side in metres; the chunk entity's translation is its corner.
    pub chunk_size: f32,
    /// Full density holds to `fade_start` and reaches zero at `fade_end`.
    pub fade_start: f32,
    pub fade_end: f32,
    /// Blades per chunk at full density.
    pub blades_per_chunk: f32,
    pub texel_count: f32,
    pub inverse_square_thinning: u32,
    pub bounds: Vec4,
    pub wheels: WheelMapParams,
    /// Downwind direction (x, z), speed in m/s and gustiness, for every layer.
    pub wind: Vec4,
    /// Nought to scatter by the layer's own reckoning; otherwise the share of
    /// this layer allowed outside the ground's grass patches.
    pub follow_grass: f32,
    /// How the wheels have worn this field: half the gauge between the ruts,
    /// half the width of one, how bare the rut is and how bare the rest is.
    pub tread: Vec4,
    /// How far this field's plants carry past its own edge, in metres.
    pub soft_border: f32,
    /// The line the wheels follow, as eight points two to a column, with
    /// (how many, half the worn width) beside it. Fewer than two points and the
    /// wear runs down the field's own long axis.
    pub way: Mat4,
    pub way_more: Mat4,
    pub way_shape: Vec4,
    /// Radians the field's pattern is turned about the vertical.
    pub yaw: f32,
}

/// Carries the environment's wind to every field's vegetation uniforms,
/// writing only when it changed so the chunk uniforms are not rewritten.
pub(crate) fn sync_wind(
    settings: Res<crate::host::CoverWind>,
    mut fields: ResMut<RenderFields>,
) {
    let wind = settings.vector();
    if fields.0.values().all(|field| field.params.wind == wind) {
        return;
    }
    for field in fields.0.values_mut() {
        field.params.wind = wind;
    }
}

pub struct VegetationPlugin;

impl Plugin for VegetationPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((
            ExtractComponentPlugin::<VegetationChunk>::default(),
            ExtractComponentPlugin::<NoVegetation>::default(),
            ExtractResourcePlugin::<RenderFields>::default(),
        ));
        app.sub_app_mut(RenderApp)
            .add_render_command::<Transparent3d, DrawVegetation>()
            .init_resource::<SpecializedMeshPipelines<VegetationPipeline>>()
            .add_systems(
                RenderStartup,
                init_vegetation_pipeline.after(MeshPipelineSystems),
            )
            .init_resource::<VegetationUniforms>()
            .init_resource::<TrampleMirrors>()
            .add_systems(
                Render,
                (
                    queue_vegetation.in_set(RenderSystems::QueueMeshes),
                    prepare_vegetation_uniforms.in_set(RenderSystems::PrepareResources),
                    (super::reset::reset_gpu_fields, carry_wheel_tracks, stamp_wheel_contacts, stamp_tool_contacts)
                        .chain()
                        .in_set(RenderSystems::PrepareResources),
                    prepare_vegetation_bind_group.in_set(RenderSystems::PrepareBindGroups),
                ),
            );
    }
}

/// Transparent3d sort offset placing vegetation before every blended item.
pub(crate) const OPAQUE_FIRST: f32 = -1.0e6;

/// Slack on a detail band's edges, matching `runtime::BAND_MARGIN_M`.
const BAND_MARGIN_M: f32 = 2.0;

/// Six clip-space half-space planes extracted from a view's reverse-Z
/// `clip_from_world` matrix (left, right, bottom, top, far, near).
#[derive(Clone, Copy, Debug)]
pub(crate) struct ViewFrustum([Vec4; 6]);

impl ViewFrustum {
    pub(crate) fn from_clip_from_world(m: Mat4) -> Self {
        let r0 = m.row(0);
        let r1 = m.row(1);
        let r2 = m.row(2);
        let r3 = m.row(3);
        Self([r3 + r0, r3 - r0, r3 + r1, r3 - r1, r2, r3 - r2])
    }

    #[inline]
    pub(crate) fn intersects_aabb(&self, min: Vec3, max: Vec3) -> bool {
        let center = (min + max) * 0.5;
        let half = (max - min) * 0.5;
        for plane in self.0 {
            let n = plane.truncate();
            if n.dot(center) + plane.w + half.dot(n.abs()) < 0.0 {
                return false;
            }
        }
        true
    }
}

/// Builds a frustum for `view` from its clip and world transforms.
pub(crate) fn view_frustum(view: &ExtractedView) -> ViewFrustum {
    let clip_from_world = view.clip_from_view * view.world_from_view.affine().inverse();
    ViewFrustum::from_clip_from_world(clip_from_world)
}

/// Whether a vegetation chunk intersects `view`'s frustum, fade range, and
/// optional LOD distance band.
pub(crate) fn chunk_in_view(
    corner: Vec2,
    size: f32,
    height_span: Vec2,
    fade_end: f32,
    band: Option<Vec2>,
    view: &ExtractedView,
    frustum: &ViewFrustum,
) -> bool {
    let min = Vec3::new(corner.x, height_span.x, corner.y);
    let max = Vec3::new(corner.x + size, height_span.y, corner.y + size);
    let eye = view.world_from_view.translation();
    let clamped = eye.clamp(min, max);
    let nearest_sq = (eye - clamped).length_squared();
    if nearest_sq > fade_end * fade_end {
        return false;
    }
    if let Some(band) = band {
        let max_d = band.y + BAND_MARGIN_M;
        if max_d.is_finite() && nearest_sq > max_d * max_d {
            return false;
        }
        let min_d = (band.x - BAND_MARGIN_M).max(0.0);
        if min_d > 0.0 {
            let far = Vec3::new(
                (eye.x - min.x).abs().max((eye.x - max.x).abs()),
                (eye.y - min.y).abs().max((eye.y - max.y).abs()),
                (eye.z - min.z).abs().max((eye.z - max.z).abs()),
            );
            if far.length_squared() < min_d * min_d {
                return false;
            }
        }
    }
    frustum.intersects_aabb(min, max)
}

#[allow(clippy::too_many_arguments)]
fn queue_vegetation(
    draw_functions: Res<DrawFunctions<Transparent3d>>,
    vegetation_pipeline: Res<VegetationPipeline>,
    mut pipelines: ResMut<SpecializedMeshPipelines<VegetationPipeline>>,
    pipeline_cache: Res<PipelineCache>,
    meshes: Res<RenderAssets<RenderMesh>>,
    chunks: Query<(Entity, &MainEntity, &VegetationChunk)>,
    mut phases: ResMut<ViewSortedRenderPhases<Transparent3d>>,
    views: Query<&ExtractedView, (With<ExtractedCamera>, Without<NoVegetation>)>,
    view_key_cache: Res<ViewKeyCache>,
    fields: Res<RenderFields>,
    mut warned: Local<bool>,
) {
    if fields.0.is_empty() {
        return;
    }
    let draw_vegetation = draw_functions.read().id::<DrawVegetation>();
    for view in &views {
        let Some(phase) = phases.get_mut(&view.retained_view_entity) else {
            continue;
        };
        let Some(&view_key) = view_key_cache.get(&view.retained_view_entity) else {
            continue;
        };
        let view_from_world = view.world_from_view.affine().inverse();
        let frustum = view_frustum(view);
        for (entity, main_entity, draw) in &chunks {
            if !fields.0.contains_key(&draw.field_id) || draw.instances == 0 || draw.blade.is_some() {
                continue;
            }
            if !chunk_in_view(
                draw.corner,
                draw.size,
                draw.height_span,
                draw.fade_end,
                None,
                view,
                &frustum,
            ) {
                continue;
            }
            let Some(mesh) = meshes.get(draw.mesh.id()) else {
                continue;
            };
            let key = view_key
                | MeshPipelineKey::from_primitive_topology_and_strip_index(
                    mesh.primitive_topology(),
                    mesh.index_format(),
                );
            let pipeline = match pipelines.specialize(
                &pipeline_cache,
                &vegetation_pipeline,
                (key, draw.shader.clone(), draw.cutout, draw.sieve.is_some()),
                &mesh.layout,
            ) {
                Ok(pipeline) => pipeline,
                Err(error) => {
                    if !*warned {
                        warn!("vegetation pipeline for {:?}: {error}", draw.shader.path());
                        *warned = true;
                    }
                    continue;
                }
            };

            let half = draw.size * 0.5;
            let mesh_center = Vec3::new(draw.corner.x + half, 0.0, draw.corner.y + half);
            // Sort key `OPAQUE_FIRST - view z`: every chunk ahead of the blended
            // items, nearest chunk first.
            let view_z = view_from_world.transform_point3(mesh_center).z;
            phase.add_retained(Transparent3d {
                sorting_info: TransparentSortingInfo3d::Sorted {
                    mesh_center,
                    depth_bias: OPAQUE_FIRST - 2.0 * view_z,
                },
                entity: (entity, *main_entity),
                pipeline,
                draw_function: draw_vegetation,
                distance: 0.0,
                batch_range: 0..1,
                extra_index: PhaseItemExtraIndex::None,
                indexed: true,
            });
        }
    }
}

/// One persistent uniform slot per chunk. A chunk writes its own slot when
/// it streams in or changes; the whole buffer is rewritten only when it
/// grows or the fields are rebuilt. Rewriting every chunk each frame cost
/// ~25-35 ms in uploads.
#[derive(Resource, Default)]
pub(crate) struct VegetationUniforms {
    buffer: Option<Buffer>,
    capacity: u32,
    next: u32,
    free: Vec<u32>,
    slots: HashMap<Entity, (u32, u64)>,
}

#[derive(Component)]
pub(crate) struct VegetationOffset(pub(crate) u32);

fn chunk_params(draw: &VegetationChunk, field: &FieldGpu) -> VegetationParams {
    let (way, way_more, way_shape) = draw.way.packed();
    VegetationParams {
        way,
        way_more,
        way_shape,
        corner: draw.corner,
        chunk_size: draw.size,
        blades_per_chunk: draw.capacity,
        fade_start: draw.fade_start,
        fade_end: draw.fade_end,
        inverse_square_thinning: u32::from(draw.inverse_square_thinning),
        follow_grass: draw.follow_grass,
        tread: draw.tread,
        soft_border: draw.soft_border,
        ..field.params
    }
}

fn chunk_digest(draw: &VegetationChunk) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut digest = std::hash::DefaultHasher::new();
    (draw.field_id, draw.inverse_square_thinning).hash(&mut digest);
    for value in [draw.corner.x, draw.corner.y, draw.size, draw.capacity, draw.fade_start, draw.fade_end] {
        value.to_bits().hash(&mut digest);
    }
    digest.finish()
}

fn encode_params(params: &VegetationParams) -> Vec<u8> {
    let mut bytes = encase::UniformBuffer::new(Vec::<u8>::new());
    bytes.write(params).expect("encode vegetation params");
    bytes.into_inner()
}

fn prepare_vegetation_uniforms(
    mut commands: Commands,
    fields: Res<RenderFields>,
    chunks: Query<(Entity, &VegetationChunk)>,
    uniforms: ResMut<VegetationUniforms>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
) {
    let stride = VegetationParams::min_size()
        .get()
        .next_multiple_of(render_device.limits().min_uniform_buffer_offset_alignment as u64);
    let VegetationUniforms { buffer, capacity, next, free, slots } = uniforms.into_inner();
    slots.retain(|entity, (slot, _)| {
        let live = chunks.contains(*entity);
        if !live {
            free.push(*slot);
        }
        live
    });
    let mut changed = Vec::new();
    for (entity, draw) in &chunks {
        let Some(field) = fields.0.get(&draw.field_id) else {
            continue;
        };
        let digest = chunk_digest(draw);
        let slot = match slots.get(&entity) {
            Some(&(_, known)) if known == digest => continue,
            Some(&(slot, _)) => slot,
            None => free.pop().unwrap_or_else(|| {
                *next += 1;
                *next - 1
            }),
        };
        slots.insert(entity, (slot, digest));
        commands.entity(entity).insert(VegetationOffset((slot as u64 * stride) as u32));
        changed.push((slot, chunk_params(draw, field)));
    }

    if buffer.is_none() || *next > *capacity || fields.is_changed() {
        *capacity = (*next).max(*capacity).max(256).next_power_of_two();
        let target = buffer.get_or_insert_with(|| {
            render_device.create_buffer(&BufferDescriptor {
                label: Some("vegetation chunk uniforms"),
                size: *capacity as u64 * stride,
                usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        });
        if target.size() < *capacity as u64 * stride {
            *target = render_device.create_buffer(&BufferDescriptor {
                label: Some("vegetation chunk uniforms"),
                size: *capacity as u64 * stride,
                usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        let mut data = vec![0u8; (*capacity as u64 * stride) as usize];
        for (entity, draw) in &chunks {
            let (Some(field), Some(&(slot, _))) = (fields.0.get(&draw.field_id), slots.get(&entity))
            else {
                continue;
            };
            let bytes = encode_params(&chunk_params(draw, field));
            let at = (slot as u64 * stride) as usize;
            data[at..at + bytes.len()].copy_from_slice(&bytes);
        }
        render_queue.write_buffer(target, 0, &data);
        return;
    }
    let Some(target) = buffer.as_ref() else {
        return;
    };
    for (slot, params) in changed {
        render_queue.write_buffer(target, slot as u64 * stride, &encode_params(&params));
    }
}

/// Field bindings per field and albedo, and the empty group bound where the
/// mesh pipeline expects per-mesh data the vegetation shaders never read.
#[derive(Resource)]
pub(crate) struct FieldBindGroups {
    pub(crate) fields: HashMap<(Entity, Option<AssetId<Image>>), BindGroup>,
    pub(crate) empty: BindGroup,
}

/// Field bindings rebuilt against the current dynamic uniform buffer, one per
/// field and albedo in use.
#[allow(clippy::too_many_arguments)]
pub(crate) fn prepare_vegetation_bind_group(
    mut commands: Commands,
    fields: Res<RenderFields>,
    chunks: Query<&VegetationChunk>,
    images: Res<RenderAssets<GpuImage>>,
    fallback: Res<FallbackImage>,
    pipeline: Res<VegetationPipeline>,
    pipeline_cache: Res<PipelineCache>,
    render_device: Res<RenderDevice>,
    uniforms: Res<VegetationUniforms>,
    mut empty: Local<Option<BindGroup>>,
) {
    let mut groups = HashMap::default();
    if let Some(buffer) = uniforms.buffer.as_ref() {
        let binding = BufferBinding {
            buffer,
            offset: 0,
            size: Some(VegetationParams::min_size()),
        };
        for draw in &chunks {
            let key = (draw.field_id, draw.albedo.as_ref().map(Handle::id));
            if groups.contains_key(&key) {
                continue;
            }
            let Some(field) = fields.0.get(&draw.field_id) else {
                continue;
            };
            let albedo = match key.1 {
                Some(id) => images.get(id),
                None => Some(&fallback.d2),
            };
            let (Some(image), Some(trample), Some(work), Some(albedo)) = (
                images.get(&field.heightmap),
                images.get(&field.trample),
                images.get(&field.work),
                albedo,
            ) else {
                continue;
            };
            let group = render_device.create_bind_group(
                "field vegetation",
                &pipeline_cache.get_bind_group_layout(&pipeline.field_layout),
                &BindGroupEntries::sequential((
                    &image.texture_view,
                    &pipeline.sampler,
                    binding.clone(),
                    &trample.texture_view,
                    &albedo.texture_view,
                    &albedo.sampler,
                    &pipeline.wind_map,
                    &pipeline.wind_sampler,
                    &work.texture_view,
                )),
            );
            groups.insert(key, group);
        }
    }
    let empty = empty
        .get_or_insert_with(|| {
            render_device.create_bind_group(
                "vegetation empty",
                &pipeline_cache.get_bind_group_layout(&pipeline.empty_layout),
                &[],
            )
        })
        .clone();
    commands.insert_resource(FieldBindGroups { fields: groups, empty });
}

/// Longest pause, and furthest move, a wheel's stamp is swept across; past
/// either it left the ground or was moved, and starts afresh.
const SWEEP_GAP_S: f32 = 3.0;
const SWEEP_GAP_M: f32 = 1.5;

/// Lays the line each wheel drove since its last stamp into the wheel maps:
/// a texel near it gets its distance inside the tyre's edge, merged with
/// what it already holds by `trample::merged`.
fn stamp_wheel_contacts(
    fields: Res<RenderFields>,
    epoch: Res<super::reset::FieldResetEpoch>,
    mut seen_epoch: Local<u64>,
    contacts: Option<Res<WheelContacts>>,
    images: Res<RenderAssets<GpuImage>>,
    render_queue: Res<RenderQueue>,
    mut mirrors: ResMut<TrampleMirrors>,
    mut last: Local<HashMap<u64, (Vec2, f32)>>,
    mut stamped: Local<bevy::platform::collections::HashSet<Entity>>,
) {
    if *seen_epoch != epoch.0 {
        *seen_epoch = epoch.0;
        last.clear();
        stamped.clear();
    }
    stamped.retain(|entity| fields.0.contains_key(entity));
    let Some(contacts) = contacts else {
        return;
    };
    let now = contacts.now;
    mirrors.sweep(
        |id| {
            fields.0.values().chain(&fields.1.fields)
                .find(|field| field.trample.id() == *id)
                .map(|field| trample::horizon(field.params.wheels.recovery_seconds))
        },
        now,
    );
    last.retain(|_, (_, seen)| trample::age(now, *seen) < SWEEP_GAP_S);
    if contacts.contacts.is_empty() {
        return;
    }
    let ground = |contact: &super::contacts::WheelContact| Vec2::new(contact.position.x, contact.position.z);
    let starts: Vec<Vec2> = contacts
        .contacts
        .iter()
        .map(|contact| match last.get(&contact.wheel) {
            Some(&(was, _)) if was.distance(ground(contact)) < SWEEP_GAP_M => was,
            _ => ground(contact),
        })
        .collect();
    for contact in &contacts.contacts {
        last.insert(contact.wheel, (ground(contact), now));
    }
    for (&entity, field) in &fields.0 {
        let Some(map) = images.get(&field.trample) else {
            continue;
        };
        let wheels = field.params.wheels;
        let tpm = wheels.texels_per_metre;
        let corner = IVec2::new(wheels.width as i32 - 1, wheels.height as i32 - 1);
        let mirror = mirrors.maps.entry(field.trample.id()).or_default();
        for (contact, &start) in contacts.contacts.iter().zip(&starts) {
            let from = (start - wheels.origin) * tpm;
            let to = (ground(contact) - wheels.origin) * tpm;
            // The tread is measured across from the wheel's steadied line.
            let line = (contact.centreline - wheels.origin) * tpm;
            let roll = contact.direction.normalize_or(Vec2::X);
            let half_width = contact.width * 0.5 * tpm;
            for (z, x0, x1) in trample::rows(from, to, half_width, IVec2::ZERO, corner) {
                let data: Vec<u16> = (x0..=x1)
                    .flat_map(|x| {
                        let at = IVec2::new(x, z);
                        let depth = trample::inside(at.as_vec2(), from, to, half_width);
                        let kept = if depth > -EDGE_REACH_TEXELS {
                            let [time, packed] = trample_texel(now, roll, depth, contact.scrub);
                            // How far along the track, from the machine's rolled
                            // distance, never from a projection with a lever arm.
                            let [along, place] = if field.tread {
                                let texel = Vec2::new(x as f32, z as f32);
                                let from_machine = texel - (contact.anchor - wheels.origin) * tpm;
                                tread_texel(
                                    contact.travelled + from_machine.dot(roll) / tpm,
                                    (texel - line).dot(roll.perp()) / tpm,
                                    contact.width * 0.5,
                                )
                            } else {
                                [0, 0]
                            };
                            let kept = merged(mirror.get(at), [time, packed, along, place], now, wheels.recovery_seconds);
                            mirror.set(at, kept, now);
                            kept
                        } else {
                            mirror.get(at)
                        };
                        kept.into_iter().take(if field.tread { 4 } else { 2 })
                    })
                    .collect();
                let span = (x1 - x0 + 1) as u32;
                let mut target = map.texture.as_image_copy();
                target.origin = Origin3d { x: x0 as u32, y: z as u32, z: 0 };
                render_queue.write_texture(
                    target,
                    bytemuck::cast_slice(&data),
                    TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(span * if field.tread { 8 } else { 4 }),
                        rows_per_image: None,
                    },
                    Extent3d { width: span, height: 1, depth_or_array_layers: 1 },
                );
                if stamped.insert(entity) {
                    info!(
                        "field {entity}: first wheel stamp at {:?}, clock {:.2}, map origin {:?}",
                        contact.position, now, wheels.origin
                    );
                }
            }
        }
    }
}

/// Writes the patches tools are working into the work maps of the fields
/// that can be worked. A worked texel keeps the newest pass over it: the
/// tool, the way it went, and where across its width the texel lay, so the
/// ridges a pass leaves run unbroken down it. Each map is mirrored here, so a
/// frame's patches go up as one rectangle however many parts made them.
fn stamp_tool_contacts(
    fields: Res<RenderFields>,
    epoch: Res<super::reset::FieldResetEpoch>,
    mut seen_epoch: Local<u64>,
    contacts: Option<Res<super::tillage::ToolContacts>>,
    images: Res<RenderAssets<GpuImage>>,
    render_queue: Res<RenderQueue>,
    mut mirrors: Local<HashMap<AssetId<Image>, Vec<[u16; 4]>>>,
) {
    if *seen_epoch != epoch.0 {
        *seen_epoch = epoch.0;
        mirrors.clear();
    }
    mirrors.retain(|id, _| fields.0.values().any(|field| field.work.id() == *id));
    let Some(contacts) = contacts else {
        return;
    };
    if contacts.contacts.is_empty() {
        return;
    }
    for field in fields.0.values().filter(|field| field.workable) {
        let Some(work) = images.get(&field.work) else {
            continue;
        };
        let wheels = field.params.wheels;
        let map = super::tillage::WorkMap {
            origin: wheels.origin,
            texels_per_metre: wheels.texels_per_metre,
            size: IVec2::new(wheels.width as i32, wheels.height as i32),
        };
        let width = map.size.x;
        if !contacts.contacts.iter().any(|contact| map.reach(contact).is_some()) {
            continue;
        }
        let texels = mirrors
            .entry(field.work.id())
            .or_insert_with(|| vec![[0; 4]; (map.size.x * map.size.y) as usize]);
        let (mut dirty_low, mut dirty_high) = (IVec2::MAX, IVec2::MIN);
        for contact in &contacts.contacts {
            if let Some((low, high)) = map.stamp(texels, contact) {
                dirty_low = dirty_low.min(low);
                dirty_high = dirty_high.max(high);
            }
        }
        if dirty_low.cmpgt(dirty_high).any() {
            continue;
        }
        let size = dirty_high - dirty_low + IVec2::ONE;
        let data: Vec<[u16; 4]> = (dirty_low.y..=dirty_high.y)
            .flat_map(|z| {
                let row = (z * width) as usize;
                texels[row + dirty_low.x as usize..=row + dirty_high.x as usize].iter().copied()
            })
            .collect();
        let mut target = work.texture.as_image_copy();
        target.origin = Origin3d { x: dirty_low.x as u32, y: dirty_low.y as u32, z: 0 };
        render_queue.write_texture(
            target,
            bytemuck::cast_slice(&data),
            TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(size.x as u32 * 8),
                rows_per_image: Some(size.y as u32),
            },
            Extent3d { width: size.x as u32, height: size.y as u32, depth_or_array_layers: 1 },
        );
    }
}

#[derive(Resource)]
pub(crate) struct VegetationPipeline {
    mesh_pipeline: MeshPipeline,
    pub(crate) field_layout: BindGroupLayoutDescriptor,
    pub(crate) empty_layout: BindGroupLayoutDescriptor,
    /// A sieved chunk's surviving candidates, at the chunk's own offset.
    pub(crate) sieve_layout: BindGroupLayoutDescriptor,
    sampler: Sampler,
    wind_map: TextureView,
    wind_sampler: Sampler,
}

pub(crate) fn init_vegetation_pipeline(
    mut commands: Commands,
    mesh_pipeline: Res<MeshPipeline>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
) {
    let field_layout = BindGroupLayoutDescriptor::new(
        "vegetation field layout",
        &BindGroupLayoutEntries::sequential(
            ShaderStages::VERTEX_FRAGMENT | ShaderStages::COMPUTE,
            (
                texture_2d(TextureSampleType::Float { filterable: false }),
                sampler(SamplerBindingType::NonFiltering),
                uniform_buffer::<VegetationParams>(true),
                texture_2d(TextureSampleType::Uint),
                texture_2d(TextureSampleType::Float { filterable: true }),
                sampler(SamplerBindingType::Filtering),
                texture_2d(TextureSampleType::Float { filterable: true }),
                sampler(SamplerBindingType::Filtering),
                // Where tools have worked the ground, at binding 8.
                texture_2d(TextureSampleType::Uint),
            ),
        ),
    );
    let sampler = render_device.create_sampler(&SamplerDescriptor {
        label: Some("vegetation heightmap sampler"),
        address_mode_u: AddressMode::ClampToEdge,
        address_mode_v: AddressMode::ClampToEdge,
        mag_filter: FilterMode::Nearest,
        min_filter: FilterMode::Nearest,
        ..default()
    });
    let wind_map = render_device
        .create_texture_with_data(
            &render_queue,
            &TextureDescriptor {
                label: Some("vegetation gust map"),
                size: Extent3d {
                    width: super::wind_map::SIZE,
                    height: super::wind_map::SIZE,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D2,
                format: TextureFormat::Rgba8Unorm,
                usage: TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            },
            TextureDataOrder::LayerMajor,
            &super::wind_map::bake(),
        )
        .create_view(&TextureViewDescriptor::default());
    let wind_sampler = render_device.create_sampler(&SamplerDescriptor {
        label: Some("vegetation gust sampler"),
        address_mode_u: AddressMode::Repeat,
        address_mode_v: AddressMode::Repeat,
        mag_filter: FilterMode::Linear,
        min_filter: FilterMode::Linear,
        ..default()
    });
    commands.insert_resource(VegetationPipeline {
        mesh_pipeline: mesh_pipeline.clone(),
        field_layout,
        empty_layout: BindGroupLayoutDescriptor::new("vegetation empty layout", &[]),
        sieve_layout: BindGroupLayoutDescriptor::new(
            "vegetation sieve layout",
            &BindGroupLayoutEntries::single(
                ShaderStages::VERTEX,
                binding_types::storage_buffer_read_only_sized(true, None),
            ),
        ),
        sampler,
        wind_map,
        wind_sampler,
    });
}

/// Light through leaves from behind: Bevy's diffuse transmission, or with
/// `GEARBOX_GRASS_BACKLIGHT=cheap` one view-dependent lobe instead.
pub(crate) fn back_light_defs(defs: &mut Vec<bevy::shader::ShaderDefVal>) {
    if std::env::var("GEARBOX_GRASS_BACKLIGHT").is_ok_and(|value| value == "cheap") {
        defs.push("GRASS_CHEAP_BACKLIGHT".into());
    } else {
        defs.push("STANDARD_MATERIAL_DIFFUSE_TRANSMISSION".into());
        defs.push("STANDARD_MATERIAL_DIFFUSE_OR_SPECULAR_TRANSMISSION".into());
    }
}

impl SpecializedMeshPipeline for VegetationPipeline {
    /// Mesh key, shader, whether the layer is cut out, and whether sieved.
    type Key = (MeshPipelineKey, Handle<Shader>, bool, bool);

    fn specialize(
        &self,
        (mesh_key, shader, cutout, sieved): Self::Key,
        layout: &MeshVertexBufferLayoutRef,
    ) -> Result<RenderPipelineDescriptor, SpecializedMeshPipelineError> {
        let mut descriptor = self.mesh_pipeline.specialize(mesh_key, layout)?;
        descriptor.vertex.shader = shader.clone();
        let fragment = descriptor.fragment.as_mut().unwrap();
        fragment.shader = shader;
        back_light_defs(&mut fragment.shader_defs);
        if cutout {
            descriptor.vertex.shader_defs.push("VEGETATION_CUTOUT".into());
            fragment.shader_defs.push("VEGETATION_CUTOUT".into());
        }
        if std::env::var_os("GEARBOX_VEG_FLAT").is_some() {
            fragment.shader_defs.push("VEGETATION_FLAT".into());
        }
        if sieved {
            descriptor.vertex.shader_defs.push("VEGETATION_SIEVED".into());
        }
        if let Some(mesh_group) = descriptor.layout.get_mut(2) {
            *mesh_group = if sieved { self.sieve_layout.clone() } else { self.empty_layout.clone() };
        }
        descriptor.layout.push(self.field_layout.clone());
        descriptor.primitive.cull_mode = None;
        descriptor.multisample.alpha_to_coverage_enabled = cutout && descriptor.multisample.count > 1;
        Ok(descriptor)
    }
}

type DrawVegetation = (
    SetItemPipeline,
    SetMeshViewBindGroup<0>,
    SetMeshViewBindingArrayBindGroup<1>,
    SetSieveBindGroup<2>,
    SetFieldBindGroup<3>,
    DrawBlades,
);

/// A sieved chunk's survivors at its own offset, or the empty group.
struct SetSieveBindGroup<const I: usize>;

impl<P: PhaseItem, const I: usize> RenderCommand<P> for SetSieveBindGroup<I> {
    type Param = (Option<SRes<FieldBindGroups>>, SRes<super::sieve::SieveViews>);
    type ViewQuery = &'static ExtractedView;
    type ItemQuery = Read<VegetationChunk>;

    #[inline]
    fn render<'w>(
        item: &P,
        view: &'w ExtractedView,
        draw: Option<&'w VegetationChunk>,
        (groups, sieves): SystemParamItem<'w, '_, Self::Param>,
        pass: &mut TrackedRenderPass<'w>,
    ) -> RenderCommandResult {
        let (Some(groups), Some(draw)) = (groups, draw) else {
            return RenderCommandResult::Skip;
        };
        if draw.sieve.is_none() {
            pass.set_bind_group(I, &groups.into_inner().empty, &[]);
            return RenderCommandResult::Success;
        }
        let Some((group, slot)) = sieves.into_inner().slot(view.retained_view_entity, item.entity()) else {
            return RenderCommandResult::Skip;
        };
        pass.set_bind_group(I, group, &[slot.region]);
        RenderCommandResult::Success
    }
}

pub(crate) struct SetEmptyBindGroup<const I: usize>;

impl<P: PhaseItem, const I: usize> RenderCommand<P> for SetEmptyBindGroup<I> {
    type Param = Option<SRes<FieldBindGroups>>;
    type ViewQuery = ();
    type ItemQuery = ();

    #[inline]
    fn render<'w>(
        _item: &P,
        _view: (),
        _entity: Option<()>,
        groups: SystemParamItem<'w, '_, Self::Param>,
        pass: &mut TrackedRenderPass<'w>,
    ) -> RenderCommandResult {
        let Some(groups) = groups else {
            return RenderCommandResult::Skip;
        };
        pass.set_bind_group(I, &groups.into_inner().empty, &[]);
        RenderCommandResult::Success
    }
}

struct SetFieldBindGroup<const I: usize>;

impl<P: PhaseItem, const I: usize> RenderCommand<P> for SetFieldBindGroup<I> {
    type Param = Option<SRes<FieldBindGroups>>;
    type ViewQuery = ();
    type ItemQuery = (Read<VegetationOffset>, Read<VegetationChunk>);

    #[inline]
    fn render<'w>(
        _item: &P,
        _view: (),
        offset: Option<(&'w VegetationOffset, &'w VegetationChunk)>,
        field: SystemParamItem<'w, '_, Self::Param>,
        pass: &mut TrackedRenderPass<'w>,
    ) -> RenderCommandResult {
        let (Some(field), Some((offset, draw))) = (field, offset) else {
            return RenderCommandResult::Skip;
        };
        let key = (draw.field_id, draw.albedo.as_ref().map(Handle::id));
        let Some(group) = field.into_inner().fields.get(&key) else {
            return RenderCommandResult::Skip;
        };
        pass.set_bind_group(I, group, &[offset.0]);
        RenderCommandResult::Success
    }
}

struct DrawBlades;

impl<P: PhaseItem> RenderCommand<P> for DrawBlades {
    type Param = (
        SRes<RenderAssets<RenderMesh>>,
        SRes<MeshAllocator>,
        SRes<super::sieve::SieveViews>,
    );
    type ViewQuery = &'static ExtractedView;
    type ItemQuery = Read<VegetationChunk>;

    #[inline]
    fn render<'w>(
        item: &P,
        view: &'w ExtractedView,
        draw: Option<&'w VegetationChunk>,
        (meshes, mesh_allocator, sieves): SystemParamItem<'w, '_, Self::Param>,
        pass: &mut TrackedRenderPass<'w>,
    ) -> RenderCommandResult {
        let mesh_allocator = mesh_allocator.into_inner();
        let Some(draw) = draw else {
            return RenderCommandResult::Skip;
        };
        let mesh_id = draw.mesh.id();
        let Some(gpu_mesh) = meshes.into_inner().get(mesh_id) else {
            return RenderCommandResult::Skip;
        };
        let Some(vertex_slice) = mesh_allocator.mesh_vertex_slice(&mesh_id) else {
            return RenderCommandResult::Skip;
        };
        pass.set_vertex_buffer(0, vertex_slice.buffer.slice(..));
        match &gpu_mesh.buffer_info {
            RenderMeshBufferInfo::Indexed {
                index_format,
                count,
            } => {
                let Some(index_slice) = mesh_allocator.mesh_index_slice(&mesh_id) else {
                    return RenderCommandResult::Skip;
                };
                pass.set_index_buffer(index_slice.buffer.slice(..), *index_format);
                let start = index_slice.range.start;
                if draw.sieve.is_some() {
                    let Some(args) = sieves.into_inner().args(view.retained_view_entity, item.entity()) else {
                        return RenderCommandResult::Skip;
                    };
                    pass.draw_indexed_indirect(args.0, args.1);
                    return RenderCommandResult::Success;
                }
                if draw.variants.is_empty() {
                    pass.draw_indexed(
                        start..(start + count),
                        vertex_slice.range.start as i32,
                        0..draw.instances,
                    );
                }
                // One draw per clump variant; the first instance tells the
                // shader the variant count and which variant this is.
                let variants = draw.variants.len() as u32;
                for (variant, range) in draw.variants.iter().enumerate() {
                    let variant = variant as u32;
                    let instances = (draw.instances + variants - 1 - variant) / variants;
                    let first = (variants << 28) | (variant << 24);
                    pass.draw_indexed(
                        (start + range.start)..(start + range.end),
                        vertex_slice.range.start as i32,
                        first..first + instances,
                    );
                }
            }
            RenderMeshBufferInfo::NonIndexed => {
                pass.draw(vertex_slice.range, 0..draw.instances);
            }
        }
        RenderCommandResult::Success
    }
}

/// A new field takes the wheel tracks of the retired fields it overlaps: the
/// shared part of each old map is copied into the new one, texel for texel.
fn carry_wheel_tracks(
    fields: Res<RenderFields>,
    epoch: Res<super::reset::FieldResetEpoch>,
    mut seen_epoch: Local<u64>,
    images: Res<RenderAssets<GpuImage>>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
    mut mirrors: ResMut<TrampleMirrors>,
    mut carried: Local<bevy::platform::collections::HashSet<Entity>>,
) {
    if *seen_epoch != epoch.0 {
        *seen_epoch = epoch.0;
        carried.clear();
    }
    carried.retain(|entity| fields.0.contains_key(entity));
    if fields.1.fields.is_empty() {
        return;
    }
    let mut encoder = render_device.create_command_encoder(&default());
    let mut copied = false;
    for (&entity, field) in &fields.0 {
        let Some(new) = images.get(&field.trample) else {
            continue;
        };
        if !carried.insert(entity) {
            continue;
        }
        let tpm = field.params.wheels.texels_per_metre;
        let bounds = field.params.bounds;
        for old in fields
            .1
            .fields
            .iter()
            .filter(|old| old.tread == field.tread && old.trample.id() != field.trample.id())
        {
            let Some(source) = images.get(&old.trample) else {
                continue;
            };
            let low = bounds.xy().max(old.params.bounds.xy());
            let high = bounds.zw().min(old.params.bounds.zw());
            if !low.cmplt(high).all() {
                continue;
            }
            let from = ((low - old.params.wheels.origin) * tpm).round().as_uvec2();
            let to = ((low - field.params.wheels.origin) * tpm).round().as_uvec2();
            let room = |size: Vec2, at: UVec2| (size.as_uvec2()).saturating_sub(at);
            let old_size = Vec2::new(old.params.wheels.width, old.params.wheels.height);
            let new_size = Vec2::new(field.params.wheels.width, field.params.wheels.height);
            let extent = ((high - low) * tpm)
                .floor()
                .as_uvec2()
                .min(room(old_size, from))
                .min(room(new_size, to));
            if extent.x == 0 || extent.y == 0 {
                continue;
            }
            let mut src = source.texture.as_image_copy();
            src.origin = Origin3d { x: from.x, y: from.y, z: 0 };
            let mut dst = new.texture.as_image_copy();
            dst.origin = Origin3d { x: to.x, y: to.y, z: 0 };
            encoder.copy_texture_to_texture(
                src,
                dst,
                Extent3d { width: extent.x, height: extent.y, depth_or_array_layers: 1 },
            );
            copied = true;
            let moved = mirrors.maps.get(&old.trample.id()).map(|mirror| {
                mirror.carried(from.as_ivec2(), to.as_ivec2(), extent.as_ivec2())
            });
            let mirror = mirrors.maps.entry(field.trample.id()).or_default();
            for (at, texel, newest) in moved.into_iter().flatten() {
                mirror.set(at, texel, newest);
            }
        }
    }
    if copied {
        render_queue.submit([encoder.finish()]);
    }
}
