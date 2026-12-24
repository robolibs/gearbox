use bevy::platform::collections::HashSet;
use bevy::prelude::*;
use bevy::render::extract_resource::ExtractResource;
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::*;
use bevy::render::renderer::{RenderDevice, RenderQueue};
use bevy::render::texture::GpuImage;

use crate::contacts::{TrailKeeper, WheelContacts, WheelTrails};
use crate::render::RenderFields;
use crate::tillage::{ToolContacts, WorkedCells};
use crate::trample::TrampleMirrors;

#[derive(Resource, ExtractResource, Clone, Copy, Default)]
#[extract_app(bevy::render::RenderApp)]
pub(crate) struct FieldResetEpoch(pub u64);

/// Restore unworked ground and remove wheel tracks without changing the layout.
pub fn reset_field_interactions(world: &mut World) {
    let Some(mut epoch) = world.get_resource_mut::<FieldResetEpoch>() else {
        return;
    };
    epoch.0 = epoch.0.wrapping_add(1);
    world.resource_mut::<ToolContacts>().contacts.clear();
    world.resource_mut::<WheelContacts>().contacts.clear();
    world.resource_mut::<WheelTrails>().points.clear();
    *world.resource_mut::<TrailKeeper>() = default();
    *world.resource_mut::<WorkedCells>() = default();
    world.resource_mut::<RenderFields>().1 = default();
}

#[derive(Default)]
pub(crate) struct PendingFieldReset {
    epoch: u64,
    images: HashSet<AssetId<Image>>,
}

pub(crate) fn reset_gpu_fields(
    epoch: Res<FieldResetEpoch>,
    fields: Res<RenderFields>,
    images: Res<RenderAssets<GpuImage>>,
    device: Res<RenderDevice>,
    queue: Res<RenderQueue>,
    mut mirrors: ResMut<TrampleMirrors>,
    mut pending: Local<PendingFieldReset>,
) {
    let ids: HashSet<_> = fields
        .0
        .values()
        .chain(&fields.1.fields)
        .flat_map(|field| [field.trample.id(), field.work.id()])
        .collect();
    if pending.epoch != epoch.0 {
        pending.epoch = epoch.0;
        pending.images = ids.clone();
        *mirrors = default();
    }
    pending.images.retain(|id| ids.contains(id));
    let ready: Vec<_> = pending
        .images
        .iter()
        .filter_map(|id| images.get(*id).map(|image| (*id, image)))
        .collect();
    if ready.is_empty() {
        return;
    }
    let row_bytes = ready
        .iter()
        .map(|(_, image)| clear_row_bytes(&image.texture))
        .max()
        .unwrap();
    let zero = device.create_buffer(&BufferDescriptor {
        label: Some("field reset zero rows"),
        size: u64::from(row_bytes) * 64,
        usage: BufferUsages::COPY_SRC | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor {
        label: Some("reset worked fields"),
    });
    encoder.clear_buffer(&zero, 0, None);
    for (id, image) in ready {
        clear_map(&mut encoder, &zero, &image.texture);
        pending.images.remove(&id);
    }
    queue.submit([encoder.finish()]);
}

fn clear_row_bytes(texture: &Texture) -> u32 {
    aligned_row_bytes(texture.width(), texture.format())
}

fn aligned_row_bytes(width: u32, format: TextureFormat) -> u32 {
    (width * format.block_copy_size(None).unwrap()).div_ceil(256) * 256
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::contacts::{TrailPoint, WheelContact};
    use crate::tillage::{ToolContact, ToolKind};

    #[test]
    fn reset_clears_work_and_tracks_but_preserves_field_layout_and_images() {
        let mut world = World::new();
        world.init_resource::<FieldResetEpoch>();
        world.init_resource::<ToolContacts>();
        world.init_resource::<WheelContacts>();
        world.init_resource::<WheelTrails>();
        world.init_resource::<TrailKeeper>();
        world.init_resource::<WorkedCells>();
        world.init_resource::<RenderFields>();
        world.init_resource::<Assets<Image>>();
        world.init_resource::<crate::FieldLayout>();
        let layout = world.resource::<crate::FieldLayout>().clone();
        let handle = world.resource_mut::<Assets<Image>>().add(Image::default());
        let field = world.spawn_empty().id();
        let gpu = crate::render::FieldGpu {
            heightmap: handle.clone(),
            trample: handle.clone(),
            work: handle.clone(),
            workable: true,
            params: default(),
            tread: true,
        };
        world
            .resource_mut::<RenderFields>()
            .0
            .insert(field, gpu.clone());
        world.resource_mut::<RenderFields>().1.fields.push(gpu);
        world.resource_mut::<WorkedCells>().relief.insert((1, 2));
        world
            .resource_mut::<WorkedCells>()
            .by_kind
            .entry(ToolKind::DiscHarrow)
            .or_default()
            .insert((1, 2));
        world
            .resource_mut::<ToolContacts>()
            .contacts
            .push(ToolContact {
                kind: ToolKind::DiscHarrow,
                position: Vec3::ZERO,
                direction: Vec2::X,
                across: 0.,
                width: 6.,
                edges: Vec2::new(-3., 3.),
                length: 1.,
                depth: 0.1,
            });
        world
            .resource_mut::<WheelContacts>()
            .contacts
            .push(WheelContact {
                position: Vec3::ZERO,
                direction: Vec2::X,
                width: 0.5,
                scrub: 0.,
                travelled: 1.,
                anchor: Vec2::ZERO,
                centreline: Vec2::ZERO,
                length: None,
                ground_kpa: 100.,
                wheel: 1,
            });
        world
            .resource_mut::<WheelTrails>()
            .points
            .push(TrailPoint::default());
        world
            .resource_mut::<TrailKeeper>()
            .saw("wheel", Vec2::ZERO, 0.25, 100., 1.);
        reset_field_interactions(&mut world);
        assert!(world.resource::<ToolContacts>().contacts.is_empty());
        assert!(world.resource::<WheelContacts>().contacts.is_empty());
        assert!(world.resource::<WheelTrails>().points.is_empty());
        assert!(world.resource::<TrailKeeper>().flattened(2.).is_empty());
        assert!(world.resource::<WorkedCells>().relief.is_empty());
        assert_eq!(world.resource::<WorkedCells>().total_worked_area_m2(), 0.);
        assert!(world.resource::<RenderFields>().1.fields.is_empty());
        assert_eq!(
            world.resource::<RenderFields>().0[&field].work.id(),
            handle.id()
        );
        assert_eq!(*world.resource::<crate::FieldLayout>(), layout);
        assert!(world.entities().contains(field));
        assert_eq!(world.resource::<FieldResetEpoch>().0, 1);
        reset_field_interactions(&mut world);
        assert_eq!(world.resource::<FieldResetEpoch>().0, 2);
    }

    #[test]
    fn reset_without_field_plugin_is_a_noop() {
        let mut world = World::new();
        reset_field_interactions(&mut world);
        assert!(!world.contains_resource::<FieldResetEpoch>());
    }

    #[test]
    fn zero_copy_rows_cover_both_map_formats_and_partial_rows() {
        assert_eq!(aligned_row_bytes(2, TextureFormat::Rgba16Uint), 256);
        assert_eq!(aligned_row_bytes(65, TextureFormat::Rg16Uint), 512);
        assert_eq!(aligned_row_bytes(65, TextureFormat::Rgba16Uint), 768);
        assert_eq!(aligned_row_bytes(8192, TextureFormat::Rgba16Uint), 65536);
    }

    #[test]
    #[ignore = "requires Vulkan via oslo make test-field-reset-gpu"]
    fn gpu_reset_zeroes_existing_maps_including_partial_strips() {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::VULKAN,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let adapter = pollster::block_on(instance.request_adapter(&default())).unwrap();
        let (device, queue) = pollster::block_on(adapter.request_device(&default())).unwrap();
        for format in [TextureFormat::Rg16Uint, TextureFormat::Rgba16Uint] {
            for (width, height) in [(2, 2), (65, 130), (8192, 1)] {
                let size = Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                };
                let texture = Texture::from(device.create_texture(&TextureDescriptor {
                    label: None,
                    size,
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: TextureDimension::D2,
                    format,
                    usage: TextureUsages::COPY_DST | TextureUsages::COPY_SRC,
                    view_formats: &[],
                }));
                let row = clear_row_bytes(&texture);
                let layout = TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(row),
                    rows_per_image: None,
                };
                queue.write_texture(
                    texture.as_image_copy(),
                    &vec![0xab; (row * height) as usize],
                    layout,
                    size,
                );
                let zero = Buffer::from(device.create_buffer(&BufferDescriptor {
                    label: None,
                    size: u64::from(row) * 64,
                    usage: BufferUsages::COPY_SRC | BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }));
                let readback = device.create_buffer(&BufferDescriptor {
                    label: None,
                    size: u64::from(row * height),
                    usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                });
                let mut encoder = device.create_command_encoder(&default());
                encoder.clear_buffer(&zero, 0, None);
                clear_map(&mut encoder, &zero, &texture);
                clear_map(&mut encoder, &zero, &texture);
                encoder.copy_texture_to_buffer(
                    texture.as_image_copy(),
                    TexelCopyBufferInfo {
                        buffer: &readback,
                        layout,
                    },
                    size,
                );
                queue.submit([encoder.finish()]);
                let (send, receive) = std::sync::mpsc::channel();
                readback
                    .slice(..)
                    .map_async(wgpu::MapMode::Read, move |result| {
                        send.send(result).unwrap()
                    });
                device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
                receive.recv().unwrap().unwrap();
                let bytes = readback.slice(..).get_mapped_range().unwrap();
                assert!(
                    bytes.iter().all(|byte| *byte == 0),
                    "{format:?} {width}x{height}"
                );
            }
        }
    }
}

fn clear_map(encoder: &mut CommandEncoder, zero: &Buffer, texture: &Texture) {
    for y in (0..texture.height()).step_by(64) {
        let mut target = texture.as_image_copy();
        target.origin.y = y;
        encoder.copy_buffer_to_texture(
            TexelCopyBufferInfo {
                buffer: zero,
                layout: TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(clear_row_bytes(texture)),
                    rows_per_image: None,
                },
            },
            target,
            Extent3d {
                width: texture.width(),
                height: (texture.height() - y).min(64),
                depth_or_array_layers: 1,
            },
        );
    }
}
