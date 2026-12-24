use std::collections::BTreeMap;

use bevy::asset::RenderAssetUsages;
use bevy::image::{CompressedImageFormats, ImageSampler, ImageType};
use bevy::prelude::*;
use gearbox_greenhouse::{Plant, Species};

#[path = "../../src/greenhouse/crops.rs"]
mod crops;

use crops::{Detail, STAGES};

struct StageMeshes([Option<Handle<Mesh>>; 3]);

fn photo_atlas(species: &str) -> &'static [u8] {
    match species {
        "red_beet" => include_bytes!("assets/leaves/spinach_leaves.png"),
        "radish" => include_bytes!("assets/leaves/radish_leaves.png"),
        "strawberry" => include_bytes!("assets/leaves/strawberry_leaves.png"),
        "lettuce" => include_bytes!("assets/leaves/lettuce_leaves.png"),
        species => panic!("missing Ares leaf atlas for {species}"),
    }
}

struct CropModel {
    stage: [Vec<StageMeshes>; 2],
    leaf: Handle<StandardMaterial>,
    stressed: Handle<StandardMaterial>,
}

#[derive(Resource)]
pub(super) struct CropLibrary {
    species: BTreeMap<&'static str, CropModel>,
    stem: Handle<StandardMaterial>,
    fruit: Handle<StandardMaterial>,
}

impl CropLibrary {
    pub fn new<'a>(
        species: impl Iterator<Item = &'a str>,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
        images: &mut Assets<Image>,
    ) -> Self {
        let mut library = BTreeMap::new();
        for id in species {
            let s = gearbox_greenhouse::species::by_name(id).expect("validated crop");
            library.entry(s.name).or_insert_with(|| {
                let image = images.add(
                    Image::from_buffer(
                        photo_atlas(s.name),
                        ImageType::Extension("png"),
                        CompressedImageFormats::NONE,
                        true,
                        ImageSampler::linear(),
                        RenderAssetUsages::RENDER_WORLD,
                    )
                    .expect("bundled high-resolution crop atlas"),
                );
                let tint = crops::sound_tint(s);
                let mut leaf = |rgb: Vec3| {
                    materials.add(StandardMaterial {
                        base_color: Color::linear_rgb(rgb.x, rgb.y, rgb.z),
                        base_color_texture: Some(image.clone()),
                        alpha_mode: AlphaMode::Mask(0.5),
                        double_sided: true,
                        cull_mode: None,
                        perceptual_roughness: 0.63,
                        ..default()
                    })
                };
                let leaf_ok = leaf(tint);
                let stressed = leaf(tint * Vec3::new(0.8, 0.73, 0.43));
                let stage = [Detail::Near, Detail::Far].map(|detail| {
                    (0..STAGES)
                        .map(|i| {
                            let parts = crops::prefab(s, i, detail);
                            StageMeshes([
                                Some(meshes.add(parts.leaves)),
                                parts.parts.map(|m| meshes.add(m)),
                                parts.fruit.map(|m| meshes.add(m)),
                            ])
                        })
                        .collect()
                });
                CropModel {
                    stage,
                    leaf: leaf_ok,
                    stressed,
                }
            });
        }
        Self {
            species: library,
            stem: materials.add(StandardMaterial {
                perceptual_roughness: 0.7,
                ..default()
            }),
            fruit: materials.add(StandardMaterial {
                perceptual_roughness: 0.31,
                ..default()
            }),
        }
    }

    pub fn part(
        &self,
        s: &Species,
        maturity: f64,
        healthy: bool,
        fruit: bool,
        part: u8,
    ) -> Option<(Handle<Mesh>, Handle<StandardMaterial>)> {
        self.part_at_detail(s, maturity, healthy, fruit, part, false)
    }

    fn part_at_detail(
        &self,
        s: &Species,
        maturity: f64,
        healthy: bool,
        fruit: bool,
        part: u8,
        compact: bool,
    ) -> Option<(Handle<Mesh>, Handle<StandardMaterial>)> {
        let species = self.species.get(s.name)?;
        let stage = (maturity.clamp(0.0, 1.0) * (STAGES - 1) as f64).round() as usize;
        if part == 2 && !fruit {
            return None;
        }
        let mesh = species.stage[usize::from(compact)][stage].0[part as usize]
            .as_ref()?
            .clone();
        let material = match part {
            0 if healthy => &species.leaf,
            0 => &species.stressed,
            1 => &self.stem,
            _ => &self.fruit,
        };
        Some((mesh, material.clone()))
    }

    pub fn plant(
        &self,
        plant: &Plant,
        part: u8,
    ) -> Option<(Handle<Mesh>, Handle<StandardMaterial>)> {
        self.bedding(plant, part, false)
    }

    pub fn bedding(
        &self,
        plant: &Plant,
        part: u8,
        compact: bool,
    ) -> Option<(Handle<Mesh>, Handle<StandardMaterial>)> {
        if !plant.emerged {
            return None;
        }
        self.part_at_detail(
            plant.species,
            plant.maturity(),
            plant.alive && plant.health > 0.55,
            plant.edible_g > 0.25,
            part,
            compact,
        )
    }
}
