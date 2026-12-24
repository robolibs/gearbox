use bevy::material::OpaqueRendererMethod;
use bevy::pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin};
use bevy::prelude::*;
use bevy::render::render_resource::AsBindGroup;
use bevy::shader::ShaderRef;

#[derive(Asset, AsBindGroup, TypePath, Clone)]
pub struct LeafWind {
    #[uniform(100)]
    pub air: Vec4,
    #[uniform(100)]
    pub center: Vec2,
}

impl MaterialExtension for LeafWind {
    fn vertex_shader() -> ShaderRef {
        "embedded://apple_harvest/apple_harvest/orchard_wind.wesl".into()
    }

    fn enable_prepass() -> bool {
        false
    }
}

pub type WindFoliage = ExtendedMaterial<StandardMaterial, LeafWind>;

pub struct OrchardWindPlugin;

impl Plugin for OrchardWindPlugin {
    fn build(&self, app: &mut App) {
        bevy::asset::embedded_asset!(app, "examples", "orchard_wind.wesl");
        app.add_plugins(MaterialPlugin::<WindFoliage>::default());
    }
}

pub fn wind_material(mut base: StandardMaterial) -> WindFoliage {
    base.opaque_render_method = OpaqueRendererMethod::Forward;
    ExtendedMaterial {
        base,
        extension: LeafWind {
            air: Vec4::ZERO,
            center: Vec2::ZERO,
        },
    }
}
