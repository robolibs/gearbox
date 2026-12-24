use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use std::collections::BTreeMap;

use super::mission::Mission;

const WIDTH: u32 = 720;
const HEIGHT: u32 = 450;
const FONT: &str = include_str!("assets/telemetry_font.txt");
const INK: [u8; 4] = [231, 245, 242, 255];
const MUTED: [u8; 4] = [161, 195, 191, 255];
const ACCENT: [u8; 4] = [107, 226, 194, 255];
const PLATE: [u8; 4] = [11, 22, 25, 224];

#[derive(Component)]
pub struct HudPlane;

#[derive(Resource)]
pub struct Hud {
    image: Handle<Image>,
    chars: BTreeMap<u8, [u8; 7]>,
    last: [String; 4],
}

impl Hud {
    pub fn spawn(
        commands: &mut Commands,
        images: &mut Assets<Image>,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
    ) {
        let chars = FONT
            .lines()
            .map(|line| {
                let (char, bits) = line.split_once(' ').expect("font row");
                let hex = std::array::from_fn(|i| {
                    u8::from_str_radix(&bits[i * 2..i * 2 + 2], 16).expect("font glyph")
                });
                (char.as_bytes()[0], hex)
            })
            .collect();
        let image = images.add(Image::new_fill(
            Extent3d {
                width: WIDTH,
                height: HEIGHT,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            &[0; 4],
            TextureFormat::Rgba8UnormSrgb,
            RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
        ));
        let material = materials.add(StandardMaterial {
            base_color_texture: Some(image.clone()),
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            fog_enabled: false,
            ..default()
        });
        commands.spawn((
            Mesh3d(meshes.add(Rectangle::new(1.0, 1.0))),
            MeshMaterial3d(material),
            Transform::default(),
            HudPlane,
            bevy::light::NotShadowCaster,
        ));
        commands.insert_resource(Self {
            image,
            chars,
            last: Default::default(),
        });
    }

    pub fn paint(&mut self, images: &mut Assets<Image>, mission: &Mission, paused: bool) {
        let h = &mission.farm.house;
        let a = &h.rooms[0].air;
        let owner = mission.motion.pose.controller;
        let support = |arm| {
            mission
                .motion
                .pose
                .support_name(&mission.design, arm)
                .replace("upper", "U")
                .replace("middle", "M")
                .replace("lower", "L")
        };
        let phase = if mission.drive.hold_mask != 0 {
            "COMMAND HOLD / LATCHES RETAINED"
        } else {
            mission.motion.pose.phase
        };
        let task = if paused {
            "PAUSED"
        } else if let Some(tour) = mission.access_active() {
            tour.name()
        } else {
            mission.active().map_or("STANDBY", |job| job.name())
        };
        let facts = [
            format!(
                "SOL {:.2}  /  {:.0} KPA  /  {:.0} C  /  {:.0}% RH",
                mission.farm.sol,
                a.pressure_kpa,
                a.temperature_c,
                a.humidity * 100.0
            ),
            format!(
                "TANK {:.0} L  /  BAT {:.1} KWH  /  STORED {:.2} KG",
                h.tanks[0].water_l,
                h.power.charge_wh / 1000.0,
                if h.store.kg() > 0.0 {
                    h.store.kg()
                } else {
                    0.0
                }
            ),
            format!(
                "{} / ARM {} HEAD {} / {} + {}",
                task,
                owner + 1,
                if mission.drive.leader(owner) == 0 {
                    "A"
                } else {
                    "B"
                },
                support(0),
                support(1)
            ),
            format!("{phase}  /  SHARPA WAVE"),
        ];
        if self.last == facts {
            return;
        }
        self.last = facts;
        let Some(mut image) = images.get_mut(&self.image) else {
            return;
        };
        let Some(pixels) = image.data.as_mut() else {
            return;
        };
        pixels.fill(0);
        let mut canvas = Bitmap {
            pixels,
            chars: &self.chars,
        };
        canvas.box_at(11, 11, 312, 51, PLATE);
        canvas.box_at(11, 11, 3, 51, ACCENT);
        canvas.text(22, 18, 2, "ARES  /  GREENHOUSE", INK);
        canvas.text(22, 39, 1, &self.last[0], MUTED);
        canvas.text(22, 49, 1, &self.last[1], MUTED);
        canvas.box_at(11, 400, 347, 39, PLATE);
        canvas.box_at(11, 400, 3, 39, ACCENT);
        canvas.text(22, 409, 1, &self.last[2], ACCENT);
        canvas.text(22, 423, 1, &self.last[3], INK);
    }
}

struct Bitmap<'a> {
    pixels: &'a mut [u8],
    chars: &'a BTreeMap<u8, [u8; 7]>,
}

impl Bitmap<'_> {
    fn box_at(&mut self, x: u32, y: u32, w: u32, h: u32, rgba: [u8; 4]) {
        for row in y..(y + h).min(HEIGHT) {
            for col in x..(x + w).min(WIDTH) {
                let i = ((row * WIDTH + col) * 4) as usize;
                self.pixels[i..i + 4].copy_from_slice(&rgba);
            }
        }
    }
    fn text(&mut self, x: u32, y: u32, scale: u32, text: &str, color: [u8; 4]) {
        for (i, key) in text.bytes().enumerate() {
            let Some(glyph) = self.chars.get(&key.to_ascii_uppercase()) else {
                continue;
            };
            for (r, mask) in glyph.iter().enumerate() {
                for c in 0..5 {
                    if mask & (1 << (4 - c)) != 0 {
                        self.box_at(
                            x + (i as u32 * 6 + c) * scale,
                            y + r as u32 * scale,
                            scale,
                            scale,
                            color,
                        )
                    }
                }
            }
        }
    }
}
