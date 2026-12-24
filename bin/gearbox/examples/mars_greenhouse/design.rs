use std::collections::{BTreeMap, BTreeSet};

use anyhow::{Result, ensure};
use glam::DVec3;
use serde::Deserialize;

pub const GANTRY_RAILS: usize = 11;
pub const WALL_RAILS: usize = 12;
pub const GRID_SWITCHES: usize = 193;
pub const SERVICE_SITES: usize = 12;

#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    West,
    East,
    North,
    South,
}

impl Side {
    pub const ALL: [Self; 4] = [Self::West, Self::East, Self::North, Self::South];
    pub const fn name(self) -> &'static str {
        match self {
            Self::West => "west",
            Self::East => "east",
            Self::North => "north",
            Self::South => "south",
        }
    }
    pub const fn index(self) -> usize {
        self as usize
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AccessTour {
    Wall(Side),
    Ladder,
    Rack,
    Grid,
}

impl AccessTour {
    pub const ALL: [Self; 5] = [
        Self::Wall(Side::West),
        Self::Wall(Side::East),
        Self::Wall(Side::North),
        Self::Wall(Side::South),
        Self::Ladder,
    ];
    pub const EXTRA: [Self; 2] = [Self::Grid, Self::Rack];
    pub const fn name(self) -> &'static str {
        match self {
            Self::Wall(side) => side.name(),
            Self::Ladder => "fixed steps",
            Self::Rack => "Grid and rack lift",
            Self::Grid => "Ceiling X/Z grid",
        }
    }
    pub const fn side(self) -> Side {
        match self {
            Self::Wall(side) => side,
            Self::Ladder => Side::West,
            Self::Rack | Self::Grid => Side::North,
        }
    }
}

#[derive(Debug, Deserialize)]
pub struct WallGate {
    pub id: Side,
    pub roof: usize,
    pub gate_z: f64,
    pub berth: f64,
    pub survey: f64,
}

#[derive(Debug, Deserialize)]
pub struct WallRail {
    pub id: String,
    pub side: Side,
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    pub tangent: [f64; 3],
    pub travel: f64,
}

impl WallRail {
    pub fn point(&self, along: f64) -> DVec3 {
        DVec3::from_array(self.origin) + DVec3::from_array(self.tangent) * along
    }
}

#[derive(Debug, Deserialize)]
pub struct FixedStep {
    pub id: String,
    pub p: [f64; 3],
    pub normal: [f64; 3],
}

#[derive(Debug, Deserialize)]
pub struct GridSwitch {
    pub side: Option<Side>,
    pub origin: [f64; 3],
    pub frame: [f64; 4],
}

impl GridSwitch {
    pub fn center(&self) -> DVec3 {
        DVec3::from_array(self.origin)
    }

    pub fn normal(&self) -> DVec3 {
        glam::DQuat::from_array(self.frame) * DVec3::Y
    }
}

#[derive(Debug, Deserialize)]
pub struct RackGrid {
    pub xmin: f64,
    pub xmax: f64,
    pub home_x: f64,
    pub mast_z: f64,
    pub dock_z: f64,
    pub top: f64,
    pub work_x: f64,
    pub work_z: f64,
    pub decks: [f64; 3],
}

impl RackGrid {
    pub fn dock(&self, x: f64, y: f64) -> DVec3 {
        DVec3::new(x, y, self.dock_z)
    }

    pub fn level(&self, deck: usize) -> f64 {
        self.decks[deck] + 0.36
    }
}

#[derive(Debug, Deserialize)]
pub struct Design {
    pub version: u32,
    pub title: String,
    pub sol_hours: f64,
    pub rail_y: f64,
    pub rail_limit: f64,
    pub rails: Vec<f64>,
    pub walls: Vec<WallGate>,
    pub wall_rails: Vec<WallRail>,
    pub switches: Vec<GridSwitch>,
    pub grid_pitch: f64,
    pub fixed_steps: Vec<FixedStep>,
    pub rack: RackGrid,
    pub trays: Vec<TrayLayout>,
    pub stations: BTreeMap<String, [f64; 3]>,
    pub palette: BTreeMap<String, [f32; 4]>,
    pub solids: Vec<Solid>,
    pub climate: ClimateLayout,
    pub power: PowerLayout,
    pub water: WaterLayout,
    pub seed_stock: u32,
    pub spares: u32,
}

#[derive(Debug, Deserialize)]
pub struct TrayLayout {
    pub id: String,
    pub bank: String,
    pub tier: u8,
    pub service: bool,
    pub perimeter: bool,
    pub species: String,
    pub role: Role,
    pub p: [f64; 3],
    pub slots: Vec<[f64; 3]>,
    pub area: f64,
    pub initial_days: f64,
    pub vacant: usize,
    pub ppfd: f64,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    Nursery,
    Grow,
}

#[derive(Debug, Deserialize)]
pub struct Solid {
    pub id: String,
    pub p: [f64; 3],
    pub size: [f64; 3],
    pub q: [f64; 4],
    pub material: String,
    pub layer: String,
    pub shape: String,
}

#[derive(Debug, Deserialize)]
pub struct ClimateLayout {
    pub width: f64,
    pub length: f64,
    pub volume: f64,
    pub temperature: f64,
    pub humidity: f64,
    pub co2: f64,
    pub pressure: f64,
    pub daylight_fraction: f64,
}

#[derive(Debug, Deserialize)]
pub struct PowerLayout {
    pub reactor_w: f64,
    pub solar_area: f64,
    pub battery_wh: f64,
}

#[derive(Debug, Deserialize)]
pub struct WaterLayout {
    pub capacity_l: f64,
    pub ec: f64,
    pub reserve_l: f64,
    pub initial_fill: f64,
    pub initial_biofilm: f64,
}

impl Design {
    pub fn crossing(&self, side: Option<Side>, center: DVec3) -> Option<usize> {
        self.switches
            .iter()
            .position(|node| node.side == side && node.center().distance_squared(center) < 1e-10)
    }

    pub fn load() -> Result<Self> {
        let design: Self = serde_json::from_str(include_str!("assets/habitat.json"))?;
        design.validate()?;
        Ok(design)
    }

    fn validate(&self) -> Result<()> {
        ensure!(self.version == 2, "unsupported habitat asset version");
        ensure!(
            self.sol_hours >= 24.0 && self.sol_hours <= 25.0,
            "invalid sol"
        );
        ensure!(
            self.rails.len() == GANTRY_RAILS && self.rail_y > 2.5 && self.rail_limit > 0.0,
            "invalid rail grid"
        );
        ensure!(
            self.rails.windows(2).all(|x| x[1] > x[0]),
            "rails must be west to east"
        );
        ensure!(
            self.rails.windows(3).all(|x| x[2] - x[0] < 2.85),
            "leapfrog gaps exceed arm reach"
        );
        let r = &self.rack;
        ensure!(r.xmin < r.home_x && r.home_x < r.xmax && (r.xmin..r.xmax).contains(&r.work_x));
        ensure!(r.mast_z < r.dock_z && r.dock_z < r.work_z && r.level(2) < r.top);
        ensure!(r.decks.windows(2).all(|s| s[1] - s[0] >= 0.80));
        ensure!(
            self.walls.len() == Side::ALL.len() && self.wall_rails.len() == WALL_RAILS,
            "incomplete wall network"
        );
        ensure!(
            self.switches.len() == GRID_SWITCHES,
            "incomplete square grid"
        );
        ensure!(
            self.grid_pitch > 0.6
                && self
                    .rails
                    .windows(2)
                    .all(|p| (p[1] - p[0] - self.grid_pitch).abs() < 1e-8),
            "nonuniform ceiling pitch"
        );
        for &x in &self.rails {
            for &z in &self.rails {
                ensure!(
                    self.crossing(None, DVec3::new(x, self.rail_y, z)).is_some(),
                    "missing ceiling switch at ({x}, {z})"
                );
            }
        }
        for (i, gate) in self.walls.iter().enumerate() {
            ensure!(
                gate.id == Side::ALL[i]
                    && gate.roof < GANTRY_RAILS
                    && gate.gate_z.abs() <= self.rail_limit,
                "invalid wall gate"
            );
            let rail_set = &self.wall_rails[i * 3..i * 3 + 3];
            ensure!(
                rail_set
                    .windows(2)
                    .all(|r| (r[0].origin[1] - r[1].origin[1] - self.grid_pitch).abs() < 1e-8),
                "nonuniform wall pitch"
            );
            for rail in rail_set {
                let n = DVec3::from_array(rail.normal);
                let t = DVec3::from_array(rail.tangent);
                ensure!(
                    rail.side == gate.id
                        && rail.travel > 0.0
                        && gate.berth.abs() <= rail.travel
                        && gate.survey.abs() <= rail.travel,
                    "wall berth outside track"
                );
                ensure!(
                    (n.length_squared() - 1.0).abs() < 1e-10
                        && (t.length_squared() - 1.0).abs() < 1e-10
                        && n.dot(t).abs() < 1e-10,
                    "invalid wall track axes"
                );
                let columns = ((rail.travel - 0.24) / self.grid_pitch).floor() as i32;
                for col in -columns..=columns {
                    let node =
                        self.crossing(Some(gate.id), rail.point(f64::from(col) * self.grid_pitch));
                    ensure!(
                        node.is_some_and(|k| self.switches[k].normal().distance(n) < 1e-6),
                        "missing or misaligned {} wall switch at {col}",
                        gate.id.name()
                    );
                }
            }
            let roof = DVec3::new(self.rails[gate.roof], self.rail_y, gate.gate_z);
            ensure!(
                roof.distance(rail_set[0].point(gate.berth)) < 2.10,
                "roof gate outside wall transfer reach"
            );
        }
        ensure!(
            self.fixed_steps.len() == 4,
            "four fixed step seats required"
        );
        ensure!(
            self.fixed_steps.windows(2).all(|s| s[0].p[1] > s[1].p[1]
                && DVec3::from_array(s[0].p).distance(DVec3::from_array(s[1].p)) < 1.10),
            "invalid fixed-step spacing"
        );
        ensure!(
            self.rails
                .iter()
                .all(|x| x.abs() < self.climate.width / 2.0),
            "rail outside chamber"
        );
        ensure!(
            self.climate.width > 0.0 && self.climate.length > 0.0 && self.climate.volume > 0.0,
            "invalid envelope"
        );
        ensure!(
            self.climate.pressure > 0.0
                && (0.0..1.0).contains(&self.climate.humidity)
                && (0.0..=1.0).contains(&self.climate.daylight_fraction),
            "invalid atmosphere"
        );
        ensure!(
            self.water.capacity_l > 0.0
                && self.water.reserve_l >= 0.0
                && self.water.ec > 0.0
                && (0.0..=1.0).contains(&self.water.initial_fill)
                && (0.0..=1.0).contains(&self.water.initial_biofilm),
            "invalid water inventory"
        );
        ensure!(
            self.power.reactor_w > 0.0
                && self.power.battery_wh > 0.0
                && self.power.solar_area > 0.0,
            "invalid power bus"
        );
        ensure!(
            self.seed_stock > 0 && self.spares > 0,
            "invalid supply inventory"
        );
        let reachable = |p: [f64; 3]| {
            p[1] >= 0.0
                && p[1] < self.rail_y
                && p[2].abs() < self.rail_limit
                && self.rails.iter().any(|x| (x - p[0]).abs() <= 0.65)
        };
        for name in ["seed", "crate", "waste", "loop", "air"] {
            ensure!(
                self.stations.get(name).copied().is_some_and(reachable),
                "unreachable or missing station {name}"
            );
        }
        let mut names = BTreeSet::new();
        let mut banks = BTreeMap::<_, [Option<&TrayLayout>; 3]>::new();
        for tray in &self.trays {
            ensure!(names.insert(&tray.id), "duplicate tray {}", tray.id);
            ensure!((1..=3).contains(&tray.tier), "invalid tier in {}", tray.id);
            ensure!(
                !tray.service || (!tray.perimeter && tray.tier == 3),
                "invalid service deck in {}",
                tray.id
            );
            let slot = &mut banks.entry(&tray.bank).or_default()[usize::from(tray.tier - 1)];
            ensure!(
                slot.replace(tray).is_none(),
                "duplicated tier in {}",
                tray.bank
            );
            ensure!(
                gearbox_greenhouse::species::by_name(&tray.species).is_some(),
                "unknown crop {}",
                tray.species
            );
            ensure!(
                tray.area > 0.0
                    && tray.ppfd > 0.0
                    && tray.initial_days >= 0.0
                    && tray.vacant < tray.slots.len(),
                "invalid tray {}",
                tray.id
            );
            ensure!(
                !tray.slots.is_empty() && tray.slots.iter().copied().all(reachable),
                "unreachable tray slots in {}",
                tray.id
            );
        }
        for (bank, tiers) in banks {
            let [Some(a), Some(b), Some(c)] = tiers else {
                anyhow::bail!("rack {bank} must have exactly three planted tiers");
            };
            ensure!(
                [a, b]
                    .into_iter()
                    .all(|t| t.p[0] == c.p[0] && t.p[2] == c.p[2] && t.perimeter == c.perimeter)
                    && b.p[1] - a.p[1] > 0.45
                    && c.p[1] - b.p[1] > 0.45,
                "misaligned shelves in rack {bank}"
            );
        }
        ensure!(
            self.trays.iter().any(|t| t.role == Role::Nursery),
            "no nursery"
        );
        ensure!(
            self.trays.iter().any(|t| t.role == Role::Grow),
            "no production beds"
        );
        names.clear();
        for s in &self.solids {
            ensure!(names.insert(&s.id), "duplicate solid {}", s.id);
            ensure!(
                self.palette.contains_key(&s.material),
                "unknown material {}",
                s.material
            );
            ensure!(s.size.iter().all(|x| *x > 0.0), "degenerate solid {}", s.id);
            ensure!(
                s.p.iter().all(|x| x.is_finite()) && !s.layer.is_empty(),
                "invalid solid placement {}",
                s.id
            );
            ensure!(
                matches!(s.shape.as_str(), "box" | "sphere" | "cylinder")
                    || (s.layer == "glazing"
                        && matches!(s.shape.as_str(), "vault" | "berm" | "glass_panel"))
                    || (s.layer == "rail_hardware"
                        && matches!(s.shape.as_str(), "rail_profile" | "annulus")),
                "unknown shape on {}",
                s.id
            );
            ensure!(
                (s.q.iter().map(|x| x * x).sum::<f64>() - 1.0).abs() < 1e-5,
                "invalid orientation on {}",
                s.id
            );
        }
        Ok(())
    }

    pub fn near_rail(&self, x: f64) -> usize {
        self.rails
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| (*a - x).abs().total_cmp(&(*b - x).abs()))
            .map_or(0, |(i, _)| i)
    }

    pub fn station(&self, name: &str) -> DVec3 {
        DVec3::from_array(self.stations[name])
    }

    pub fn slot(&self, id: gearbox_greenhouse::PlantId) -> DVec3 {
        DVec3::from_array(self.trays[id.tray].slots[id.slot])
    }
}
