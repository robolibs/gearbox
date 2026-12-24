use std::collections::BTreeMap;

use anyhow::{Result, anyhow, ensure};
use gearbox_greenhouse::house::Harvest;
use gearbox_greenhouse::power::surface_irradiance;
use gearbox_greenhouse::{
    Climate, Event, Fault, House, Lamp, Medium, Outside, Plant, PlantId, Room, Stage, Surroundings,
    Tank, Tray,
};
use glam::DVec3;

use super::design::{Design, Role};

const DAY: f64 = 86_400.0;
const SERVICE_TOLERANCE: f64 = 0.024;
const BIN_RELEASE_M: f64 = 0.015;
const TANK_CLEANING_L: f64 = 12.0;
const POLLINATION_GAP: f64 = 0.78;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Work {
    Sow(PlantId),
    Transplant { source: PlantId, target: PlantId },
    Harvest(PlantId),
    Clear(PlantId),
    Pollinate(PlantId),
    Scout(PlantId),
    Repair(Fault),
    Refill,
    CleanTank,
}

impl Work {
    pub fn name(self) -> &'static str {
        match self {
            Self::Sow(_) => "sow",
            Self::Transplant { .. } => "transplant",
            Self::Harvest(_) => "harvest",
            Self::Clear(_) => "clear",
            Self::Pollinate(_) => "pollinate",
            Self::Scout(_) => "scout",
            Self::Repair(_) => "repair",
            Self::Refill => "refill",
            Self::CleanTank => "clean_tank",
        }
    }
}

#[derive(Debug)]
pub enum Cargo {
    Seed,
    Plug(Plant),
    Produce(Harvest),
    Waste,
}

#[derive(Debug, Default, PartialEq)]
pub struct Counts {
    pub jobs: BTreeMap<&'static str, usize>,
    pub delivered_kg: f64,
    pub watered_l: f64,
    pub ledger_events: usize,
}

#[derive(Debug)]
pub struct Farm {
    pub house: House,
    pub sol: f64,
    pub sun: f64,
    pub dust: f64,
    pub reserve_l: f64,
    pub seed_stock: u32,
    pub spares: u32,
    pub counts: Counts,
    recent_pollination: BTreeMap<PlantId, f64>,
    recent_scout: BTreeMap<PlantId, f64>,
}

fn seeded(
    species: &'static gearbox_greenhouse::Species,
    days: f64,
    ppfd: f64,
    sol_hours: f64,
) -> Plant {
    let mut plant = Plant::sown(species);
    let hours = species.photoperiod_h;
    let mut nominal = Surroundings::nominal(species, ppfd);
    nominal.cycle_hours = sol_hours;
    nominal.lit_hours = hours;
    let mut seconds = 0.0_f64;
    while seconds < days * DAY {
        let step = (days * DAY - seconds).min(600.0);
        let hour = (seconds / 3600.0).rem_euclid(sol_hours);
        nominal.ppf = if (5.0..5.0 + hours).contains(&hour) {
            ppfd
        } else {
            0.0
        };
        plant.grow(step, &nominal);
        seconds += step;
    }
    plant
}

impl Farm {
    pub fn new(design: &Design) -> Self {
        let mut house = House::new(design.sol_hours);
        let set = &design.climate;
        let climate = Climate {
            temperature_c: set.temperature,
            humidity: set.humidity,
            co2_ppm: set.co2,
            pressure_kpa: set.pressure,
            walls_w_k: 71.0,
            heat_capacity_j_k: 14.0e6,
            ..Climate::growth_room().serving(design.trays.iter().map(|t| t.area).sum())
        };
        let mut room = Room::new("Ares", set.volume, climate);
        room.glazing = set.daylight_fraction;
        house.rooms.push(room);
        house.tanks.push(Tank::new(
            "recirculation",
            design.water.capacity_l,
            design.water.ec,
        ));
        house.tanks[0].water_l = design.water.initial_fill * design.water.capacity_l;
        house.tanks[0].biofilm = design.water.initial_biofilm;
        house.power.reactor_w = design.power.reactor_w;
        house.power.solar_m2 = design.power.solar_area;
        house.power.battery_wh = design.power.battery_wh;
        house.power.charge_wh = design.power.battery_wh * 0.75;
        for (i, t) in design.trays.iter().enumerate() {
            let species = gearbox_greenhouse::species::by_name(&t.species).expect("validated crop");
            let n = t.slots.len();
            let service = n.min(super::design::SERVICE_SITES);
            let cohorts: Vec<_> = (0..service)
                .map(|age| {
                    seeded(
                        species,
                        t.initial_days - 0.30 * age as f64,
                        t.ppfd,
                        design.sol_hours,
                    )
                })
                .collect();
            house
                .lamps
                .push(Lamp::new(&t.id, t.ppfd, t.area, species.photoperiod_h));
            house.trays.push(Tray {
                name: t.id.clone(),
                room: 0,
                tank: 0,
                lamps: vec![i],
                area_m2: t.area,
                medium: Medium::Hydroponic,
                slots: (0..n)
                    .map(|p| {
                        let vacant = match t.role {
                            Role::Nursery => p < service && p >= service.saturating_sub(t.vacant),
                            Role::Grow => p < t.vacant,
                        };
                        if t.initial_days <= 0.0 || vacant {
                            None
                        } else {
                            Some(cohorts[p % cohorts.len()].clone())
                        }
                    })
                    .collect(),
                per_slot: 1.0,
            });
        }
        Self {
            house,
            sol: 0.38,
            sun: 0.0,
            dust: 0.32,
            reserve_l: design.water.reserve_l,
            seed_stock: design.seed_stock,
            spares: design.spares,
            counts: Counts::default(),
            recent_pollination: BTreeMap::new(),
            recent_scout: BTreeMap::new(),
        }
    }

    pub fn advance(&mut self, seconds: f64) {
        let sol_secs = self.house.cycle_hours * 3600.0;
        let mut left = seconds.max(0.0);
        while left > 0.0 {
            let dt = left.min(300.0);
            let fraction = self.sol.rem_euclid(1.0);
            let sun_angle = ((fraction - 0.25) * std::f64::consts::TAU).sin().max(0.0) * 1.13;
            self.sun = surface_irradiance(595.0, sun_angle, self.dust);
            self.counts.ledger_events += self
                .house
                .step(
                    dt,
                    fraction * self.house.cycle_hours,
                    &Outside::mars(fraction * 24.0),
                    self.sun,
                )
                .len();
            self.sol += dt / sol_secs;
            left -= dt;
        }
    }

    pub fn dispatch(&self, design: &Design) -> Option<Work> {
        self.dispatch_available(design, |_| true)
    }

    pub fn dispatch_available(
        &self,
        design: &Design,
        allowed: impl Fn(Work) -> bool,
    ) -> Option<Work> {
        let service = |id: PlantId| design.trays[id.tray].service;
        let allow = |job| {
            allowed(job)
                && match job {
                    Work::Sow(id)
                    | Work::Harvest(id)
                    | Work::Clear(id)
                    | Work::Pollinate(id)
                    | Work::Scout(id) => service(id),
                    Work::Transplant { source, target } => service(source) && service(target),
                    _ => true,
                }
        };
        if self.spares > 0 {
            if let Some(fault) = self
                .house
                .faults
                .iter()
                .copied()
                .find(|f| Self::service_station(*f).is_some() && allow(Work::Repair(*f)))
            {
                return Some(Work::Repair(fault));
            }
        }
        let tank = &self.house.tanks[0];
        if tank.water_l < tank.capacity_l * 0.68 && self.reserve_l > 0.1 && allow(Work::Refill) {
            return Some(Work::Refill);
        }
        if tank.biofilm >= 0.55 && self.reserve_l >= self.cleaning_cost() && allow(Work::CleanTank)
        {
            return Some(Work::CleanTank);
        }
        let recently = |map: &BTreeMap<PlantId, f64>, id, gap| {
            map.get(&id).is_some_and(|sol| self.sol - sol < gap)
        };
        let plants = || self.house.plants();
        let pollination = || {
            plants()
                .find(|(id, p)| {
                    p.flowering()
                        && p.pollen < 0.78
                        && allow(Work::Pollinate(*id))
                        && !recently(&self.recent_pollination, *id, POLLINATION_GAP)
                })
                .map(|(id, _)| Work::Pollinate(id))
        };
        let scout = || {
            plants()
                .filter(|(id, p)| {
                    p.alive && allow(Work::Scout(*id)) && !recently(&self.recent_scout, *id, 1.0)
                })
                .min_by(|(a, _), (b, _)| {
                    self.recent_scout
                        .get(a)
                        .copied()
                        .unwrap_or(-1.0)
                        .total_cmp(&self.recent_scout.get(b).copied().unwrap_or(-1.0))
                })
                .map(|(id, _)| Work::Scout(id))
        };
        if let Some((id, _)) =
            plants().find(|(id, p)| p.stage() == Stage::Dead && allow(Work::Clear(*id)))
        {
            return Some(Work::Clear(id));
        }
        let ticket = self.counts.jobs.values().sum::<usize>() % 7;
        if matches!(ticket, 2 | 5) {
            if let Some(work) = pollination() {
                return Some(work);
            }
        }
        if ticket == 6 {
            if let Some(work) = scout() {
                return Some(work);
            }
        }
        let slots = |role| {
            self.house
                .trays
                .iter()
                .enumerate()
                .filter(move |(tray, _)| {
                    let deck = &design.trays[*tray];
                    deck.service && deck.role == role
                })
                .flat_map(|(tray, t)| {
                    t.slots
                        .iter()
                        .enumerate()
                        .map(move |(slot, p)| (PlantId { tray, slot }, p))
                })
        };
        let mut empty = slots(Role::Grow).filter(|(_, p)| p.is_none());
        let transplant = || {
            empty.clone().find_map(|(target, _)| {
                slots(Role::Nursery)
                    .find(|(from, p)| {
                        design.trays[from.tray].species == design.trays[target.tray].species
                            && allow(Work::Transplant {
                                source: *from,
                                target,
                            })
                            && p.as_ref().is_some_and(|p| p.emerged && p.transplantable())
                    })
                    .map(|(source, _)| Work::Transplant { source, target })
            })
        };
        let sow = || {
            (self.seed_stock > 0)
                .then(|| slots(Role::Nursery).find(|(id, p)| p.is_none() && allow(Work::Sow(*id))))
                .flatten()
                .map(|(id, _)| Work::Sow(id))
        };
        let clear_nursery = || {
            slots(Role::Nursery)
                .find(|(id, p)| {
                    allow(Work::Clear(*id))
                        && p.as_ref().is_some_and(|p| p.emerged && !p.transplantable())
                })
                .map(|(id, _)| Work::Clear(id))
        };
        if let Some(work) = match ticket {
            1 => transplant().or_else(clear_nursery),
            4 => sow().or_else(clear_nursery).or_else(transplant),
            _ => None,
        } {
            return Some(work);
        }
        if let Some((id, _)) = plants().find(|(id, p)| {
            allow(Work::Harvest(*id)) && matches!(p.stage(), Stage::Ripe | Stage::Spent)
        }) {
            return Some(Work::Harvest(id));
        }
        if let Some(work) = transplant() {
            return Some(work);
        }
        if self.seed_stock > 0 {
            if let Some(work) = clear_nursery() {
                return Some(work);
            }
            if let Some(work) = sow() {
                return Some(work);
            }
            if let Some((id, _)) = empty.find(|(id, _)| {
                allow(Work::Sow(*id))
                    && !slots(Role::Nursery).any(|(from, p)| {
                        design.trays[from.tray].species == design.trays[id.tray].species
                            && p.as_ref()
                                .is_some_and(|p| p.alive && (!p.emerged || p.transplantable()))
                    })
            }) {
                return Some(Work::Sow(id));
            }
        }
        pollination().or_else(scout)
    }

    pub fn eligible(&self, job: Work) -> bool {
        let plant = |id| self.house.plant(id);
        match job {
            Work::Sow(id) => self.seed_stock > 0 && plant(id).is_none(),
            Work::Transplant { source, target } => {
                plant(source).is_some_and(Plant::transplantable) && plant(target).is_none()
            }
            Work::Harvest(id) => {
                plant(id).is_some_and(|p| matches!(p.stage(), Stage::Ripe | Stage::Spent))
            }
            Work::Clear(id) => plant(id).is_some(),
            Work::Scout(id) => plant(id).is_some_and(|p| p.alive),
            Work::Pollinate(id) => plant(id).is_some_and(Plant::flowering),
            Work::Repair(fault) => self.spares > 0 && self.house.faults.contains(&fault),
            Work::Refill => {
                self.reserve_l > 0.0
                    && self.house.tanks[0].water_l < self.house.tanks[0].capacity_l * 0.9
            }
            Work::CleanTank => {
                self.reserve_l >= self.cleaning_cost() && self.house.tanks[0].biofilm > 0.0
            }
        }
    }

    pub fn service_station(fault: Fault) -> Option<&'static str> {
        match fault {
            Fault::Fans(0) | Fault::Hvac(0) | Fault::Co2Feed(0) | Fault::Leak(0) => Some("air"),
            Fault::Pump(0) | Fault::WaterLeak(0) => Some("loop"),
            _ => None,
        }
    }

    fn cleaning_cost(&self) -> f64 {
        let tank = &self.house.tanks[0];
        TANK_CLEANING_L + (tank.capacity_l * 0.9 - tank.water_l).max(0.0)
    }

    pub fn sites(&self, design: &Design, job: Work) -> (DVec3, Option<DVec3>) {
        let canopy = |id| {
            let height = self
                .house
                .plant(id)
                .map_or(0.0, |p| p.species.height_m * p.size());
            design.slot(id) + DVec3::Y * height * 0.68
        };
        let release = |bin| Some(design.station(bin) + DVec3::Y * BIN_RELEASE_M);
        let pinch = |pos| pos + DVec3::Y * 0.012;
        match job {
            Work::Sow(id) => (pinch(design.station("seed")), Some(pinch(design.slot(id)))),
            Work::Harvest(id) => (canopy(id), release("crate")),
            Work::Clear(id) => (canopy(id), release("waste")),
            Work::Transplant { source, target } => {
                (pinch(design.slot(source)), Some(pinch(design.slot(target))))
            }
            Work::Scout(id) | Work::Pollinate(id) => (canopy(id), None),
            Work::Repair(fault) => (
                pinch(design.station(Self::service_station(fault).expect("serviceable fault"))),
                None,
            ),
            Work::Refill | Work::CleanTank => (pinch(design.station("loop")), None),
        }
    }

    pub fn pick(&mut self, design: &Design, job: Work, tcp: DVec3) -> Result<Option<Cargo>> {
        let (target, drop) = self.sites(design, job);
        ensure!(
            tcp.distance(target) <= SERVICE_TOLERANCE,
            "{} out of reach",
            job.name()
        );
        let bad = |error| anyhow!("{}: {error}", job.name());
        let cargo = match job {
            Work::Sow(_) => {
                ensure!(self.seed_stock > 0, "seed hopper empty");
                self.seed_stock -= 1;
                Some(Cargo::Seed)
            }
            Work::Transplant { source, .. } => {
                let (p, _) = self.house.lift(source).map_err(bad)?;
                Some(Cargo::Plug(p))
            }
            Work::Harvest(id) => {
                let Event::Harvested(_, amount) = self.house.harvest(id).map_err(bad)? else {
                    unreachable!()
                };
                let stock = if amount.species.edible == gearbox_greenhouse::Edible::Grain {
                    &mut self.house.store.raw
                } else {
                    &mut self.house.store.produce
                };
                if let Some((_, held)) = stock
                    .iter_mut()
                    .find(|(s, _)| std::ptr::eq(*s, amount.species))
                {
                    *held = (*held - amount.fresh_kg).max(0.0);
                }
                stock.retain(|(_, held)| *held > 1e-9);
                Some(Cargo::Produce(amount))
            }
            Work::Clear(id) => {
                self.house.clear(id).map_err(bad)?;
                Some(Cargo::Waste)
            }
            Work::Pollinate(id) => {
                self.house.pollinate(id).map_err(bad)?;
                self.recent_pollination.insert(id, self.sol);
                None
            }
            Work::Scout(id) => {
                ensure!(self.house.plant(id).is_some(), "nothing to scout");
                self.recent_scout.insert(id, self.sol);
                None
            }
            Work::Repair(fault) => {
                ensure!(self.spares > 0, "no service spares");
                ensure!(
                    self.house.repair(fault).is_some(),
                    "fault is no longer active"
                );
                self.spares -= 1;
                None
            }
            Work::Refill => {
                let tank = &mut self.house.tanks[0];
                let liters = (tank.capacity_l * 0.90 - tank.water_l).clamp(0.0, self.reserve_l);
                ensure!(liters > 0.0, "no available refill");
                self.reserve_l -= liters;
                tank.water_l += liters;
                self.counts.watered_l += liters;
                None
            }
            Work::CleanTank => {
                let liters = self.cleaning_cost();
                ensure!(self.reserve_l >= liters, "insufficient cleaning reserve");
                self.reserve_l -= liters;
                self.house.tanks[0].clean();
                None
            }
        };
        if drop.is_none() {
            *self.counts.jobs.entry(job.name()).or_default() += 1;
        }
        Ok(cargo)
    }

    pub fn deliver(&mut self, design: &Design, job: Work, cargo: Cargo, tcp: DVec3) -> Result<()> {
        let (_, destination) = self.sites(design, job);
        ensure!(
            destination.is_some_and(|p| p.distance(tcp) <= SERVICE_TOLERANCE),
            "delivery out of reach"
        );
        match (job, cargo) {
            (Work::Sow(id), Cargo::Seed) => {
                let species = gearbox_greenhouse::species::by_name(&design.trays[id.tray].species)
                    .expect("validated crop");
                self.house
                    .sow(id, species)
                    .map_err(|e| anyhow!("sowing: {e}"))?;
            }
            (Work::Transplant { target, .. }, Cargo::Plug(plant)) => {
                self.house
                    .place(target, plant)
                    .map_err(|e| anyhow!("transplanting: {e}"))?;
            }
            (Work::Harvest(_), Cargo::Produce(crop)) => {
                self.house.store.add(crop.species, crop.fresh_kg);
                self.counts.delivered_kg += crop.fresh_kg;
            }
            (Work::Clear(_), Cargo::Waste) => {}
            _ => return Err(anyhow!("cargo does not match {}", job.name())),
        };
        *self.counts.jobs.entry(job.name()).or_default() += 1;
        Ok(())
    }
}
