use anyhow::{Context, Result, ensure};
use gearbox_greenhouse::Fault;

use super::control::Drive;
use super::design::{AccessTour, Design};
use super::farm::{Cargo, Farm, Work};
use super::rig::{Motion, PayloadBounds, TCP_M};

const CLOCK_RATIO: f64 = 360.0;
const FARM_STEP: f64 = 120.0;
const ACTION_DWELL: f64 = 0.26;

#[derive(Debug)]
enum Action {
    Pick(Work),
    Deliver(Work, Cargo),
    Access(AccessTour),
}

#[derive(Debug)]
pub struct Survey {
    pub route: AccessTour,
    pub pressure_kpa: f64,
}

#[derive(Debug)]
pub struct Mission {
    pub design: Design,
    pub farm: Farm,
    pub motion: Motion,
    pub drive: Drive,
    pub seconds: f64,
    pub last_action: String,
    action: Option<Action>,
    dwell: f64,
    farm_time: f64,
    pub practice_faults: bool,
    drill: u8,
    computer_drill: bool,
    auto_access: usize,
    requested_access: Option<AccessTour>,
    pub surveys: Vec<Survey>,
    pub rejected_routes: u64,
    pub last_route_rejection: Option<String>,
    excluded: Vec<(Work, f64)>,
    retry_after: f64,
    recover_routes: bool,
}

impl Mission {
    pub fn from_design(design: Design) -> Self {
        let farm = Farm::new(&design);
        let motion = Motion::new(&design);
        Self {
            design,
            farm,
            motion,
            drive: Drive::default(),
            seconds: 0.0,
            last_action: "Systems nominal".into(),
            action: None,
            dwell: 0.0,
            farm_time: 0.0,
            practice_faults: true,
            drill: 0,
            computer_drill: false,
            auto_access: 0,
            requested_access: None,
            surveys: Vec::new(),
            rejected_routes: 0,
            last_route_rejection: None,
            excluded: Vec::new(),
            retry_after: 0.0,
            recover_routes: false,
        }
    }

    pub fn enable_route_guards(&mut self) -> Result<()> {
        self.motion.enable_collision_gate()?;
        self.recover_routes = true;
        Ok(())
    }

    fn route_error(&mut self, work: Option<Work>, error: anyhow::Error) -> Result<()> {
        if !self.recover_routes && work.is_none() {
            return Err(error);
        }
        self.rejected_routes += 1;
        self.last_action = "Clearance hold; planning another route".into();
        self.last_route_rejection = Some(format!("{error:#}"));
        self.retry_after = self.seconds + 2.0;
        if let Some(work) = work {
            self.excluded.push((work, self.seconds + 23.0));
        }
        Ok(())
    }

    pub fn active(&self) -> Option<Work> {
        match self.action.as_ref() {
            Some(Action::Pick(w) | Action::Deliver(w, _)) => Some(*w),
            _ => None,
        }
    }

    pub fn access_active(&self) -> Option<AccessTour> {
        match self.action {
            Some(Action::Access(tour)) => Some(tour),
            _ => None,
        }
    }

    pub fn request_access(&mut self, access: AccessTour) {
        self.requested_access = Some(access);
    }

    pub fn cut_computer(&mut self) {
        let arm = self.motion.pose.controller;
        let head = self.drive.cut_leader(arm);
        self.last_action = format!(
            "Arm {} head {} lost power",
            arm + 1,
            if head == 0 { "A" } else { "B" }
        );
    }

    pub fn cargo(&self) -> Option<&Cargo> {
        match self.action.as_ref() {
            Some(Action::Deliver(_, cargo)) => Some(cargo),
            _ => None,
        }
    }

    fn drills(&mut self) {
        if !self.practice_faults {
            return;
        }
        let incident = match self.drill {
            0 if self.seconds >= 28.0 => Some(Fault::Pump(0)),
            1 if self.seconds >= 130.0 => Some(Fault::Fans(0)),
            2 if self.seconds >= 254.0 => Some(Fault::WaterLeak(0)),
            _ => None,
        };
        if let Some(fault) = incident {
            self.drill += 1;
            self.farm.house.raise(fault);
            self.last_action = format!("Training fault raised: {fault:?}");
        }
        if !self.computer_drill && self.seconds >= 81.0 {
            self.computer_drill = true;
            self.cut_computer();
        }
    }

    pub fn step(&mut self, dt: f64) -> Result<()> {
        ensure!(
            dt.is_finite() && dt > 0.0 && dt <= 0.3,
            "invalid motion tick"
        );
        self.seconds += dt;
        self.farm_time += CLOCK_RATIO * dt;
        if self.farm_time >= FARM_STEP {
            self.farm.advance(self.farm_time);
            self.farm_time = 0.0;
        }
        self.drills();
        if !self.drive.command_frame(dt) {
            return Ok(());
        }
        if self.motion.busy() {
            self.motion.tick(dt);
            return Ok(());
        }
        if self.action.is_some() && self.dwell < ACTION_DWELL {
            self.dwell += dt;
            return Ok(());
        }
        self.dwell = 0.0;
        let Some(action) = self.action.take() else {
            if self.seconds < self.retry_after {
                return Ok(());
            }
            self.excluded.retain(|(_, until)| *until > self.seconds);
            let work = self.farm.dispatch_available(&self.design, |job| {
                !self.excluded.iter().any(|(held, _)| *held == job)
            });
            let manual = self.requested_access.take();
            let survey_due = self.auto_access < AccessTour::ALL.len()
                && self.farm.sol >= 1.15 + self.auto_access as f64 * 1.72;
            if let Some(tour) = manual.or_else(|| {
                if survey_due && !matches!(work, Some(Work::Repair(_))) {
                    let tour = AccessTour::ALL[self.auto_access];
                    self.auto_access += 1;
                    Some(tour)
                } else {
                    None
                }
            }) {
                if let Err(error) = self
                    .motion
                    .tour(&self.design, tour)
                    .with_context(|| format!("entering {} survey route", tour.name()))
                {
                    return self.route_error(None, error);
                }
                self.action = Some(Action::Access(tour));
            } else if let Some(work) = work {
                let point = self.farm.sites(&self.design, work).0;
                if let Err(error) = self
                    .motion
                    .go(&self.design, point)
                    .with_context(|| format!("routing {}", work.name()))
                {
                    return self.route_error(Some(work), error);
                }
                self.action = Some(Action::Pick(work));
            }
            return Ok(());
        };
        let tcp = self.motion.pose.tcp();
        match action {
            Action::Pick(job) => {
                if !self.farm.eligible(job) {
                    self.last_action = format!("Replanned: {} no longer due", job.name());
                    return Ok(());
                }
                let (p, to) = self.farm.sites(&self.design, job);
                if tcp.distance(p) > 0.020 {
                    if let Err(error) = self
                        .motion
                        .go(&self.design, p)
                        .context("following a moving canopy")
                    {
                        return self.route_error(Some(job), error);
                    }
                    self.action = Some(Action::Pick(job));
                } else {
                    let payload = match job {
                        Work::Sow(_) => Some(PayloadBounds {
                            half_width: 0.035,
                            half_height: 0.021,
                            offset: TCP_M - 0.030,
                        }),
                        Work::Transplant { .. } => Some(PayloadBounds {
                            half_width: 0.100,
                            half_height: 0.088,
                            offset: TCP_M - 0.095,
                        }),
                        Work::Harvest(_) => Some(PayloadBounds {
                            half_width: 0.149,
                            half_height: 0.117,
                            offset: TCP_M - 0.125,
                        }),
                        Work::Clear(_) => Some(PayloadBounds {
                            half_width: 0.082,
                            half_height: 0.039,
                            offset: TCP_M - 0.045,
                        }),
                        _ => None,
                    };
                    if let Some(drop) = to
                        && let Err(error) = self
                            .motion
                            .go_loaded(&self.design, drop, payload)
                            .with_context(|| format!("delivering {}", job.name()))
                    {
                        return self.route_error(Some(job), error);
                    }
                    match self.farm.pick(&self.design, job, tcp) {
                        Ok(Some(cargo)) => {
                            ensure!(self.motion.busy(), "cargo has no planned destination");
                            self.action = Some(Action::Deliver(job, cargo));
                        }
                        Ok(None) => {
                            self.motion.cancel_pending();
                            self.last_action = format!("Completed {}", job.name());
                        }
                        Err(error) => {
                            self.motion.cancel_pending();
                            return Err(error);
                        }
                    }
                }
            }
            Action::Deliver(job, cargo) => {
                self.farm.deliver(&self.design, job, cargo, tcp)?;
                self.motion.pose.payload = None;
                self.last_action = format!("Completed {}", job.name());
            }
            Action::Access(route) => {
                let pressure_kpa = self.farm.house.rooms[0].air.pressure_kpa;
                self.surveys.push(Survey {
                    route,
                    pressure_kpa,
                });
                self.last_action = format!("{} survey: {:.1} kPa", route.name(), pressure_kpa);
            }
        }
        Ok(())
    }
}
