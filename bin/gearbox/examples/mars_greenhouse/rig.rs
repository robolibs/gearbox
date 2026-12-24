use std::collections::{BTreeMap, VecDeque};

use anyhow::{Result, ensure};
use glam::{DQuat, DVec3};

use super::design::{AccessTour, Design, GANTRY_RAILS, GRID_SWITCHES, WALL_RAILS};

#[path = "access.rs"]
mod access;
#[path = "collision.rs"]
mod collision;
#[path = "grid.rs"]
mod grid;
#[path = "kinematics.rs"]
mod kinematics;
use kinematics::{Geometry, Joints, Solver};

pub const LINK_M: f64 = 1.51;
pub const TCP_M: f64 = 0.181;
pub const TCP_LOCAL: DVec3 = DVec3::new(0.058, -TCP_M, 0.026);
const WRIST_M: f64 = 0.36;
const DOCK_DRIVE_M: f64 = 0.128;
const LINK_ROLL_M: f64 = 0.194;

fn segment_gap(p: DVec3, a: DVec3, q: DVec3, b: DVec3) -> f64 {
    let u = a - p;
    let v = b - q;
    let r = p - q;
    let uu = u.dot(u);
    let vv = v.dot(v);
    let uv = u.dot(v);
    let ur = u.dot(r);
    let vr = v.dot(r);
    if uu < 1e-14 {
        return p.distance(q + v * (vr / vv.max(1e-14)).clamp(0.0, 1.0));
    }
    if vv < 1e-14 {
        return q.distance(p + u * (-ur / uu).clamp(0.0, 1.0));
    }
    let den = uu * vv - uv * uv;
    let mut s = if den > 1e-10 {
        ((uv * vr - ur * vv) / den).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let tv = (uv * s + vr) / vv.max(1e-10);
    let t = tv.clamp(0.0, 1.0);
    if (t - tv).abs() > 1e-10 {
        s = ((uv * t - ur) / uu.max(1e-10)).clamp(0.0, 1.0);
    }
    (p + u * s).distance(q + v * t)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    SideA,
    SideB,
    Top,
}

impl Port {
    fn normal(self) -> DVec3 {
        match self {
            Self::SideA => -DVec3::X,
            Self::SideB => DVec3::X,
            Self::Top => DVec3::Y,
        }
    }

    pub fn position(self) -> DVec3 {
        match self {
            Self::Top => DVec3::new(0.0, 0.054, 0.0),
            Self::SideA => DVec3::new(-0.116, -0.076, 0.0),
            Self::SideB => DVec3::new(0.116, -0.076, 0.0),
        }
    }

    fn opposite(self) -> Self {
        match self {
            Self::SideA => Self::SideB,
            _ => Self::SideA,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub p: DVec3,
    pub q: DQuat,
}

impl Frame {
    fn along(p: DVec3, normal: DVec3) -> Self {
        Self {
            p,
            q: DQuat::from_rotation_arc(DVec3::Y, normal),
        }
    }
    fn sample(self, end: Self, t: f64) -> Self {
        Self {
            p: self.p.lerp(end.p, t),
            q: self.q.slerp(end.q, t),
        }
    }
    pub fn normal(self) -> DVec3 {
        self.q * DVec3::Y
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hold {
    Free,
    Rail(usize),
    Wall(usize),
    Step(usize),
    Rack,
    Tool(Port),
}

impl Hold {
    pub fn supports(self) -> bool {
        matches!(
            self,
            Self::Rail(_) | Self::Wall(_) | Self::Step(_) | Self::Rack
        )
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Head {
    pub frame: Frame,
    pub hold: Hold,
}

#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub arms: [[Head; 2]; 2],
    pub carriages: [f64; GANTRY_RAILS],
    pub wall_carriages: [f64; WALL_RAILS],
    pub roof_x: [f64; GANTRY_RAILS],
    pub roof_yaw: [f64; GANTRY_RAILS],
    pub wall_y: [f64; WALL_RAILS],
    pub wall_yaw: [f64; WALL_RAILS],
    pub switch_yaw: [f64; GRID_SWITCHES],
    clearance_y: [f64; 2],
    pub rack_x: f64,
    pub rack_y: f64,
    pub tool: Frame,
    pub controller: usize,
    pub phase: &'static str,
    pub payload: Option<PayloadBounds>,
    solution: [Joints; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct PayloadBounds {
    pub half_width: f64,
    pub half_height: f64,
    pub offset: f64,
}

fn port(tool: Frame, mount: Port) -> Frame {
    Frame {
        p: tool.p + tool.q * mount.position(),
        q: tool.q * DQuat::from_rotation_arc(DVec3::Y, mount.normal()),
    }
}

fn dock(design: &Design, rail: usize, z: f64) -> Head {
    Head {
        frame: Frame::along(DVec3::new(design.rails[rail], design.rail_y, z), -DVec3::Y),
        hold: Hold::Rail(rail),
    }
}

fn idle(anchor: Head) -> Head {
    Head {
        frame: Frame::along(anchor.frame.p + DVec3::new(0.0, -1.62, 0.93), DVec3::Y),
        hold: Hold::Free,
    }
}

impl Pose {
    pub fn home(design: &Design) -> Self {
        let a = dock(design, 2, 1.12);
        let b = dock(design, 3, -0.36);
        let tool = Frame {
            p: a.frame.p + DVec3::new(0.26, -1.63, 0.78),
            q: DQuat::IDENTITY,
        };
        let mut carriages = std::array::from_fn(|i| -3.2 + 0.57 * i as f64);
        carriages[2] = a.frame.p.z;
        carriages[3] = b.frame.p.z;
        Self {
            arms: [
                [
                    a,
                    Head {
                        frame: port(tool, Port::Top),
                        hold: Hold::Tool(Port::Top),
                    },
                ],
                [b, idle(b)],
            ],
            carriages,
            wall_carriages: [0.0; WALL_RAILS],
            roof_x: [0.0; GANTRY_RAILS],
            roof_yaw: [0.0; GANTRY_RAILS],
            wall_y: [0.0; WALL_RAILS],
            wall_yaw: [0.0; WALL_RAILS],
            switch_yaw: [0.0; GRID_SWITCHES],
            clearance_y: [0.0; 2],
            rack_x: design.rack.home_x,
            rack_y: design.rack.top,
            tool,
            controller: 0,
            phase: "Standing by",
            payload: None,
            solution: [Joints::default(); 2],
        }
    }

    pub fn tcp(self) -> DVec3 {
        self.tool.p + self.tool.q * TCP_LOCAL
    }

    pub fn anchor(self, arm: usize) -> (usize, usize) {
        self.arms[arm]
            .iter()
            .enumerate()
            .find_map(|(i, h)| {
                if let Hold::Rail(rail) = h.hold {
                    Some((i, rail))
                } else {
                    None
                }
            })
            .expect("arm has stable rail support")
    }

    pub fn support(self, arm: usize) -> Option<(usize, Head)> {
        self.arms[arm]
            .into_iter()
            .enumerate()
            .find(|(_, h)| h.hold.supports())
    }

    pub fn support_name(self, design: &Design, arm: usize) -> String {
        self.arms[arm]
            .iter()
            .filter_map(|h| match h.hold {
                Hold::Rail(i) => Some(format!("G{}", i + 1)),
                Hold::Wall(i) => Some(design.wall_rails[i].id.replace('_', " ")),
                Hold::Step(i) => Some(design.fixed_steps[i].id.replace('_', " ")),
                Hold::Rack => Some("Rack lift".into()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("+")
    }

    pub fn wall_contact(self) -> Option<(usize, Head)> {
        self.arms.iter().enumerate().find_map(|(i, arm)| {
            arm.iter()
                .copied()
                .find(|h| matches!(h.hold, Hold::Wall(_) | Hold::Step(_)))
                .map(|h| (i, h))
        })
    }

    pub fn rack_contact(self) -> Option<(usize, Head)> {
        self.arms.iter().enumerate().find_map(|(i, arm)| {
            arm.iter()
                .copied()
                .find(|h| h.hold == Hold::Rack)
                .map(|h| (i, h))
        })
    }

    fn halt_grip(&mut self, arm: usize, i: usize, hold: Hold) {
        self.arms[arm][i].hold = hold;
        if let Hold::Tool(p) = hold {
            self.arms[arm][i].frame = port(self.tool, p)
        }
    }

    fn align_tool(&mut self) {
        for arm in &mut self.arms {
            for h in arm {
                if let Hold::Tool(mount) = h.hold {
                    h.frame = port(self.tool, mount);
                }
            }
        }
    }

    fn guide(&self, arm: usize) -> [DVec3; 3] {
        let [a, b] = self.arms[arm].map(|h| h.frame.p + h.frame.normal() * WRIST_M);
        let d = b - a;
        let dir = d.normalize_or_zero();
        let centre = |i: usize| (self.arms[i][0].frame.p.x + self.arms[i][1].frame.p.x) * 0.5;
        let x = centre(arm);
        let peer = centre(1 - arm);
        let inward = (x.abs() / 6.25).clamp(0.0, 1.0).powi(5);
        let edge_steer = ((x.abs() - 4.65) / 1.65).clamp(0.0, 1.0) * -x.signum();
        let vertically = if self.phase == "Standing by" {
            -1.43
        } else {
            -0.62
        };
        let standard = DVec3::new(
            ((x - peer) * 2.1).tanh() * 0.72 * (1.0 - inward) + edge_steer * 1.04,
            vertically + 0.13 * inward,
            1.17 + 0.13 * inward,
        );
        let side_bias = |p: DVec3| {
            DVec3::new(
                -p.x.signum() * ((p.x.abs() - 6.46) / 0.38).clamp(0.0, 1.0),
                0.0,
                -p.z.signum() * ((p.z.abs() - 6.47) / 0.41).clamp(0.0, 1.0),
            )
        };
        let side_wall = side_bias(self.arms[arm][0].frame.p) + side_bias(self.arms[arm][1].frame.p);
        let strength = side_wall.length().clamp(0.0, 1.0);
        let wall_bend = side_wall.normalize_or_zero() * 0.55 + DVec3::Y * 1.36;
        let bend = if self.arms[arm].iter().any(|h| h.hold == Hold::Rack) {
            DVec3::new(0.12, 1.38, -0.10)
        } else {
            standard.lerp(wall_bend, strength)
        };
        let side = (bend - dir * bend.dot(dir)).normalize_or(DVec3::Z);
        [
            a,
            (a + b) * 0.5
                + side
                    * (LINK_M * LINK_M - d.length_squared() * 0.25)
                        .max(0.0)
                        .sqrt(),
            b,
        ]
    }

    fn geometry(&self, arm: usize) -> Geometry {
        let angles = self.solution[arm];
        Geometry::new(self.arms[arm][angles.base].frame, angles)
    }

    pub fn joints(&self, arm: usize) -> [DVec3; 3] {
        self.geometry(arm).joints.map(|f| f.p)
    }

    pub fn head_frame(&self, arm: usize, side: usize) -> Frame {
        self.geometry(arm).heads[side]
    }

    pub fn link_frame(&self, arm: usize, link: usize) -> Frame {
        self.geometry(arm).links[link]
    }

    pub fn drive_frame(&self, arm: usize, joint: usize) -> Frame {
        self.geometry(arm).joints[joint]
    }

    pub fn neck_frame(&self, arm: usize, side: usize) -> Frame {
        self.geometry(arm).necks[side]
    }

    pub fn pitch_frame(&self, arm: usize, side: usize) -> Frame {
        self.geometry(arm).pitch[side]
    }

    fn solve(
        &mut self,
        solver: &Solver,
        cabin: &collision::Cabin,
        bases: [usize; 2],
        previous: [Joints; 2],
        strict: bool,
    ) -> Result<()> {
        if strict && let Some(hit) = cabin.clear_tool(self) {
            anyhow::bail!(
                "{} would touch {} ({:+.3} m) during {}",
                hit.moving,
                hit.other,
                hit.gap,
                self.phase
            );
        }
        self.solution = std::array::from_fn(|i| Joints {
            base: bases[i],
            q: previous[i].from_base(bases[i]),
        });
        if (0..2).all(|i| {
            let other = 1 - bases[i];
            let actual = self.head_frame(i, other);
            let wanted = self.arms[i][other].frame;
            actual.p.distance(wanted.p) < 0.000018 && actual.q.dot(wanted.q).abs() > 0.999999999
        }) && (0..2).all(|i| {
            self.clearance_y[i] == 0.0
                || self
                    .joints(i)
                    .iter()
                    .all(|p| p.y + 1e-8 >= self.clearance_y[i])
        }) && (strict || self.link_separation() > 0.38)
            && (!strict
                || (cabin.clear_arm(self, 0).is_none()
                    && cabin.clear_arm(self, 1).is_none()
                    && cabin.hand_hit(self, 0).is_none()
                    && cabin.hand_hit(self, 1).is_none()
                    && cabin.peer_hit(self).is_none()))
        {
            return Ok(());
        }
        match self.solve_candidates(solver, cabin, bases, previous, strict, false) {
            Err(_) => self.solve_candidates(solver, cabin, bases, previous, strict, true),
            result => result,
        }
    }

    fn solve_candidates(
        &mut self,
        solver: &Solver,
        cabin: &collision::Cabin,
        bases: [usize; 2],
        previous: [Joints; 2],
        strict: bool,
        dense: bool,
    ) -> Result<()> {
        let mut options = [Vec::new(), Vec::new()];
        for i in 0..2 {
            let base = bases[i];
            let frames = self.arms[i].map(|h| h.frame);
            let old = previous[i].from_base(base);
            let [a, elbow, b] = self.guide(i);
            let center = (a + b) * 0.5;
            let axis = (b - a).normalize_or(DVec3::Y);
            let seed = |angle| {
                let aim = center + DQuat::from_axis_angle(axis, angle) * (elbow - center);
                kinematics::elbow_seeds(frames[base], frames[1 - base], aim, old)
            };
            let hint = kinematics::forward(frames[base], old).0[3].p - center;
            let prior = (hint - axis * hint.dot(axis))
                .normalize_or((elbow - center).normalize_or(DVec3::X));
            let polish = |angle| {
                let aim = center
                    + DQuat::from_axis_angle(axis, angle) * prior * (elbow - center).length();
                kinematics::elbow_seeds(frames[base], frames[1 - base], aim, old)[0]
            };
            let mut seeds = vec![
                old,
                polish(0.0),
                polish(-0.09),
                polish(0.09),
                seed(0.0)[0],
                seed(-0.54)[0],
                seed(0.54)[0],
            ];
            if dense {
                seeds.extend(
                    [
                        0.0,
                        -0.54,
                        0.54,
                        -1.05,
                        1.05,
                        -1.58,
                        1.58,
                        -2.1,
                        2.1,
                        -2.62,
                        2.62,
                        std::f64::consts::PI,
                    ]
                    .into_iter()
                    .flat_map(seed),
                );
            }
            let mut collision = None;
            let fitted = solver.solve(frames[base], frames[1 - base], &seeds)?;
            let fits = fitted.len();
            options[i] = fitted
                .into_iter()
                .filter(|q| {
                    self.solution[i] = Joints { base, q: *q };
                    if strict
                        && let Some(hit) =
                            cabin.clear_arm(self, i).or_else(|| cabin.hand_hit(self, i))
                    {
                        collision = Some(hit);
                        return false;
                    }
                    if strict
                        && previous[i].q.iter().any(|q| q.abs() > 0.001)
                        && q.iter().zip(old).any(|(q, p)| (q - p).abs() > 0.48)
                    {
                        return false;
                    }
                    true
                })
                .collect();
            if options[i].is_empty()
                && let Some(hit) = collision
            {
                anyhow::bail!(
                    "arm {}: {} would touch {} ({:+.3} m) during {}",
                    i + 1,
                    hit.moving,
                    hit.other,
                    hit.gap,
                    self.phase
                );
            }
            ensure!(
                !options[i].is_empty(),
                "arm {}: no continuous Molla posture ({fits} pose fits) during {}",
                i + 1,
                self.phase
            );
        }
        let mut best = None;
        let mut rejected_pair = None;
        let guide = [self.guide(0)[1], self.guide(1)[1]];
        for a in &options[0] {
            for b in &options[1] {
                self.solution = [
                    Joints {
                        base: bases[0],
                        q: *a,
                    },
                    Joints {
                        base: bases[1],
                        q: *b,
                    },
                ];
                let gap = self.link_separation();
                if !strict && gap <= 0.38 {
                    continue;
                }
                if strict && let Some(hit) = cabin.peer_hit(self) {
                    rejected_pair = Some(hit);
                    continue;
                }
                if (0..2).any(|i| {
                    self.joints(i)
                        .iter()
                        .any(|p| p.y < 0.62_f64.max(self.clearance_y[i]))
                }) {
                    continue;
                }
                let cost: f64 = self
                    .solution
                    .iter()
                    .enumerate()
                    .map(|(i, actual)| {
                        actual
                            .q
                            .iter()
                            .zip(previous[i].from_base(bases[i]))
                            .map(|(q, p)| (q - p).powi(2))
                            .sum::<f64>()
                    })
                    .sum();
                let cost = cost
                    + (0..2)
                        .map(|i| guide[i].distance_squared(self.joints(i)[1]))
                        .sum::<f64>()
                        * if strict { 0.17 } else { 0.035 };
                if best.is_none_or(|(score, _)| cost < score) {
                    best = Some((cost, self.solution));
                }
            }
        }
        self.solution = match (best, rejected_pair) {
            (Some((_, pose)), _) => pose,
            (None, Some(hit)) => anyhow::bail!(
                "{} would touch {} ({:+.3} m) during {}",
                hit.moving,
                hit.other,
                hit.gap,
                self.phase
            ),
            (None, None) => anyhow::bail!("no separated IK posture during {}", self.phase),
        };
        Ok(())
    }

    pub fn inspect(&self, design: &Design) -> Result<()> {
        self.inspect_switches(design)?;
        let mut supports = Vec::new();
        let mut tool_ports = Vec::new();
        for i in 0..2 {
            for side in 0..2 {
                let head = self.arms[i][side];
                if head.hold != Hold::Free {
                    kinematics::check_tip(self.head_frame(i, side), head.frame).map_err(|e| {
                        anyhow::anyhow!(
                            "arm {} head {} {:?} during {}: {e}",
                            i + 1,
                            side + 1,
                            head.hold,
                            self.phase
                        )
                    })?;
                }
            }
            ensure!(
                self.arms[i].iter().any(|h| h.hold.supports()),
                "arm {} unsupported during {}",
                i,
                self.phase
            );
            let [a, e, b] = self.joints(i);
            ensure!(
                (a.distance(e) - LINK_M).abs() < 2e-6 && (b.distance(e) - LINK_M).abs() < 2e-6,
                "arm {} outside reach during {} ({:.2} m between shoulders)",
                i,
                self.phase,
                a.distance(b)
            );
            let wall = self.arms[i]
                .iter()
                .any(|h| matches!(h.hold, Hold::Wall(_) | Hold::Step(_) | Hold::Rack));
            if wall {
                ensure!(
                    !self.arms[i].iter().any(|h| matches!(h.hold, Hold::Tool(_))),
                    "access arm must be unloaded"
                );
                ensure!(
                    [a, e, b].iter().all(|p| p.y > 0.56),
                    "wall access link touches the deck during {} ({:.2}, {:.2}, {:.2} m)",
                    self.phase,
                    a.y,
                    e.y,
                    b.y
                );
            }
            for h in self.arms[i] {
                if h.hold.supports() {
                    ensure!(!supports.contains(&h.hold), "two heads occupy one support");
                    supports.push(h.hold);
                }
                if let Hold::Rail(lane) = h.hold {
                    ensure!(
                        h.frame.p.z.abs() <= design.rail_limit + 1e-8
                            && self.roof_mount(design, lane).distance(h.frame.p) < 1e-7,
                        "latched head off the carriage"
                    );
                }
                if let Hold::Wall(index) = h.hold {
                    let rail = &design.wall_rails[index];
                    let along = self.wall_carriages[index];
                    ensure!(
                        along.abs() <= rail.travel + 1e-8
                            && self.wall_mount(design, index).distance(h.frame.p) < 1e-7
                            && DVec3::from_array(rail.normal).distance(h.frame.normal()) < 1e-7,
                        "latched head off the wall carriage"
                    );
                }
                if let Hold::Step(index) = h.hold {
                    let rung = &design.fixed_steps[index];
                    ensure!(
                        DVec3::from_array(rung.p).distance(h.frame.p) < 1e-7
                            && DVec3::from_array(rung.normal).distance(h.frame.normal()) < 1e-7,
                        "latched head off the fixed step"
                    );
                }
                if h.hold == Hold::Rack {
                    let r = &design.rack;
                    ensure!(
                        (r.xmin..=r.xmax).contains(&self.rack_x)
                            && (r.level(0) - 1e-8..=r.top + 1e-8).contains(&self.rack_y)
                            && r.dock(self.rack_x, self.rack_y).distance(h.frame.p) < 1e-7
                            && DVec3::Z.distance(h.frame.normal()) < 1e-7,
                        "latched head off the rack lift"
                    );
                }
                if let Hold::Tool(mount) = h.hold {
                    ensure!(
                        !tool_ports.contains(&mount),
                        "two hands occupying the same tool face"
                    );
                    ensure!(
                        h.frame.p.distance(port(self.tool, mount).p) < 1e-7,
                        "tool separated from a latched hand"
                    );
                    tool_ports.push(mount);
                }
            }
        }
        ensure!(
            self.arms[self.controller]
                .iter()
                .any(|h| matches!(h.hold, Hold::Tool(_))),
            "unowned hand"
        );
        Ok(())
    }

    pub fn link_separation(&self) -> f64 {
        let a = self.joints(0);
        let b = self.joints(1);
        (0..2)
            .flat_map(|i| (0..2).map(move |j| segment_gap(a[i], a[i + 1], b[j], b[j + 1])))
            .fold(f64::INFINITY, f64::min)
    }
}

#[derive(Debug)]
struct Segment {
    start: Pose,
    end: Pose,
    duration: f64,
    mirror: Option<usize>,
    knots: Vec<[Joints; 2]>,
    playback: Vec<f64>,
}

impl Segment {
    fn intent(&self, t: f64) -> Pose {
        if t >= self.duration {
            return self.end;
        }
        let p = (t / self.duration).clamp(0.0, 1.0);
        let u = p * p * (3.0 - 2.0 * p);
        let mut pose = self.start;
        pose.phase = self.end.phase;
        if pose
            .arms
            .iter()
            .all(|arm| arm.iter().any(|head| matches!(head.hold, Hold::Tool(_))))
        {
            pose.phase = "Both heads latched; donor controls";
        }
        pose.tool = pose.tool.sample(self.end.tool, u);
        for i in 0..GANTRY_RAILS {
            pose.carriages[i] += (self.end.carriages[i] - pose.carriages[i]) * u;
            pose.roof_x[i] += (self.end.roof_x[i] - pose.roof_x[i]) * u;
            pose.roof_yaw[i] += (self.end.roof_yaw[i] - pose.roof_yaw[i]) * u;
        }
        for i in 0..WALL_RAILS {
            pose.wall_carriages[i] += (self.end.wall_carriages[i] - pose.wall_carriages[i]) * u;
            pose.wall_y[i] += (self.end.wall_y[i] - pose.wall_y[i]) * u;
            pose.wall_yaw[i] += (self.end.wall_yaw[i] - pose.wall_yaw[i]) * u;
        }
        if self.start.switch_yaw != self.end.switch_yaw {
            for i in 0..GRID_SWITCHES {
                pose.switch_yaw[i] += (self.end.switch_yaw[i] - pose.switch_yaw[i]) * u;
            }
        }
        pose.rack_x += (self.end.rack_x - pose.rack_x) * u;
        pose.rack_y += (self.end.rack_y - pose.rack_y) * u;
        for a in 0..2 {
            pose.clearance_y[a] += (self.end.clearance_y[a] - pose.clearance_y[a]) * u;
            for i in 0..2 {
                pose.arms[a][i].frame = pose.arms[a][i].frame.sample(self.end.arms[a][i].frame, u);
            }
        }
        pose.align_tool();
        pose
    }

    fn sample(&self, t: f64) -> Pose {
        let mut pose = self.intent(t);
        let frame = (t / self.duration).clamp(0.0, 1.0) * (self.knots.len() - 1) as f64;
        let index = (frame.floor() as usize).min(self.knots.len() - 2);
        let weight = frame - index as f64;
        pose.solution =
            std::array::from_fn(|i| self.knots[index][i].blend(self.knots[index + 1][i], weight));
        let control = pose.controller;
        if pose.arms[1 - control]
            .iter()
            .all(|head| !matches!(head.hold, Hold::Tool(_)))
        {
            for side in 0..2 {
                if let Hold::Tool(mount) = pose.arms[control][side].hold {
                    let actual = pose.head_frame(control, side);
                    let orientation =
                        actual.q * DQuat::from_rotation_arc(DVec3::Y, mount.normal()).conjugate();
                    pose.tool = Frame {
                        p: actual.p - orientation * mount.position(),
                        q: orientation,
                    };
                    pose.align_tool();
                    break;
                }
            }
        }
        pose
    }

    fn playback_duration(&self) -> f64 {
        self.playback.last().copied().unwrap_or(self.duration)
    }

    fn at_playback(&self, t: f64) -> Pose {
        if self.playback.is_empty() || t >= self.playback_duration() {
            return self.sample(if self.playback.is_empty() {
                t
            } else {
                self.duration
            });
        }
        let upper = self
            .playback
            .partition_point(|&next| next <= t)
            .clamp(1, self.playback.len() - 1);
        let lo = self.playback[upper - 1];
        let hi = self.playback[upper];
        let fraction =
            ((upper - 1) as f64 + (t - lo) / (hi - lo)) / (self.playback.len() - 1) as f64;
        self.sample(fraction * self.duration)
    }

    fn cap_joint_rates(&mut self) {
        let mut elapsed = 0.0;
        let base_dt = self.duration / (self.knots.len() - 1) as f64;
        self.playback.push(0.0);
        for pair in self.knots.windows(2) {
            let largest = (0..2)
                .flat_map(|i| pair[0][i].q.iter().zip(pair[1][i].q))
                .map(|(a, b)| (b - a).abs())
                .fold(0.0_f64, f64::max);
            elapsed += base_dt.max(largest / 1.85);
            self.playback.push(elapsed);
        }
    }
}

#[derive(Debug)]
pub struct Motion {
    pub pose: Pose,
    elapsed: f64,
    pub handoffs: u64,
    pub rail_changes: u64,
    pub wall_transfers: u64,
    pub step_transfers: u64,
    pub min_gap: (f64, &'static str),
    segments: VecDeque<Segment>,
    ik: Solver,
    cabin: collision::Cabin,
    guarded: bool,
    pub intersections: BTreeMap<(&'static str, String, &'static str), f64>,
}

impl Motion {
    pub fn new(design: &Design) -> Self {
        let ik = Solver::new().expect("Ares Molla articulation");
        let cabin = collision::Cabin::from_design(design);
        let guarded = std::env::var_os("ARES_TEST_COLLISION_GATE").is_some();
        let mut pose = Pose::home(design);
        pose.solve(&ik, &cabin, [0, 0], pose.solution, guarded)
            .expect("Ares parked posture");
        Self {
            pose,
            elapsed: 0.0,
            handoffs: 0,
            rail_changes: 0,
            wall_transfers: 0,
            step_transfers: 0,
            min_gap: (f64::INFINITY, "Standing by"),
            segments: VecDeque::new(),
            ik,
            cabin,
            guarded,
            intersections: BTreeMap::new(),
        }
    }

    pub fn busy(&self) -> bool {
        !self.segments.is_empty()
    }

    pub fn enable_collision_gate(&mut self) -> Result<()> {
        let bases = self.pose.solution.map(|j| j.base);
        let previous = if self.pose.phase == "Standing by" {
            std::array::from_fn(|i| Joints {
                base: bases[i],
                q: [0.0; 7],
            })
        } else {
            self.pose.solution
        };
        self.pose
            .solve(&self.ik, &self.cabin, bases, previous, true)?;
        self.guarded = true;
        Ok(())
    }

    pub fn cancel_pending(&mut self) {
        debug_assert_eq!(self.elapsed, 0.0);
        self.segments.clear();
    }

    pub fn tick(&mut self, mut dt: f64) {
        while let Some(segment) = self.segments.front() {
            let duration = segment.playback_duration();
            let take = dt.min(duration - self.elapsed);
            self.elapsed += take;
            if self.elapsed + 1e-10 < duration {
                self.pose = segment.at_playback(self.elapsed);
                break;
            }
            self.pose = segment.at_playback(duration);
            self.elapsed = 0.0;
            if segment.end.controller != segment.start.controller {
                self.handoffs += 1
            }
            let count = |p: Pose, i| {
                p.arms[i as usize]
                    .iter()
                    .filter(|h| h.hold.supports())
                    .count()
            };
            for i in 0..2 {
                if count(segment.start, i) == 2 && count(segment.end, i) == 1 {
                    self.rail_changes += 1;
                    let old = segment.start.arms[i as usize];
                    if old.iter().any(|h| matches!(h.hold, Hold::Step(_))) {
                        self.step_transfers += 1;
                    } else if old.iter().any(|h| matches!(h.hold, Hold::Wall(_))) {
                        self.wall_transfers += 1;
                    }
                }
            }
            self.segments.pop_front();
            dt -= take;
            if dt <= 1e-10 {
                break;
            }
        }
    }

    pub fn go(&mut self, design: &Design, target: DVec3) -> Result<()> {
        self.go_loaded(design, target, None)
    }

    pub fn go_loaded(
        &mut self,
        design: &Design,
        target: DVec3,
        payload: Option<PayloadBounds>,
    ) -> Result<()> {
        self.plan(design, |b| {
            b.at.payload = payload;
            b.service(target)
        })
    }

    pub fn tour(&mut self, design: &Design, tour: AccessTour) -> Result<()> {
        self.plan(design, |b| b.access_tour(tour))
    }

    fn plan(
        &mut self,
        design: &Design,
        make: impl Fn(&mut Builder<'_>) -> Result<()>,
    ) -> Result<()> {
        ensure!(!self.busy(), "arm motion is already in progress");
        let strict = self.guarded;
        let mut errors = Vec::new();
        for variant in 0..6 {
            match self.plan_variant(design, &make, variant, strict) {
                Ok(()) => return Ok(()),
                Err(e) => errors.push(format!("{e:#}")),
            }
        }
        errors.dedup();
        anyhow::bail!("{}", errors.join(" | "));
    }

    fn plan_variant(
        &mut self,
        design: &Design,
        make: impl Fn(&mut Builder<'_>) -> Result<()>,
        variant: usize,
        strict: bool,
    ) -> Result<()> {
        let mut b = Builder {
            design,
            at: self.pose,
            segments: VecDeque::new(),
            variant,
        };
        make(&mut b)?;
        let mut planned_gap = self.min_gap;
        let mut previous = self.pose.solution;
        for index in 0..b.segments.len() {
            let mirror = b.segments[index].mirror.map(|forward| {
                debug_assert!(forward < index);
                b.segments[forward].knots.clone()
            });
            let segment = &mut b.segments[index];
            let bases = std::array::from_fn(|i| segment.start.support(i).unwrap().0);
            let steps = ((segment.duration * 56.0).ceil() as usize).max(16);
            for i in 0..=steps {
                let mut pose = segment.intent(segment.duration * i as f64 / steps as f64);
                if let Some(ref knots) = mirror {
                    debug_assert_eq!(knots.len(), steps + 1);
                    pose.solution = std::array::from_fn(|arm| Joints {
                        base: bases[arm],
                        q: knots[steps - i][arm].from_base(bases[arm]),
                    });
                    if i == 0 {
                        ensure!(
                            (0..2).all(|arm| pose.solution[arm]
                                .q
                                .into_iter()
                                .zip(previous[arm].from_base(bases[arm]))
                                .all(|(a, b)| (a - b).abs() < 1e-4)),
                            "return path does not start at the held joint configuration"
                        );
                    }
                } else if i == 0 {
                    pose.solution = std::array::from_fn(|i| Joints {
                        base: bases[i],
                        q: previous[i].from_base(bases[i]),
                    });
                } else {
                    pose.solve(&self.ik, &self.cabin, bases, previous, strict)
                        .map_err(|error| {
                            anyhow::anyhow!("{} at knot {i}/{steps}: {error:#}", segment.end.phase)
                        })?;
                }
                pose.inspect(design).map_err(|error| {
                    anyhow::anyhow!("{} at knot {i}/{steps}: {error:#}", segment.end.phase)
                })?;
                let gap = pose.link_separation();
                ensure!(
                    strict || gap > 0.38,
                    "link clearance {:.3} m during {}",
                    gap,
                    pose.phase
                );
                if gap < planned_gap.0 {
                    planned_gap = (gap, pose.phase)
                }
                previous = pose.solution;
                segment.knots.push(previous);
            }
            if strict {
                for i in 0..steps * 2 {
                    let pose = segment.sample(segment.duration * i as f64 / (steps * 2) as f64);
                    pose.inspect(design)?;
                    if let Some(hit) = self
                        .cabin
                        .clear_tool(&pose)
                        .or_else(|| self.cabin.clear_arm(&pose, 0))
                        .or_else(|| self.cabin.clear_arm(&pose, 1))
                        .or_else(|| self.cabin.hand_hit(&pose, 0))
                        .or_else(|| self.cabin.hand_hit(&pose, 1))
                        .or_else(|| self.cabin.peer_hit(&pose))
                    {
                        anyhow::bail!(
                            "sweep during {}: {} would touch {} ({:+.3} m)",
                            pose.phase,
                            hit.moving,
                            hit.other,
                            hit.gap
                        );
                    }
                }
                segment.cap_joint_rates();
            }
            if std::env::var_os("ARES_TRACE_GEOMETRY").is_some() {
                for i in 0..=steps * 2 {
                    let pose = segment.sample(segment.duration * i as f64 / (steps * 2) as f64);
                    for hit in self.cabin.contacts(&pose) {
                        let key = (hit.moving, hit.other, pose.phase);
                        let gap = self.intersections.entry(key).or_insert(hit.gap);
                        *gap = gap.min(hit.gap);
                    }
                }
            }
        }
        self.segments = b.segments;
        self.min_gap = planned_gap;
        Ok(())
    }
}

struct Builder<'a> {
    design: &'a Design,
    at: Pose,
    segments: VecDeque<Segment>,
    variant: usize,
}

impl Builder<'_> {
    fn hand_travel_drop(&self) -> f64 {
        [1.32, 1.57, 1.68, 1.64, 1.81, 1.91][self.variant]
    }

    fn move_to(&mut self, mut end: Pose, s: f64, phase: &'static str) {
        end.phase = phase;
        self.segments.push_back(Segment {
            start: self.at,
            end,
            duration: s,
            mirror: None,
            knots: Vec::new(),
            playback: Vec::new(),
        });
        self.at = end;
    }

    fn lift(&mut self) {
        let n = self.at.controller;
        let (i, rail) = self.at.anchor(n);
        let mut out = self.at;
        let drop = self.hand_travel_drop();
        let stagger = [0.49, 0.66, 0.81, 1.09, 1.22, 1.38][self.variant];
        if (out.tool.p.z - out.arms[n][i].frame.p.z).abs() < stagger - 0.07 {
            let sign = (self.at.arms[n][i].frame.p.z - out.tool.p.z).signum();
            let a = out.tool.p.z + sign * stagger;
            let b = out.tool.p.z - sign * stagger;
            let z = if a.abs() <= self.design.rail_limit {
                a
            } else {
                b
            };
            out.arms[n][i].frame.p.z = z;
            out.carriages[rail] = z;
            if self.variant >= 3 {
                self.move_to(out, 0.39, "Staggering the carriage before lifting the hand");
            }
        }
        out.tool.p.y = out.arms[n][i].frame.p.y - drop;
        out.align_tool();
        self.move_to(out, 0.72, "Retracting above the growing racks");
    }

    fn slide(&mut self, z: [f64; 2]) {
        if matches!(self.variant, 1 | 2) {
            let first = if self.variant == 1 {
                self.at.controller
            } else {
                1 - self.at.controller
            };
            let mut first_stop =
                std::array::from_fn(|i| self.at.arms[i][self.at.anchor(i).0].frame.p.z);
            first_stop[first] = z[first];
            self.slide_pair(first_stop);
        }
        self.slide_pair(z);
    }

    fn slide_pair(&mut self, z: [f64; 2]) {
        let mut out = self.at;
        let mut span = 0.0_f64;
        for (i, key) in z.into_iter().enumerate() {
            let (a, rail) = self.at.anchor(i);
            let delta = key.clamp(-self.design.rail_limit, self.design.rail_limit)
                - self.at.arms[i][a].frame.p.z;
            span = span.max(delta.abs());
            for h in &mut out.arms[i] {
                h.frame.p.z += delta
            }
            out.carriages[rail] = out.arms[i][a].frame.p.z;
            if out.controller == i {
                out.tool.p.z += delta
            }
        }
        out.align_tool();
        if span > 1e-6 {
            self.move_to(
                out,
                span / 1.65 + 0.2,
                "Carriages translating on their rails",
            )
        }
    }

    fn exchange(&mut self, receiver: usize, work_mount: bool) {
        let donor = self.at.controller;
        let (a, ra) = self.at.anchor(donor);
        let (b, rb) = self.at.anchor(receiver);
        let side = (self.design.rails[rb] - self.design.rails[ra]).signum();
        let Hold::Tool(original) = self.at.arms[donor][1 - a].hold else {
            unreachable!()
        };
        let receiving = if work_mount {
            Port::Top
        } else {
            original.opposite()
        };
        assert!(original != receiving);
        let sign = if original == Port::Top {
            receiving.normal().x * side
        } else {
            -original.normal().x * side
        };
        let yaw = if sign >= 0.0 {
            0.0
        } else {
            std::f64::consts::PI
        };
        let z = 0.0;
        let sign = (self.at.tool.p.z - self.at.arms[donor][a].frame.p.z).signum();
        let staggered = self.variant >= 3;
        if staggered {
            let mut offsets = [z, z];
            offsets[donor] -= sign * 0.76;
            offsets[receiver] += sign * 0.77;
            self.slide(offsets);
        } else {
            self.slide([z, z]);
        }
        let approach_offset = sign
            * match self.variant {
                3 => 0.12,
                4 => 0.19,
                5 => 0.23,
                _ => 0.58,
            };
        let mut align = self.at;
        align.tool = Frame {
            p: DVec3::new(
                (self.design.rails[ra] + self.design.rails[rb]) * 0.5,
                self.design.rail_y - if self.variant == 0 { 1.35 } else { 1.47 },
                z + approach_offset,
            ),
            q: DQuat::from_rotation_y(yaw),
        };
        align.align_tool();
        self.move_to(align, 0.86, "Aligning the wrist captures");
        let mut receive = align;
        let socket = port(align.tool, receiving);
        let mut stage = align;
        let away = DVec3::Z * sign * if staggered { 0.51 } else { -0.72 };
        stage.arms[receiver][1 - b].frame.p = if receiving == Port::Top {
            socket.p + socket.normal() * 0.23 + DVec3::X * side * 0.24 + away
        } else {
            socket.p + socket.normal() * 0.50 - DVec3::Y * 0.07 + away
        };
        self.move_to(stage, 0.54, "Receiver stages clear of the transfer socket");
        stage.arms[receiver][1 - b].frame.q = socket.q;
        self.move_to(stage, 0.54, "Receiver aligns the keyed wrist");
        receive.arms[receiver][1 - b].frame = Frame {
            p: socket.p + socket.normal() * 0.16,
            q: socket.q,
        };
        self.move_to(receive, 0.63, "Receiving head approaches");
        receive.halt_grip(receiver, 1 - b, Hold::Tool(receiving));
        self.move_to(receive, 0.34, "Both heads latched; donor controls");
        let mut release = receive;
        release.halt_grip(donor, 1 - a, Hold::Free);
        release.controller = receiver;
        self.move_to(release, 0.34, "Receiver takes control; donor releases");
        let leaving = release.arms[donor][1 - a].frame;
        if original != Port::Top {
            release.arms[donor][1 - a].frame.p += leaving.normal() * 0.15;
            self.move_to(release, 0.30, "Donor backs out along the released socket");
        }
        release.arms[donor][1 - a] = idle(release.arms[donor][a]);
        self.move_to(release, 0.51, "Empty hand retracts");
        self.lift();
    }

    fn leap(&mut self, moving: usize, to: usize) {
        let (a, r) = self.at.anchor(moving);
        let hold = self.at.anchor(1 - moving).0;
        let mut z = self.at.arms[1 - moving][hold].frame.p.z;
        let toward_center = if z > 0.0 { -1.0 } else { 1.0 };
        let order = (self.at.arms[moving][a].frame.p.z - z).signum();
        let distance = if self.variant == 2 { 3.18 } else { 2.35 };
        let side = if self.variant == 1 {
            -toward_center
        } else if self.variant >= 3 && (z + order * distance).abs() <= self.design.rail_limit {
            order
        } else {
            toward_center
        };
        let bypass = (z + side * distance).clamp(-self.design.rail_limit, self.design.rail_limit);
        let mut destinations = [z, z];
        destinations[moving] = bypass;
        self.slide(destinations);
        z = bypass;
        let mut approach = self.at;
        let span = (approach.carriages[to] - z).abs();
        approach.carriages[to] = z;
        if span > 1e-6 {
            self.move_to(
                approach,
                span / 2.2 + 0.12,
                "Empty destination carriage approaches",
            );
        }
        let next = dock(self.design, to, z);
        let mut pivot = self.at;
        let free = &mut pivot.arms[moving][1 - a].frame;
        free.p.x += (next.frame.p.x - free.p.x) * 0.46;
        self.move_to(pivot, 0.62, "Free wrist clears the wall before turning");
        let mut turn = self.at;
        turn.arms[moving][1 - a].frame.q = next.frame.q;
        self.move_to(turn, 0.65, "Free wrist turns below the gantry");
        let mut below = turn;
        below.arms[moving][1 - a].frame = Frame {
            p: next.frame.p + next.frame.normal() * 0.50,
            q: next.frame.q,
        };
        self.move_to(below, 0.96, "Free head traverses below the rails");
        let mut reach = self.at;
        reach.arms[moving][1 - a] = next;
        self.move_to(reach, 0.68, "Empty arm seats along the rail dock normal");
        let mut release = reach;
        release.halt_grip(moving, a, Hold::Free);
        self.move_to(release, 0.35, "Old rail releases after overlap");
        let free = &mut release.arms[moving][a].frame;
        free.p += free.normal() * 0.42;
        self.move_to(
            release,
            0.43,
            "Released head clears the underside of the rail",
        );
        release.arms[moving][a] = idle(release.arms[moving][1 - a]);
        self.move_to(
            release,
            (self.design.rails[r] - self.design.rails[to]).abs() / 2.9 + 0.35,
            "Empty arm folds under the new carriage",
        );
    }

    fn position_team(&mut self, target: usize) -> Result<usize> {
        self.lift();
        for _ in 0..self.design.rails.len() {
            let a = self.at.anchor(0).1;
            let b = self.at.anchor(1).1;
            if target == a || target == b {
                break;
            }
            ensure!(a.abs_diff(b) == 1, "the arms have lost adjacent rails");
            let lead = if (target > a) == (a > b) { 0 } else { 1 };
            let new = if target > a.max(b) {
                a.max(b) + 1
            } else {
                a.min(b) - 1
            };
            if self.at.controller != lead {
                self.exchange(lead, false)
            }
            self.leap(1 - lead, new);
        }
        let worker = if self.at.anchor(0).1 == target { 0 } else { 1 };
        ensure!(
            self.at.anchor(worker).1 == target,
            "cannot service rail {}",
            target + 1
        );
        Ok(worker)
    }

    fn service(&mut self, site: DVec3) -> Result<()> {
        let site = site - TCP_LOCAL;
        let current = self.at.controller;
        let (support_head, support_rail) = self.at.anchor(current);
        let reuse = matches!(self.variant, 0 | 2 | 4)
            && self.at.arms[current][1 - support_head].hold == Hold::Tool(Port::Top)
            && (self.design.rails[support_rail] - site.x).abs() <= 1.34;
        let target = if reuse {
            support_rail
        } else {
            self.design.near_rail(site.x)
        };
        let worker = self.position_team(target)?;
        let grip = |p: Pose, arm| {
            let (index, _) = p.anchor(arm);
            p.arms[arm][1 - index].hold
        };
        if self.at.controller != worker && grip(self.at, 1 - worker) == Hold::Tool(Port::Top) {
            self.exchange(worker, false);
        }
        if self.at.controller == worker && grip(self.at, worker) != Hold::Tool(Port::Top) {
            self.exchange(1 - worker, false);
        }
        if self.at.controller != worker {
            self.exchange(worker, true);
        }
        let mut z = [site.z, site.z];
        let held = self.at.anchor(worker).0;
        let tool_side = (self.at.tool.p.z - self.at.arms[worker][held].frame.p.z).signum();
        let reach_back = if site.y > 1.88 {
            [1.32, 1.55, 1.73, 1.46, 1.62, 1.84][self.variant]
        } else {
            0.48
        };
        let approach_z = site.z - tool_side * reach_back;
        z[worker] = if approach_z.abs() <= self.design.rail_limit {
            approach_z
        } else {
            site.z + tool_side * reach_back
        };
        let other_head = self.at.anchor(1 - worker).0;
        let order = (self.at.arms[1 - worker][other_head].frame.p.z
            - self.at.arms[worker][held].frame.p.z)
            .signum();
        let clear = z[worker] + order * 1.75;
        z[1 - worker] = if self.variant >= 3 && clear.abs() <= self.design.rail_limit {
            clear
        } else {
            site.z + if site.z > 0.0 { -1.55 } else { 1.55 }
        };
        self.slide(z);
        let mut out = self.at;
        out.tool.p.x = site.x;
        out.tool.p.y = self.design.rail_y - self.hand_travel_drop();
        out.align_tool();
        self.move_to(out, 0.63, "Tool moves laterally at travel height");
        out.tool = Frame {
            p: DVec3::new(site.x, self.design.rail_y - self.hand_travel_drop(), site.z),
            q: DQuat::IDENTITY,
        };
        out.align_tool();
        self.move_to(out, 0.57, "Flange aligned vertically above the worksite");
        out.tool = Frame {
            p: site + DVec3::Y * 0.38,
            q: DQuat::IDENTITY,
        };
        out.align_tool();
        self.move_to(out, 0.88, "Top mount over worksite");
        out.tool.p = site;
        out.align_tool();
        self.move_to(out, 0.81, "Tool seated at the worksite");
        Ok(())
    }
}
