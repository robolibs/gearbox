use std::f64::consts::FRAC_PI_2;

use anyhow::{Context, Result, ensure};
use glam::DVec3;

use super::super::design::{AccessTour, Design, Side};
use super::{Builder, Frame, Head, Hold, Pose, dock, idle};

fn wall_head(design: &Design, index: usize, along: f64) -> Head {
    let rail = &design.wall_rails[index];
    Head {
        frame: Frame::along(rail.point(along), DVec3::from_array(rail.normal)),
        hold: Hold::Wall(index),
    }
}

fn step_head(design: &Design, index: usize) -> Head {
    let step = &design.fixed_steps[index];
    Head {
        frame: Frame::along(DVec3::from_array(step.p), DVec3::from_array(step.normal)),
        hold: Hold::Step(index),
    }
}

fn folded(head: Head) -> Head {
    if matches!(head.hold, Hold::Rail(_)) {
        return idle(head);
    }
    if head.hold == Hold::Rack {
        return Head {
            frame: Frame::along(head.frame.p + DVec3::new(-2.91, 0.14, 0.22), DVec3::NEG_Y),
            hold: Hold::Free,
        };
    }
    let normal = head.frame.normal();
    let up = if head.frame.p.y > 2.65 { 0.06 } else { 0.25 };
    Head {
        frame: Frame::along(head.frame.p + normal * 1.03 + DVec3::Y * up, DVec3::Y),
        hold: Hold::Free,
    }
}

impl Builder<'_> {
    fn rewind_from(&self, first: usize) -> Vec<(usize, Pose, f64)> {
        self.segments
            .iter()
            .enumerate()
            .skip(first)
            .map(|(index, s)| (index, s.start, s.duration))
            .collect()
    }

    fn rewind_access(
        &mut self,
        arm: usize,
        path: Vec<(usize, Pose, f64)>,
        phase: &'static str,
        mirror: bool,
    ) {
        for (index, pose, seconds) in path.into_iter().rev() {
            let mut release = self.at;
            for i in 0..2 {
                if release.arms[arm][i].hold.supports() && pose.arms[arm][i].hold == Hold::Free {
                    release.arms[arm][i].hold = Hold::Free;
                }
            }
            if release.arms[arm].map(|h| h.hold) != self.at.arms[arm].map(|h| h.hold) {
                self.move_to(release, 0.21, "Return dock secured; previous dock released");
            }
            self.move_to(pose, seconds, phase);
            if mirror {
                self.segments.back_mut().unwrap().mirror = Some(index);
            }
        }
    }

    fn roof_grid(&mut self) -> Result<()> {
        let arm = 1 - self.at.controller;
        let (_, lane) = self.at.anchor(arm);
        let (_, partner) = self.at.anchor(1 - arm);
        let outward = if lane < partner { -1 } else { 1 };
        let choices = |direction: isize| {
            (1..=2)
                .map_while(|d| {
                    let i = lane.checked_add_signed(direction * d)?;
                    (i < self.design.rails.len() && i != partner).then_some(i)
                })
                .collect::<Vec<_>>()
        };
        let mut lanes = choices(outward);
        if lanes.is_empty() {
            lanes = choices(-outward);
        }
        let next = *lanes.last().context("no free roof cells for the trolley")?;
        let pitch = self.design.grid_pitch;
        let along = self.at.carriages[lane];
        let offset = [-1.0, 0.0, 1.0, -2.0, 2.0, 0.0][self.variant];
        let z = ((along / pitch).round() + offset).clamp(-4.0, 4.0) * pitch;
        let direction = if z >= 0.0 { 1.0 } else { -1.0 };
        let z_exit = z + direction * pitch;
        let parked = z - direction * (pitch * 0.80);
        let origin = |i| DVec3::new(self.design.rails[i], self.design.rail_y, z);
        let nodes: Vec<_> = std::iter::once(lane)
            .chain(lanes.iter().copied())
            .map(|i| {
                self.design
                    .crossing(None, origin(i))
                    .context("missing ceiling turntable")
            })
            .collect::<Result<_>>()?;
        let first = self.segments.len();
        let mut stops = std::array::from_fn(|i| self.at.carriages[self.at.anchor(i).1]);
        stops[arm] = z;
        self.slide(stops);
        let mut pose = self.at;
        let mut distance: f64 = 0.0;
        for &i in &lanes {
            distance = distance.max((pose.carriages[i] - parked).abs());
            pose.carriages[i] = parked;
        }
        self.move_to(
            pose,
            0.22 + distance / 1.65,
            "Waiting trolleys clear the cross route",
        );
        for &i in &nodes[1..] {
            pose.switch_yaw[i] = FRAC_PI_2;
        }
        self.move_to(pose, 0.82, "Empty switches line up for X");
        pose.roof_yaw[lane] = FRAC_PI_2;
        pose.switch_yaw[nodes[0]] = FRAC_PI_2;
        self.move_to(pose, 1.03, "Turntable indexes; arm remains docked");
        let dx = self.design.rails[next] - self.design.rails[lane];
        pose.roof_x[lane] = dx;
        for h in &mut pose.arms[arm] {
            h.frame.p.x += dx;
        }
        self.move_to(pose, 0.22 + dx.abs() / 1.1, "Same trolley slides across X");
        pose.roof_yaw[lane] = 0.0;
        pose.switch_yaw[*nodes.last().unwrap()] = 0.0;
        self.move_to(pose, 1.03, "Same trolley indexes back to Z");
        pose.carriages[lane] = z_exit;
        for h in &mut pose.arms[arm] {
            h.frame.p.z += z_exit - z;
        }
        self.move_to(
            pose,
            0.22 + pitch / 1.1,
            "Same trolley slides along the new Z lane",
        );
        let back = self.rewind_from(first);
        self.rewind_access(arm, back, "Trolley returns through the square grid", true);
        Ok(())
    }

    fn wall_grid(&mut self, arm: usize, side: Side, first: usize, visit: f64) -> Result<()> {
        let start = self.segments.len();
        let pitch = self.design.grid_pitch;
        let cap = ((self.design.wall_rails[first].travel - 0.24) / pitch).floor();
        let col = (visit / pitch).round().clamp(-cap, cap) * pitch;
        let park_sign = if col > 0.0 { -1.0 } else { 1.0 };
        let park = col + park_sign * pitch * 0.78;
        let mut nodes = [0; 3];
        for (i, node) in nodes.iter_mut().enumerate() {
            let rail = &self.design.wall_rails[first + i];
            *node = self
                .design
                .crossing(Some(side), rail.point(col))
                .context("missing wall turntable")?;
            if i != 0 {
                self.stage_wall_carriage(first + i, park);
            }
        }
        self.roll_wall(arm, col);
        let mut pose = self.at;
        pose.switch_yaw[nodes[1]] = FRAC_PI_2;
        pose.switch_yaw[nodes[2]] = FRAC_PI_2;
        self.move_to(pose, 0.83, "Wall switches align their vertical races");
        pose.wall_yaw[first] = FRAC_PI_2;
        pose.switch_yaw[nodes[0]] = FRAC_PI_2;
        self.move_to(pose, 1.02, "Wall trolley indexes; wrist still docked");
        pose.wall_y[first] = -pitch;
        for h in &mut pose.arms[arm] {
            h.frame.p.y -= pitch;
        }
        self.move_to(
            pose,
            0.25 + pitch / 0.76,
            "Same trolley slides down the wall on Y",
        );
        let (_, base) = pose.support(arm).expect("wall trolley support");
        let free = 1 - pose.support(arm).unwrap().0;
        let tangent = DVec3::from_array(self.design.wall_rails[first].tangent);
        pose.arms[arm][free].frame.p = base.frame.p
            + base.frame.normal() * [1.32, 1.20, 1.46, 1.13, 1.34, 1.52][self.variant]
            + DVec3::Y * [0.41, 0.48, 0.53, 0.37, 0.45, 0.56][self.variant]
            + tangent * [0.26, -0.31, 0.12, -0.32, 0.41, -0.46][self.variant];
        pose.clearance_y[arm] = pitch + 0.68;
        self.move_to(
            pose,
            1.10,
            "Trolley pauses while the wrist clears the lower aisle",
        );
        pose.wall_y[first] = -2.0 * pitch;
        pose.clearance_y[arm] = 0.68;
        for h in &mut pose.arms[arm] {
            h.frame.p.y -= pitch;
        }
        self.move_to(
            pose,
            0.25 + pitch / 0.76,
            "Same trolley slides down the wall on Y",
        );
        pose.wall_yaw[first] = 0.0;
        pose.switch_yaw[nodes[2]] = 0.0;
        pose.clearance_y[arm] = 0.0;
        self.move_to(pose, 1.02, "Wall trolley returns to its horizontal axis");
        self.roll_wall(arm, visit);
        let back = self.rewind_from(start);
        self.survey_surface(arm);
        self.rewind_access(arm, back, "Returning along the wall grid", false);
        Ok(())
    }

    fn rack_head(&self) -> Head {
        Head {
            frame: Frame::along(
                self.design.rack.dock(self.at.rack_x, self.at.rack_y),
                DVec3::Z,
            ),
            hold: Hold::Rack,
        }
    }

    fn move_rack_lift(&mut self, rider: Option<usize>, x: f64, y: f64, phase: &'static str) {
        let mut pose = self.at;
        let shift = DVec3::new(x - pose.rack_x, y - pose.rack_y, 0.0);
        pose.rack_x = x;
        pose.rack_y = y;
        if let Some(i) = rider {
            for h in &mut pose.arms[i] {
                h.frame.p += shift;
            }
        }
        let seconds = (shift.x.abs() / 1.32 + shift.y.abs() / 0.76 + 0.18).max(0.26);
        self.move_to(pose, seconds, phase);
    }

    fn rack_tour(&mut self) -> Result<()> {
        let arm = 1 - self.at.controller;
        let (_, lane) = self.at.anchor(arm);
        let roof_x = self.design.rails[lane];
        let grid = &self.design.rack;
        let dx = [1.32, 1.47, 1.63, 1.18, 1.72, 1.26][self.variant];
        let berth = roof_x + dx;
        ensure!(
            (grid.xmin..=grid.xmax).contains(&berth),
            "roof lane cannot reach the rack grid berth"
        );
        let z = -self.design.rail_limit + [0.19, 0.30, 0.43, 0.54, 0.24, 0.09][self.variant];
        let mut stops = std::array::from_fn(|i| self.at.arms[i][self.at.anchor(i).0].frame.p.z);
        let initial_stops = stops;
        stops[arm] = z;
        self.slide(stops);
        self.move_rack_lift(
            None,
            berth,
            grid.top,
            "Cross carriage approaching the roof berth",
        );
        let entry = self.segments.len();
        self.transfer_rack(arm, self.rack_head());
        let return_wrist = self.rewind_from(entry);
        self.move_rack_lift(
            Some(arm),
            grid.work_x,
            grid.top,
            "Arm riding the transverse roof grid",
        );
        for tier in (0..3).rev() {
            let y = grid.level(tier);
            self.move_rack_lift(
                Some(arm),
                grid.work_x,
                y,
                "Arm descending on the rack-side lift",
            );
            let (latched, _) = self.at.support(arm).expect("rack lift support");
            let mut probe = self.at;
            probe.arms[arm][1 - latched].frame = Frame::along(
                grid.dock(grid.work_x - 2.90, y + 0.175) + DVec3::Z * (grid.work_z - grid.dock_z),
                DVec3::NEG_Y,
            );
            self.move_to(
                probe,
                0.76,
                [
                    "Head inside the lower tier",
                    "Head inside the middle tier",
                    "Head inside the upper tier",
                ][tier],
            );
            self.move_to(probe, 0.36, "Holding the shelf inspection pose");
            probe.arms[arm][1 - latched] = folded(probe.arms[arm][latched]);
            self.move_to(probe, 0.76, "Withdrawing from the rack shelf");
        }
        self.move_rack_lift(
            Some(arm),
            grid.work_x,
            grid.top,
            "Lift returning the arm to the roof grid",
        );
        self.move_rack_lift(
            Some(arm),
            berth,
            grid.top,
            "Cross carriage returning to its roof berth",
        );
        self.rewind_access(
            arm,
            return_wrist,
            "Returning the unloaded arm to the overhead dock",
            false,
        );
        self.slide(initial_stops);
        Ok(())
    }

    fn transfer_rack(&mut self, arm: usize, target: Head) {
        let (latched, old) = self.at.support(arm).expect("transfer support");
        let other = 1 - latched;
        let mut stage = self.at;
        stage.arms[arm][other].frame.p.x = target.frame.p.x;
        self.move_to(stage, 0.63, "Empty wrist swings laterally below the grid");
        stage.arms[arm][other].frame.q = target.frame.q;
        self.move_to(stage, 0.61, "Empty wrist rolls to face the rack dock");
        let mut pose = self.at;
        pose.arms[arm][other].frame = Frame {
            p: target.frame.p + target.frame.normal() * 0.19,
            q: target.frame.q,
        };
        self.move_to(pose, 0.82, "Free head approaching the rack transfer dock");
        pose.arms[arm][other] = target;
        self.move_to(pose, 0.28, "Transfer dock seated");
        self.move_to(pose, 0.31, "Both supports latched; verify load path");
        pose.arms[arm][latched].hold = Hold::Free;
        self.move_to(pose, 0.21, "Old support released");
        pose.arms[arm][latched].frame.p += old.frame.normal() * 0.19;
        self.move_to(pose, 0.46, "Released wrist backs out of its dock");
        pose.arms[arm][latched].frame.p += DVec3::new(-0.45, 0.0, 0.45);
        self.move_to(pose, 0.59, "Released wrist opens the span below the grid");
        pose.arms[arm][latched] = folded(target);
        self.move_to(pose, 0.84, "Unloaded arm folding on the new support");
    }

    fn stage_wall_carriage(&mut self, index: usize, along: f64) {
        let mut pose = self.at;
        let span = (pose.wall_carriages[index] - along).abs();
        if span < 1e-8 {
            return;
        }
        assert!(
            pose.arms
                .iter()
                .flatten()
                .all(|h| h.hold != Hold::Wall(index))
        );
        pose.wall_carriages[index] = along;
        self.move_to(
            pose,
            span / 1.9 + 0.12,
            "Wall carriage moving to the transfer berth",
        );
    }

    fn roll_wall(&mut self, arm: usize, along: f64) {
        let (_, head) = self.at.support(arm).expect("wall carriage support");
        let Hold::Wall(index) = head.hold else {
            unreachable!()
        };
        let old = self.at.wall_carriages[index];
        let mut pose = self.at;
        pose.wall_carriages[index] = along;
        let shift = DVec3::from_array(self.design.wall_rails[index].tangent) * (along - old);
        for h in &mut pose.arms[arm] {
            h.frame.p += shift;
        }
        self.move_to(
            pose,
            shift.length() / 1.04 + 0.3,
            "Arm riding the wall rail",
        );
    }

    fn transfer_support(&mut self, arm: usize, target: Head) {
        let (latched, old) = self.at.support(arm).expect("transfer support");
        let other = 1 - latched;
        assert_eq!(self.at.arms[arm][other].hold, Hold::Free);
        let mut pose = self.at;
        pose.arms[arm][other].frame = Frame {
            p: target.frame.p + target.frame.normal() * 0.19,
            q: target.frame.q,
        };
        let rung = matches!(target.hold, Hold::Step(_)) || matches!(old.hold, Hold::Step(_));
        self.move_to(
            pose,
            0.82,
            if rung {
                "Empty head reaching a fixed-step seat"
            } else {
                "Free head approaching the next carriage"
            },
        );
        pose.arms[arm][other] = target;
        self.move_to(pose, 0.28, "New support seated");
        self.move_to(pose, 0.31, "Both supports latched; verify load path");
        pose.arms[arm][latched].hold = Hold::Free;
        self.move_to(pose, 0.21, "Old support released");
        pose.arms[arm][latched] = folded(target);
        self.move_to(pose, 0.68, "Unloaded arm folding on the new support");
    }

    fn survey_surface(&mut self, arm: usize) {
        let (latched, anchor) = self.at.support(arm).expect("survey support");
        let parked = self.at.arms[arm][1 - latched];
        let mut pose = self.at;
        let normal = anchor.frame.normal();
        let lamp = anchor.frame.p + normal * 0.94 + DVec3::Y * 0.37;
        pose.arms[arm][1 - latched].frame = Frame::along(lamp, -normal);
        self.move_to(pose, 0.72, "Head camera aligned to the seal witness patch");
        self.move_to(pose, 0.80, "Unloaded seal survey");
        pose.arms[arm][1 - latched] = parked;
        self.move_to(pose, 0.69, "Seal survey finished; return to the gantry");
    }

    pub(super) fn access_tour(&mut self, tour: AccessTour) -> Result<()> {
        if tour == AccessTour::Grid {
            return self.roof_grid();
        }
        if tour == AccessTour::Rack {
            return self.rack_tour();
        }
        let side = tour.side().index();
        let gate = &self.design.walls[side];
        let first = 3 * side;
        let visit = gate.survey;
        let z = gate.gate_z;
        let berth = gate.berth;
        let roof = gate.roof;
        let arm = self.position_team(roof)?;
        let partner = 1 - arm;
        if self.at.controller == arm {
            self.exchange(partner, false);
        }
        ensure!(
            self.at.controller == partner,
            "unloaded survey requires a partner holding the Sharpa hand"
        );
        let mut positions = [z, z];
        positions[partner] = z - z.signum() * 3.05;
        self.slide(positions);
        self.stage_wall_carriage(first, berth);
        self.transfer_support(arm, wall_head(self.design, first, berth));

        match tour {
            AccessTour::Rack | AccessTour::Grid => unreachable!(),
            AccessTour::Wall(side) => self.wall_grid(arm, side, first, visit)?,
            AccessTour::Ladder => {
                let rail = &self.design.wall_rails[first];
                let rung = &self.design.fixed_steps[0];
                let ladder = ((DVec3::from_array(rung.p) - DVec3::from_array(rail.origin))
                    .dot(DVec3::from_array(rail.tangent)))
                .clamp(-rail.travel, rail.travel);
                self.roll_wall(arm, ladder);
                for i in 0..self.design.fixed_steps.len() {
                    self.transfer_support(arm, step_head(self.design, i));
                }
                self.survey_surface(arm);
                for i in (0..self.design.fixed_steps.len() - 1).rev() {
                    self.transfer_support(arm, step_head(self.design, i));
                }
                self.transfer_support(arm, wall_head(self.design, first, ladder));
                self.roll_wall(arm, berth);
            }
        }
        self.transfer_support(arm, dock(self.design, roof, z));
        Ok(())
    }
}
