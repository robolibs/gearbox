const HEARTBEAT_TIMEOUT_S: f64 = 0.45;
const TAKEOVER_SETTLE_S: f64 = 0.20;
const FEEDBACK_TIMEOUT_S: f64 = 0.18;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HeadHealth {
    Leader,
    Standby,
    Offline,
    Isolated,
}

#[derive(Clone, Copy, Debug)]
struct HeadComputer {
    powered: bool,
    link: bool,
    heartbeat: f64,
    seen_at: f64,
    seen_frame: u64,
}

impl Default for HeadComputer {
    fn default() -> Self {
        Self {
            powered: true,
            link: true,
            heartbeat: 0.0,
            seen_at: 0.0,
            seen_frame: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Lease {
    head: usize,
    epoch: u64,
    next_frame: u64,
}

#[derive(Debug, Default)]
struct Pair {
    heads: [HeadComputer; 2],
    leader: usize,
    fence: u64,
    hold_since: Option<f64>,
}

impl Pair {
    fn ready(&self, head: usize, clock: f64, frame: u64) -> bool {
        let c = self.heads[head];
        c.powered && c.link && c.seen_frame == frame && clock - c.seen_at <= FEEDBACK_TIMEOUT_S
    }

    fn authorize(&mut self, clock: f64, frame: u64) -> (Option<Lease>, bool) {
        for computer in &mut self.heads {
            if computer.powered && computer.link {
                computer.heartbeat = clock;
                computer.seen_at = clock;
                computer.seen_frame = frame;
            }
        }
        let mut switched = false;
        if self.ready(self.leader, clock, frame) {
            self.hold_since = None;
        } else {
            let held = *self.hold_since.get_or_insert(clock);
            let candidate = 1 - self.leader;
            if clock - self.heads[self.leader].heartbeat >= HEARTBEAT_TIMEOUT_S
                && clock - held >= TAKEOVER_SETTLE_S
                && self.ready(candidate, clock, frame)
            {
                self.leader = candidate;
                self.fence += 1;
                self.hold_since = None;
                switched = true;
            } else {
                return (None, false);
            }
        }
        (
            Some(Lease {
                head: self.leader,
                epoch: self.fence,
                next_frame: frame + 1,
            }),
            switched,
        )
    }

    fn accepts(&self, lease: Lease, clock: f64, frame: u64) -> bool {
        self.ready(lease.head, clock, frame)
            && lease.head == self.leader
            && lease.epoch == self.fence
            && lease.next_frame == frame + 1
    }
}

#[derive(Debug, Default)]
pub struct Drive {
    arms: [Pair; 2],
    frame: u64,
    clock: f64,
    pub hold_mask: u8,
    pub failovers: u32,
    pub held_seconds: f64,
}

impl Drive {
    pub fn leader(&self, arm: usize) -> usize {
        self.arms[arm].leader
    }

    pub fn health(&self, arm: usize, head: usize) -> HeadHealth {
        let pair = &self.arms[arm];
        let c = pair.heads[head];
        if !c.powered {
            HeadHealth::Offline
        } else if !c.link {
            HeadHealth::Isolated
        } else if pair.leader == head {
            HeadHealth::Leader
        } else {
            HeadHealth::Standby
        }
    }

    pub fn cut_leader(&mut self, arm: usize) -> usize {
        let pair = &mut self.arms[arm];
        let leader = pair.leader;
        pair.heads[leader].powered = false;
        leader
    }

    pub fn restore(&mut self) {
        for pair in &mut self.arms {
            for h in &mut pair.heads {
                h.powered = true;
                h.link = true;
            }
        }
    }

    pub fn command_frame(&mut self, dt: f64) -> bool {
        self.clock += dt;
        self.hold_mask = 0;
        for (i, pair) in self.arms.iter_mut().enumerate() {
            let (permission, switched) = pair.authorize(self.clock, self.frame);
            self.failovers += u32::from(switched);
            if !permission.is_some_and(|p| pair.accepts(p, self.clock, self.frame)) {
                self.hold_mask |= 1 << i;
            }
        }
        if self.hold_mask != 0 {
            self.held_seconds += dt;
            return false;
        }
        self.frame += 1;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn old_commands_are_fenced_even_after_the_failed_head_reboots() {
        let mut d = Drive::default();
        assert!(d.command_frame(0.02));
        let old = Lease {
            head: 0,
            epoch: 0,
            next_frame: d.frame + 1,
        };
        d.cut_leader(0);
        for _ in 0..5 {
            assert!(!d.command_frame(0.04));
        }
        assert!(!d.arms[0].accepts(old, d.clock, d.frame));
        for _ in 0..18 {
            d.command_frame(0.04);
        }
        assert_eq!(d.failovers, 1);
        assert_eq!(d.leader(0), 1);
        d.restore();
        let replay = Lease {
            next_frame: d.frame + 1,
            ..old
        };
        assert!(!d.arms[0].accepts(replay, d.clock, d.frame));
        assert!(d.command_frame(0.04));
        assert_eq!(d.leader(0), 1);
    }

    #[test]
    fn loss_of_the_backup_feedback_link_cannot_promote_a_stale_head() {
        let mut d = Drive::default();
        d.command_frame(0.01);
        d.arms[0].heads[1].link = false;
        d.cut_leader(0);
        for _ in 0..32 {
            assert!(!d.command_frame(0.05));
        }
        assert_eq!(d.failovers, 0);
        assert_eq!(d.hold_mask, 1);
        d.arms[0].heads[1].link = true;
        assert!(d.command_frame(0.05));
        assert_eq!(d.leader(0), 1);
    }
}
