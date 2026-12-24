use std::collections::BTreeMap;

use glam::{DQuat, DVec3};

use super::super::design::Design;
use super::{Frame, Hold, LINK_M, Port, Pose, TCP_LOCAL, port, segment_gap};

const SKIN: f64 = 0.008;

#[derive(Clone, Copy, Debug)]
struct Capsule {
    a: DVec3,
    b: DVec3,
    radius: f64,
    label: &'static str,
}

impl Capsule {
    fn new(a: DVec3, b: DVec3, radius: f64, label: &'static str) -> Self {
        Self {
            a,
            b,
            radius,
            label,
        }
    }

    fn gap(self, b: Self) -> f64 {
        segment_gap(self.a, self.b, b.a, b.b) - self.radius - b.radius
    }
}

#[derive(Debug)]
struct Fixture {
    name: String,
    at: DVec3,
    inverse: DQuat,
    half: DVec3,
    min: DVec3,
    max: DVec3,
}

impl Fixture {
    fn new(name: String, at: DVec3, q: DQuat, half: DVec3) -> Self {
        let aabb = (q * DVec3::X).abs() * half.x
            + (q * DVec3::Y).abs() * half.y
            + (q * DVec3::Z).abs() * half.z;
        Self {
            name,
            at,
            inverse: q.conjugate(),
            half,
            min: at - aabb,
            max: at + aabb,
        }
    }

    fn gap(&self, capsule: Capsule) -> f64 {
        let lo = capsule.a.min(capsule.b);
        let hi = capsule.a.max(capsule.b);
        let broad = (self.min - hi).max(lo - self.max).max(DVec3::ZERO).length() - capsule.radius;
        if broad > 0.028 {
            return broad;
        }
        let a = self.inverse * (capsule.a - self.at);
        let b = self.inverse * (capsule.b - self.at);
        distance_to_box(a, b, self.half) - capsule.radius
    }

    fn obb(&self) -> OrientedBox {
        OrientedBox::from_half(
            Frame {
                p: self.at,
                q: self.inverse.conjugate(),
            },
            self.half,
        )
    }
}

fn distance_to_box(a: DVec3, b: DVec3, half: DVec3) -> f64 {
    let d = b - a;
    let mut breaks = [0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];
    let mut n = 2;
    for axis in 0..3 {
        if d[axis].abs() < 1e-14 {
            continue;
        }
        for side in [-half[axis], half[axis]] {
            let t = (side - a[axis]) / d[axis];
            if t > 0.0 && t < 1.0 {
                breaks[n] = t;
                n += 1;
            }
        }
    }
    breaks[..n].sort_by(f64::total_cmp);
    breaks[..n]
        .windows(2)
        .map(|w| {
            let middle = a + d * ((w[0] + w[1]) * 0.5);
            let target = middle.clamp(-half, half);
            let weights =
                DVec3::from_array(std::array::from_fn(|i| f64::from(middle[i] != target[i])));
            let on = (a - target) * weights;
            let dir = d * weights;
            let t = (-on.dot(dir) / dir.length_squared().max(1e-24)).clamp(w[0], w[1]);
            let p = a + d * t;
            (p - p.clamp(-half, half)).length()
        })
        .fold(f64::INFINITY, f64::min)
}

#[derive(Debug)]
pub(super) struct Cabin {
    fixtures: Vec<Fixture>,
    tiles: BTreeMap<(i32, i32), Vec<usize>>,
}

fn tile(x: f64) -> i32 {
    (x * 0.5).floor() as i32
}

#[derive(Debug)]
pub(super) struct Contact {
    pub gap: f64,
    pub moving: &'static str,
    pub other: String,
}
const PART_STATION: [u8; 17] = [0, 1, 1, 2, 2, 3, 3, 4, 4, 4, 5, 5, 6, 6, 7, 7, 8];
const HEAD_B: usize = PART_STATION.len() - 1;

fn self_contacts(arm: &[Capsule; PART_STATION.len()]) -> impl Iterator<Item = Contact> + '_ {
    arm.iter().enumerate().flat_map(|(i, a)| {
        arm.iter()
            .enumerate()
            .skip(i + 1)
            .filter_map(move |(j, b)| {
                if PART_STATION[j] - PART_STATION[i] <= 1 {
                    return None;
                }
                let gap = a.gap(*b);
                (gap < SKIN).then(|| Contact {
                    gap,
                    moving: a.label,
                    other: format!("own {}", b.label),
                })
            })
    })
}

#[derive(Clone, Copy)]
struct OrientedBox {
    at: DVec3,
    axes: [DVec3; 3],
    half: DVec3,
}

impl OrientedBox {
    fn from_half(frame: Frame, half: DVec3) -> Self {
        Self {
            at: frame.p,
            axes: [DVec3::X, DVec3::Y, DVec3::Z].map(|v| frame.q * v),
            half,
        }
    }

    fn bounds(self) -> (DVec3, DVec3) {
        let r = self.axes[0].abs() * self.half.x
            + self.axes[1].abs() * self.half.y
            + self.axes[2].abs() * self.half.z;
        (self.at - r, self.at + r)
    }

    fn gap(self, part: Capsule) -> f64 {
        let local = |p: DVec3| DVec3::from_array(self.axes.map(|v| v.dot(p - self.at)));
        distance_to_box(local(part.a), local(part.b), self.half) - part.radius
    }

    fn intersects(self, b: Self) -> bool {
        let delta = b.at - self.at;
        let separates = |axis: DVec3| {
            let extent = |s: Self| DVec3::from_array(s.axes.map(|a| a.dot(axis).abs())).dot(s.half);
            delta.dot(axis).abs() > extent(self) + extent(b)
        };
        !self.axes.into_iter().chain(b.axes).any(separates)
            && !self
                .axes
                .into_iter()
                .any(|a| b.axes.into_iter().any(|b| separates(a.cross(b))))
    }
}

fn pitch_castings_hit(g: super::Geometry) -> Option<Contact> {
    let section = |f: Frame, [y0, y1, x0, x1, z]: [f64; 5]| {
        OrientedBox::from_half(
            Frame {
                p: f.p + f.q * DVec3::new((x0 + x1) * 0.5, (y0 + y1) * 0.5, 0.0),
                q: f.q,
            },
            DVec3::new((x1 - x0) * 0.5, (y1 - y0) * 0.5, z),
        )
    };
    (0..2).find_map(|i| {
        let [neck, pitch] = [g.necks[i], g.pitch[i]];
        if neck.normal().dot(pitch.normal()) > 0.0 {
            return None;
        }
        let input = [
            [0.010, 0.061, -0.081, 0.057, 0.064],
            [0.061, 0.103, -0.100, 0.037, 0.061],
            [0.103, 0.148, -0.120, 0.018, 0.055],
            [0.148, 0.191, -0.126, -0.007, 0.061],
            [0.191, 0.251, -0.131, -0.017, 0.076],
        ]
        .map(|s| section(neck, s));
        let output = [
            [0.025, 0.093, 0.013, 0.129, 0.069],
            [0.093, 0.128, -0.003, 0.123, 0.060],
            [0.128, 0.160, -0.023, 0.101, 0.056],
            [0.160, 0.181, -0.046, 0.077, 0.059],
        ];
        output
            .into_iter()
            .map(|s| section(pitch, s))
            .any(|out| input.iter().any(|&inside| inside.intersects(out)))
            .then(|| Contact {
                gap: 0.0,
                moving: if i == 0 {
                    "pitch yoke A"
                } else {
                    "pitch yoke B"
                },
                other: "own curved input casting".into(),
            })
    })
}

impl Cabin {
    pub fn from_design(design: &Design) -> Self {
        let fixtures: Vec<_> = design
            .solids
            .iter()
            .filter(|solid| {
                !matches!(solid.layer.as_str(), "exterior" | "terrain" | "glazing")
                    && !solid.id.starts_with("StationMarker_")
            })
            .map(|solid| {
                Fixture::new(
                    solid.id.clone(),
                    DVec3::from_array(solid.p),
                    DQuat::from_array(solid.q),
                    DVec3::from_array(solid.size) * 0.5,
                )
            })
            .collect();
        let mut tiles: BTreeMap<(i32, i32), Vec<usize>> = BTreeMap::new();
        for (i, fixture) in fixtures.iter().enumerate() {
            for x in tile(fixture.min.x)..=tile(fixture.max.x) {
                for z in tile(fixture.min.z)..=tile(fixture.max.z) {
                    tiles.entry((x, z)).or_default().push(i);
                }
            }
        }
        Self { fixtures, tiles }
    }

    pub fn contacts(&self, pose: &Pose) -> Vec<Contact> {
        let arms = [arm(pose, 0), arm(pose, 1)];
        let parts = arms.iter().flatten();
        let mut contacts = Vec::new();
        for part in parts {
            for f in &self.fixtures {
                let gap = f.gap(*part);
                if gap < SKIN {
                    contacts.push(Contact {
                        gap,
                        moving: part.label,
                        other: f.name.clone(),
                    });
                }
            }
        }
        for a in arms[0] {
            for b in arms[1] {
                let gap = a.gap(b);
                if gap < SKIN {
                    contacts.push(Contact {
                        gap,
                        moving: a.label,
                        other: format!("peer {}", b.label),
                    });
                }
            }
        }
        for (i, arm) in arms.iter().enumerate() {
            contacts.extend(self_contacts(arm));
            contacts.extend(pitch_castings_hit(pose.geometry(i)));
        }
        contacts.extend(self.clear_tool(pose));
        contacts.sort_by(|a, b| a.gap.total_cmp(&b.gap));
        contacts
    }

    fn fixture_hit(&self, parts: &[Capsule]) -> Option<Contact> {
        parts.iter().find_map(|p| {
            let r = DVec3::splat(p.radius + SKIN);
            let min = p.a.min(p.b) - r;
            let max = p.a.max(p.b) + r;
            for x in tile(min.x)..=tile(max.x) {
                for z in tile(min.z)..=tile(max.z) {
                    if let Some(tile) = self.tiles.get(&(x, z)) {
                        for &id in tile {
                            let f = &self.fixtures[id];
                            let gap = f.gap(*p);
                            if gap < SKIN {
                                return Some(Contact {
                                    gap,
                                    moving: p.label,
                                    other: f.name.clone(),
                                });
                            }
                        }
                    }
                }
            }
            None
        })
    }

    pub fn clear_arm(&self, pose: &Pose, i: usize) -> Option<Contact> {
        let geometry = pose.geometry(i);
        let parts = arm_shape(geometry);
        self.fixture_hit(&parts)
            .or_else(|| self_contacts(&parts).next())
            .or_else(|| pitch_castings_hit(geometry))
    }

    pub fn clear_tool(&self, pose: &Pose) -> Option<Contact> {
        tool(pose)
            .into_iter()
            .find_map(|part| self.tool_fixture_hit(part))
            .or_else(|| {
                let load = pose.payload?;
                self.tool_fixture_hit(ToolPart {
                    bounds: OrientedBox::from_half(
                        Frame {
                            p: pose.tool.p
                                + pose.tool.q * DVec3::new(TCP_LOCAL.x, -load.offset, TCP_LOCAL.z),
                            q: pose.tool.q,
                        },
                        DVec3::new(load.half_width, load.half_height, load.half_width)
                            + DVec3::splat(SKIN * 0.5),
                    ),
                    socket: None,
                    label: "payload",
                })
            })
    }

    fn tool_fixture_hit(&self, part: ToolPart) -> Option<Contact> {
        let (min, max) = part.bounds.bounds();
        for x in tile(min.x)..=tile(max.x) {
            for z in tile(min.z)..=tile(max.z) {
                for id in self.tiles.get(&(x, z)).into_iter().flatten() {
                    let fixture = &self.fixtures[*id];
                    if min.cmple(fixture.max).all()
                        && max.cmpge(fixture.min).all()
                        && part.bounds.intersects(fixture.obb())
                    {
                        return Some(Contact {
                            gap: 0.0,
                            moving: part.label,
                            other: fixture.name.clone(),
                        });
                    }
                }
            }
        }
        None
    }

    pub fn peer_hit(&self, pose: &Pose) -> Option<Contact> {
        let b = arm(pose, 1);
        arm(pose, 0).into_iter().find_map(|a| {
            b.iter().find_map(|b| {
                let gap = a.gap(*b);
                (gap < SKIN).then(|| Contact {
                    gap,
                    moving: a.label,
                    other: format!("peer {}", b.label),
                })
            })
        })
    }

    pub fn hand_hit(&self, pose: &Pose, i: usize) -> Option<Contact> {
        let tool = tool(pose);
        arm(pose, i).into_iter().enumerate().find_map(|(id, part)| {
            tool.iter().find_map(|tool_part| {
                if matches!(id, 0 | HEAD_B)
                    && let Some(socket) = tool_part.socket
                {
                    let head = pose.arms[i][usize::from(id == HEAD_B)];
                    let seat = port(pose.tool, socket);
                    let approach = head.hold == Hold::Free
                        && head.frame.p.distance(seat.p) < 0.14
                        && head.frame.normal().dot(seat.normal()) > 0.98;
                    if head.hold == Hold::Tool(socket) || approach {
                        return None;
                    }
                }
                let gap = tool_part.bounds.gap(part);
                (gap < SKIN).then(|| Contact {
                    gap,
                    moving: part.label,
                    other: tool_part.label.to_owned(),
                })
            })
        })
    }
}

fn arm(pose: &Pose, i: usize) -> [Capsule; PART_STATION.len()] {
    let geometry = pose.geometry(i);
    arm_shape(geometry)
}

fn arm_shape(g: super::Geometry) -> [Capsule; PART_STATION.len()] {
    let l = LINK_M;
    let local = |f: Frame, a, b, r, label| {
        Capsule::new(
            f.p + f.q * DVec3::from_array(a),
            f.p + f.q * DVec3::from_array(b),
            r,
            label,
        )
    };
    let side = |i, labels: [&'static str; 8]| {
        let [h, n, p, a] = [g.heads[i], g.necks[i], g.pitch[i], g.links[i]];
        [
            local(h, [0.0, 0.061, 0.0], [0.0, 0.068, 0.0], 0.109, labels[0]),
            local(
                n,
                [-0.007, 0.033, 0.0],
                [-0.067, 0.176, 0.0],
                0.074,
                labels[1],
            ),
            local(
                n,
                [-0.113, 0.232, 0.0],
                [-0.046, 0.232, 0.0],
                0.096,
                labels[2],
            ),
            local(p, [0.044, 0.0, 0.0], [0.113, 0.0, 0.0], 0.096, labels[3]),
            local(
                p,
                [0.065, 0.068, 0.0],
                [0.017, 0.171, 0.0],
                0.068,
                labels[4],
            ),
            local(
                a,
                [0.0, 0.263, 0.0],
                [0.0, l - 0.263, 0.0],
                0.080,
                labels[5],
            ),
            local(
                a,
                [0.0, l - 0.263, 0.0],
                [0.0, l - 0.092, 0.101],
                0.081,
                labels[6],
            ),
            local(a, [0.0, l, 0.067], [0.0, l, 0.115], 0.126, labels[7]),
        ]
    };
    let [ha, na, ia, oa, ya, ta, ba, ea] = side(
        0,
        [
            "head A",
            "neck A",
            "pitch input A",
            "pitch output A",
            "pitch yoke A",
            "structural tube A",
            "tube elbow neck A",
            "elbow rotor A",
        ],
    );
    let [hb, nb, ib, ob, yb, tb, bb, eb] = side(
        1,
        [
            "head B",
            "neck B",
            "pitch input B",
            "pitch output B",
            "pitch yoke B",
            "structural tube B",
            "tube elbow neck B",
            "elbow rotor B",
        ],
    );
    [
        ha,
        na,
        ia,
        oa,
        ya,
        ta,
        ba,
        ea,
        local(g.joints[1], [0.0; 3], [0.0; 3], 0.088, "elbow axle"),
        eb,
        bb,
        tb,
        yb,
        ob,
        ib,
        nb,
        hb,
    ]
}

#[derive(Clone, Copy)]
struct ToolPart {
    bounds: OrientedBox,
    socket: Option<Port>,
    label: &'static str,
}

fn tool(pose: &Pose) -> [ToolPart; 6] {
    let make = |p, h: DVec3, socket, label| ToolPart {
        bounds: OrientedBox::from_half(
            Frame {
                p: pose.tool.p + pose.tool.q * p,
                q: pose.tool.q,
            },
            h + DVec3::splat(SKIN * 0.5),
        ),
        socket,
        label,
    };
    [
        make(
            DVec3::new(0.0, -0.026, 0.0),
            DVec3::new(0.049, 0.047, 0.049),
            Some(Port::Top),
            "wrist reducer",
        ),
        make(
            DVec3::new(0.0, 0.038, 0.0),
            DVec3::new(0.050, 0.017, 0.050),
            Some(Port::Top),
            "wrist face",
        ),
        make(
            DVec3::new(-0.077, -0.076, 0.0),
            DVec3::new(0.040, 0.024, 0.028),
            Some(Port::SideA),
            "left capture saddle",
        ),
        make(
            DVec3::new(0.077, -0.076, 0.0),
            DVec3::new(0.040, 0.024, 0.028),
            Some(Port::SideB),
            "right capture saddle",
        ),
        make(
            DVec3::new(0.005, -0.123, 0.0),
            DVec3::new(0.045, 0.048, 0.051),
            None,
            "Wave palm",
        ),
        make(
            DVec3::new(0.046, -0.185, 0.005),
            DVec3::new(0.050, 0.040, 0.057),
            None,
            "Wave finger workspace",
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn folded_tubes_are_checked_even_though_the_elbow_bearing_mates() {
        let frame = Frame {
            p: DVec3::ZERO,
            q: DQuat::IDENTITY,
        };
        let straight = super::super::Joints {
            base: 0,
            q: [0.0; 7],
        };
        let mut folded = straight;
        folded.q[3] = 3.06;
        let swept = |q| arm_shape(super::super::Geometry::new(frame, q));
        assert!(self_contacts(&swept(straight)).next().is_none());
        assert!(
            self_contacts(&swept(folded)).any(|contact| {
                contact.moving.contains("tube") && contact.other.contains("tube")
            })
        );
    }

    #[test]
    fn capsule_distance_handles_near_corner_and_crossing_between_clear_endpoints() {
        let half = DVec3::splat(1.0);
        assert_eq!(distance_to_box(DVec3::X * -2.0, DVec3::X * 2.0, half), 0.0);
        let a = DVec3::new(-2.0, 1.5, 1.5);
        let b = DVec3::new(2.0, 1.5, 1.5);
        assert!((distance_to_box(a, b, half) - 0.5_f64.hypot(0.5)).abs() < 1e-12);
    }
}
