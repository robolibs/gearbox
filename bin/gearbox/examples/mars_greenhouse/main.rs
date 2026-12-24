#[allow(dead_code)]
#[path = "scenario.rs"]
mod scenario;

use anyhow::Result;
use design::{AccessTour, Design, Side};
use mission::Mission;
use scenario::{design, farm, mission, rig, view};

fn main() -> Result<()> {
    let design = Design::load()?;
    let mut mission = Mission::from_design(design);
    let args: Vec<_> = std::env::args().skip(1).collect();
    let value = |key| {
        args.windows(2)
            .find(|a| &a[0] == key)
            .map(|a| a[1].as_str())
    };
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!(
            "mars_greenhouse [--shot overview|inside|aisle|hands|detail|rack|grid]\n  --check --sols N  Run the farm headlessly\n  --capture PATH --at SECONDS  Render a native image\n  --no-drills  Disable the three training faults"
        );
        return Ok(());
    }
    if let Some(asset) = value("--asset") {
        let capture = std::path::PathBuf::from(value("--capture").unwrap_or("target/ares/usd.png"));
        if let Some(parent) = capture.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)?;
        }
        return view::asset_view::render(view::asset_view::AssetShot::from_name(asset)?, capture);
    }
    mission.practice_faults = !args.iter().any(|a| a == "--no-drills");
    if args.iter().any(|a| a == "--guarded") {
        mission.enable_route_guards()?;
    }
    if args.iter().any(|a| a == "--check") {
        let sols = value("--sols").map_or(Ok(3.0), str::parse::<f64>)?;
        anyhow::ensure!(
            (0.05..=100.0).contains(&sols),
            "--sols must be between 0.05 and 100"
        );
        let target = mission.farm.sol + sols;
        while mission.farm.sol < target {
            if let Err(error) = mission.step(0.10) {
                anyhow::bail!(
                    "sol {:.3}; {:.3} kg already delivered; {} handoffs: {error:#}",
                    mission.farm.sol,
                    mission.farm.counts.delivered_kg,
                    mission.motion.handoffs
                );
            }
        }
        let farm = &mission.farm;
        let design = &mission.design;
        println!(
            "{}: {} rails, {} trays, {} occupied places, {:.1} kPa, {:.0} L",
            design.title,
            design.rails.len(),
            design.trays.len(),
            farm.house.plants().count(),
            farm.house.rooms[0].air.pressure_kpa,
            farm.house.tanks[0].water_l,
        );
        println!(
            "Ares: sol {:.3}; jobs {:?}; {:.3} kg delivered; {:.2} L used from reserve; {} direct handoffs, {} rail changes, {} active faults",
            farm.sol,
            farm.counts.jobs,
            farm.counts.delivered_kg,
            design.water.reserve_l - farm.reserve_l,
            mission.motion.handoffs,
            mission.motion.rail_changes,
            farm.house.faults.len()
        );
        println!(
            "Ares: minimum planned link centerline gap {:.3} m ({})",
            mission.motion.min_gap.0, mission.motion.min_gap.1
        );
        println!(
            "Ares: {} wall transfers, {} step transfers, {} head failovers, {:.2}s holding latches without commands",
            mission.motion.wall_transfers,
            mission.motion.step_transfers,
            mission.drive.failovers,
            mission.drive.held_seconds
        );
        if mission.rejected_routes != 0 {
            println!(
                "Ares: {} guarded route rejections; last: {}",
                mission.rejected_routes,
                mission.last_route_rejection.as_deref().unwrap_or("unknown")
            );
        }
        for reading in &mission.surveys {
            println!(
                "Ares survey: {} / {:.2} kPa",
                reading.route.name(),
                reading.pressure_kpa
            );
        }
        let mut hits: Vec<_> = mission.motion.intersections.iter().collect();
        hits.sort_by(|(_, a), (_, b)| a.total_cmp(b));
        for ((moving, other, phase), gap) in hits.into_iter().take(65) {
            println!("{moving:>14} {gap:+.3} m {other:<30} {phase}");
        }
        return Ok(());
    }
    let shot = match value("--shot").unwrap_or("overview") {
        "overview" => view::Shot::Overview,
        "inside" => view::Shot::Inside,
        "aisle" => view::Shot::Aisle,
        "hands" => view::Shot::Hands,
        "detail" => view::Shot::HandDetail,
        "rack" => view::Shot::Rack,
        "grid" => view::Shot::Grid,
        other => anyhow::bail!("unknown camera {other}"),
    };
    let capture = value("--capture").map(std::path::PathBuf::from);
    if let Some(path) = &capture {
        let until = value("--at").map_or(Ok(10.0), str::parse::<f64>)?;
        anyhow::ensure!(
            (0.0..=3600.0).contains(&until),
            "--at must be between 0 and 3600 motion seconds"
        );
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)?;
        }
        while mission.seconds + 1e-8 < until {
            mission.step((until - mission.seconds).min(1.0 / 60.0))?;
        }
        if let Some(mark) = value("--event") {
            match mark {
                "wall" => mission.request_access(AccessTour::Wall(Side::West)),
                "ladder" => mission.request_access(AccessTour::Ladder),
                "rack" => mission.request_access(AccessTour::Rack),
                "grid" => mission.request_access(AccessTour::Grid),
                "grid-turn" => mission.request_access(AccessTour::Grid),
                _ => {}
            }
            let event: fn(&Mission) -> bool = match mark {
                "handoff" => |m| {
                    m.motion.pose.arms.iter().all(|arm| {
                        arm.iter()
                            .any(|head| matches!(head.hold, rig::Hold::Tool(_)))
                    })
                },
                "harvest" => |m| match m.active() {
                    Some(farm::Work::Harvest(id)) => {
                        matches!(m.cargo(), Some(farm::Cargo::Produce(_)))
                            && m.motion.pose.tcp().y > m.design.slot(id).y + 0.48
                    }
                    _ => false,
                },
                "repair" => {
                    |m| matches!(m.active(), Some(farm::Work::Repair(_))) && !m.motion.busy()
                }
                "wall" => |m| {
                    m.motion.pose.wall_contact().is_some_and(|(_, h)| {
                        matches!(h.hold,rig::Hold::Wall(i)
                            if m.motion.pose.wall_y[i] < -1.99 * m.design.grid_pitch)
                    })
                },
                "ladder" => |m| {
                    m.motion.pose.arms.iter().any(|arm| {
                        arm.iter().all(|h| matches!(h.hold, rig::Hold::Step(_)))
                            && arm.iter().any(|h| matches!(h.hold, rig::Hold::Step(2)))
                    })
                },
                "control-hold" => |m| m.drive.hold_mask != 0,
                "rack" => |m| rack_level(&m.design, &m.motion.pose) == Some(1),
                "grid" => |m| {
                    let pose = m.motion.pose;
                    pose.lateral_rider().is_some_and(|(_, i)| {
                        pose.roof_yaw[i] > 1.56 && pose.roof_x[i].abs() > 0.23
                    })
                },
                "grid-turn" => |m| {
                    let pose = m.motion.pose;
                    pose.lateral_rider()
                        .is_some_and(|(_, i)| (0.74..0.83).contains(&pose.roof_yaw[i]))
                },
                _ => anyhow::bail!("unknown capture event {mark}"),
            };
            let timeout = mission.seconds + 900.0;
            while !event(&mission) && mission.seconds < timeout {
                mission.step(1.0 / 60.0)?;
            }
            anyhow::ensure!(event(&mission), "no {mark} event after {until:.1} seconds");
            println!(
                "Ares capture: {mark} at {:.3}s / sol {:.3}",
                mission.seconds, mission.farm.sol
            );
        }
    }
    let path = capture.ok_or_else(|| anyhow::anyhow!(
        "Ares is a Gearbox scene: use oslo make run-mars-greenhouse, or pass --capture PATH for a still"
    ))?;
    view::run(mission, shot, path)
}

fn rack_level(design: &Design, pose: &rig::Pose) -> Option<usize> {
    let (arm, _) = pose.rack_contact()?;
    let (latched, _) = pose.support(arm)?;
    let free = pose.head_frame(arm, 1 - latched).p;
    if free.z < design.rack.work_z - 0.015 {
        return None;
    }
    (0..3).find(|&tier| (pose.rack_y - design.rack.level(tier)).abs() < 0.015)
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use farm::{Cargo, Farm, Work};
    use gearbox_greenhouse::{Fault, PlantId};
    use glam::DVec3;

    #[test]
    fn rack_grid_has_two_planted_sides_and_no_central_racks() {
        let design = Design::load().unwrap();
        for side in [-1.0, 1.0] {
            let mut rows: Vec<_> = design
                .trays
                .iter()
                .filter(|t| t.tier == 3 && t.p[0] * side > 0.0)
                .map(|t| t.p[2])
                .collect();
            rows.sort_by(f64::total_cmp);
            assert_eq!(rows.len(), 11);
            assert!(rows.windows(2).all(|z| (z[1] - z[0] - 1.06).abs() < 1e-6));
        }
        for tray in &design.trays {
            assert!(
                tray.slots
                    .iter()
                    .all(|site| site[0].abs() >= 3.0 && site[0].signum() == tray.p[0].signum())
            );
        }
        for part in design
            .solids
            .iter()
            .filter(|s| s.layer == "rack" && !s.id.starts_with("Grid"))
        {
            assert!(
                part.p[0].abs() - part.size[0] * 0.5 >= 3.0,
                "{} encroaches on the open aisle",
                part.id
            );
        }
    }

    #[test]
    fn dense_crop_bays_start_with_real_plants_and_four_service_vacancies() {
        let design = Design::load().unwrap();
        let farm = Farm::new(&design);
        assert_eq!(design.trays.len(), 66);
        assert_eq!(
            design
                .trays
                .iter()
                .map(|t| t.bank.as_str())
                .collect::<std::collections::BTreeSet<_>>()
                .len(),
            22
        );
        assert_eq!(design.trays.iter().filter(|t| t.service).count(), 16);
        assert_eq!(
            design.trays.iter().map(|t| t.slots.len()).sum::<usize>(),
            3900
        );
        assert_eq!(farm.house.plants().count(), 3896);
        assert_eq!(
            farm.house
                .plants()
                .filter(|(site, _)| design.trays[site.tray].perimeter)
                .count(),
            1260
        );
        assert_eq!(
            farm.house
                .plants()
                .filter(|(site, p)| design.trays[site.tray].service
                    && site.slot >= design::SERVICE_SITES
                    && p.emerged)
                .count(),
            688
        );
        for tray in &design.trays {
            for (i, a) in tray.slots.iter().enumerate() {
                for b in &tray.slots[i + 1..] {
                    assert!(
                        DVec3::from_array(*a).distance(DVec3::from_array(*b))
                            >= if tray.perimeter { 0.135 } else { 0.151 }
                    );
                }
            }
        }
        assert_eq!(farm.house.rooms[0].glazing, 0.22);
        assert!(design.palette["glass"][3] < 0.20);
    }

    #[test]
    fn sharpa_asset_has_unscaled_vendor_geometry_and_matching_pinching_datums() {
        use openusd::{sdf, usd::Stage, vt::Value};

        let assets =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/mars_greenhouse/assets");
        let stage = Stage::open(assets.join("sharpa_tool.usda").to_str().unwrap()).unwrap();
        let xyz = |id| {
            let path = sdf::Path::new(&format!("/AresSharpa/{id}")).unwrap();
            let prim = stage.prim(path).unwrap();
            let Some(Value::Vec3d(p)) = prim.attribute("xformOp:translate").get::<Value>().unwrap()
            else {
                panic!("{id}: missing mount translation")
            };
            DVec3::new(p.x, p.y, p.z)
        };
        assert_eq!(xyz("TCP"), rig::TCP_LOCAL);
        assert_eq!(xyz("Mount_Top"), rig::Port::Top.position());
        assert_eq!(xyz("Mount_SideA"), rig::Port::SideA.position());
        assert_eq!(xyz("Mount_SideB"), rig::Port::SideB.position());
        assert!(usd_bevy::authoring::prim_exists(
            &stage,
            "/AresSharpa/Hand/right_hand_C_MC/visuals/mesh_right_hand_C_MC_visual"
        ));
        assert!(usd_bevy::authoring::prim_exists(
            &stage,
            "/AresSharpa/Hand/right_index_DP"
        ));
        let hand = stage
            .prim(sdf::Path::new("/AresSharpa/Hand").unwrap())
            .unwrap();
        assert!(
            hand.attribute("xformOpOrder")
                .get::<Value>()
                .unwrap()
                .is_some_and(|attr| matches!(attr, Value::TokenVec(ops)
                    if ops.iter().all(|op| op.as_str() != "xformOp:scale")))
        );
        let pad = stage
            .prim(sdf::Path::new("/AresSharpa/Hand/right_thumb_elastomer").unwrap())
            .unwrap();
        assert!(
            pad.api_schemas()
                .unwrap()
                .iter()
                .all(|schema| schema.as_str() != "PhysicsRigidBodyAPI")
        );
    }

    #[test]
    fn refuses_remote_work_and_commits_the_repair_only_at_service_port() {
        let design = Design::load().unwrap();
        let mut farm = Farm::new(&design);
        farm.house.raise(Fault::Pump(0)).unwrap();
        let job = farm.dispatch(&design).unwrap();
        assert_eq!(job, Work::Repair(Fault::Pump(0)));
        assert!(farm.pick(&design, job, DVec3::ZERO).is_err());
        assert!(farm.house.tanks[0].pump_failed);
        assert!(
            farm.pick(&design, job, design.station("loop"))
                .unwrap()
                .is_none()
        );
        assert!(!farm.house.tanks[0].pump_failed);
        assert_eq!(farm.spares, design.spares - 1);
    }

    #[test]
    fn plants_and_resources_are_stepped_by_the_native_house() {
        let design = Design::load().unwrap();
        let mut farm = Farm::new(&design);
        let before = farm.house.plants().map(|(_, p)| p.biomass_g).sum::<f64>();
        let stock = farm.reserve_l;
        farm.advance(10_800.0);
        let after = farm.house.plants().map(|(_, p)| p.biomass_g).sum::<f64>();
        assert!(farm.house.power.supply_w > 100.0);
        assert!(farm.house.rooms[0].air.pressure_kpa > 70.0);
        assert!(after > before);
        farm.house.tanks[0].water_l = 220.0;
        let job = farm.dispatch(&design).unwrap();
        assert_eq!(job, Work::Refill);
        farm.pick(&design, job, design.station("loop")).unwrap();
        assert!(farm.house.tanks[0].water_l > 350.0);
        assert_eq!(stock - farm.reserve_l, farm.counts.watered_l);
    }

    #[test]
    fn planting_and_transplanting_require_a_real_payload() {
        let design = Design::load().unwrap();
        let mut farm = Farm::new(&design);
        let from = PlantId { tray: 0, slot: 0 };
        let to = PlantId { tray: 1, slot: 0 };
        let job = Work::Transplant {
            source: from,
            target: to,
        };
        let payload = farm.pick(&design, job, design.slot(from)).unwrap().unwrap();
        assert!(matches!(payload, Cargo::Plug(_)));
        assert!(farm.house.plant(from).is_none());
        assert!(farm.house.plant(to).is_none());
        farm.deliver(&design, job, payload, design.slot(to))
            .unwrap();
        assert!(farm.house.plant(to).is_some());
        let job = Work::Sow(from);
        let payload = farm
            .pick(&design, job, design.station("seed"))
            .unwrap()
            .unwrap();
        assert_eq!(farm.seed_stock, design.seed_stock - 1);
        farm.deliver(&design, job, payload, design.slot(from))
            .unwrap();
        assert!(farm.house.plant(from).is_some());
    }

    #[test]
    fn reaches_far_and_near_worksites_with_direct_handoffs() {
        let design = Design::load().unwrap();
        let mut motion = rig::Motion::new(&design);
        for site in [
            design.station("crate"),
            design.station("loop"),
            design.station("seed"),
            DVec3::new(design.rails[10] - 0.06, 1.16, -4.4),
            DVec3::new(design.rails[0] + 0.06, 1.22, 4.7),
        ] {
            motion.go(&design, site).unwrap();
            let mut steps = 0;
            while motion.busy() {
                motion.tick(0.02);
                motion.pose.inspect(&design).unwrap();
                steps += 1;
                assert!(steps < 10000);
            }
            assert!(motion.pose.tcp().distance(site) < 0.0005);
            let arm = motion.pose.controller;
            assert!(
                motion.pose.arms[arm]
                    .iter()
                    .any(|h| h.hold == rig::Hold::Tool(rig::Port::Top))
            );
        }
        assert!(motion.handoffs >= 12 && motion.rail_changes >= 12);
    }

    #[test]
    fn authored_kit_reopens_after_relocation() {
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("examples/mars_greenhouse/assets");
        let files = [
            ("ares_greenhouse.usda", "Ares"),
            ("habitat.usda", "AresGreenhouse"),
            ("crop_canopy.usda", "AresCropCanopy"),
            ("rail_arm.usda", "AresInchworm"),
            ("rail_carriage.usda", "AresRailCarriage"),
            ("rail_interface.usda", "AresRailInterface"),
            ("rack_mast.usda", "AresRackMast"),
            ("rack_leaf_lettuce.usda", "RackLeaf_lettuce"),
            ("rack_leaf_spinach.usda", "RackLeaf_spinach"),
            ("rack_leaf_radish.usda", "RackLeaf_radish"),
            ("rack_leaf_strawberry.usda", "RackLeaf_strawberry"),
            ("sharpa_tool.usda", "AresSharpa"),
        ];
        let directory = std::env::temp_dir().join(format!("ares-usd-test-{}", std::process::id()));
        std::fs::create_dir(&directory).unwrap();
        struct TestDirectory(PathBuf);
        impl Drop for TestDirectory {
            fn drop(&mut self) {
                let _ = std::fs::remove_dir_all(&self.0);
            }
        }
        let copy = TestDirectory(directory);
        for (file, _) in files {
            std::fs::copy(assets.join(file), copy.0.join(file)).unwrap();
        }
        for (folder, extension) in [("surfaces", "jpg"), ("leaves", "png"), ("sharpa", "usdz")] {
            std::fs::create_dir(copy.0.join(folder)).unwrap();
            for texture in std::fs::read_dir(assets.join(folder)).unwrap() {
                let texture = texture.unwrap();
                if texture
                    .path()
                    .extension()
                    .is_some_and(|ext| ext == extension)
                {
                    std::fs::copy(
                        texture.path(),
                        copy.0.join(folder).join(texture.file_name()),
                    )
                    .unwrap();
                }
            }
        }
        for (file, root) in files {
            let stage = openusd::usd::Stage::open(copy.0.join(file).to_str().unwrap()).unwrap();
            assert_eq!(stage.default_prim().unwrap().as_str(), root);
            if file == "ares_greenhouse.usda" {
                for path in [
                    "/Ares/Habitat/Habitat/Panel_End_1_4",
                    "/Ares/Habitat/WallAccess/rung_1",
                    "/Ares/Habitat/Looks/ceramic/Diffuse",
                    "/Ares/Plants/Looks/crop_strawberry/Diffuse",
                    "/Ares/Arm_Inspection/Head_A",
                    "/Ares/Arm_Working/Head_B",
                    "/Ares/Habitat/Habitat/RoofRail_2_HardenedRace_1",
                    "/Ares/Habitat/Habitat/StepDock_1_DatumRing",
                    "/Ares/Roof_Carriage_1/DatumRing",
                    "/Ares/Wall_Carriage_south_middle/Roller_2_1",
                    "/Ares/Grid_Trolley/DatumRing",
                    "/Ares/Habitat/Habitat/GridRotor_1_HardenedRace_1",
                    "/Ares/Habitat/Habitat/GridRotor_121_RotatingPlate",
                    "/Ares/Habitat/Habitat/GridRotor_193_RotatingPlate",
                    "/Ares/Habitat/Habitat/WallUpright_west_1_HardenedRace_1",
                    "/Ares/Rack_Mast/Spine_1",
                    "/Ares/Rack_Mast/Lift_HardenedRace_1",
                    "/Ares/Habitat/Habitat/Stack_3_Shelf_3_DrainDeck",
                    "/Ares/Stack_3_Shelf_3_Plant_3/Leaf_1",
                    "/Ares/Habitat/Habitat/LeafSouth_Shelf_1_DrainDeck",
                    "/Ares/Habitat/Habitat/LeafSouth_Shelf_2_DrainDeck",
                    "/Ares/Habitat/Habitat/LeafSouth_DrainDeck",
                    "/Ares/BerryNorth_Shelf_2_Plant_3/Leaf_1",
                    "/Ares/Working_Hand/Mount_Top",
                    "/Ares/Working_Hand/Hand/right_index_DP",
                    "/Ares/Working_Hand/Hand/right_thumb_elastomer",
                ] {
                    assert!(usd_bevy::authoring::prim_exists(&stage, path), "{path}");
                }
            }
        }
    }

    #[test]
    fn rail_races_fit_the_authored_rollers_and_dock_plane() {
        use openusd::{sdf, usd::Stage, vt::Value};

        let stage = Stage::open(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/examples/mars_greenhouse/assets/rail_interface.usda"
        ))
        .unwrap();
        let points = |part: &str| {
            let path = sdf::Path::new(&format!("/AresRailInterface/{part}")).unwrap();
            let mesh = stage.prim(path).unwrap();
            let get = |name| mesh.attribute(name).get::<Value>().unwrap().unwrap();
            let Value::Vec3fVec(points) = get("points") else {
                panic!("{part}: points")
            };
            let Value::Vec3d(p) = get("xformOp:translate") else {
                panic!("{part}: translation")
            };
            let shift = DVec3::new(p.x, p.y, p.z);
            points
                .iter()
                .map(|p| shift + DVec3::new(p.x as f64, p.y as f64, p.z as f64))
                .collect::<Vec<_>>()
        };
        for (side, sign) in [(1, -1.0), (2, 1.0)] {
            let rail = points(&format!("Guide/HardenedRace_{side}"));
            let mut profile: Vec<(f64, f64)> = rail.iter().map(|p| (p.y, sign * p.z)).collect();
            profile.sort_by(|a, b| a.0.total_cmp(&b.0).then(b.1.total_cmp(&a.1)));
            profile.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-8);
            let outer = profile
                .iter()
                .map(|p| p.1)
                .fold(f64::NEG_INFINITY, f64::max);
            assert!((outer - 0.064).abs() < 1e-7);
            for roller in 1..=2 {
                let wheel = points(&format!("Carriage/Roller_{side}_{roller}"));
                let mut gap = f64::INFINITY;
                for p in wheel {
                    if let Some(edge) = profile.windows(2).find(|e| p.y >= e[0].0 && p.y <= e[1].0)
                    {
                        let [(y0, z0), (y1, z1)] = [edge[0], edge[1]];
                        let z = z0 + (z1 - z0) * (p.y - y0) / (y1 - y0);
                        gap = gap.min(sign * p.z - z);
                    }
                }
                assert!(gap.abs() < 0.00005, "roller {side}/{roller}: {gap} m");
            }
        }
        let face = points("Carriage/DatumRing");
        let diameter = 2.0 * face.iter().map(|p| p.x.hypot(p.z)).fold(0.0, f64::max);
        assert!((0.199..0.204).contains(&diameter));
        assert!(face.iter().any(|p| p.y.abs() < 1e-7));
        assert!(face.iter().all(|p| p.y <= 1e-7));
        let body = points("Carriage/BridgeCasting");
        assert!(
            body.iter()
                .all(|p| p.x.abs() <= 0.161 && p.z.abs() <= 0.113)
        );

        let design = Design::load().unwrap();
        let installed = |prefix: &str, origin: DVec3, normal: DVec3, tangent: DVec3| {
            for side in 1..=2 {
                let id = format!("{prefix}_HardenedRace_{side}");
                let s = design.solids.iter().find(|s| s.id == id).unwrap();
                let q = glam::DQuat::from_array(s.q).normalize();
                let delta = DVec3::from_array(s.p) - origin;
                let offset = if side == 1 { -0.052 } else { 0.052 };
                assert!(((q * DVec3::X).dot(tangent).abs() - 1.0).abs() < 1e-6);
                assert!(((q * DVec3::Y).dot(normal) - 1.0).abs() < 1e-6);
                assert!((delta.dot(normal) + 0.196).abs() < 1e-6);
                assert!((delta.dot(q * DVec3::Z) - offset).abs() < 1e-6);
            }
        };
        for (i, &x) in design.rails.iter().enumerate() {
            installed(
                &format!("RoofRail_{i}"),
                DVec3::new(x, design.rail_y, 0.0),
                DVec3::NEG_Y,
                DVec3::Z,
            );
        }
        for guide in &design.wall_rails {
            installed(
                &format!("WallRail_{}", guide.id),
                DVec3::from_array(guide.origin),
                DVec3::from_array(guide.normal),
                DVec3::from_array(guide.tangent),
            );
        }
        installed(
            "GridTransfer",
            DVec3::new(0.0, 4.479, design.rack.mast_z),
            DVec3::NEG_Y,
            DVec3::X,
        );

        let stage = Stage::open(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/examples/mars_greenhouse/assets/rack_mast.usda"
        ))
        .unwrap();
        for (i, sign) in [(1, -1.0), (2, 1.0)] {
            let path = sdf::Path::new(&format!("/AresRackMast/Lift_HardenedRace_{i}")).unwrap();
            let race = stage.prim(path).unwrap();
            let Some(Value::Vec3d(p)) = race.attribute("xformOp:translate").get::<Value>().unwrap()
            else {
                panic!("lift race {i}: translation");
            };
            assert!((p.x - sign * 0.052).abs() < 1e-6);
            assert!((p.z + design.rack.mast_z + 0.196 - design.rack.dock_z).abs() < 1e-6);
            assert!(p.y - 1.75 < design.rack.level(0) - 0.105);
            assert!(p.y + 1.75 > design.rack.top + 0.105);
        }
    }

    #[test]
    fn orthogonal_wall_routes_ride_all_four_sides_and_keep_the_fixed_steps() {
        use design::AccessTour;
        let design = Design::load().unwrap();
        let mut motion = rig::Motion::new(&design);
        for tour in AccessTour::ALL {
            motion
                .tour(&design, tour)
                .unwrap_or_else(|e| panic!("{}: {e:#}", tour.name()));
            let mut deepest = false;
            let mut saw_overlap = false;
            let mut vertical = (f64::INFINITY, f64::NEG_INFINITY);
            let mut trolley = None;
            let mut n = 0;
            while motion.busy() {
                motion.tick(0.02);
                motion.pose.inspect(&design).unwrap();
                if let Some((arm, h)) = motion.pose.wall_contact() {
                    assert_ne!(motion.pose.controller, arm);
                    assert!(
                        motion.pose.arms[arm]
                            .iter()
                            .all(|h| !matches!(h.hold, rig::Hold::Tool(_)))
                    );
                    saw_overlap |= motion.pose.arms[arm].iter().all(|h| h.hold.supports());
                    deepest |= match tour {
                        AccessTour::Wall(side) => {
                            let rig::Hold::Wall(i) = h.hold else {
                                unreachable!()
                            };
                            assert_eq!(i, *trolley.get_or_insert(i));
                            assert_eq!(design.wall_rails[i].side, side);
                            let y = motion.pose.wall_y[i];
                            vertical.0 = vertical.0.min(y);
                            vertical.1 = vertical.1.max(y);
                            y < -1.99 * design.grid_pitch
                        }
                        AccessTour::Ladder => h.hold == rig::Hold::Step(3),
                        AccessTour::Rack | AccessTour::Grid => false,
                    };
                }
                n += 1;
                assert!(n < 20_000);
            }
            assert!(
                saw_overlap && deepest,
                "{} did not reach its survey station",
                tour.name()
            );
            assert!(
                motion.pose.wall_contact().is_none(),
                "surveyor did not return"
            );
            if matches!(tour, AccessTour::Wall(_)) {
                assert!(
                    vertical.1 - vertical.0 > 1.99 * design.grid_pitch,
                    "{} vertical stroke {vertical:?}",
                    tour.name()
                );
            }
        }
        assert!(motion.wall_transfers >= 4 && motion.step_transfers >= 8);
    }

    #[test]
    fn orthogonal_interlock_requires_a_matched_switch_and_stops_before_rotation() {
        let design = Design::load().unwrap();
        let mut pose = rig::Motion::new(&design).pose;
        let arm = 1 - pose.controller;
        let (_, trolley) = pose.anchor(arm);
        let dz = -pose.carriages[trolley];
        pose.carriages[trolley] = 0.0;
        for head in &mut pose.arms[arm] {
            head.frame.p.z += dz;
        }
        let node = design
            .crossing(None, pose.roof_mount(&design, trolley))
            .unwrap();
        pose.switch_yaw[node] = 0.67;
        assert!(
            pose.inspect(&design)
                .unwrap_err()
                .to_string()
                .contains("unaligned switch")
        );
        pose.roof_yaw[trolley] = 0.67;
        pose.inspect(&design).unwrap();
        pose.roof_x[trolley] = 0.02;
        assert!(
            pose.inspect(&design)
                .unwrap_err()
                .to_string()
                .contains("outside a switch")
        );
    }

    #[test]
    fn orthogonal_ceiling_route_slides_one_trolley_without_a_latch_change() {
        let design = Design::load().unwrap();
        let mut motion = rig::Motion::new(&design);
        motion.enable_collision_gate().unwrap();
        let unloaded = 1 - motion.pose.controller;
        let initial = motion.pose.anchor(unloaded);
        let mut across = (f64::INFINITY, f64::NEG_INFINITY);
        let mut onward = (f64::INFINITY, f64::NEG_INFINITY);
        let mut partial = false;
        motion.tour(&design, AccessTour::Grid).unwrap();
        let mut ticks = 0;
        while motion.busy() {
            motion.tick(1.0 / 120.0);
            let pose = motion.pose;
            pose.inspect(&design).unwrap();
            assert_eq!(pose.anchor(unloaded), initial);
            assert_eq!(pose.arms[unloaded][1 - initial.0].hold, rig::Hold::Free);
            let yaw = pose.roof_yaw[initial.1];
            let x = pose.roof_x[initial.1];
            if yaw > 0.001 && yaw < 1.569 {
                partial = true;
                let center = pose.roof_mount(&design, initial.1);
                let i = design
                    .crossing(None, center)
                    .expect("a turning trolley must be centered");
                assert!((pose.switch_yaw[i] - yaw).abs() < 1e-8);
            }
            if yaw > 1.569 {
                across.0 = across.0.min(x);
                across.1 = across.1.max(x);
            }
            if yaw < 0.001 && x.abs() >= design.grid_pitch - 1e-5 {
                let z = pose.carriages[initial.1];
                onward.0 = onward.0.min(z);
                onward.1 = onward.1.max(z);
            }
            ticks += 1;
            assert!(ticks < 7200);
        }
        assert!(partial);
        assert!(across.1 - across.0 > 1.99 * design.grid_pitch);
        assert!(onward.1 - onward.0 > 1.0);
        assert_eq!(motion.rail_changes, 0);
        assert!(motion.pose.switch_yaw.iter().all(|v| *v == 0.0));
        eprintln!(
            "One trolley, no latch change: X {:.3} m, new Z {:.3} m",
            across.1 - across.0,
            onward.1 - onward.0
        );
    }

    #[test]
    fn rack_grid_reaches_all_three_tiers_with_the_collision_gate() {
        let design = Design::load().unwrap();
        let mut motion = rig::Motion::new(&design);
        motion.enable_collision_gate().unwrap();
        motion.tour(&design, AccessTour::Rack).unwrap();
        let mut shelves = [false; 3];
        let mut latched_span = (f64::INFINITY, f64::NEG_INFINITY);
        let mut ticks = 0;
        while motion.busy() {
            motion.tick(1.0 / 120.0);
            let pose = motion.pose;
            pose.inspect(&design).unwrap();
            if let Some((arm, _)) = pose.rack_contact() {
                assert_ne!(arm, pose.controller);
                latched_span.0 = latched_span.0.min(pose.rack_x);
                latched_span.1 = latched_span.1.max(pose.rack_x);
            }
            if let Some(tier) = rack_level(&design, &pose) {
                shelves[tier] = true;
            }
            ticks += 1;
            assert!(ticks < 7200);
        }
        assert_eq!(shelves, [true; 3]);
        assert_eq!(motion.rail_changes, 2);
        assert!(latched_span.1 - latched_span.0 >= 0.35);
        assert!(motion.pose.rack_contact().is_none());
        eprintln!(
            "Rack inspection: all three tiers, {:.2} m transverse travel, {:.1} motion seconds",
            latched_span.1 - latched_span.0,
            ticks as f64 / 120.0
        );
    }

    #[test]
    fn rack_grid_harvests_from_a_side_top_deck_with_clearance() {
        let mut mission = Mission::from_design(Design::load().unwrap());
        mission.enable_route_guards().unwrap();
        mission.practice_faults = false;
        while mission.farm.sol < 2.5 && mission.farm.counts.delivered_kg == 0.0 {
            mission.step(0.10).unwrap();
        }
        assert!(
            mission.farm.counts.delivered_kg > 0.0,
            "no guarded harvest; last rejection: {:?}",
            mission.last_route_rejection
        );
        eprintln!(
            "Delivered {:.3} kg from a working top deck",
            mission.farm.counts.delivered_kg
        );
    }

    #[test]
    fn guarded_plan_does_not_publish_a_trajectory_into_a_blocked_worksite() {
        let mut design = Design::load().unwrap();
        let target = design.station("crate");
        design.solids.push(design::Solid {
            id: "Test_Obstructed_Station".into(),
            p: (target + DVec3::Y * 0.75).to_array(),
            size: [1.0, 0.92, 0.90],
            q: glam::DQuat::IDENTITY.to_array(),
            material: "steel".into(),
            layer: "solid".into(),
            shape: "box".into(),
        });
        let mut motion = rig::Motion::new(&design);
        motion.enable_collision_gate().unwrap();
        let home = motion.pose.tcp();
        assert!(motion.go(&design, target).is_err());
        assert!(!motion.busy());
        assert_eq!(motion.pose.tcp(), home);
    }

    #[test]
    fn complete_ares_run_sows_tends_harvests_and_recovers_faults() {
        let mut mission = Mission::from_design(Design::load().unwrap());
        let wilted = mission.farm.house.plants().next().unwrap().0;
        mission.farm.house.trays[wilted.tray].slots[wilted.slot]
            .as_mut()
            .unwrap()
            .alive = false;
        let limit = mission.farm.sol + 12.0;
        while mission.farm.sol < limit {
            mission.step(0.10).unwrap();
        }
        for work in [
            "sow",
            "transplant",
            "pollinate",
            "scout",
            "harvest",
            "refill",
            "clean_tank",
            "clear",
        ] {
            assert!(
                mission
                    .farm
                    .counts
                    .jobs
                    .get(work)
                    .is_some_and(|count| *count > 0),
                "no {work} completed; jobs {:?}; last rejection {:?}",
                mission.farm.counts.jobs,
                mission.last_route_rejection
            );
        }
        assert_eq!(mission.farm.counts.jobs.get("repair"), Some(&3));
        assert_eq!(mission.farm.house.faults.len(), 0);
        assert!(mission.farm.counts.delivered_kg > 2.0);
        assert!(mission.farm.reserve_l < mission.design.water.reserve_l);
        assert!(mission.farm.house.plants().count() > 10);
        assert!(mission.motion.handoffs > 100 && mission.motion.rail_changes > 100);
        assert!(mission.motion.min_gap.0 > 0.38);
        assert_eq!(
            mission.surveys.iter().map(|s| s.route).collect::<Vec<_>>(),
            design::AccessTour::ALL
        );
        assert_eq!(mission.drive.failovers, 1);
        assert!(mission.drive.held_seconds > 0.30);
    }

    #[test]
    fn failed_head_holds_every_latch_and_resumes_the_original_plan() {
        let mut mission = Mission::from_design(Design::load().unwrap());
        mission.practice_faults = false;
        mission.step(0.1).unwrap();
        for _ in 0..15 {
            mission.step(0.025).unwrap();
        }
        assert!(mission.motion.busy());
        let position = mission.motion.pose;
        let leader = position.controller;
        mission.cut_computer();
        for _ in 0..14 {
            mission.step(0.025).unwrap();
            assert_ne!(mission.drive.hold_mask, 0);
            assert_eq!(mission.motion.pose.tool.p, position.tool.p);
            for arm in 0..2 {
                for head in 0..2 {
                    assert_eq!(
                        mission.motion.pose.arms[arm][head].hold,
                        position.arms[arm][head].hold
                    );
                    assert_eq!(
                        mission.motion.pose.arms[arm][head].frame.p,
                        position.arms[arm][head].frame.p
                    );
                }
            }
        }
        for _ in 0..20 {
            mission.step(0.025).unwrap();
        }
        assert_eq!(mission.drive.hold_mask, 0);
        assert_eq!(mission.drive.leader(leader), 1);
        assert_eq!(mission.drive.failovers, 1);
        assert_ne!(mission.motion.pose.tool.p, position.tool.p);
    }
}
