# Ares: an arm-managed Mars greenhouse

From the Gearbox root:

```sh
oslo make run-mars-greenhouse
oslo make test-mars-greenhouse
oslo make test-mars-rail
oslo make test-mars-rack
oslo make test-mars-orthogonal
oslo make test-mars-ik-gpu
oslo make check-mars-greenhouse --guarded --sols=2.5
```

Ares runs inside Gearbox's regular window, not in a separate viewer. From any Mars world in Gearbox, open **Farm → Load Ares greenhouse** to add it to the current viewport. Orbit with the primary mouse button, pan with the middle button, and zoom with the wheel, just as in other Gearbox scenes. The normal Gearbox play/pause button controls the arm simulation.

Eleven three-tier racks run along each glazed side wall. The two rows leave a clear center roughly six metres wide, with no island tables or crosswise racks. The greenhouse starts with 3,896 live plants across 66 decks. The lower shelves have their own channels, supply and return lines, and recessed LEDs beneath the deck above. Two dual-ended arms serve the open top decks and the side-mounted air and water equipment. The rear lift route inspects all three decks of the end rack on the right without harvesting. All plants use the same live growth, lighting, and nutrient model.

The ceiling is an eleven-by-eleven square grid with a 1.25 m pitch on both axes. All four walls use the same pitch horizontally and vertically. A flush quarter-turn switch holds the trolley at a crossing, turns its wheel races 90°, and aligns them with the perpendicular rail before travel resumes. A swivel keeps the arm's dock orientation unchanged while the trolley chassis turns. The same head stays latched to the same trolley for both axes. The drive, lock, and alignment checks are kinematic; brake load and motor torque are not simulated.

The roof and wall rails share a 128 mm-wide guide profile and a compact carriage with four captured V-rollers, an encoder pickup and one recessed dock. The Sharpa Wave stays with the partner during an unloaded access route. One wall also has four fixed seats using the same dock face. The small wrist adapter has one working flange and two temporary capture saddles.

The north end has a separate mast for the rack inspection. The arm transfers from the roof, rides the mast sideways, then reaches into each of the three decks of the end rack from behind. The live Gearbox example queues the ceiling X/Z route at startup.

Each arm models a computer at either end. If the leader stops responding, commands pause and the latches hold. Only a standby with current feedback may take over. The default run injects head-computer, pump, fan, and water-leak faults and schedules the five access routes.

The inchworm arms use Molla's seven-axis HJCD-LM pose solver. The dock-roll, transverse pitch, and tube-roll axes are spaced apart on both ends. Each head can become the kinematic base without changing the physical joint configuration. The nine visible arm assemblies and the attached tool follow forward kinematics. The live planner tests the proposed path against bounds for the individual arm assemblies, tool, payload, and fixed equipment. It refuses paths with insufficient clearance, holds the current latches, and considers other work rather than forcing the move. A carry path is planned before taking anything out of a tray. The live planner uses the CPU solver; the Vulkan test exercises the same Ares articulation in a batch.

The **Farm** tab shows the current operation, tank and harvest totals, handoffs, and head failovers. **Ceiling X/Z grid** queues the ceiling lane change; **Grid and rack lift** queues the three-deck inspection. The same tab can frame the greenhouse, toggle the cutaway, queue wall or fixed-step routes, and inject faults. **Frame greenhouse** sets the normal Gearbox view once; the mouse stays in control afterward.

## USD assets

Open **`assets/ares_greenhouse.usda`** for the assembled inspection pose. Keep its sibling stages, `sharpa/`, `surfaces/`, and `leaves/` together. The kit uses local data only.

| Asset | Contents |
| --- | --- |
| `habitat.usda` | Clear glazing, roof grid, three-level nutrient-film racks, LED fixtures, airlocks, insulated crown and thermal service equipment |
| `crop_canopy.usda` | Photographic crop meshes at the startup planting positions, referenced by the inspection assembly only |
| `rail_arm.usda` | Inchworm arm with compact camera-equipped docking heads, separate roll and pitch cartridges, tapered structural tubes, and opposed elbow rotors |
| `rail_carriage.usda` | Compact bogie with four grooved steel rollers, an encoder pickup, bumper pads, and a recessed docking face |
| `rack_mast.usda` | Traveling rack-side mast, floor-guide followers, captive vertical races and position scale |
| `rack_leaf_*.usda` | Portable lettuce, beet, radish, and strawberry foliage prototypes for the inspection assembly |
| `rail_interface.usda` | The same carriage assembled on a short rail section for close inspection of the races, mounting saddles, and end stops |
| `sharpa_tool.usda` | Unscaled Sharpa Wave right hand, Ares wrist adapter, capture saddles and calibrated thumb/index pinch point |

The static assembly is for inspection; the running example loads the same component USDs and moves the arms, 22-DOF hand and carriages. Molla solves thumb/index pinch targets at the authored TCP. The live hand plays joint-limited FK between open and pinch poses; it does not simulate tactile forces. Both inspection and live crops use photographed leaf meshes, and the live meshes change with species, growth and condition.

```sh
oslo make assets-mars-greenhouse
oslo make render-mars-review
oslo make render-mars-usd --asset=interior
oslo make render-mars-usd --asset=service
oslo make render-mars-usd --asset=arm
oslo make render-mars-usd --asset=rail
oslo make render-mars-usd --asset=hand
oslo make capture-mars-greenhouse --shot=hands --event=handoff --output=target/ares/handoff.png
oslo make capture-mars-greenhouse --shot=hands --event=ladder --output=target/ares/ladder.png
oslo make capture-mars-greenhouse --shot=rack --event=rack --at=0 --guarded --output=target/ares/ares-three-tier-lift.png
oslo make capture-mars-greenhouse --shot=aisle --at=0 --output=target/ares/ares-two-sides.png
oslo make capture-mars-greenhouse --shot=grid --event=grid --at=0 --guarded --output=target/ares/ares-square-slide.png
oslo make capture-mars-greenhouse --shot=grid --event=grid-turn --at=0 --guarded --output=target/ares/ares-square-turn.png
```

Asset renders go to `target/ares/usd-ASSET.png` by default. Oslo Lua can regenerate the kit and the shared layout manifest; the tests check reproducibility and open the kit from a relocated copy.

The arm exterior takes its cues from the [GITAI IN2](https://gitai.tech/wp-content/uploads/2023/04/Inchworm-IN2-datasheet.pdf); its housings were built around the Ares articulation rather than retargeting another robot's kinematics. The enclosed, LED-lit growth room and separate air, root-zone, and service systems draw on [DLR's EDEN ISS](https://www.dlr.de/en/research-and-transfer/projects-and-missions/eden-iss/the-eden-iss-greenhouse) and the [NASA/University of Arizona greenhouse prototype](https://www.nasa.gov/science-research/lunar-martian-greenhouses-designed-to-mimic-those-on-earth/). Ares uses three-tier nutrient-film growing racks; it is not a replica of EDEN ISS.

The in-plane junction uses the same mechanical principle as [industrial four-way overhead monorail turntables](https://www.overheadlifting.org/adding-switches-curves-to-monorails-increases-material-movement-flexibility/): the rail deck and captured trolley turn together. No support transfer is part of changing axes inside the grid. The separate ceiling-to-wall docking routes still have to pass the collision guard before they run.

The arm and latches are kinematic models. The obstacle check uses sampled collision volumes, not exact collision against every rendered triangle or plant. Unobstructed motion tests and guarded route acceptance are separate checks. This example does not qualify loaded climbing, physical computer redundancy, or the enclosure as a pressure vessel.
