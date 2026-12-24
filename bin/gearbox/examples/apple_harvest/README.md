# Orchard apple harvest

```sh
oslo make test-apple-harvest
oslo make check-apple-fleet --seconds=78
oslo make record-apple-harvest
oslo make record-apple-harvest --output=/tmp/apple-preview.mp4 --seconds=35
oslo make record-apple-harvest --output=/tmp/fleet-preview.mp4 --seconds=7 --fleet-preview
```

The full recording is `~/Videos/gearbox/apple_suction_demo.mp4`. The recorder advances eight 240 Hz physics steps per running frame at 30 fps. The leak inspection pauses physics without speeding up the parts before or after it.

`STEM_SNAP` reports tension, bending, torsion, and the stem angle from vertical at failure. `LEAK_INSPECT` reports the pressure, sealed rim fraction, and obstructions on the selected sightline. `ORCHARD_SUMMARY` reports deliveries, distinct trees, elapsed physics time, and whether the original load stayed inside the first bin.

`CUP_FLEX` measures the live FEM lip displacement relative to the unloaded cup in its collar frame. `PLACE_VENT` reports fruit speed and clearance over the liner or the existing fruit pile. The placement controller keeps vacuum on until the fruit is aligned and stable near that support.

The orchard has 14 rows with 35 tree positions per row. Three work-zone trees run the live branch and foliage solvers; the other 487 use shared meshes and three foliage detail levels. Fruit mounts use real branch-surface sockets and angled peduncles, with the stem rest frame carried by each live branch. The visible peduncle connects the branch and fruit sockets until abscission.

The demo opens with two apples on the first tree. It shows a successful pick, a failed seal on the second apple, and a short base reposition before retrying that same apple. It tracks successful bin placements before clearing the first tree.

One 60 Hz Molla Vulkan batch solves the primary arm and 16 individually targeted field arms. The field bases are staggered in twelve aisles across the whole orchard. Ten more wheel-driven transporters carry slatted bins along separate lane-center runs, while the two foreground shuttles continue to perform live fruit handling. Background cargo is visual. `FLEET_TRANSPORT` reports the number of patrolling units and their traveled distances.

IK adds local avoidance objectives. A separate path guard uses convex hulls of the actual Gen3 CAD links and chassis/mast/tool envelopes to check nonadjacent pairs on both joint commands and the primary arm's integrated state. The guard excludes connected joint interfaces. Clearance telemetry is for those shapes, not a guarantee of contact-free operation against every branch, other robot, or object.

Wood uses angle-compliant limb bonds and capsule contacts between branches, against the arm, and against carried fruit. Connected junctions and overlapping segments in the settled tree are excluded from branch-to-branch contact. The leaf attachment break threshold is separate from the petiole stiffness. The nearby background leaves use wind-driven GPU deformation; those background trees do not participate in rigid-contact physics. Visual inspection is still needed for the foreground: capsule and blade contacts do not establish exhaustive mesh-level non-intersection.
