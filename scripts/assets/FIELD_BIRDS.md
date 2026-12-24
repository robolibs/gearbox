# Animated field birds

Asset: `bin/gearbox/assets/animals/lapwing/lapwing.usdz`.
Editable layer: `bin/gearbox/assets/animals/lapwing/lapwing.usda`.
Blender source: `bin/gearbox/assets/animals/lapwing/lapwing.blend`.
Generator: `scripts/assets/lapwing_rebuild.py`.

The replacement lapwing has a continuous body/neck/head mesh, individual
layered contour and flight feathers, glossy eyes, a curved crest, bill,
scaled legs, toes and claws. A 16-joint armature skins the geometry.
It is authored in metres, Z-up, with
local +X forward. `/bird` has the native USD `motion` variants `idle`, `walk`,
`peck` and `flap`. Each selects a two-second, 24 Hz sampled UsdSkel cycle.
Ground poses use a folded feather set; flight selects the fully spread set.
There is no authored takeoff/landing transition between these sets.
Grounded feet use two-bone IK while the neck and body bend to peck.
The Blender actions drive feather-set visibility as well as the bones.
The kinematic rigid body has a spherical collision proxy.

```sh
oslo make field-bird-asset
oslo make test-field-bird-asset
oslo make bird-motion-deps
oslo make test-bird-kinematic
oslo make test-bird-mpc
```

The four close-up pose renders and validation report are in
`target/bird-nest/lapwing-rebuild/`. The package contains a binary USD layer
with vertex colors and materials, no external textures or mesh dependencies.
Validation compares the packaged USD skinning against Blender's evaluated
mesh positions, checks loops/bindings and reopens an isolated copy.
Native tests open the stage with `openusd_schemas::schema_registry()`;
plain `Stage::open` does not register the typed skeleton schemas.
The Python extension is built directly from `../ondrive`, not a substitute
Python controller. Build the simulator after changing the native loader or
kinematic synchronization.

## Asset review checkpoint

The replacement has passed package isolation, all four motion loops, skin
weights, grounded-foot checks and Blender/USD evaluated-mesh comparison
(maximum sampled error below 0.2 micrometres). The peck reaches 2.32 mm
above the ground. The native reader samples all four variants and builds
their GPU skinning palettes. The wait-only controller tests cover long-interval
braking/recovery as well as corridor waiting and original-line tracking.

`hero.png`, `walking.png`, `pecking.png` and `wings.png` are the close-up
review deliverables. The new birds were subsequently spawned by the recording
launcher: `target/bird-nest/recording-check-01/06-yielding-to-moving-birds-camera.png`
shows the replacement meshes in the native camera. That take completed the
nest pass and exercised stationary bird waiting followed by line resumption.
Both Gearbox and Rerun closed before that take's final bird report. The launcher
now supervises its controller in a separate process and aborts if either
application disconnects.

`target/bird-nest/recordings/closer-birds-check-02/` subsequently completed both
phases. The tractor approached before waiting: the closest stationary wait
clearance was 1.790 m, versus approximately 9 m in the earlier run. It recorded
25 stationary waiting samples, 247 native bird detections, and one resume on
the original line. Minimum whole-rig clearance was 1.572 m; maximum line error
was 0.00724 m. Parallel pose requests reduced the maximum control interval to
0.692 s, with no interval resets. The actual camera capture
`06-yielding-to-moving-birds-camera.png` was inspected; no camera zoom or FOV
change was used. This is a completed simulator take, not real-machine safety
qualification.

## Demonstration

With a dedicated Gearbox instance already running:

```sh
oslo make bird-field-demo --args='--output=target/bird-nest/field'
```

Use `--connect=rerun+http://127.0.0.1:9876/proxy` for an existing Rerun viewer.
Only the 3D pane above and the full-image RGB pane below are used. Camera
frames are JPEG-compressed before streaming to bound recording bandwidth.
Bird and nest boxes use a single bright pink stroke and appear only
in the camera pane.

The nest protection sequence runs first. Fourteen lapwings then populate the
field: six walking, four pecking and four flying. One walker lingers in the
swath and a low flyer approaches from the right. The three other flyers circle
off the driving line. The crossing flyer climbs into a continuous turn instead
of hanging at the end of its crossing. The crossing walker also keeps moving
once off the line. Flying paths vary in altitude and turn the bird toward its
direction of travel. Root motion places them in the world; their USD skeletons
provide the wingbeats and steps. They keep moving during the final-view hold.

The two crossing birds use the unchanged detailed USDZ. The other twelve use
`bin/gearbox/assets/animals/lapwing/lapwing_flock.usdz`, with the same rig,
materials, collider and motion clips at 48,858 instead of 370,160 triangles
per bird. Rebuild the lighter package with `oslo make lapwing-flock-asset`
after modifying the original rig or geometry.

`ondrive.ObstacleTracker` receives measured scene positions and estimates
velocities. The low flyer turns away and climbs as the tractor approaches.
The walker stays in the swath until the controller has yielded and measured
the tractor stationary for 0.8 simulation seconds, then scurries aside.
Both leave without teleporting and stay off the line. MPC cruises at 2.1 m/s
before and after the stop. The wait gate includes the **mounted harrow** and
releases after 0.35 simulated seconds continuously clear.
MPC tracks the unchanged line with Ackermann limits; bird obstacles never
generate a steering detour. Completion requires staying within 0.20 m and
0.08 rad of the line. The nest's earlier side-step remains separate.
Independent measured bird-to-rig clearance must stay above 0.25 m.

`report.json` covers the nest phase; `birds-report.json` and
`birds-trace.jsonl` cover the moving-obstacle phase, including boxed-frame
counts, elapsed time, the deliberate stop, and measured travel for each
walker and each flyer in the second half of the pass. `--birds-only` resumes
from a successfully completed nest scene using the same output directory.

The full recording continues through an 8 m radius U-turn beyond the wheat
field boundary. On the next row the tractor stays on the line and stops to
lift over a nest outside the tyre tracks but inside the harrow pass. The flock
continues to animate during the turn and the lift.

`oslo make test-bird-flock-live --args='--birds-only'` checks just the bird
phase in a dedicated offscreen instance. In
`target/bird-nest/flock-checks/20261129-221903/`, all fourteen birds loaded and
the tractor completed the phase after stopping and resuming on its line.
Every walker travelled at least 33.9 m and every flyer travelled at least
74.9 m after the first 27 simulation seconds. Minimum rig clearance was
1.376 m. The run recovered from one brief TF interruption. The native camera
captures and original Rerun layout recording are in the same directory.

The updated scatter run `target/bird-nest/flock-checks/20261129-223822/`
completed the same 53 m bird pass in 29.5 simulation seconds and 66 wall
seconds (previously 79 simulation seconds and approximately 253 wall seconds
in the same offscreen fixture). Both crossing birds scattered, there were no
yield or TF hold samples, and minimum rig clearance was 1.379 m. The camera
logged 86 frames with same-sample recognition boxes. The nest pass completed
with the new free-cruise speed in the full check `20261129-223353/`.

The deliberate-stop run `target/bird-nest/flock-checks/20261129-225152/`
completed the bird phase in 32.6 simulation seconds. It recorded one resume
and 2.29 seconds from the first to last stationary yield sample, with no TF
holds or control resets. `06-stopped-for-bird-camera.png` and
`07-bird-cleared-camera.png` show the stop and resumption with camera boxes.

The RGB-only run `target/bird-nest/flock-checks/20261129-232019/` completed
both phases without recognition. It logged 98 frames with a projected nest
box, 189 with projected bird boxes, one bird stop and resume, and no control
interval resets or TF holds. The same capture names show the pink boxes.

## Simulation contracts

- These are prescribed kinematic actors, not freely flying aerodynamic bodies.
- Tracking positions come from the simulator scene API. For each RGB frame,
  the camera transform and bird positions are interpolated at the frame's
  simulation time, then 3D bounds are projected and clipped into image boxes.
  Rerun only draws 3D bird markers for those same in-frame birds. The nest
  uses its static measured world position. No detector or recognition stream
  is used.
- Future scripted bird paths are not passed to MPC. Predictions are estimated
  from successive observed positions.
- Birds remain conservative 2D obstacles regardless of altitude. The three
  circling flyers stay off the driving corridor.
- The demo uploads short rolling world paths with their simulation timestamps.
  The native loader interpolates each bird's translation and heading every
  frame, blends path updates, and advances the USD clip on the same simulation
  clock. Kinematic bodies and collision proxies follow the interpolated root.
- This is a simulator example, not a safety-qualified wildlife controller.
