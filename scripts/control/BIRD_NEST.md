# Camera-guided nest demonstration

The demo moves the Kubota and mounted Knoche harrow to ENU `(60, 60)` inside
the harvested field, away from the central farm track. It places the nest
16 m ahead, 0.9 m to one side, with three tilted eggs by default.

The Rerun layout contains exactly two vertically stacked views: 3D above and
the larger RGB front camera below. The image is fitted to its full pixel bounds;
projected wheel paths are clipped to those bounds. Both views show the original
driving line. No depth pane or telemetry dashboard is opened.
The nest and bird boxes use a single bright pink stroke. They and their
labels appear only in the Rerun camera. The Gearbox viewport uses its
built-in follow mode on the Kubota.

## Run

For a screen recording of the nest pass, animated birds, headland U-turn
and next row, run from any directory:

```sh
/home/bresilla/data/code/robolibs/gearbox/scripts/record-birds.sh
```

Or, inside the checkout, use `oslo make bird-recording`. This builds the
native binaries and ondrive binding, refreshes measured machine geometry,
opens or reuses the dedicated Gearbox instance and Rerun viewer, and starts
a ten-second countdown **after** the live camera is ready. Start your screen
recorder during that countdown. The full sequence then runs automatically.

`scripts/record-birds.sh --countdown 20` gives more preparation time.
Ctrl+C brakes and releases the tractor. On completion it stops and leaves
the windows open; run the same command again for another take. Each take
gets a new directory under `target/bird-nest/recordings/`, with readiness,
trace, safety reports and screenshots. Existing nonempty output directories
and simultaneous recording controllers are rejected. The script does not
start the screen recorder itself.

### Headless split-screen test

Install the export viewer in an isolated environment, then run the smoke
recipe from this checkout:

```sh
uv venv target/bird-nest/rerun-export-0.43.1
uv pip install --python target/bird-nest/rerun-export-0.43.1/bin/python rerun-sdk==0.43.1 Pillow==12.0.0
oslo make bird-split-smoke
```

This records a short tractor roll, not the full nest and flock run. No desktop
windows are opened. In `target/bird-nest/split-smoke/`, each take contains
`gearbox.mp4` and `rerun.mp4` (960×1080 each), plus `split-test.mp4` (1920×1080,
30 fps) and the replayable `rerun.rrd`. The native recorder writes
`gearbox-native.sim-time.csv`; the exporter uses those frame timestamps to seek
the Rerun viewer on the same simulation timeline. The regular launcher keeps
its original Rerun version.

`oslo make bird-cinema` uses the same headless export for a short film of the
first nest pass. It stages the flock before recording, follows the harrow
through the lift, raised pass, and lowering, then shows the intact nest and
orbits the staggered takeoff. The camera boxes and Rerun bird markers are
limited to 15 m and to the current RGB image. The movie, raw takes, and shot
timings are saved under `target/bird-nest/cinema/`.

`oslo make bird-cinema --args='--full'` records the continuous sequence: the
first nest, the flock takeoff and wait, the actual field-end turn, and the
second nest stop, lift, pass, lower and return to work. The 24 birds start in
front and move into their approach paths before the controller reaches them.
Seven lift off in succession; the added birds stay off the tractor's line.
The two views remain locked to the same simulation timeline. Outputs are in
`target/bird-nest/full-film/`, with the stitched `full-nest-and-flock.mp4`
and the individual Gearbox and Rerun panels.

The launcher only resets the selected dedicated demo scene, refuses unrelated
object IDs and restarts that instance if its binary is stale or it was started
without RGB-only cameras. It reuses
Rerun on port 9876; `--rerun-port` or `--connect` can select another viewer.
No extra Rerun dashboards or sensor panes are started.
The Gearbox **Clear** button and API `clear(scope="all")` also restore worked
ground: harrow ridges, work maps, tyre tracks and worked-area history are reset
without changing the field layout, roads or terrain. Clearing only machines,
props or markers preserves that ground history. The reset keeps existing GPU
image handles and clears their contents, including the CPU mirrors and trail
history used for later stamping.

`oslo make test-field-reset` checks CPU state; `test-field-reset-gpu` reads back
both native map formats after clearing, including partial rows and strips.
`test-field-reset-live` drives a real harrow in a dedicated offscreen instance.
The inspected before/after captures in `target/field-clear/20261129-203542/`
show a 128 m² coarse worked-area sample preserved by scoped clears and restored
to stubble by full Clear.
The launcher supervises the controller in a separate process. Closing Gearbox
or disconnecting Rerun aborts the take, stops the controller and requests an
emergency zero-velocity command if Gearbox remains available. Transport stalls
cannot keep the launcher waiting forever. `controller.log` retains its output;
`launcher-error.json` records failed or interrupted takes.
Startup checks that the compositor answers before selecting a display socket.
If the simulator fails before the controller starts, `startup-error.log`
includes the CLI error and fresh native log tail.
`target/bird-nest/label-launch-check/` contains the verified startup and
camera/viewport captures after passing a stale Wayland socket. The launcher
selected `wayland-1`, opened Gearbox and Rerun, and reached camera readiness.
The test was stopped after nest detection and the first lift; it was not a
complete recording.

Machine discovery retries individual transport timeouts during USD loading,
using a monotonic polling deadline. Authentication and decoding failures are
not retried. `oslo make test-bird-recording` includes the client regression tests.
The startup-timeout regression was checked through tractor/harrow loading,
the live camera and countdown in `target/bird-nest/startup-timeout-check/`;
that check was intentionally interrupted before movement, leaving the tractor
braked. It is startup evidence, not a completed autonomous take.

The bird phase drains camera and tractor pose streams while the bird pose
requests are in flight. A control interval above three simulation seconds
brakes and resets the MPC warm start and bird velocity estimates instead of
terminating the take. Shorter intervals use the measured elapsed time for
bird prediction and braking distance, without resetting the tracker.
Movement requires three timely samples, a stopped tractor, and a continuously
clear corridor for 0.35 simulation seconds. TF older than one wall second brakes for recovery;
three seconds without TF aborts. Invalid timestamps, missing bird poses and
clearance violations still abort. `birds-report.json` records
`control_interval_resets`, `max_control_interval_s` and `tf_holds`.
The bird pose requests run together through persistent workers and independent request clients,
then the controller reads their measured poses and refreshes tractor TF.

An attachment request can complete while its response times out; a retry then
reports that the harrow is already attached. Setup accepts that exact response
only after verifying the harrow is on the tractor's rear three-point hitch.
Other attachment failures still abort. Native logs from the field-clear test
confirmed this can happen even in a fresh instance, not just a repeated take.

Use the repository's Nix environment. Start a dedicated Gearbox instance:

```sh
GEARBOX_PHYSICS_BACKEND=cpu GEARBOX_RENDERER=pbr GEARBOX_NO_SENSOR_SHADOWS=1 \
  GEARBOX_RGB_ONLY_CAMERAS=1 \
  oslo make run --args='--name bird-nest-demo --detach'
oslo make bird-nest-machine-geometry
oslo make test-bird-nest-control
oslo make bird-nest-demo
```

The demo creates its own Rerun stream. Do not run a separate `rungear` bridge
for this example. To use an existing Rerun viewer instead of opening one:

```sh
oslo make bird-nest-demo --args='--connect=rerun+http://127.0.0.1:9876/proxy'
```

Options include `--eggs=2..5`, `--distance=16`, `--offset=-0.9`,
`--output=target/bird-nest/live`, and `--timeout=300` (wall seconds).
`--setup-only` displays the scene and projected paths while keeping the
tractor braked until timeout or interruption.

Only use the dedicated instance: the script clears its old demo scene and
refuses to clear an instance containing unrelated object IDs. Interrupting
the script brakes and releases the tractor; it does not lower a raised
harrow onto a nest.

## Sequence

1. Cruise with the implement lowered.
2. Project the nest's measured world position into the RGB frame and
   intersect its image box with the projected four-wheel footprint strips.
3. Shift smoothly sideways to center the nest between the tyres, finishing
   the turn before the front wheels reach it.
4. Brake before the front discs reach the nest; wait for the tractor to stop.
5. Lift the hitch and verify clearance from live disc transforms.
6. Drive with the harrow raised until the rearmost disc/roller envelope has
   cleared the nest by 0.8 m.
7. Brake and lower to the measured working height.
8. Return smoothly to the original driving line over 8 m, then settle for at
   least 2 m until cross-track error is below 0.10 m and heading error below
   0.04 rad.
9. Continue on that line for another 5 m and require renewed soil-work activity
   and an increase in worked area.
10. Yield to the crossing bird, then work to the end of the harvested wheat.
11. After the full harrow clears the field boundary, raise it, follow an
    8 m radius U-turn, then align on the adjacent row and lower it. Once the
    arc ends, only straight-row steering is used. If alignment cannot settle
    before the nest, the tractor brakes rather than returning to the arc.
12. Stop for the four-egg nest under an outer disc track, beyond the tyres.
    Lift the harrow, drive straight past the nest, lower it after the last
    roller clears, and resume tilling on the same row.

## Measurements and limits

- The native TF root uses USD Z-up world axes. It is converted to site ENU;
  machine-specific odometry datums are not mixed with prop world positions.
- Projection uses the live camera-link transform, image dimensions and FOV.
  The camera transform is interpolated at the RGB frame's simulation time.
- Wheel paths are a constant-curvature prediction using measured yaw rate,
  speed, tyre widths and a local ground plane fitted to wheel contact heights.
- Wheel safety uses all four live, oriented tyre footprints, the full tyre
  radius, a 0.19 m nest radius and a strict 0.15 m clearance threshold.
- Disc measurements use the actual USD collider centers/radii. Rotating a
  spherical collider does not rotate an enclosing cube into a larger bound.
  The geometry manifest is checked against both machine asset hashes.
- Passing requires more than 0.35 m vertical clearance above the nest. The
  first movement after lifting requires a further 0.025 m margin.
- Missing/late image overlap, incomplete centering, stale TF, failed lift/lower,
  loss of clearance or failure to resume tilling aborts the drive and brakes.
- The nest is loaded 2 mm above the terrain origin so it remains a static
  collider rather than entering the generic grounded-prop gravity settling path.

No recognition stream or vision model is used. The pose-projected nest box
gates the maneuver; the prop's known world pose supplies the target and the
safety checks. This is a simulator demo, not a safety-qualified controller
for real machinery.

## Evidence

The output directory contains `setup.json`, timestamped `trace.jsonl`,
`report.json`, and viewport/camera captures before the side-step, during straddling,
with the implement raised, passing overhead, returning to the line and after resuming.
Gearbox keeps following the tractor; there is no automatic close-up or look back.
Check `completed`
and `error` in the report; asset validation or unit tests alone do not prove
the live maneuver passed.
`headland-report.json` and `headland-trace.jsonl` cover the measured field
edge, the U-turn and the straight stop/lift/pass at the second nest. The
report records tyre clearance, vertical clearance with the discs over the
nest, and deviation from the return row.

`oslo make test-bird-flock-live --args='--headland-only'` exercises the native
headland and second-nest maneuver with the slow, uneven control intervals
recorded in the desktop take. It skips the flock and first nest pass.

In the newer sequence, `10-headland-u-turn.png` shows the follow camera
outside the wheat field, `11-next-row-nest-camera.png` shows the nest beside
the wheel paths, and `11c-discs-over-side-nest.png` shows the raised pass.

The full take `target/bird-nest/recordings/closer-birds-check-02/` completed
the nest and moving-bird phases. Its closest stationary bird wait was 1.790 m,
with 25 stopped waiting samples, one resume and 247 native camera detections.
The bird phase used the unchanged camera view and original driving line;
`06-yielding-to-moving-birds-camera.png` shows the closer bird in the foreground.
