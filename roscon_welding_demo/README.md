# Dual-arm steel-frame welding

[![Dual-arm welding in RViz](docs/images/steel_frame_demo.png)](docs/videos/welding_showcase_15s.mp4)

[15-second showcase](docs/videos/welding_showcase_15s.mp4) ·
[20-second planner explanation](docs/videos/welding_planners_20s.mp4)

This package contains one demo: two ABB IRB1300 robots facing each other across
one shared steel-frame fixture, planning **six long welds—three per robot**. Robot 1 is at the world
origin; robot 2 is at `(2.0, 0.9, 0)` m, rotated 180 degrees. Both arms weld
simultaneously along plate-to-beam joints. I-beam webs/flanges, cross-members, supports,
bolted brackets and bolt heads all participate in collision checking. Yellow
robots, opaque steel surfaces, blue-white arc glow, sparks and orange weld beads
provide an industrial preview inspired by the reference image. Arc effects are
illustrative; they do not simulate welding physics.

Source license: [Apache 2.0](LICENSE); robot attribution is in
[roscon_description/NOTICE.md](../roscon_description/NOTICE.md).

## Run

From the ROS 2 Jazzy workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to roscon_welding_demo
source install/setup.bash
ros2 launch roscon_welding_demo demo.launch.py
```

There are no single-arm modes, separate-station scenarios, or alternate demo
launches. The obsolete taught-path executable, configurations and video are removed.

## Welds at part connections

[config/dual_welds.yaml](config/dual_welds.yaml) defines three joint boundaries in
robot-local coordinates, mirrored for the opposing robot. The cell generator uses
these definitions for both the physical plates and the seam waypoints, keeping
all six welds on actual part edges.

| Paired round | Connection | Weld length per arm |
| --- | --- | --- |
| 1 | Straight splice-plate lap joint | 500 mm |
| 2 | Curved gusset-to-beam lap joint | About 508 mm |
| 3 | Three-sided corner reinforcement-plate perimeter | 640 mm |

The plates sit on the beam flanges at Z = 0.750 m and are 8 mm thick.
Seam markers and deposited beads follow their top edges at Z = 0.758 m.
The downward-facing torch TCP follows at Z = 0.763 m, with 5 mm standoff.
Straight and corner edges are sampled at 5 mm spacing; the bowed edge uses
101 samples of `4t(1−t)`. Every plate is included in collision checking.
Yellow and cyan polylines show the complete seam shapes.

Each round uses the existing `roscon_planner::DualPlanner`:

1. **Point to point:** coordinated 12-joint RRTConnect transfer above both starts.
2. **Surface:** descend 80 mm with the arcs off.
3. **Surface:** follow the complete straight, curved or corner seams with both arcs on.
4. **Surface:** retract vertically with the arcs off.

A final point-to-point transfer returns both torch tips to their home poses.
The cycle has four point-to-point calls and nine surface calls. IPOPT solves
surface IK at the actual torch TCP by default; optional `mdn_dls` uses learned
goal proposals and DLS tracking; optional CHOMP refines transfers. Only the
initial home joint pose is configured; the welding motions are planned online.

The demo starts idle with both robots at home; it does not plan on startup.
Click **Plan weld cycle**, then **Play / resume** after validation succeeds.
Home joint states are published during model loading and planning so both robots
remain visible. The standalone executable with `play:=false` still runs a
planning-only validation for automated tests.

## RViz CPU/GPU controls

The **Collision computation** panel is included in this demo and the single-/dual-arm
planner demos. Choose the collision checker and **CPU** or **GPU (CUDA)**, then
click **Apply collision settings**. The **Applied** label reports the active setting.
FCL is CPU-only, so selecting FCL disables GPU selection. OMPL, IPOPT and CHOMP
remain CPU computations; GPU selection accelerates sphere/SDF collision checks.

Applying settings stops welding playback, clears the old cycle and resets the
preview to home. Click **Plan weld cycle**, then **Play / resume**. **Pause** freezes
playback and disables both arcs. Changing a planner demo's settings invalidates
its path until revalidation/replanning. Device selection survives robot selection
changes in the dual planner demo. CUDA availability/initialization failures are
shown in the panel without silently switching to CPU.

Conservative sphere/SDF approximations can still reject close arm clearances;
changing devices does not bypass arm collision checks. A failed cycle remains stopped,
and the panel can select FCL/CPU and plan again without restarting the demo.

## Timing and collision checks

Both arms use one trajectory clock. Welding phases are slowed together to bound
sampled TCP speed to 20 mm/s. Existing quintic timing stops at IK samples, so
this demonstration does not model constant-speed industrial welding.

Every phase is planned before playback and checked against the complete cell,
including robot–robot and robot–environment collisions. Torch visuals and TCPs
are retained, but torch collision geometry is omitted from the generated cell
for all backends (FCL, spheres and SDF). Torch contact is therefore not checked. An
independent FCL check validates each resulting path. Weld TCPs must remain within
1 mm of the requested seam polyline. Failed planning or validation aborts playback.
These are sampled checks; the demo does not control hardware or simulate weld physics.

Options:

- `rviz:=false`: headless planning and playback.
- `playback_speed:=3.0`: faster visual preview without changing planned timing.
- `ik_method:=ipopt|mdn_dls`: default IPOPT, or trained MDN CUDA goal proposals
  corrected with CPU DLS and CPU DLS surface continuation.
- `optimizer:=none|chomp`: transfer refinement (default: `none`).
- `backend:=fcl|spheres|sdf`: planning collision checks (default: `fcl`).
- `collision_device:=cpu|cuda`: spheres/SDF device (default: `cpu`).

FCL remains the default; sphere/SDF modes use conservative arm geometry. CUDA modes require a CUDA build and device. Only run one demo at a time.

On one local run of the six-segment cell, total process time (model loading,
all 13 planning phases and validation, without playback) was 26.5 s for FCL/CPU,
29.3 s for spheres/CUDA, and 38.7 s for SDF/CUDA. These are individual measurements,
not guaranteed timings. SDF collision queries skip mesh evaluation for spheres
provably separated from mesh bounds; transfer simplification uses bounded checked
shortcuts. Surface IK and independent FCL validation still run for the full cycle.

The node logs total planning time per phase. Its optional `report_file` parameter
writes methods, timings, sample counts, seam shapes and lengths to YAML.
`/planner/set_backend` changes backend/device; `/welding/replan`,
`/welding/play` and `/welding/pause` control the cycle.
`/welding/status` reports the phase; `/welding/robot_N/active` reports each arc.

## Code and tests

- `scripts/dual_welding_cell.py`: compose the opposing robots and shared fixture.
- `scripts/weld_joints.py`: generate matching joint geometry and seam waypoints.
- `src/dual_welding_demo.cpp`: load generated seams, call existing planners, validate
  and publish synchronized playback.
- `test/test_weld_joints.py`: verify seams lie on plate boundaries and beam flanges.
- `test/test_dual_welding.py`: check startup home transforms, six long seams, both
  planning methods, simultaneous arcs and rejection of blocked/overlapping geometry.

```bash
colcon test --packages-select roscon_welding_demo --event-handlers console_direct+
colcon test-result --verbose
```

## Recorded learned-IK demonstration

- [15-second welding showcase](docs/videos/welding_showcase_15s.mp4)
- [20-second planner explanation](docs/videos/welding_planners_20s.mp4)

Both recordings use SDF/CUDA collision checks and `ik_method:=mdn_dls`.
The existing trained flange MDN runs on CUDA; a fixed tool transform converts
TCP targets into the flange poses expected by that checkpoint. DLS corrects all
learned goal proposals, and the accepted solution closest to the current joints
is selected. Surface motion uses DLS continuation from those learned goal
solutions, with MDN proposals available if continuation fails. There is no IPOPT
fallback in this mode. OMPL RRTConnect plans the coordinated transfers on CPU.
The recordings show accelerated playback after the complete cycle is validated.
Torches remain visual-only and are excluded from collision checks.

To reproduce (ROS/workspace environment sourced, desktop display available):

```bash
python3 scripts/recording/record_welding.py
python3 scripts/recording/render_welding.py
```

The recorder saves the actual phase timeline and planning report in
`/tmp/welding-recording`. Validate learned mode with
`ROSCON_TEST_IK=mdn_dls ROSCON_TEST_DEVICE=cuda colcon test --packages-select roscon_welding_demo`.
