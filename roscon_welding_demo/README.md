# IRB1300 welding showcase

A plate-panel fabrication example: one ABB IRB1300 welds a **400 mm butt seam**
between plates on a table. The torch approaches, travels at nominal **20 mm/s**
with **5 mm standoff**, retracts and returns home. A yellow line marks the seam;
a blue sphere indicates the active arc. The torch has a 180 mm TCP offset.

## Build and run

Requires ROS 2 Jazzy, RViz, and the local description, collision, kinematics,
planner and RViz plugin packages. `rosdep` installs their system dependencies
(including FCL, OMPL, Ceres and yaml-cpp). CUDA and Gazebo are not required.
From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to roscon_welding_demo
source install/setup.bash
ros2 launch roscon_welding_demo demo.launch.py
```

The cycle runs once, then holds home. Relaunch to repeat; add `rviz:=false` for
headless playback. Run only one demo at a time to avoid competing joint publishers.
This package replaces `roscon_gearbox_demo`.

## Try motion planning

```bash
ros2 launch roscon_welding_demo demo.launch.py mode:=planner target:=seam_start
```

In the panel select **Load demo target → Plan → Validate → Play**. Presets are
`seam_start`, `seam_end` and `retract`. Targets refer to the **torch TCP**, not the
bare flange. `backend:=fcl|spheres|sdf` selects the planner collision method.
Sphere covers can reject the narrow welding clearance; FCL is the showcase default.
An OMPL path to a seam endpoint is an approach motion, not a straight weld path.
The showcase instead uses dense taught waypoints and validates their interpolation.

## Configuration

- `config/environment.yaml`: table and three plates, in the left robot base frame.
- `config/weld_path.yaml`: timed joints, TCP positions and arc state for the cycle.
- `config/targets.yaml`: Surface planning presets expressed as joint configurations.
- `roscon_description/urdf/irb1300_welding.urdf.xacro`: shared robot and torch.

The seam runs from `(0.88, 0.25, 0.75)` to `(0.88, 0.65, 0.75)` in the
robot base frame. This preview validates one robot only.

Rebuild and relaunch after editing. Playback checks the complete path with FCL
before publishing joints, including the torch geometry, limits and singularity
threshold. Adjacent links and the explicit wrist/mount pairs in the YAML are
excluded. This is a visualization demo, without weld physics or hardware control;
sampled checks are not continuous collision guarantees.

## Validation

```bash
ros2 run roscon_welding_demo validate_cell
colcon test --packages-select roscon_welding_demo --event-handlers console_direct+
colcon test-result --verbose
```

Checks cover sampled FCL collisions, joint limits, 0.5 rad/s maximum joint speed,
1 mm weld-path accuracy, downward torch orientation and rejection of a path into
the fixture. `src/validate_cell.cpp` also provides the validated showcase playback.

## Two robots welding simultaneously

[Watch the 25-second preview](docs/videos/dual_welding_demo.mp4): simple and complex
cases receive 12.5 seconds each, with playback accelerated 2.68×. The video
contains the RViz scene only, without a closing flowchart or status bar.

```bash
# Two separate stations; both arms approach, weld, retract and return together.
ros2 launch roscon_welding_demo dual_demo.launch.py scenario:=simple

# Opposing arms weld two seams on a shared table inside a three-piece fixture.
ros2 launch roscon_welding_demo dual_demo.launch.py scenario:=complex
```

Both cases run once, then hold home. Add `rviz:=false` for headless playback.
The simple case places the second robot 1.6 m along Y. The complex case places
it at (2.0, 0.9, 0) m, rotated 180 degrees: its seam is at X=1.12 m while
robot 1 welds at X=0.88 m. The arms travel in opposite world Y directions,
with 240 mm between seams. Two fixture posts and an overhead beam constrain
the shared cell. Yellow and cyan lines identify the two welds; matching
spheres indicate each active arc.

One node publishes all 12 joint positions from one clock at 50 Hz. Both arcs
are active together during the weld. Each full cycle takes approximately
34.5 seconds at the taught 20 mm/s welding speed, excluding startup validation.
The existing taught path is reused in each robot's local base frame; this is
synchronized playback, not a new online dual-arm welding planner.

Before playback, FCL checks 1,023 simultaneous configurations against the full
cell, including both torches, all inter-arm pairs, fixtures and within-arm
self-collisions. Joint increments between validation samples are at most
0.01 rad. Checks also cover limits, singularity threshold, 0.5 rad/s joint
speed, 1 mm weld TCP accuracy and downward torch orientation. Only the original
within-arm adjacent/wrist/torch exclusions are retained. A colliding cycle
fails before any joint playback. These are sampled checks, not continuous
collision guarantees or hardware execution certification.

`dual_welding_pipeline` exercises both complete cycles, simultaneous movement
and arc activation, return to home, and rejection of a blocked torch and
intentionally overlapping robots. Run it with the package tests above.
