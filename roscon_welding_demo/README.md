# IRB1300 welding showcase

A plate-panel fabrication example: one ABB IRB1300 welds a **400 mm butt seam**
between plates on a table. The torch approaches, travels at nominal **20 mm/s**
with **5 mm standoff**, retracts and returns home. A yellow line marks the seam;
a blue sphere indicates the active arc. The fixture and 180 mm TCP offset match
the existing two-robot Gazebo example.

## Build and run

Requires ROS 2 Jazzy, RViz, and the local description, collision, kinematics,
planner and RViz plugin packages. `rosdep` installs their system dependencies
(including FCL, OMPL, Ceres, STOMP and yaml-cpp). CUDA and Gazebo are not required.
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

## Configuration and Gazebo alignment

- `config/environment.yaml`: table and three plates, in the left robot base frame.
- `config/weld_path.yaml`: timed joints, TCP positions and arc state for the cycle.
- `config/targets.yaml`: Cartesian planning presets expressed as joint configurations.
- `roscon_description/urdf/irb1300_welding.urdf.xacro`: shared robot and torch.

The RViz base corresponds to Gazebo world `(-1, -0.45, 0)`; add `(1, 0.45, 0)`
to Gazebo world positions to express them here. The left seam runs from
`(0.88, 0.25, 0.75)` to `(0.88, 0.65, 0.75)` in this base frame.
The initial taught path matches `roscon_welding_gazebo/config/weld_path.yaml`.
They are separate files for now: update and validate both when changing a seam.
The second robot, synchronized execution and shared scene/path loading are the
next Gazebo integration step; this preview validates one robot only.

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
