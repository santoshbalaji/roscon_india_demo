# Surface planner

The Surface planner converts an ordered sequence of Cartesian
positions and orientations into a timed joint trajectory. It calls the IPOPT
solver from `roscon_kinematics` directly. The Point to Point planner uses OMPL sampling-based planning for free-space
joint motion and obstacle detours.

## RViz waypoint editor

Launch the normal demo with `ros2 launch roscon_planner demo.launch.py`. In the
**Motion planning** panel, open the **Surface** tab. The **Point to Point** tab
contains the separate single-pose and sampling-planner controls. Each tab keeps
its own pose draft when switching.

- Enter XYZ (metres) and RPY (degrees), or drag/rotate the interactive target.
  **Copy current pose** is a useful starting point. Press **Add pose** for each
  waypoint; changes to the fields do not modify a saved row until **Update selected**.
- Select a row to edit it. **Move up/down**, **Remove**, and **Clear** manage order.
- **Plan surface path** computes the path from the backend's current displayed
  joints. **Play / resume**, **Pause**, and **Reset to demo start** control preview.
- Numbered RGB axes show full waypoint orientations. Cyan connects the requested
  poses; the green tool-path line shows the validated result. A rejected request
  clears the old path and reports its failing waypoint.

The existing collision selector applies to both planning modes. Changing it pauses
preview and requires validation or replanning. Editing the waypoint list disables
Surface playback until a new plan succeeds. The backend is the only joint-state
publisher; the panel never controls the robot directly.

## Build and standalone launch

Use the [planner dependencies and build instructions](../README.md#build-and-launch).
The new service interface requires rebuilding `roscon_msgs` as well:

```bash
cd ~/event_ws/roscon_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to roscon_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch roscon_planner cartesian.launch.py
```

In another sourced terminal, submit the included three-waypoint example:

```bash
ros2 service call /cartesian_planner/plan roscon_msgs/srv/PlanCartesian --stdin \
  < "$(ros2 pkg prefix --share roscon_planner)/config/cartesian_example.yaml"
```

The example starts at `[0.0, -0.2, -0.6, -1.0, 1.0, 0.0]` radians for
`joint_1` through `joint_6`. Replace those values with the actual starting
configuration and edit the poses for your task. Position is in metres;
orientation is a quaternion with `x`, `y`, `z`, `w` components.

## Interface

The Surface planner retains its existing ROS interface names for compatibility.
Both services use `roscon_msgs/srv/PlanCartesian`:

| Service | Purpose | Start state |
| --- | --- | --- |
| `/planner/plan_cartesian` | Normal demo / RViz panel | Empty `start` uses current displayed joints; supplied joints must match them |
| `/cartesian_planner/plan` | Standalone planning service | Explicit `start` is required |

The normal demo stores the result for its existing playback controls and publishes
`/planner/trajectory` and `/planner/path_markers`. It calls the same Cartesian
planner library directly; no second planning node needs to run.

- `start`: a `sensor_msgs/JointState` containing every chain joint exactly once.
  Names can be in any order. Only names and positions are used; there is no
  implicit current-state subscription or reuse of a previous plan's endpoint in
  the standalone service.
- `waypoints`: a `geometry_msgs/PoseArray`, in traversal order, whose frame must
  match `base_link` (or the configured base frame). Quaternions are normalized;
  zero/nonfinite quaternions are rejected. No TF conversion is performed.
- Response: `success`, `message`, `failed_waypoint` (zero-based, or `-1` when not
  associated with a waypoint), and `trajectory`. Failure returns no partial path.

Standalone output is also published on `/cartesian_planner/trajectory` as a
transient-local `trajectory_msgs/JointTrajectory`. Each point contains positions,
velocities, accelerations, and strictly increasing `time_from_start`. A failed
request clears the published trajectory. The header timestamp is zero, leaving
execution scheduling to the consumer.

The standalone node plans only. The normal demo can preview its stored trajectory
in RViz using its existing joint-state publisher. Preview honors trajectory timing
and linearly interpolates the dense output samples; it does not send hardware
commands. Requests are processed serially and may take time for infeasible targets.

## Seed continuity and path checks

1. Start at the explicit joint state and calculate its Cartesian pose with FK.
2. Interpolate each Cartesian segment with linear position interpolation and
   shortest-arc quaternion SLERP. Both translation and rotation determine sampling.
3. Seed each IK call with the previous **accepted** joint solution. This carries
   the elbow/wrist branch forward instead of restarting at a fixed or random seed.
4. Reject any adjacent IK solution that exceeds `max_joint_step` in any physical
   joint. Angles are not wrapped across full turns on bounded joints.
5. If IK or edge validation fails, recursively subdivide the Cartesian segment.
   At the subdivision limit, try small, bounded perturbations of the previous
   joints and choose the valid result closest to that previous configuration.
6. Check interpolated joint edges for joint limits, singularity margin, collisions,
   and Cartesian pose error. Validate the timed output states again.

The planner does not silently switch to a distant branch. If no local continuous
path is found, it reports the input waypoint that failed. This is not proof that
no solution exists. If a branch change is needed, supply intermediate poses or
use the Point to Point planner for a separate reconfiguration, then restart from its final
joints. Increasing `max_joint_step` explicitly relaxes the continuity bound;
all edge checks still apply. A straight Cartesian segment blocked by an obstacle
fails instead of detouring away from the requested path.

## Smooth timing and configuration

Each accepted IK edge uses a quintic time law, `s(u) = 10u³ − 15u⁴ + 6u⁵`.
Joint positions follow the validated joint line without spline overshoot.
Velocity and acceleration are zero at each IK sample, so the concatenated
trajectory is **C2 continuous**. Segment durations enforce the configured scalar
velocity and acceleration limits for every joint. These are demo limits, not
limits derived from a hardware controller.

This conservative timing **stops at every sampled IK configuration**, including
intermediate samples. It is not constant-speed Cartesian motion or blended
fly-through machining. Collision and Cartesian-deviation checks are discrete;
they do not certify continuous collision clearance between samples.

Standalone settings are in [`config/cartesian.yaml`](../config/cartesian.yaml).
For the normal RViz demo, [`config/planner.yaml`](../config/planner.yaml) exposes
`cartesian_translation_step`, `cartesian_rotation_step`, `cartesian_max_joint_step`,
`cartesian_max_velocity`, and `cartesian_max_acceleration`. It uses the shared
`minimum_singular_value` and limits output to 10,000 points for the existing path
validator. Other Cartesian settings use the library defaults.

Standalone defaults:

| Setting | Default | Purpose |
| --- | --- | --- |
| `translation_step` / `rotation_step` | 0.02 m / 0.08 rad | Maximum spacing between requested IK targets |
| `max_joint_step` | 0.2 rad | Maximum adjacent IK change per joint |
| `validation_joint_step` | 0.01 rad | Joint edge validation resolution (at least four samples per edge) |
| `max_subdivisions` | 6 | Adaptive bisection depth |
| `max_ik_calls` / `max_output_points` | 2000 / 100000 | Planning/output budgets |
| `max_velocity` / `max_acceleration` | 0.5 rad/s / 1.0 rad/s² | Per-joint timing limits |
| `sample_period` | 0.02 s | Maximum interval between output points |
| `position_tolerance` / `orientation_tolerance` | 0.005 m / 0.02 rad | Cartesian acceptance tolerances |
| `minimum_singular_value` | 0.05 | Scaled Jacobian singularity margin |
| `collision_backend` | `fcl` | `fcl`, `spheres`, or `sdf` |

Override configuration with `parameters:=/absolute/path/cartesian.yaml`; custom
robot/scene inputs use `urdf_file:=...` and `environment_file:=...`.

## Tests

```bash
colcon test --packages-select roscon_planner \
  --ctest-args -R 'test_cartesian|cartesian_integration|cartesian_preview' --output-on-failure
colcon test-result --verbose
```

Tests cover ordered poses, explicit start states, orientation-only targets,
duplicate waypoints, adaptive subdivision, joint-jump rejection, timing limits,
blocked scenes, invalid inputs, output budgets, and service failure cleanup.

## Code structure

- `src/cartesian_planner.cpp`: `plan` walks the requested poses; `advance` carries
  the previous joints through subdivisions; `solveFromSeed` calls IK;
  `validEdge` checks continuity and collisions; `addTiming` builds the trajectory.
- `src/cartesian_messages.hpp`: shared conversion between ROS messages and the
  small C++ planner types.
- `src/cartesian_node.cpp`: standalone request/response service.
- `src/node.cpp`: demo integration, stored-path visualization, and playback.
- `roscon_rviz_plugins/src/planner_waypoints.cpp`: list editing, request submission,
  and waypoint markers. The panel layout remains in `planner_panel.cpp`.
