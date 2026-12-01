# Surface planner

The Surface planner converts an ordered sequence of Surface
positions and orientations into a timed joint trajectory. It uses IPOPT or MDN + DLS from `roscon_kinematics`, selected in the ROS node. The Point to Point planner uses OMPL sampling-based planning for free-space
joint motion and obstacle detours.

## Dual-arm GPU recording

[Watch the 21-second surface-planning video](videos/dual_robot_surface_planning_gpu.mp4)
and [view the architecture diagram](images/dual_robot_surface_architecture.png).
[Recorded requests, trajectories, checks and timings](videos/dual_robot_surface_results.json)
are included for inspection.

The recording shows a robot–pillar rejection (0–3 s), an inter-arm rejection
(3–6 s), then a deliberately revised waypoint route with IPOPT (6–13.5 s)
and MDN+DLS (13.5–21 s). The architecture is provided as a separate image.
Red ghosts indicate colliding requested endpoints, never executed poses.
The Surface planner subdivides the supplied Cartesian segments; it does not
create obstacle detours. The recording client explicitly supplies the revised
waypoints after the blocked requests fail with empty trajectories.

SDF environment validity and sphere-based self/inter-arm validity run on CUDA.
IPOPT and DLS correction run on CPU. MDN is configured for CUDA, but this route
succeeds through DLS continuation without invoking neural proposal batches.
Both successful trajectories passed independent complete-path validation at a
maximum joint sampling step of 0.01 rad (2,977 and 2,978 checked states).

Measured planning service wall times were **10.029 s (IPOPT)** and
**0.907 s (MDN+DLS)**. They include IK, collision checks, time parameterization
and final validation; they exclude playback and independent post-checks.
These separate calls are demonstration timings, not isolated solver or GPU
benchmarks. Each approximately 58-second trajectory is compressed into 7.5 seconds.

To reproduce after building and sourcing this workspace, with CUDA and an X desktop:

```bash
bash scripts/recording/record_dual_surface.sh
```

The script uses an isolated ROS domain and Xephyr display. Override
`SHOWCASE_CAPTURE_DIR`, `SHOWCASE_ROS_DOMAIN`, or `SHOWCASE_DISPLAY` as needed.
It saves the final artifacts in this package's `docs/videos` and `docs/images`.

## RViz waypoint editor

Launch the normal demo with `ros2 launch roscon_planner demo.launch.py`. In the
**Motion planning** panel, open the **Surface** tab. The **Point to Point** tab
contains the separate single-pose and sampling-planner controls. Each tab keeps
its own pose draft when switching.

- Enter XYZ (metres) and RPY (degrees), or drag/rotate the interactive target.
  **Copy current pose** is a useful starting point. Press **Add pose** for each
  waypoint; changes to the fields do not modify a saved row until **Update selected**.
- Select a row to edit it. **Move up/down**, **Remove**, and **Clear** manage order.
- Select **IPOPT** or **MDN + DLS** in the **IK method** selector.
- **Plan surface path** computes the path from the backend's current displayed
  joints. **Play / resume**, **Pause**, and **Reset to demo start** control preview.
- Numbered RGB axes show full waypoint orientations. Cyan connects the requested
  poses; the green tool-path line shows the validated result. A rejected request
  clears the old path and reports its failing waypoint.

The existing collision selector applies to both planning modes. Changing it pauses
preview and requires validation or replanning. Editing the waypoint list disables
Surface playback until a new plan succeeds. The backend is the only joint-state
publisher; the panel never controls the robot directly.

## Build and combined launch

Use the [planner dependencies and build instructions](../README.md#build-and-launch).
The new service interface requires rebuilding `roscon_msgs` as well:

```bash
cd ~/event_ws/roscon_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to roscon_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch roscon_planner demo.launch.py rviz:=false \
  initial_joints:="[0.0, -0.2, -0.6, -1.0, 1.0, 0.0]"
```

In another sourced terminal, submit the included three-waypoint example:

```bash
ros2 service call /planner/plan_surface roscon_msgs/srv/PlanSurface --stdin \
  < "$(ros2 pkg prefix --share roscon_planner)/config/surface_example.yaml"
```

The example starts at `[0.0, -0.2, -0.6, -1.0, 1.0, 0.0]` radians for
`joint_1` through `joint_6`. Replace those values with the actual starting
configuration and edit the poses for your task. Position is in metres;
orientation is a quaternion with `x`, `y`, `z`, `w` components.

## Interface

The combined demo exposes `roscon_msgs/srv/PlanSurface`:

| Service | Purpose | Start state |
| --- | --- | --- |
| `/planner/plan_surface` | Normal demo / RViz panel | Empty `start` uses current displayed joints; supplied joints must match them |

The normal demo stores the result for its existing playback controls and publishes
`/planner/trajectory` and `/planner/path_markers`. It calls the same Surface
planner library directly; no second planning node needs to run.

- `start`: a `sensor_msgs/JointState` containing every chain joint exactly once.
  Leave it empty to use the displayed joints. Otherwise, names can be in any order,
  but positions must match the displayed state; it cannot teleport the robot.
- `waypoints`: a `geometry_msgs/PoseArray`, in traversal order, whose frame must
  match `base_link` (or the configured base frame). Quaternions are normalized;
  zero/nonfinite quaternions are rejected. No TF conversion is performed.
- Response: `success`, `message`, `failed_waypoint` (zero-based, or `-1` when not
  associated with a waypoint), and `trajectory`. Failure returns no partial path.

Output is published on `/planner/trajectory` as a
transient-local `trajectory_msgs/JointTrajectory`. Each point contains positions,
velocities, accelerations, and strictly increasing `time_from_start`. A failed
request clears the published trajectory. The header timestamp is zero, leaving
execution scheduling to the consumer.

The combined node can preview its stored trajectory
in RViz using its existing joint-state publisher. Preview honors trajectory timing
and linearly interpolates the dense output samples; it does not send hardware
commands. Requests are processed serially and may take time for infeasible targets.

## Seed continuity and path checks

1. Start at the explicit joint state and calculate its Cartesian pose with FK.
2. Interpolate each Cartesian segment with linear position interpolation and
   shortest-arc quaternion SLERP. Both translation and rotation determine sampling.
3. Seed each IK call with the previous **accepted** joint solution. This carries
   the elbow/wrist branch forward instead of restarting at a fixed or random seed.
4. Reject any adjacent IK solution that exceeds `surface_max_joint_step` in any physical
   joint. Angles are not wrapped across full turns on bounded joints.
5. If IK or edge validation fails, recursively subdivide the Cartesian segment.
   At the subdivision limit, IPOPT tries bounded local perturbations; MDN supplies
   learned proposals. Choose the valid result closest to the previous configuration.
6. Check interpolated joint edges for joint limits, singularity margin, collisions,
   and Cartesian pose error. Validate the timed output states again.

The planner does not silently switch to a distant branch. If no local continuous
path is found, it reports the input waypoint that failed. This is not proof that
no solution exists. If a branch change is needed, supply intermediate poses or
use the Point to Point planner for a separate reconfiguration, then restart from its final
joints. Increasing `surface_max_joint_step` explicitly relaxes the continuity bound;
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
intermediate samples. It is not constant-speed Surface motion or blended
fly-through machining. Collision and Surface-deviation checks are discrete;
they do not certify continuous collision clearance between samples.

[`config/point_to_point.yaml`](../config/point_to_point.yaml) exposes
`surface_translation_step`, `surface_rotation_step`, `surface_max_joint_step`,
`surface_max_velocity`, and `surface_max_acceleration`. It uses the shared
`minimum_singular_value` and limits output to 10,000 points for the existing path
validator. The remaining surface settings are exposed with the same `surface_` prefix.

Combined-node defaults (surface-specific parameters use the `surface_` prefix):

| Setting | Default | Purpose |
| --- | --- | --- |
| `surface_translation_step` / `surface_rotation_step` | 0.02 m / 0.08 rad | Maximum spacing between requested IK targets |
| `surface_max_joint_step` | 0.2 rad | Maximum adjacent IK change per joint |
| `surface_validation_joint_step` | 0.01 rad | Joint edge validation resolution (at least four samples per edge) |
| `surface_max_subdivisions` | 6 | Adaptive bisection depth |
| `surface_max_ik_calls` / `surface_max_output_points` | 2000 / 10000 | Planning/output budgets |
| `surface_max_velocity` / `surface_max_acceleration` | 0.5 rad/s / 1.0 rad/s² | Per-joint timing limits |
| `surface_sample_period` | 0.02 s | Maximum interval between output points |
| `position_tolerance` / `orientation_tolerance` | 0.005 m / 0.02 rad | Surface acceptance tolerances |
| `minimum_singular_value` | 0.05 | Scaled Jacobian singularity margin |
| `collision_backend` | `fcl` | `fcl`, `spheres`, or `sdf` |

Override configuration with `parameters:=/absolute/path/point_to_point.yaml`; custom
robot/scene inputs use `urdf_file:=...` and `environment_file:=...`.

## Tests

```bash
colcon test --packages-select roscon_planner \
  --ctest-args -R 'test_surface|surface_integration|surface_preview' --output-on-failure
colcon test-result --verbose
```

Tests cover ordered poses, explicit start states, orientation-only targets,
duplicate waypoints, adaptive subdivision, joint-jump rejection, timing limits,
blocked scenes, invalid inputs, output budgets, and service failure cleanup.

## Code structure

- `src/surface/planner.cpp`: `plan` walks the requested poses; `advance` carries
  the previous joints through subdivisions; `solveFromSeed` calls IK;
  `validEdge` checks continuity and collisions; `addTiming` builds the trajectory.
- `src/common/surface_messages.hpp`: shared conversion between ROS messages and the
  small C++ planner types.
- `src/planning_node.cpp`: demo integration, stored-path visualization, and playback.
- `roscon_rviz_plugins/src/planner_waypoints.cpp`: list editing, request submission,
  and waypoint markers. The panel layout remains in `planner_panel.cpp`.

## IK and collision devices

Set `ik_method: ipopt` or `ik_method: mdn` in `PlanSurface`; an empty value uses
`surface_ik_method` from launch. Unknown methods and missing/incompatible MDN
models reject the request and clear the previous result. MDN is loaded lazily,
so an unavailable model does not prevent IPOPT planning.

Both methods first use the last accepted joints, subdivide difficult segments,
and reject branch jumps. MDN uses bounded DLS for continuation, then learned
proposals for recovery; it never invokes IPOPT. Each correction consumes the
same `surface_max_ik_calls` budget. Joint paths and timed samples retain the shared collision
validation. This remains discrete sampling, not a continuous collision guarantee.

`collision_device:=cuda` routes sphere and SDF checks to the shared GPU code in
`roscon_collision`. `mdn_device:=cuda` selects GPU inference; correction remains
CPU. Both options accept `cpu`. FCL and CHOMP clearance always use CPU. The demo launch defaults to CUDA and use the bundled arm checkpoint;
`learned_model` can select another compatible checkpoint.

The demo starts at zero. Startup/reset are visualization-only;
planning still rejects invalid starts. Use the `initial_joints` launch override shown above
for the example trajectory. `surface.launch.py` and the duplicate service node were removed.
