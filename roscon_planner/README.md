# roscon_planner

| Single-arm point-to-point | Dual-arm point-to-point | Dual-arm surface planning |
| --- | --- | --- |
| [![Single-arm planning](docs/images/single_arm_demo.png)](docs/videos/single_arm_chomp_avoidance_gpu.mp4) | [![Dual-arm planning](docs/images/dual_arm_demo.png)](docs/videos/dual_robot_chomp_avoidance_gpu.mp4) | [![Surface planning](docs/images/surface_demo.png)](docs/videos/dual_robot_surface_planning_gpu.mp4) |

Two planners with separate implementations and RViz tabs:

| Planner | Method | Input |
| --- | --- | --- |
| **Point to Point** | IPOPT goal IK, OMPL RRTConnect/RRTstar/PRM, optional CHOMP refinement | One target pose |
| **Surface** | IPOPT, seed continuation and smooth joint timing | Ordered position/orientation waypoints |

Both use `roscon_collision::SceneChecker` directly for self/environment collision
checks. Sphere and SDF validity checks default to **CUDA**. FCL and CHOMP clearance
calculations stay on CPU. IPOPT runs on CPU.

## Build and launch

Use Ubuntu 24.04 with ROS 2 Jazzy. Dependencies include IPOPT, Eigen, KDL, OMPL,
FCL, Assimp, yaml-cpp, RViz and interactive_markers. GPU mode requires a
CUDA toolkit and compatible NVIDIA driver. Local dependencies are `roscon_msgs`,
`roscon_description`, `roscon_collision`, `roscon_kinematics`, and `roscon_rviz_plugins`.

From the workspace root, with rosdep initialized:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to roscon_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch roscon_planner demo.launch.py
```

Run this demo separately from the kinematics/collision demos: it owns the displayed
joint states. The planner uses numerical IK and uniform OMPL sampling.

For CPU mode, build with `-DROSCON_ENABLE_CUDA=OFF` and launch with:

```bash
ros2 launch roscon_planner demo.launch.py collision_device:=cpu
```

Device selection is explicit; failures do not silently switch to CPU.


The robot starts with all joints at **zero**; reset restores that same display pose.
Planning validates this pose with the selected collision backend and existing
singularity limits. To choose another initial configuration, for example:

```bash
ros2 launch roscon_planner demo.launch.py \
  initial_joints:="[0.0, -0.2, -0.6, -1.0, 1.0, 0.0]"
```

`surface.launch.py` is no longer needed: `demo.launch.py` provides both the
Point-to-Point and Surface services. Use `rviz:=false` for service-only operation.

## CPU/GPU collision selection

The **Collision computation** RViz panel selects CPU or GPU (CUDA) for sphere/SDF
checks. Choose the backend and device, then **Apply collision settings**. FCL,
OMPL, IPOPT and CHOMP clearance remain CPU-based. The panel shows the applied
backend/device and any CUDA error. Applying settings stops playback and requires
validation or replanning. The active device persists when switching robots in
the dual-arm demo.

## RViz workflow

- **Point to Point:** enter a target, choose the sampling planner and refinement,
  then click **Plan point to point**.
- **Surface:** enter poses and click **Add pose** in traversal order,
  then click **Plan surface path**. IPOPT solves the waypoint poses.
- Choose **fcl**, **spheres**, or **sdf** with the shared collision selector.
  **Play / resume**, **Pause**, and **Reset to demo start** control the preview.

The panel displays waypoints and the validated trajectory. Editing surface
waypoints requires replanning before playback. Planning and
marker edits do not themselves move the robot.

Both tabs show live **Total planning time**, the submitted **Timed method**, and
the final success/failure status for the latest request. Robot selection clears
these results. The timing history table has been removed. In both-arm mode,
use the **Robot 1** and **Robot 2** target tabs to edit each pose in its own base
frame. Hover over status messages to read their full text; expand **Current
joint values** when needed.

These are panel-observed wall times for the whole planning request, including
ROS/UI overhead and excluding playback. They are not isolated collision-check
or optimizer timings, and runs with different targets or random searches are
not controlled performance comparisons.

## Single-arm obstacle-avoidance showcase

[22.5-second CHOMP comparison video](docs/videos/single_arm_chomp_avoidance_gpu.mp4)
shows RRTConnect alone and RRTConnect + CHOMP-style refinement with FCL, spheres,
and SDF. Sphere and SDF validity checks run on CUDA; FCL and CHOMP clearance
calculations run on CPU. All six runs use the same valid start and target,
and a blocking pillar. The direct joint interpolation is rejected by every
backend; each recorded detour is independently validated before playback.
A red ghost shows the colliding midpoint of direct motion; it is not executed.
The green curve is the accepted tool path, with collision checks on all arm links.

Each clip displays planning wall time, including goal IK, OMPL, optional CHOMP,
final validation, and ROS service overhead. Extra post-plan verification and
playback are excluded. These are separate stochastic OMPL runs, not paired
refinements of one seed path or isolated collision-kernel benchmarks. Planning
waits are removed and each playback is fitted to 3.5 seconds.

| Collision backend | OMPL only | OMPL + CHOMP |
| --- | ---: | ---: |
| FCL (CPU) | 3.940 s | 6.124 s |
| Spheres (CUDA) | 4.397 s | 6.480 s |
| SDF (CUDA) | 4.973 s | 4.458 s |

The optimizer is this repository's educational CHOMP-style covariant refinement,
not upstream MoveIt CHOMP. Validation is discrete at the configured 0.03 rad
maximum joint step, not a continuous-collision guarantee.

- [Methodology and collision connectivity diagram](docs/images/single_arm_avoidance_methodology.png)
- [Timings, trajectories, direct-path rejection evidence, and validation results](docs/videos/single_arm_avoidance_gpu_results.json)
- [Recording obstacle scene](scripts/recording/avoidance_environment.yaml)

To reproduce on a sourced ROS workspace with an X desktop, run
`bash scripts/recording/record_avoidance.sh`. It requires Xephyr, FFmpeg, Python
Pillow, NumPy, and SciPy. Choose an unused display and ROS domain with
`SHOWCASE_DISPLAY` and `SHOWCASE_ROS_DOMAIN`. Raw recordings are written to
`/tmp/planner-avoidance-gpu` by default. CUDA is required by default; set
`SHOWCASE_COLLISION_DEVICE=cpu` for an explicitly CPU recording. The capture queries
the running planner’s device and verifies its CUDA context before recording.
The capture rejects successful plans if their direct
endpoint interpolation does not hit the pillar, or their full detour fails
independent validation. Failed planning attempts are retained in the results.

## Two-robot demo

```bash
ros2 launch roscon_planner dual_demo.launch.py
```

Choose **Both arms (12 DOF)** to plan and preview both robots together. Point to
Point searches a combined 12-joint space; Surface follows paired Cartesian poses
using IPOPT. All collision checks include both moving arms.

Choose **robot_1** or **robot_2** for individual planning with the other arm fixed.
Both start near zero. Changing modes preserves the displayed joints and clears
old plans and waypoints. See the [two-robot guide](docs/dual_robot_demo.md).

The [25-second complex dual-arm video](docs/videos/dual_robot_chomp_avoidance_gpu.mp4)
shows a two-pillar crossing and a cluttered gantry/workpiece scene. Within each
scene, FCL CPU, SDF GPU and spheres GPU validate and replay the exact same
RRTConnect + CHOMP trajectory. Captions show total shared planning time
(including retries) plus each backend's validation, with both components listed. The
[recording guide](docs/dual_robot_demo.md#recorded-complex-collision-comparison)
links the scenes, validation evidence and reproduction script.

## Surface IK and continuity

IPOPT tries the previous accepted joints first and subdivides difficult Cartesian
segments. The single-arm planner also tries bounded local seed perturbations at
the subdivision limit. Both planners reject joint jumps.

Candidates must pass pose, joint-limit, singularity, edge and collision checks.
The final trajectory is checked again after C2 timing, which stops at each accepted
IK sample. Validation uses discrete samples; this is a visualization demo, not a
continuous collision guarantee or hardware controller.

One launch starts both planning services and RViz. To run without RViz:

```bash
ros2 launch roscon_planner demo.launch.py rviz:=false
```

## Interfaces and configuration

| Service | Type |
| --- | --- |
| `/planner/plan_point_to_point` | `roscon_msgs/srv/PlanPointToPoint` |
| `/planner/plan_surface` | `roscon_msgs/srv/PlanSurface` |

`PlanSurface.ik_method` accepts `ipopt` or an empty string. The service uses the displayed start joints; any explicit start must match them. Failed requests clear previous results.

- [point_to_point.yaml](config/point_to_point.yaml): combined demo and sampling settings.
- [environment.yaml](config/environment.yaml): shared obstacles.
- [surface_example.yaml](config/surface_example.yaml): a service request example.

The old `PlanMotion` / `PlanCartesian` types and `cartesian.launch.py` have been
replaced. Rebuild dependent clients and restart RViz after updating.

## Code and tests

- `src/point_to_point/`: `PointToPointPlanner`, OMPL, CHOMP.
- `src/surface/`: `SurfacePlanner`, IK continuation and timing.
- `src/common/`: shared validation and ROS conversions.
- `src/planning_node.cpp`: combined demo, method routing and playback.

The planner libraries share validation and use IPOPT IK by default. `DualPlanner`
also accepts an optional IK callback, used by the welding demo for MDN goal
proposals and DLS continuation. The standard planner services remain IPOPT-based.

```bash
colcon test --packages-select roscon_planner roscon_rviz_plugins
# With a working CUDA device, exercise GPU collision checks:
ROSCON_TEST_DEVICE=cuda colcon test --packages-select roscon_planner
colcon test-result --verbose
```

Details: [point-to-point algorithm](docs/point_to_point_planner.md),
[surface planning and interfaces](docs/surface_planner.md).
Licensed under [Apache 2.0](LICENSE).

## Dual-arm performance study

The [detailed CPU/GPU point-to-point study](docs/dual_arm_study/report.md)
contains 360 main trials, 30 longer-budget trials, identical-state collision
microbenchmarks, validated reference detours, stage timings and raw CSV/JSON data.
It compares RRTConnect, RRTstar and PRM, with optional CHOMP, across four collision
scenarios. [Reproduction instructions](scripts/benchmark/README.md) are included.
The optimizer choices are now CHOMP and none; the default is CHOMP.
