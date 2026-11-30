# roscon_planner

Two planners with separate implementations and RViz tabs:

| Planner | Method | Input |
| --- | --- | --- |
| **Point to Point** | IPOPT goal IK, OMPL RRTConnect/RRTstar/PRM, optional STOMP or CHOMP refinement | One target pose |
| **Surface** | IPOPT or MDN + DLS, seed continuation and smooth joint timing | Ordered position/orientation waypoints |

Both use `roscon_collision::SceneChecker` directly for self/environment collision
checks. Sphere and SDF validity checks default to **CUDA**. FCL and STOMP/CHOMP clearance
calculations stay on CPU. IPOPT and DLS run on CPU; MDN inference defaults to CUDA.

## Build and launch

Use Ubuntu 24.04 with ROS 2 Jazzy. Dependencies include IPOPT, Eigen, KDL, OMPL,
STOMP, FCL, Assimp, yaml-cpp, RViz and interactive_markers. GPU mode requires a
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
joint states. Bundled MDN weights need no Python training dependencies. See the
[kinematics GPU setup](../roscon_kinematics/docs/gpu_pipeline.md) for GPU requirements.

For CPU mode, build with `-DROSCON_ENABLE_CUDA=OFF` and launch with:

```bash
ros2 launch roscon_planner demo.launch.py collision_device:=cpu mdn_device:=cpu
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

## RViz workflow

- **Point to Point:** enter a target, choose the sampling planner and refinement,
  then click **Plan point to point**.
- **Surface:** enter poses and click **Add pose** in traversal order. Choose
  **IPOPT** or **MDN + DLS** under **IK method**, then click **Plan surface path**.
- Choose **fcl**, **spheres**, or **sdf** with the shared collision selector.
  **Play / resume**, **Pause**, and **Reset to demo start** control the preview.

The panel displays waypoints and the validated trajectory. Editing surface
waypoints or the IK method requires replanning before playback. Planning and
marker edits do not themselves move the robot.

## Two-robot demo

```bash
ros2 launch roscon_planner dual_demo.launch.py
```

Choose **Both arms (12 DOF)** to plan and preview both robots together. Point to
Point searches a combined 12-joint space; Surface follows paired Cartesian poses
using IPOPT or MDN + DLS. All collision checks include both moving arms.

Choose **robot_1** or **robot_2** for individual planning with the other arm fixed.
Both start near zero. Changing modes preserves the displayed joints and clears
old plans and waypoints. See the [two-robot guide](docs/dual_robot_demo.md).

## Surface IK and continuity

Both methods try the previous accepted joints first, subdivide difficult Cartesian
segments, and reject joint jumps. IPOPT uses local seed perturbations for recovery.
MDN uses CPU DLS continuation; if subdivision fails, it generates 24 learned
proposals ordered by distance from the previous joints. MDN mode never calls IPOPT.
An easy path may need only DLS continuation, without neural recovery.

Candidates must pass pose, joint-limit, singularity, edge and collision checks.
The final trajectory is checked again after C2 timing, which stops at each accepted
IK sample. Validation uses discrete samples; this is a visualization demo, not a
continuous collision guarantee or hardware controller.

One launch starts both planning services and RViz. To run without RViz:

```bash
ros2 launch roscon_planner demo.launch.py rviz:=false surface_ik_method:=mdn
```

`surface_ik_method` is the default for requests with an empty `ik_method`; the
RViz panel sends its selected method. `learned_model` defaults to the bundled
six-axis checkpoint. Select a compatible trained model with
`learned_model:=/absolute/path/model.json`. Missing/incompatible models reject MDN
requests while IPOPT remains available. Training is provided by `roscon_kinematics`.

## Interfaces and configuration

| Service | Type |
| --- | --- |
| `/planner/plan_point_to_point` | `roscon_msgs/srv/PlanPointToPoint` |
| `/planner/plan_surface` | `roscon_msgs/srv/PlanSurface` |

`PlanSurface.ik_method` accepts `ipopt`, `mdn`, or an empty string for the launch
default. The service uses the displayed start joints; any explicit start must match them. Failed requests clear previous results.

- [point_to_point.yaml](config/point_to_point.yaml): combined demo and sampling settings.
- [environment.yaml](config/environment.yaml): shared obstacles.
- [surface_example.yaml](config/surface_example.yaml): a service request example.

The old `PlanMotion` / `PlanCartesian` types and `cartesian.launch.py` have been
replaced. Rebuild dependent clients and restart RViz after updating.

## Code and tests

- `src/point_to_point/`: `PointToPointPlanner`, OMPL, STOMP and CHOMP.
- `src/surface/`: `SurfacePlanner`, IK continuation and timing.
- `src/common/`: shared validation, ROS conversions and node-side IK selection.
- `src/planning_node.cpp`: combined demo, method routing and playback.

The two planner libraries depend on common validation, not each other. Solver
selection and MDN model loading live at the ROS node boundary.

```bash
colcon test --packages-select roscon_planner roscon_rviz_plugins
# With a working CUDA device, exercise GPU collision checks and MDN inference:
ROSCON_TEST_DEVICE=cuda colcon test --packages-select roscon_planner
colcon test-result --verbose
```

Details: [point-to-point algorithm](docs/point_to_point_planner.md),
[surface planning and interfaces](docs/surface_planner.md).
Licensed under [Apache 2.0](LICENSE).
