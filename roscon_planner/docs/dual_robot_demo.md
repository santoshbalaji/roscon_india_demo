# Two IRB1300 robots

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to roscon_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch roscon_planner dual_demo.launch.py
```

The arms are mounted at Y = -0.9 m and +0.9 m. Both start near zero at
`[0.0, -0.1, -0.15, 0.0, 0.15, 0.0]` radians. Run this demo separately from the
ordinary planner, kinematics and collision demos because their control topics overlap.

## Plan both arms together

1. Select **Both arms (12 DOF)** in **Robot**.
2. **Point to Point:** set the first arm's pose in the upper editor and the second
   arm's pose in **Robot 2 target**. **Load demo target** fills both editors.
   Choose an OMPL planner and optional refinement, then **Plan point to point**.
3. **Surface:** edit both poses and click **Add pose pair**. Add more pairs in
   order, choose **IPOPT** or **MDN + DLS**, then **Plan surface path**. Selecting
   a row restores both poses for editing; reorder/remove acts on the whole pair.
4. **Play / resume** moves both arms along the same 12-joint trajectory. Two
   interactive target markers and two tool-path lines distinguish the arms.

Coordinates in each editor are relative to that arm's own base. The first arm
uses `base_link` (an alias at `robot_1_base_link`); the second uses
`robot_2_base_link`. Moving markers only updates targets; it does not plan or move
robots. Reset restores both arms to the starting pose and clears the plan.

Point-to-point planning searches **one bounded 12-dimensional OMPL state space**.
IK supplies up to three candidate goals per arm; only jointly valid goal pairs
enter the search. STOMP/CHOMP refinement also operates on the combined path.

Surface planning advances both arms through the same fraction of each paired
Cartesian segment. Each arm seeds IK from its last accepted joints; failed steps
are subdivided, and large branch jumps are rejected. Both arms share quintic
segment timing, velocity/acceleration limits and stops at accepted IK samples.
This is constrained path following: a colliding pair is rejected if local IK and
subdivision cannot resolve it; the surface planner does not detour away from the
requested Cartesian paths or automatically schedule one arm to wait.

## Collision checks

Every combined state includes all 12 joints. `roscon_collision::SceneChecker`
checks each arm against itself, the other moving arm, and the static obstacles
in [dual_environment.yaml](../config/dual_environment.yaml). Within-arm link
exclusions match the original demo; inter-arm pairs are not excluded.

OMPL checks intermediate states during search. Both planners independently
validate edges, and playback revalidates the stored path. Collision checks are
sampled, not continuous collision guarantees. This demo visualizes trajectories;
it does not send hardware commands.

Choose **FCL**, **spheres**, or **SDF**. CUDA is the default for spheres/SDF and
MDN inference; FCL, numerical IK and OMPL run on CPU. CPU-only operation:

```bash
ros2 launch roscon_planner dual_demo.launch.py collision_device:=cpu mdn_device:=cpu
```

The MDN still models a single original six-joint arm in its local base frame;
the same checkpoint serves both identical arms. Collision validity comes from
the full-cell checker, not the network.

## Plan one arm

Select `robot_1` or `robot_2` to use the original six-joint workflow. The other
arm stays at its displayed pose and participates in collision checks as fixed
geometry. Reset affects only the selected arm. Changing modes preserves the
current joint positions, stops playback, and clears old plans and drafts.

## Services and implementation

Add `rviz:=false` for service-only use. `/planner/select_robot` accepts
`robot_1`, `robot_2`, or `both`; `/planner/robots` reports the active mode.
In coordinated mode, `PlanPointToPoint` requires `target` and `second_target`;
`PlanSurface` requires equal-length `waypoints` and `second_waypoints` arrays
in their respective base frames. Trajectories use all 12 prefixed joint names,
ordered `robot_1_joint_1` … `robot_2_joint_6`. Individual mode keeps canonical
six-joint trajectory names. An explicit Surface start must match all displayed
joints for the selected mode.

- `scripts/dual_robot_model.py`: full-cell URDF and frozen-arm snapshots.
- `scripts/dual_robot_demo.py`: displayed joints, mode selection and backend lifecycle.
- `src/dual/planner.cpp`: combined limits, collision checks and point-to-point goals.
- `src/dual/surface.cpp`: paired Cartesian continuation.
- `src/point_to_point/joint_sampling.cpp` and `src/surface/timing.cpp`: search,
  refinement and timing shared with the single-arm planners.
- `src/planning_node.cpp`: existing ROS services, target markers and playback.
