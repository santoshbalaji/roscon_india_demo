# roscon_kinematics

ROS 2 inverse-kinematics demo using **IPOPT** to solve for a robot's position and
orientation, with interactive visualization in RViz. The default model comes from
`roscon_description`.

## Demo visualization

![IPOPT kinematics demo in RViz showing the robot, interactive pose target, obstacles, and Kinematics panel](docs/images/ipopt-kinematics.png)

Use RViz's **Interact** tool to drag or rotate the target; release it to run IK.
Alternatively, enter a pose in the **Kinematics → Cartesian** tab and select
**Solve pose**. The panel shows position/orientation errors and the minimum
singular value. **Find alternatives for current target** searches multiple seeds;
select a result and choose **Preview selected solution** to display it.

## IPOPT algorithm

IPOPT is a local, interior-point optimizer for constrained nonlinear problems.
This package minimizes position error, orientation error, and a small posture
penalty that favors staying near the starting configuration. KDL computes forward
kinematics and the robot Jacobian from the URDF.

The optimization enforces joint limits with a margin and a minimum singular value
of the scaled Jacobian to avoid singular configurations. It uses finite-difference
derivatives and IPOPT's limited-memory Hessian approximation. Joint bounds and
the singularity margin are independently checked before accepting a solution;
reaching the target also requires the configured pose tolerances.

IPOPT can converge to different solutions from different seeds, and a feasible
result may only approximate the target. Collision checks filter the alternative
solutions; single-pose solves check kinematic constraints only. This demo displays
configurations and does not plan or validate motion between them.

## Dependencies

Use **Ubuntu 24.04 with ROS 2 Jazzy**. Required components include:

- **IPOPT**, **Eigen**, and **Orocos KDL / kdl_parser** for optimization and kinematics.
- **RViz2**, **robot_state_publisher**, **URDF/Xacro**, and **interactive_markers** for visualization.
- **FCL**, **Assimp**, and **yaml-cpp** for the shared collision library.
- Workspace packages: `roscon_description`, `roscon_collision`, `roscon_msgs`, and
  `roscon_rviz_plugins`.

Install build tools and resolve package dependencies from the workspace root
(after initializing rosdep if needed):

```bash
cd ~/event_ws/roscon_ws
source /opt/ros/jazzy/setup.bash
sudo apt-get update
sudo apt-get install build-essential pkg-config python3-colcon-common-extensions python3-rosdep
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

The default build uses system IPOPT (`coinor-libipopt-dev`). CUDA is optional for
the shared collision package.

## Build and launch

```bash
cd ~/event_ws/roscon_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to roscon_kinematics --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch roscon_kinematics demo.launch.py
```

For a CPU-only build, add `-DROSCON_ENABLE_CUDA=OFF` to the CMake arguments.
For a custom IPOPT installation, add `-DIPOPT_PREFIX=/absolute/path/to/ipopt`.

Solver weights, tolerances, joint margins, and startup joints are in
[`config/solver.yaml`](config/solver.yaml); obstacles are in
[`config/environment.yaml`](config/environment.yaml). Override these at launch:

```bash
ros2 launch roscon_kinematics demo.launch.py \
  parameters:=/absolute/path/solver.yaml \
  environment_file:=/absolute/path/environment.yaml
```

Use `rviz:=false` to run without the GUI. Run this demo separately from the
collision demo so they do not publish competing robot joint states.

## License

Licensed under the [Apache License 2.0](LICENSE).
