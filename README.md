# ROSCon robot demos

| Robot model | Collision checking |
| --- | --- |
| [![ABB IRB1300](roscon_description/docs/images/irb1300-rviz.png)](roscon_description/README.md) | [![SDF collision demo](roscon_collision/docs/images/sdf.png)](roscon_collision/README.md) |
| **Single-arm IK** | **IK on a linear track** |
| [![Single-arm IK](roscon_kinematics/docs/images/ipopt-kinematics.png)](roscon_kinematics/README.md) | [![Learned IK on a track](roscon_kinematics/docs/images/track_demo.png)](roscon_kinematics/docs/videos/mdn_dls_ik_demo.mp4) |
| **Single-arm motion planning** | **Dual-arm motion planning** |
| [![Single-arm obstacle avoidance](roscon_planner/docs/images/single_arm_demo.png)](roscon_planner/README.md) | [![Dual-arm obstacle avoidance](roscon_planner/docs/images/dual_arm_demo.png)](roscon_planner/docs/dual_robot_demo.md) |
| **Dual-arm surface planning** | **Dual-arm welding** |
| [![Surface planning](roscon_planner/docs/images/surface_demo.png)](roscon_planner/docs/videos/dual_robot_surface_planning_gpu.mp4) | [![Welding demo](roscon_welding_demo/docs/images/steel_frame_demo.png)](roscon_welding_demo/README.md) |

ROS 2 Jazzy demos using a shared ABB IRB1300 description.
Run each demo separately to avoid competing joint-state publishers.

| Package | Purpose | Launch command |
| --- | --- | --- |
| [roscon_collision](roscon_collision/README.md) | CPU FCL and GPU sphere/SDF collision checks | `ros2 launch roscon_collision demo.launch.py` |
| [roscon_kinematics](roscon_kinematics/README.md) | Constrained IK and interactive targets | `ros2 launch roscon_kinematics demo.launch.py` |
| [roscon_planner](roscon_planner/README.md) | Motion planning, refinement and path validation | `ros2 launch roscon_planner demo.launch.py` |
| [roscon_welding_demo](roscon_welding_demo/README.md) | Opposing arms sharing a table, with six straight, curved and corner welds | `ros2 launch roscon_welding_demo demo.launch.py` |

Each package README contains its dependencies, build/run instructions and scope.
See the [code guide](CODE_GUIDE.md) for source entry points and
[robot attribution](roscon_description/NOTICE.md) for model provenance.

## Build the demos

Use Ubuntu 24.04 and ROS 2 Jazzy. From the workspace root (the directory containing
`src`, not this repository):

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to roscon_welding_demo --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

CUDA modes require a compatible NVIDIA driver and CUDA toolkit. For a CPU-only
build, add `-DROSCON_ENABLE_CUDA=OFF`; use the CPU launch options documented in
each package. Learned welding IK specifically requires CUDA.

The welding demo starts idle. Choose collision settings, click **Plan weld cycle**,
then **Play / resume**. Its [15-second showcase](roscon_welding_demo/docs/videos/welding_showcase_15s.mp4)
and [20-second planner explanation](roscon_welding_demo/docs/videos/welding_planners_20s.mp4)
use SDF GPU checks with MDN GPU goal IK and CPU DLS tracking.

Source code, model checkpoints, recordings and benchmark evidence are retained
with their reproduction scripts. Build outputs and caches are ignored. Package
licenses and robot attribution remain beside their source files.
