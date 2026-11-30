# ROSCon robot demos

ROS 2 Jazzy demos using a shared ABB IRB1300 description.
Run each demo separately to avoid competing joint-state publishers.

| Package | Purpose | Launch command |
| --- | --- | --- |
| [roscon_collision](roscon_collision/README.md) | CPU FCL and GPU sphere/SDF collision checks | `ros2 launch roscon_collision demo.launch.py` |
| [roscon_kinematics](roscon_kinematics/README.md) | Constrained IK and interactive targets | `ros2 launch roscon_kinematics demo.launch.py` |
| [roscon_planner](roscon_planner/README.md) | Motion planning, refinement and path validation | `ros2 launch roscon_planner demo.launch.py` |
| [roscon_welding_demo](roscon_welding_demo/README.md) | Plate-panel welding showcase and planning cell | `ros2 launch roscon_welding_demo demo.launch.py` |
| [roscon_welding_gazebo](roscon_welding_gazebo/README.md) | Two-robot welding visualization in Gazebo | `ros2 launch roscon_welding_gazebo demo.launch.py` |

Each package README contains its dependencies, build/run instructions and scope.
See the [code guide](CODE_GUIDE.md) for source entry points and
[robot attribution](roscon_description/NOTICE.md) for model provenance.
