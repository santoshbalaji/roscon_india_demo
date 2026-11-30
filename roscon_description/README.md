# roscon_description

Shared **ABB IRB1300-7/1.4** model for the collision, planning and welding demos.
Includes visual/collision meshes and an optional welding torch.

![ABB IRB1300 model visualized in RViz](docs/images/irb1300-rviz.png)

## Build and visualize

With ROS 2 Jazzy installed, run from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select roscon_description
source install/setup.bash
ros2 launch roscon_description view.launch.py
```

The viewer opens RViz and the joint-state publisher GUI. Move the joint sliders
to update the robot pose in RViz. Dependencies include Xacro, RViz,
robot_state_publisher and joint_state_publisher_gui.

## Models

- `urdf/irb1300_macro.xacro`: reusable robot macro with an optional link/joint prefix.
- `urdf/irb1300.urdf.xacro`: bare robot; generates `irb1300.urdf` during the build.
- `urdf/irb1300_welding.urdf.xacro`: robot with a torch and 180 mm TCP offset.
  Generates `irb1300_welding.urdf` for planning without Gazebo plugins.
  Gazebo uses the Xacro directly with its default mount and controllers.

## License and attribution

**Apache License 2.0** — see [LICENSE](LICENSE). The model is sourced from the
original Apache-licensed IRB1300 support revision
[`6181513`](https://github.com/cmu-mfi/abb_omnicore_ros2/tree/6181513a9e4743587c2c55b607f4e556c5322992/robot_specific_config/abb_irb1300_support).
See [NOTICE.md](NOTICE.md) for attribution, source verification and local changes.

This community model is for visualization and simulation. Its approximate
inertias and calibration data are not an ABB-certified robot model.
