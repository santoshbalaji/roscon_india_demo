# ABB IRB1300 model attribution

IRB1300 Xacro and visual/collision STL files are adapted from:
https://github.com/cmu-mfi/abb_omnicore_ros2/tree/adbade1df188cd20af20a63e310e10c7745c6464/robot_specific_config/abb_irb1300_support

The support package declares Apache-2.0 (LICENSE). The repository also includes
BSD-3-Clause, copyright 2025 Carnegie Mellon University, Manufacturing Futures
Institute; retained here as LICENSE-IRB1300-BSD. Upstream support-package authors
include Geoffrey Chiou, Levi Armstrong, Yadunund, and the ROS-Industrial community.

Changes: localized mesh paths and material, recentered the CAD base mounting axis,
raised the base visual bottom to z=0, adjusted the joint_1 origin consistently,
set illustrative nonzero effort limits, and added a separate welding torch and
Gazebo controller wrapper. Mesh files are copied unchanged. The source package
contains inherited IRB1200 documentation: its inertia, effort and calibration
values should not be treated as manufacturer-verified IRB1300 data. This is a
community visualization/simulation model, not an ABB-certified digital twin.

Reusable entry points:
- `urdf/irb1300.urdf.xacro`: bare six-axis robot.
- `urdf/irb1300_macro.xacro`: reusable macro with optional caller-supplied prefix.
- `urdf/irb1300_welding.urdf.xacro`: fixed-base robot, 180 mm torch, TCP and Gazebo
  position controllers. Arguments: `arm` (topic namespace), `home` (six radians).
