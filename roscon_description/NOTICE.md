# ABB IRB1300 model attribution

This package and its adapted robot descriptions use Apache-2.0; see [LICENSE](LICENSE).

## Pinned upstream source

The IRB1300 Xacro and visual/collision STL files come from the original
IRB1300-support revision, dated 2025-11-12:

[cmu-mfi/abb_omnicore_ros2, commit 6181513a9e4743587c2c55b607f4e556c5322992](https://github.com/cmu-mfi/abb_omnicore_ros2/tree/6181513a9e4743587c2c55b607f4e556c5322992/robot_specific_config/abb_irb1300_support).

At this revision, the support package declares `Apache2` in `package.xml`, and
the repository's only license file is the Apache-2.0 `LICENSE`, copied here.
No file-specific license exceptions were found in the support package.
All 14 local STL files were verified byte-for-byte using Git blob hashes against
this revision. Later repository additions are not part of this model source.

Upstream support-package authors include Geoffrey Chiou, Levi Armstrong,
Yadunund, and the ROS-Industrial community. The IRB1300 support was contributed
through Carnegie Mellon University, Manufacturing Futures Institute's repository.

## Local adaptations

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
  position controllers. Arguments: `arm` (topic namespace), `home` (six radians),
  `gazebo` (mount/controllers, default true), `simple_collision` (boxes, default true).
