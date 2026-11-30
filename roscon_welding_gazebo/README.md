# Two ABB IRB1300 robots welding in Gazebo

Two six-axis ABB IRB1300-7/1.4 robots carry straight welding torches. They approach
a shared three-plate workpiece, trace two separate 400 mm butt seams together,
turn off their blue arc indicators, retract, and return home. Gazebo Harmonic and
ROS 2 Jazzy are used. The companion `roscon_welding_demo` previews the left-arm seam in RViz.

## Build and launch

From your workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to roscon_welding_gazebo
source install/setup.bash
ros2 launch roscon_welding_gazebo demo.launch.py
```

If Gazebo is missing: `sudo apt install ros-jazzy-ros-gz`.

```bash
# Without the Gazebo window:
ros2 launch roscon_welding_gazebo demo.launch.py headless:=true
# Show the cell without running the weld path:
ros2 launch roscon_welding_gazebo demo.launch.py demo:=false
# Start the path from another sourced terminal:
ros2 run roscon_welding_gazebo welding_demo.py --ros-args -p use_sim_time:=true
```

The controllers first move from zero angles to the starting pose. The sequence
then takes about 35 simulation seconds; slower computers take longer. Stop and
relaunch to restart. Run only one cell instance at a time because topic names are
fixed. Long pauses stop the demo after 10 wall seconds without feedback.

## Small, separate pieces

- `roscon_description/urdf/irb1300_macro.xacro`: shared robot links, joints and
  meshes. The bare `irb1300.urdf.xacro` is expanded into `irb1300.urdf` at build
  time for the collision, kinematics, planner packages; `irb1300_welding.urdf` supplies the RViz welding torch model.
- `roscon_description/urdf/irb1300_welding.urdf.xacro`: torch, TCP, fixed mount,
  simple box collision geometry, six Gazebo position controllers and joint feedback.
- `worlds/welding.sdf.xacro`: table, three plates, seam guides and arc indicators.
- `launch/demo.launch.py`: loads the shared description twice, converts it to SDF,
  and starts Gazebo, ROS bridges and separate robot state publishers.
- `config/weld_path.yaml`: named waypoints with joint angles, TCP positions,
  duration and welding on/off. Angles are radians, positions are metres.
- `scripts/welding_demo.py`: interpolates joint waypoints for both arms, checks
  feedback before advancing, and switches the visual arcs and `/welding/active`.
- `scripts/teach_path.py`: optional offline IK helper to regenerate the YAML after
  changing the seam. The playback node does not run IK or require MoveIt.

The bases are at `(-1, -0.45, 0)` and `(1, 0.45, 0)`; the second robot faces the
first with a 180-degree yaw. Both use the same path in their own base frames.
The two world seams are at `x=-0.12` and `x=0.12`, from `y=-0.2` to `0.2`.
The tool points down with a 5 mm standoff above the plate. Welding samples are
10 mm apart with 0.5 seconds between samples (nominal 20 mm/s).

To edit the seam, change `teach()` in the source package and run:

```bash
python3 src/roscon_india_demo/roscon_welding_gazebo/scripts/teach_path.py
colcon build --packages-up-to roscon_welding_gazebo
```

Robot meshes and attribution are in `roscon_description`; see its `NOTICE.md`.
The community model includes approximate inertias and calibration data, and is
not an ABB-certified model. The welding controller uses ideal velocity actuation.
This is a motion/visualization demo: no heat, metal deposition, weld-quality
prediction, collision-aware planning, or hardware control is implemented. Blue
arcs follow the taught TCP and are enabled only while joint tracking is within
0.01 rad; they are visual indicators, not measured electrical arcs. Collision
boxes are approximate. Revalidate clearance after changing the geometry/path.

## Validation

```bash
colcon test --packages-select roscon_welding_gazebo --event-handlers console_direct+
colcon test-result --verbose
```

Offline tests check all six joint limits, FK against taught TCPs, downward torch
orientation, submillimetre nominal weld interpolation, speed limits, mesh paths,
and URDF/SDF validity. Runtime testing must also check joint tracking and arc
activation through a complete approach–weld–retract cycle.
