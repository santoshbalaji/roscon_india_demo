# roscon_collision

| FCL mesh checks | GPU sphere checks | GPU SDF checks |
| --- | --- | --- |
| ![FCL in RViz](docs/images/fcl.png) | ![GPU spheres in RViz](docs/images/spheres.png) | ![GPU SDF in RViz](docs/images/sdf.png) |

Actual RViz previews at the same collision-free pose. Red/blue SDF slices show
signed distance, not robot collision status.

Move the ABB IRB1300 in RViz and inspect self-collisions and robot–environment
collisions. This is a visualization/checking demo, not a hardware controller.

## Dependencies and build

Use Ubuntu 24.04 with ROS 2 Jazzy installed. Required libraries include FCL,
Assimp and yaml-cpp; ROS dependencies include RViz, URDF and joint/robot state
publishers. The workspace supplies the robot description, RViz panels and messages.

From the ROS workspace root:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep
# Run sudo rosdep init once if rosdep has not been initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to roscon_collision \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROSCON_ENABLE_CUDA=OFF
source install/setup.bash
```

GPU modes additionally require an NVIDIA GPU, working driver, CUDA toolkit
(`nvcc`) and a CUDA-compatible host compiler. On this workspace, GCC 12 is used:

```bash
colcon build --packages-up-to roscon_collision \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROSCON_ENABLE_CUDA=ON \
  -DCMAKE_CUDA_HOST_COMPILER=/usr/bin/g++-12
source install/setup.bash
```

Install that compiler if needed (`sudo apt install g++-12`). If CUDA is not found,
the build retains FCL support; selecting a GPU mode reports an error.

## Collision methods and running

| `collision_backend` | Method | Requires |
| --- | --- | --- |
| `fcl` | Robot meshes against meshes and environment shapes | CPU |
| `gpu_spheres` | Sphere–sphere checks for self and environment collisions | CUDA |
| `gpu_sdf` | Sphere–sphere self checks; robot spheres against environment signed distances | CUDA |

```bash
ros2 launch roscon_collision demo.launch.py                         # FCL
ros2 launch roscon_collision demo.launch.py collision_backend:=gpu_spheres
ros2 launch roscon_collision demo.launch.py collision_backend:=gpu_sdf
```

Run one demo at a time. Use the RViz panel to move joints and switch methods.
Add `rviz:=false` for a headless run. **Orange** means a clear robot link,
**magenta** self-collision, **red** environment collision, and **yellow** both.
One sphere contact colors the whole link. SDF distance-slice colors are separate.

### Short demo video

[Watch the 9-second collision demo](docs/videos/collision_demo.mp4): FCL, GPU
spheres, then GPU SDF. Each method shows a clear pose, motion toward the workbench,
and a verified collision. The complete RViz interface is recorded at 1280×800,
30 fps, matching the documentation previews.

### Presentation image

[Three-method comparison image](docs/images/collision-methods.png) — an AI-generated
conceptual illustration based on the RViz previews, suitable for presentation slides.
The previews at the top are actual RViz screenshots.

## Environment configuration

Edit [config/environment.yaml](config/environment.yaml):

```yaml
sphere_radius: 0.10               # Maximum cover radius, metres; must be > 0
ignore_adjacent_links: true        # Skip direct parent–child pairs
# Optional extra exclusions; [] checks every non-neighbor pair.
disabled_self_collisions:
  - [link_2, link_4]
  - [link_4, link_6]
# Keep the objects list below these settings; use objects: [] for an empty scene.
```

The radius controls robot and environment covers; exact sphere shapes retain
their original radius. Smaller radii create more spheres and increase computation.
Covers fill link bounding boxes, so they can report collisions absent from the
meshes. Exclusions ignore entire link pairs and can hide genuine contact.
Mesh SDFs require closed, consistently oriented meshes.

Rebuild `roscon_collision` and restart after edits. To use another scene, pass
`environment_file:=/absolute/path/scene.yaml`. A launch argument such as
`sphere_radius:=0.05` overrides the YAML. `sdf_cell_size` controls visualization
sampling, not collision accuracy. `robot_file` accepts another expanded URDF.

## Code and tests

`collision_node.cpp` handles ROS, mode selection and markers. `scene_checker.cpp`
provides synchronous CPU checks for IK/planning. `sphere_*` and `sdf_*` implement
the models and CPU references; `gpu_*.cu` contains the CUDA kernels.

```bash
colcon test --packages-select roscon_collision --event-handlers console_direct+
colcon test-result --verbose
```

Set `ROSCON_TEST_CUDA=1` before `colcon test` to include GPU ROS integration tests.
Robot assets and attribution are in [roscon_description](../roscon_description/NOTICE.md).

## Shared IK/planning API

`SceneChecker` exposes synchronous candidate checks without publishing joint states.
Construct it with an explicit device (`"cpu"` by default, or `"cuda"`) and select
`"fcl"`, `"spheres"`, or `"sdf"` in `check()`. FCL stays on CPU; CUDA sphere/SDF
checks reuse this package's `GpuSpheres` and `GpuSdf` classes, geometry and pair
exclusions. GPU failure is reported, never treated as a collision-free result.
The kinematics demo selects CUDA by default; existing planner calls retain CPU
behavior. Its `clearance()` method remains a CPU reference calculation.

SDF collision-only checks first test each mesh's local bounding box on the selected
device. A sphere separated from that box cannot touch the mesh, so expensive
triangle-distance and inside/outside calculations are skipped for that pair.
Nearby pairs still use the complete mesh. Exact-distance queries and `clearance()`
do not use this shortcut; collision-only result distances can be lower bounds.

See the [kinematics GPU guide](../roscon_kinematics/docs/gpu_pipeline.md) for the call path.
