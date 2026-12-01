# roscon_kinematics

| Single-arm IK | Learned IK on a linear track |
| --- | --- |
| ![Single-arm kinematics in RViz](docs/images/ipopt-kinematics.png) | [![Track IK recording](docs/images/track_demo.png)](docs/videos/mdn_dls_ik_demo.mp4) |

ROS 2 Jazzy demos for a six-axis arm and the same arm on a linear track (7 DOF).
Compare **IPOPT** and **MDN + DLS**, with collision checks from `roscon_collision`.

## Methods

**IPOPT** uses the current configuration and 16 predefined seeds. A CPU
interior-point optimizer minimizes pose error and a small posture penalty while
constraining joint limits and the minimum Jacobian singular value.

![IPOPT search pipeline](docs/images/ipopt-method.png)

**MDN + DLS** uses a trained mixture-density network to propose 24 joint
configurations. Accurate proposals pass directly; others receive bounded CPU
damped least-squares correction. This method never calls IPOPT. Neural inference
uses CUDA by default, with explicit CPU mode available.

![MDN inference and correction pipeline](docs/images/mdn-method.png)

Both methods validate pose accuracy, joint limits and singularity, remove duplicate
configurations, and check self/environment collisions using **FCL**, **spheres**, or
**SDF**. Searches stop at three distinct valid solutions or exhausted candidates.
MDN can propose solutions for unseen poses, but neither method guarantees success
or every IK branch. These demos preview configurations, not collision-checked motion.

## Dependencies and build

Use Ubuntu 24.04 and ROS 2 Jazzy. Dependencies include IPOPT, Eigen, KDL,
yaml-cpp, FCL/Assimp, RViz2, robot_state_publisher, Xacro and interactive_markers.
Workspace packages: `roscon_description`, `roscon_collision`, `roscon_msgs`, and
`roscon_rviz_plugins`. The default GPU build also requires a CUDA toolkit and
compatible NVIDIA driver. FCL, IPOPT and DLS run on CPU.

From the workspace root, with rosdep initialized:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt-get install build-essential pkg-config python3-colcon-common-extensions python3-rosdep python3-venv
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to roscon_kinematics --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

For a CPU-only build, append `-DROSCON_ENABLE_CUDA=OFF` to the build command.
See [GPU setup](docs/gpu_pipeline.md) for CUDA details and device troubleshooting.

## Launch and use

Run one demo at a time:

```bash
ros2 launch roscon_kinematics demo.launch.py        # 6 DOF arm
# Or:
ros2 launch roscon_kinematics track_demo.launch.py  # 7 DOF arm on track
```

For CPU mode, append `mdn_device:=cpu collision_device:=cpu` to either launch.
Both demos start at zero. In **Kinematics → Cartesian**, enter a target or move
the marker, select a method and collision backend, then click **Find solutions**.
Select a result and click **Preview**. Moving the marker does not move the robot.
Diagnostics remain visible below the tabs.

Edit [solver.yaml](config/solver.yaml) for tolerances and the solution limit, or
[environment.yaml](config/environment.yaml) for obstacles. The track uses a
separate compatible MDN checkpoint. Bundled checkpoints allow inference without
installing Python training dependencies.

## Recorded track demos

- [IPOPT on the linear track](docs/videos/ipopt_ik_demo.mp4)
- [MDN + DLS on the linear track](docs/videos/mdn_dls_ik_demo.mp4)

Each video is 24 seconds, with accelerated playback labeled in the footer.
Displayed solver timings remain the original measured times. Each runs the same three pose targets with **FCL**, **spheres**, then **SDF**
on the 7-DOF robot. The overlay shows measured search times, accepted solutions,
self/environment collision rejection counts, and collision-check errors. Accepted
configurations are previewed in RViz. Collision backends run on CPU; MDN inference
runs on CUDA. These are configuration previews, not planned trajectories.

[Recorded timings and collision results](docs/videos/ik_recorded_timings.json)
include all 18 searches and the track model checksum. To reproduce from a sourced
workspace with a running X display, run
`bash scripts/recording/record_demo.sh` from this package directory. This replaces
both MP4 files; set `IK_RECORD_MODE=--pilot` for a timing-only rehearsal or
`IK_RECORD_DISPLAY` to choose an unused nested display number (default: 94). Logs and pilot timings
remain in the temporary directory printed by the recorder.

## MDN training

![MDN data generation, training and reload pipeline](docs/images/mdn-training.png)

For GPU training, create the isolated Python environment from the workspace root:

```bash
python3 -m venv --system-site-packages .venv-gpu
source .venv-gpu/bin/activate
python -m pip install -r src/roscon_india_demo/roscon_kinematics/requirements-gpu.txt
ros2 launch roscon_kinematics track_demo.launch.py
```

The requirements use CuPy with CUDA 13 runtime wheels; see [GPU setup](docs/gpu_pipeline.md)
for compatibility. Explicit CPU training uses NumPy and PyYAML instead of CuPy.
The launch's `mdn_device` selects both training and inference devices.

Open **Training → Train MDN model**. A separate process samples 40,000 bounded
joint configurations, computes FK on CPU, then trains an 8-component, 96-hidden-unit
MDN for 80 epochs. Training uses a 90/10 split, negative log likelihood and Adam
on CUDA (or explicit CPU). The best validation checkpoint is exported as JSON,
checked against the active robot, and loaded without moving it. Density loss does
not measure IK accuracy; runtime validation remains necessary.

The previous model remains usable during training and on failure. Models and
`training.log` are stored under `~/.ros/roscon_kinematics/arm/` or `track/` and reused
on the next launch. Override `training_samples`, `training_epochs`, or
`training_python` through launch arguments.

## Code layout

- `src/common/`: robot FK, Jacobian, acceptance checks and duplicate detection.
- `src/ipopt/`: IPOPT optimization and predefined seeds (`ik_solver` library).
- `src/mdn/`: learned proposals, CUDA inference and DLS correction (`mdn_solver` library).
- `src/node.cpp`: method selection, collision filtering, ROS commands and results.
- `src/training/` and `scripts/`: dataset generation, training and ROS training service.

The solver libraries depend on common robot math, not each other. See the
[learned IK guide](docs/learned_ik.md) for training details and measured limitations.
Licensed under [Apache 2.0](LICENSE).
