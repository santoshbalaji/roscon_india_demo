# GPU execution and shared collision checking

The demo uses `roscon_collision` directly as a C++ library. It does not publish
candidate joints or call the collision-demo node. The displayed robot changes
only when a valid solution is explicitly previewed.

| Stage | Implementation | Device |
|---|---|---|
| FK training data | KDL in `generate_ik_data` | CPU |
| MDN training | CuPy: forward pass, gradients, Adam updates | CUDA GPU |
| MDN neural inference | Two dense-layer CUDA kernels in `GpuMdn` | CUDA GPU |
| Feature normalization and mixture sampling | Eigen / standard C++ RNG | CPU |
| Pose, joint-limit and singularity validation | KDL / Eigen | CPU |
| Optional MDN correction | Damped least squares (no IPOPT) | CPU |
| Traditional solver | IPOPT | CPU |
| FCL collision check | `roscon_collision::SceneChecker` / FCL | CPU |
| Sphere collision check | `roscon_collision::GpuSpheres` | CUDA GPU |
| SDF collision check | `GpuSpheres` for self-collision, `GpuSdf` for obstacles | CUDA GPU |

## Collision call path

[`node.cpp`](../src/node.cpp) owns one shared scene checker:

```cpp
roscon_collision::SceneChecker checker(urdf, environment_file, sphere_radius, "cuda");
auto report = checker.check(joint_names, candidate_positions, "sdf");
```

The fourth constructor argument selects the device. The final `check()` argument
selects `fcl`, `spheres`, or `sdf`. FCL always runs on CPU.

[`SceneChecker`](../../roscon_collision/src/scene_checker.cpp) loads the URDF,
obstacles and excluded link pairs once. Its CUDA path calls the **same
`GpuSpheres` and `GpuSdf` classes used by the collision package's demo**.
Sphere covers and SDF geometry also come from that package. Buffers are uploaded
on first use and reused; candidate joint values only update transforms.

For sphere mode, robot self-pairs and robot/obstacle pairs are checked on CUDA.
For SDF mode, self-collision uses the sphere cover, while robot spheres are tested
against obstacle SDFs. This preserves the collision package's representation;
it is not a full robot-mesh SDF test. The scene-checker's planner clearance API
continues to use its explicit CPU reference calculations.

Direct MDN predictions, DLS-corrected candidates, and traditional IPOPT results pass through this checker.
Preview checks the selected configuration again. Collision errors never count
as collision-free results. Searches stop after three distinct valid solutions.

## MDN call path

[`LearnedSeeds`](../src/mdn/learned_seeds.cpp) validates the JSON checkpoint and uploads
its weights into [`GpuMdn`](../src/mdn/gpu_mdn.cu). The GPU computes the hidden tanh
layer and linear output layer. Weights and work buffers persist across searches;
kernels are warmed up during loading. The small output is copied back for seeded
mixture sampling and the existing validation/refinement pipeline. CPU and GPU
inference use the same checkpoint format and double precision.

[`train_mdn.py`](../scripts/train_mdn.py) uses one implementation of the MDN loss
and gradients, with CuPy arrays for CUDA or NumPy arrays for explicit CPU mode.
Training data, weights, gradients and Adam state stay on the selected device.
CSV loading, FK data generation, progress messages and JSON export remain on CPU.

The **Training** tab’s **Train MDN model** button calls `/ik_train_model`. The separate training process
uses the selected Python environment and `--device cuda`. On success,
`/ik_reload_model` validates and loads the new weights on the same inference device.
Bundled checkpoints need no conversion or retraining to run on CUDA.

## Installation and launch

The C++ CUDA code uses the CUDA toolkit available to CMake and builds PTX for
forward compatibility. Configure with `-DROSCON_ENABLE_CUDA=ON` (the default).

For Python training, create an isolated environment from the workspace root:

```bash
python3 -m venv --system-site-packages .venv-gpu
source .venv-gpu/bin/activate
python -m pip install -r src/roscon_india_demo/roscon_kinematics/requirements-gpu.txt
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch roscon_kinematics track_demo.launch.py
```

The supplied requirements use CUDA 13 component wheels and were verified on the
RTX 5080. They leave system Python and system CUDA untouched. For other CUDA
versions, use the matching wheel described in the [CuPy installation guide](https://docs.cupy.dev/en/stable/install.html).

Launch defaults are `mdn_device:=cuda` and `collision_device:=cuda`. An activated
virtual environment supplies the training interpreter. Alternatively, pass
`training_python:=/absolute/path/to/.venv-gpu/bin/python` explicitly. Use
`demo.launch.py` for the fixed six-axis arm.

CPU operation is an explicit choice, including training:

```bash
ros2 launch roscon_kinematics demo.launch.py mdn_device:=cpu collision_device:=cpu
```

There is no automatic GPU-to-CPU fallback. A missing CUDA build/device makes GPU
MDN unavailable or rejects GPU collision checks; CPU FCL remains usable. A missing
CuPy installation causes training to fail with a message and a log path, while
the previous model remains active.

## Verification and logs

- `[MDN] Loaded model on cuda` confirms GPU inference selection.
- `MDN training on CUDA: ...` identifies the training GPU.
- `[Collision] roscon_collision / sdf on cuda` identifies the collision route.
- The panel shows **Model ready · GPU** and training progress.

GPU tests compare MDN proposals against CPU inference, compare loss/gradients,
and compare CPU/CUDA collision reports for free, self-colliding and blocked poses.
Integration tests exercise both arm models, all collision methods, and training/reload.
Set `ROSCON_TEST_CUDA=1` and `ROSCON_TEST_DEVICE=cuda` to opt into the GPU tests;
otherwise the regression tests explicitly use CPU mode.

A small MDN and short candidate list can cost less to evaluate on CPU than the
GPU transfer/launch overhead. GPU execution is not a guarantee of lower total IK
latency; correction and collision filtering can still dominate a search.
