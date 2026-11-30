# Learned multi-solution IK

The **MDN + DLS** method implements the mixture-density-network option
from the reference diagram. A trained neural network proposes joint configurations
conditioned on the target pose. A bounded damped least-squares (DLS) step corrects proposals only when direct kinematic validation fails, then the selected
collision checker determines which results are available for preview.

## Try both methods in RViz

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to roscon_kinematics --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch roscon_kinematics demo.launch.py
```

In **Kinematics → Cartesian**:

1. Enter XYZ and roll/pitch/yaw, or use **Copy current**.
2. Choose **IPOPT** or **MDN + DLS**.
3. Select **fcl**, **spheres**, or **sdf** as the collision checker.
4. Learned IK uses 24 candidates and sampling seed 42.
5. Press **Find solutions**. Search leaves the robot unchanged.
6. Wait for completion, select a result, and press **Preview**.

The always-visible **Diagnostics** section shows the generator/checker, proposal and total elapsed
time, accepted solutions, optimization failures, duplicates, collision rejections,
and checking errors. Repeat the same target with each method to compare results.
Moving the interactive marker only updates the target fields. Click **Find
solutions** to run the selected method, then **Preview** to display a result.
The legacy `/target_pose` API remains available for explicit single IPOPT solves
without collision filtering.

A compatible trained model is loaded by the launch file. The panel reports its
availability. A missing, corrupt, or incompatible model rejects learned searches;
it does not silently substitute predefined seeds. IPOPT searches remain available.

## Simple pipeline

1. Encode the target as nine values: XYZ and the first two rotation-matrix columns.
2. Standardize using the training mean and scale. A 96-unit tanh hidden layer
   predicts eight mixture weights, joint means, and diagonal standard deviations.
3. Try component means in descending weight order, then sample the learned
   mixture. Proposed joint values are bounded to provide valid correction starts.
4. Check joint limits, FK pose errors, and the Jacobian singularity threshold.
   If the candidate already passes, skip correction; otherwise use `refine.cpp` (CPU DLS).
   The learned path never calls IPOPT.
   Both paths use the same validation helper. Approximate or failed IK is not offered.
5. Deduplicate equivalent configurations and check self/environment collisions
   using the requested **FCL (CPU), sphere (CUDA), or SDF (CUDA)** backend.
6. Stop either search after `solution_limit` collision-free solutions
   (default 3; use 0 to check every proposal), or when all proposals are exhausted.
   Rank final valid solutions by squared physical joint distance from the robot's
   configuration at search start. Preview rechecks collisions with the same backend.

The IPOPT baseline uses the current configuration plus 16 predefined seeds. The
learned method uses only neural proposals; it does not append baseline seeds.
Both use the same acceptance criteria and collision checking. Sampling seed and candidate
count control proposals, not the number of final solutions. More proposals do not
guarantee more distinct solutions or complete coverage of all IK branches.

The model learns kinematics, not obstacles. Scenes can change without retraining;
collision checks always use the current scene. Geometry, chain, joint order, or
joint-limit-margin changes require a compatible model. Load-time checks compare
joint names, bounds, and a signature of the chain's joints, transforms, and axes.

## Training from the robot model

Training uses **CuPy on CUDA**, with explicit NumPy CPU mode. Runtime neural inference uses C++/CUDA;
there is no PyTorch or Python inference server dependency.

From a sourced workspace with the GPU environment activated, generate FK data and train:

```bash
ros2 run roscon_kinematics generate_ik_data \
  "$(ros2 pkg prefix --share roscon_description)/urdf/irb1300.urdf" \
  base_link flange /tmp/ik_training 40000 123

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
ros2 run roscon_kinematics train_mdn.py \
  --data /tmp/ik_training --output /tmp/seed_mdn.json \
  --components 8 --hidden 96 --epochs 80 --batch 256 --seed 42 --device cuda

ros2 launch roscon_kinematics demo.launch.py learned_model:=/tmp/seed_mdn.json
```

The exporter samples bounded joints with a 0.01 rad joint margin, computes poses
using the same C++ `Robot` FK implementation as the solver, and writes CSV plus
chain metadata. Samples are not collision-filtered. The trainer uses a seeded
90/10 train/validation split, mixture negative log likelihood, ordinary
backpropagation, and Adam updates. It exports the best validation checkpoint as
readable JSON. Training metadata and an inference parity fixture are included.

The bundled demo model was trained on 36,000 pairs and validated on 4,000. Its
held-out negative log likelihood improved from **6.7415 to −2.2888** over 80 epochs.
This is a density-model metric, not an IK accuracy or collision-success rate.

## ROS and code map

- `/ik_search` (`roscon_msgs/msg/IKSearch`): target, `method` (`ipopt`/`learned`),
  `collision_backend` (`fcl`/`spheres`/`sdf`), `candidates` (1..128 for learned),
  and `random_seed`.
- `/ik_solutions`: generation-tagged progress and filtered results with method,
  collision backend, counts, and timings. Preview is available after completion.
- `/ik_model_status`: latched model availability information.
- `/ik_find_solutions` remains the legacy predefined-seed/SDF request topic.

`learned_seeds.cpp` contains model loading and inference, `generate_ik_data.cpp`
creates FK data, and `scripts/train_mdn.py` contains the network loss and training.
`node.cpp` selects IPOPT for the baseline and `refine.cpp` for MDN correction; the RViz
panel submits explicit options for each search. Elapsed search time includes the
candidate validation, optional optimization, scheduling, and collision checking.
Search yields between candidates on a 1 ms timer; display updates remain at 50 ms.
Logs report direct candidates, DLS corrections, and IPOPT calls separately. Learned searches report zero IPOPT calls.
Early stopping can return fewer branches and does not guarantee the closest branch.

Tests cover training gradients, Python/C++ inference parity, seeded sampling,
model compatibility, diverse refined solutions, all three collision backends,
missing-model behavior, malformed requests, and both panel selections.

```bash
colcon test --packages-select roscon_kinematics roscon_rviz_plugins \
  --event-handlers console_direct+
colcon test-result --verbose
```

Reference: [Bishop, *Mixture Density Networks* (1994)](https://www.microsoft.com/en-us/research/publication/mixture-density-networks/).

## Track model and RViz training

`track_demo.launch.py` uses the same arm plus a bounded prismatic Y joint.
`models/track_mdn.json` is trained for that seven-joint chain; the six-axis model
is deliberately rejected for it. Linear-joint duplicate tolerance is 0.01 m;
rotary-joint tolerance remains 0.05 rad with angle wrapping.

The **Training** tab’s **Train MDN model** button calls `/ik_train_model` (`std_srvs/Trigger`).
`training_node.py` runs CPU data generation followed by CUDA/CuPy training and publishes
latched progress on `/ik_training_status`. `/ik_reload_model` validates the staged
`candidate.json` before promoting it to `model.json` and replacing the active model.
A duplicate training request is rejected while a job is running. Shutting down
the demo terminates its training child process.

By default both models use 40,000 training pairs (90% train / 10% validation),
8 mixture components, 96 hidden units, 80 epochs, data seed 123 and training seed 42.
The track model's held-out NLL improved from 7.8410 to 0.9772. This is not a speed
or accuracy comparison between robot configurations.

See [GPU execution and shared collision checking](gpu_pipeline.md) for device selection, installation, and the exact library call path.

## Generalization and correction limits

The MDN can propose configurations for unseen target poses. Coverage and accuracy
are most reliable near the training distribution; neither extrapolation nor a
complete set of IK branches is guaranteed. The bundled weights are unchanged by
the DLS integration. This is a hybrid learned/numerical method, not neural-only IK.

DLS solves a small damped 6-by-6 system using the geometric Jacobian. Each step
is limited to 0.25 rad or 0.05 m, clipped to joint bounds, and backtracked if pose
error does not decrease. It stops at the existing pose tolerances, stagnation, or
80 iterations (also bounded by `max_iterations`). Final validation retains the
singularity threshold. Unlike IPOPT, DLS does not optimize a singularity constraint;
it rejects a converged configuration that fails screening. It can get stuck or
return fewer solutions. There is no hidden IPOPT fallback.

Neural inference stays on the selected CPU/CUDA device; DLS runs on CPU. IPOPT
remains a build dependency for the separate baseline method. Retraining with
better workspace coverage can improve proposals, but cannot replace validation.

### Small unseen-target comparison

A local CPU check used 20 new, uniformly sampled joint configurations per robot
(random seed 97531), FK-generated targets, the bundled models, 24 proposals
(sampling seed 42), and an early stop at three distinct valid solutions. Both
correction methods received exactly the same proposals and acceptance thresholds.

| Robot | Raw MDN: targets reached | MDN + DLS: targets reached | MDN + IPOPT: targets reached | DLS mean search time | IPOPT mean search time |
| --- | --- | --- | --- | --- | --- |
| 6 DOF arm | 0/20 | 18/20 | 18/20 | 0.43 ms | 633 ms |
| 7 DOF track | 0/20 | 19/20 | 20/20 | 0.19 ms | 749 ms |

Times include candidate validation/correction and deduplication, but exclude
network inference, collision checks, ROS scheduling, and visualization. These are
small-sample local measurements, not end-to-end latency guarantees. IPOPT also
handles its singularity constraint during optimization; DLS only screens the
final configuration. The missed track target demonstrates why DLS cannot promise
the same coverage. Raw neural predictions still need numerical correction with
these checkpoints. GPU integration tests separately exercise both robot demos
and all three collision backends.
