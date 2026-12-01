# Dual-arm point-to-point benchmark

This suite calls the production paired-pose `DualPlanner` directly. It measures
RRTConnect, RRTstar and PRM, with no refinement or CHOMP-style refinement, under
FCL/CPU, spheres/CPU, spheres/CUDA, SDF/CPU and SDF/CUDA collision checking.

Run from the ROS workspace source directory after sourcing ROS Jazzy and the
workspace dependency overlay. Use an isolated build so the recorded binaries
and fixtures remain reproducible:

```bash
colcon build --base-paths roscon_india_demo \
  --build-base /tmp/dual-study-build --install-base /tmp/dual-study-install \
  --packages-up-to roscon_planner roscon_rviz_plugins \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source /tmp/dual-study-install/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 roscon_india_demo/roscon_planner/scripts/benchmark/prepare_study.py \
  /tmp/dual-study-fixtures
python3 roscon_india_demo/roscon_planner/scripts/benchmark/run_study.py \
  --fixtures /tmp/dual-study-fixtures --output /tmp/dual-study-results \
  --bin-dir /tmp/dual-study-install/roscon_planner/lib/roscon_planner \
  --seeds 11,29,47 --budget 3
python3 roscon_india_demo/roscon_planner/scripts/benchmark/analyze_study.py \
  /tmp/dual-study-results /tmp/dual-study-analysis
```

Requires the project's ROS/CUDA dependencies plus Python YAML, NumPy and
Matplotlib. Run trials serially with other builds/tests stopped. Do not run CPU
and GPU configurations concurrently. Fresh subprocesses reset OMPL's seed.
The default 360 trials can take tens of minutes; progress is printed after each
trial. Raw paths and failed trials are retained. Existing trial keys are skipped
on resume: use a **new output directory** after changing fixtures, binaries,
budget or seeds. `--pilot` checks one RRTConnect/no-refinement seed per scenario
and device; keep pilot data separate from the main study.

`collision_benchmark` checks identical direct-route state sequences and reports
wall time per state plus collision masks. `dual_benchmark` times a warmed
planning request, excluding setup, independent post-validation and serialization.
The collision-check and clearance times in its result are **nested** costs,
not additive stages. Their calls/time include sampling, simplification, refinement
and validation, but exclude the separately measured goal-IK stage.

The fixtures contain a direct-clear route, environment-only obstruction,
inter-arm-only obstruction, and a combined obstruction. They use actual robot
geometry with the existing collision exclusions. The successful returned paths
are rechecked at 0.01 rad with both the selected backend and FCL; both Cartesian
goal poses are checked. These are discrete simulation checks, not hardware tests.

The study uses a wall-time search budget. Seeds do not make CPU and GPU search
histories identical: faster checks change how much work fits in the budget.
RRTstar/PRM optimization and path simplification are also time-dependent. The
separate collision microbenchmark is the controlled device-cost comparison.

For a separately labelled budget-sensitivity run, use a new output directory:

```bash
python3 roscon_india_demo/roscon_planner/scripts/benchmark/run_study.py \
  --fixtures /tmp/dual-study-fixtures --output /tmp/dual-study-long \
  --bin-dir /tmp/dual-study-install/roscon_planner/lib/roscon_planner \
  --scenarios environment,combined --algorithms rrt_connect --optimizers none \
  --seeds 11,29,47 --budget 10
```

`verify_witness.py` independently checks explicitly supplied lift/rotate/lower
joint-space routes for the obstructed scenarios. It uses the benchmark's direct
edge validation and skips the search by selecting an unsupported algorithm. Its
results establish sampled route feasibility only; they are never included in
planner success statistics.

## Traditional RRTConnect: more search samples

After building `roscon_planner` (which provides `joint_query_benchmark`),
run this comparison without loading or invoking a neural model:

```bash
python3 roscon_india_demo/roscon_planner/scripts/benchmark/run_sampling_budget.py \
  --budgets 3,15 --seeds 301,302,303 --output /tmp/traditional_sampling_budget.json
```

This uses the gantry/workpiece crossing, uniform RRTConnect, no optimizer, FCL CPU,
spheres GPU and SDF GPU. It reports actual search sampler calls and their rate,
including failed searches. Each successful path must pass final FCL validation.
