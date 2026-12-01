# Dual-arm point-to-point planning study

Recorded on 2026-12-01. This study exercises the production `DualPlanner::plan` implementation with paired Cartesian targets, not just a stand-alone joint-space search.

## Main findings

- The main matrix returned **165/360** successful plans; all **165** checked successes passed selected-backend and FCL sampled validation.
- GPU sphere/SDF collision checks were **2.65–4.63×** faster than the corresponding CPU checks on identical state sequences. CPU/GPU collision masks agree.
- Paired goal IK and goal filtering took a median **1.123 s** across the main trials; this CPU cost remains when collision checking uses CUDA.
- FCL binary collision checks are inexpensive in these fixtures, but its CPU minimum-distance queries can make CHOMP costly. Use the measured refinement-stage table rather than subtracting unrelated total planning times.
- A three-second search budget is intentionally bounded and insufficient for many obstructed requests. See the separate longer-budget experiment and supplied-route feasibility checks before interpreting failures.

| Scenario | Successful main trials / attempts |
| --- | --- |
| clear | 90/90 |
| environment | 0/90 |
| inter_arm | 59/90 |
| combined | 16/90 |

These counts pool different algorithms and collision models to describe scenario difficulty, not to rank devices. Exact configuration results follow.

## Scope and changes

STOMP has been removed from implementation, build dependencies, settings, service defaults, UI, tests and recording scripts. The remaining choices are RRTConnect, RRTstar and PRM, each with no optimizer or optional CHOMP-style covariant refinement. Empty optimizer selections now choose CHOMP. Obsolete standalone artifacts for the removed optimizer were also removed.

## Experimental design

- Hardware: Intel(R) Core(TM) Ultra 9 290HX Plus; NVIDIA GeForce RTX 5080 Laptop GPU, 595.99.02.
- 360 serial trials; seeds 11,29,47; one fresh process per configuration/seed, shuffled in a fixed order. OpenMP/BLAS thread caps are set to one; OMPL internal threading is unchanged. No benchmark trials run concurrently.
- Four scenarios × three OMPL algorithms × two optimizer settings × five collision/device combinations × three seeds. FCL is CPU only. Spheres and SDF are each tested on CPU and CUDA.
- OMPL search budget: **3 seconds**, separately from goal IK, simplification and refinement. RRTConnect range 0.4 rad; RRTstar range 0.4 rad; simplification allowance 0.15 s; CHOMP up to five iterations; clearance margin 0.03 m.
- Planning checks use a maximum joint step of 0.03 rad; independent post-checks use 0.01 rad, both with the selected backend and CPU FCL. Both end-effector targets are checked against 5 mm position and 0.02 rad orientation thresholds.
- Start/goal states and direct-edge collision classifications are checked before each timed planning call. This is a warmed workload: CUDA context creation, model loading and these checks are excluded. They are retained separately as setup/process measurements.
- Total time includes starting-state checks, multi-seed paired IPOPT goal IK, jointly-valid goal filtering, OMPL, simplification, CHOMP when enabled, and production final validation. It excludes ROS service overhead, playback, independent post-checks and output serialization.
- All trials, including timeouts and failures, are retained. A timeout is failure to find an exact path within this budget, not proof that no path exists.

## Scenario definitions

Both six-joint arms use the same robot model and mounts at y = −0.9 m and +0.9 m. All joints other than each arm’s first joint start and end at zero. Goals are converted to paired Cartesian poses; IK may choose other valid joint branches.

| Scenario | Start first joints (arm 1, arm 2) | Goal first joints | Environment / direct-route condition |
| --- | --- | --- | --- |
| clear | (0.3, 2.4) | (0.4, 2.3) | No obstacles; direct route clear |
| environment | (0.3, 2.4) | (1.4, 2.4) | Pillar; environment collision only |
| inter_arm | (0.3, −2.4) | (2.4, −0.3) | No environment obstacles; inter-arm collision |
| combined | (0.3, −2.4) | (2.4, −0.3) | Pillar and inter-arm collisions |

The pillar is a cylinder with radius 0.10 m and height 1.35 m, centered at (0.55, −0.35, 0.675) m. Existing adjacent-link and within-arm exclusions are preserved; there are no inter-arm exclusions. The scenario names describe the direct joint route, not every candidate explored by OMPL.

## Validation and completeness

- Successful plans: **165/360**; failed planning requests: **195**.
- Successful plans passing both selected-backend and independent FCL sampled checks: **165/165**.
- Invalid start/goal fixtures: **0**. Process/check errors: **0**.
- Maximum successful endpoint position error: 0.000205117 m; orientation error: 0.00393381 rad.
- Regression verification: 31 planner/RViz tests passed, plus the rebuilt welding-dependent pipeline test (207 checked states). The normal workspace was rebuilt after the isolated benchmark build.
- Sampled validity is not a continuous collision guarantee or a hardware execution certification.

## Planning results

Each cell below reports successes/attempts, median wall time across **all attempts**, and the observed min–max range. Successful-only medians and path metrics are in `summary.csv`. A low time with zero successes is not good planning performance.

![Planning timings and success counts](planning_performance.png)

### Clear

| Algorithm | Optimizer | Collision / device | Success | Median total (s) | Range (s) | Success-only median (s) |
| --- | --- | --- | --- | --- | --- | --- |
| prm | chomp | fcl/cpu | 3/3 | 5.543 | 5.526–5.573 | 5.543 |
| prm | none | fcl/cpu | 3/3 | 4.163 | 4.159–4.176 | 4.163 |
| rrt_connect | chomp | fcl/cpu | 3/3 | 2.511 | 2.503–2.736 | 2.511 |
| rrt_connect | none | fcl/cpu | 3/3 | 1.241 | 1.163–1.250 | 1.241 |
| rrt_star | chomp | fcl/cpu | 3/3 | 5.501 | 5.490–5.514 | 5.501 |
| rrt_star | none | fcl/cpu | 3/3 | 4.241 | 4.221–4.248 | 4.241 |
| prm | chomp | sdf/cpu | 3/3 | 4.517 | 4.500–4.716 | 4.517 |
| prm | none | sdf/cpu | 3/3 | 4.602 | 4.254–4.610 | 4.602 |
| rrt_connect | chomp | sdf/cpu | 3/3 | 1.475 | 1.456–1.484 | 1.475 |
| rrt_connect | none | sdf/cpu | 3/3 | 1.362 | 1.330–1.395 | 1.362 |
| rrt_star | chomp | sdf/cpu | 3/3 | 4.360 | 4.338–4.369 | 4.360 |
| rrt_star | none | sdf/cpu | 3/3 | 4.277 | 4.191–4.329 | 4.277 |
| prm | chomp | sdf/cuda | 3/3 | 4.343 | 4.324–4.354 | 4.343 |
| prm | none | sdf/cuda | 3/3 | 4.221 | 4.194–4.263 | 4.221 |
| rrt_connect | chomp | sdf/cuda | 3/3 | 1.322 | 1.304–1.347 | 1.322 |
| rrt_connect | none | sdf/cuda | 3/3 | 1.176 | 1.176–1.178 | 1.176 |
| rrt_star | chomp | sdf/cuda | 3/3 | 4.266 | 4.241–4.292 | 4.266 |
| rrt_star | none | sdf/cuda | 3/3 | 4.177 | 4.156–4.265 | 4.177 |
| prm | chomp | spheres/cpu | 3/3 | 4.615 | 4.417–4.876 | 4.615 |
| prm | none | spheres/cpu | 3/3 | 4.360 | 4.225–4.467 | 4.360 |
| rrt_connect | chomp | spheres/cpu | 3/3 | 1.407 | 1.346–1.487 | 1.407 |
| rrt_connect | none | spheres/cpu | 3/3 | 1.374 | 1.334–1.510 | 1.374 |
| rrt_star | chomp | spheres/cpu | 3/3 | 4.395 | 4.369–4.474 | 4.395 |
| rrt_star | none | spheres/cpu | 3/3 | 4.321 | 4.225–4.326 | 4.321 |
| prm | chomp | spheres/cuda | 3/3 | 4.292 | 4.240–4.338 | 4.292 |
| prm | none | spheres/cuda | 3/3 | 4.196 | 4.196–4.201 | 4.196 |
| rrt_connect | chomp | spheres/cuda | 3/3 | 1.339 | 1.249–1.348 | 1.339 |
| rrt_connect | none | spheres/cuda | 3/3 | 1.209 | 1.192–1.212 | 1.209 |
| rrt_star | chomp | spheres/cuda | 3/3 | 4.271 | 4.246–4.299 | 4.271 |
| rrt_star | none | spheres/cuda | 3/3 | 4.179 | 4.174–4.247 | 4.179 |

### Environment

| Algorithm | Optimizer | Collision / device | Success | Median total (s) | Range (s) | Success-only median (s) |
| --- | --- | --- | --- | --- | --- | --- |
| prm | chomp | fcl/cpu | 0/3 | 4.130 | 4.130–4.282 | — |
| prm | none | fcl/cpu | 0/3 | 4.142 | 4.090–4.180 | — |
| rrt_connect | chomp | fcl/cpu | 0/3 | 4.200 | 4.109–4.203 | — |
| rrt_connect | none | fcl/cpu | 0/3 | 4.173 | 4.165–4.308 | — |
| rrt_star | chomp | fcl/cpu | 0/3 | 4.138 | 4.130–4.191 | — |
| rrt_star | none | fcl/cpu | 0/3 | 4.131 | 4.114–4.133 | — |
| prm | chomp | sdf/cpu | 0/3 | 4.292 | 4.232–4.390 | — |
| prm | none | sdf/cpu | 0/3 | 4.180 | 4.163–4.268 | — |
| rrt_connect | chomp | sdf/cpu | 0/3 | 4.252 | 4.233–4.293 | — |
| rrt_connect | none | sdf/cpu | 0/3 | 4.165 | 4.094–4.198 | — |
| rrt_star | chomp | sdf/cpu | 0/3 | 4.230 | 4.174–4.291 | — |
| rrt_star | none | sdf/cpu | 0/3 | 4.169 | 4.095–4.173 | — |
| prm | chomp | sdf/cuda | 0/3 | 4.166 | 4.104–4.172 | — |
| prm | none | sdf/cuda | 0/3 | 4.183 | 4.154–4.210 | — |
| rrt_connect | chomp | sdf/cuda | 0/3 | 4.101 | 4.067–4.125 | — |
| rrt_connect | none | sdf/cuda | 0/3 | 4.111 | 4.109–4.135 | — |
| rrt_star | chomp | sdf/cuda | 0/3 | 4.089 | 4.072–4.207 | — |
| rrt_star | none | sdf/cuda | 0/3 | 4.137 | 4.090–4.143 | — |
| prm | chomp | spheres/cpu | 0/3 | 4.306 | 4.224–4.408 | — |
| prm | none | spheres/cpu | 0/3 | 4.289 | 4.181–4.495 | — |
| rrt_connect | chomp | spheres/cpu | 0/3 | 4.166 | 4.143–4.212 | — |
| rrt_connect | none | spheres/cpu | 0/3 | 4.179 | 4.111–4.234 | — |
| rrt_star | chomp | spheres/cpu | 0/3 | 4.191 | 4.161–4.250 | — |
| rrt_star | none | spheres/cpu | 0/3 | 4.165 | 4.080–4.300 | — |
| prm | chomp | spheres/cuda | 0/3 | 4.111 | 4.099–4.127 | — |
| prm | none | spheres/cuda | 0/3 | 4.177 | 4.099–4.205 | — |
| rrt_connect | chomp | spheres/cuda | 0/3 | 4.132 | 4.091–4.147 | — |
| rrt_connect | none | spheres/cuda | 0/3 | 4.121 | 4.078–4.148 | — |
| rrt_star | chomp | spheres/cuda | 0/3 | 4.081 | 4.075–4.097 | — |
| rrt_star | none | spheres/cuda | 0/3 | 4.105 | 4.091–4.129 | — |

### Inter Arm

| Algorithm | Optimizer | Collision / device | Success | Median total (s) | Range (s) | Success-only median (s) |
| --- | --- | --- | --- | --- | --- | --- |
| prm | chomp | fcl/cpu | 2/3 | 11.129 | 4.119–11.241 | 11.185 |
| prm | none | fcl/cpu | 1/3 | 4.206 | 4.177–4.270 | 4.270 |
| rrt_connect | chomp | fcl/cpu | 3/3 | 8.872 | 7.924–8.950 | 8.872 |
| rrt_connect | none | fcl/cpu | 3/3 | 1.278 | 1.154–1.649 | 1.278 |
| rrt_star | chomp | fcl/cpu | 3/3 | 11.915 | 11.475–12.733 | 11.915 |
| rrt_star | none | fcl/cpu | 3/3 | 4.200 | 4.163–4.230 | 4.200 |
| prm | chomp | sdf/cpu | 1/3 | 4.205 | 4.147–7.355 | 7.355 |
| prm | none | sdf/cpu | 2/3 | 5.436 | 4.215–5.561 | 5.498 |
| rrt_connect | chomp | sdf/cpu | 3/3 | 5.805 | 5.649–6.457 | 5.805 |
| rrt_connect | none | sdf/cpu | 3/3 | 4.755 | 4.317–5.285 | 4.755 |
| rrt_star | chomp | sdf/cpu | 0/3 | 4.192 | 4.104–4.205 | — |
| rrt_star | none | sdf/cpu | 0/3 | 4.140 | 4.126–4.290 | — |
| prm | chomp | sdf/cuda | 2/3 | 5.329 | 4.067–5.793 | 5.561 |
| prm | none | sdf/cuda | 2/3 | 4.621 | 4.203–5.232 | 4.927 |
| rrt_connect | chomp | sdf/cuda | 3/3 | 3.278 | 2.981–3.281 | 3.278 |
| rrt_connect | none | sdf/cuda | 3/3 | 2.302 | 2.134–2.447 | 2.302 |
| rrt_star | chomp | sdf/cuda | 2/3 | 5.740 | 4.128–6.281 | 6.011 |
| rrt_star | none | sdf/cuda | 2/3 | 5.031 | 4.080–5.288 | 5.159 |
| prm | chomp | spheres/cpu | 2/3 | 6.938 | 4.183–9.168 | 8.053 |
| prm | none | spheres/cpu | 1/3 | 4.174 | 4.097–5.744 | 5.744 |
| rrt_connect | chomp | spheres/cpu | 3/3 | 6.247 | 5.570–6.258 | 6.247 |
| rrt_connect | none | spheres/cpu | 3/3 | 4.894 | 4.441–5.054 | 4.894 |
| rrt_star | chomp | spheres/cpu | 0/3 | 4.083 | 4.053–4.171 | — |
| rrt_star | none | spheres/cpu | 0/3 | 4.169 | 4.136–4.233 | — |
| prm | chomp | spheres/cuda | 1/3 | 4.290 | 4.075–5.433 | 5.433 |
| prm | none | spheres/cuda | 1/3 | 4.192 | 4.080–4.692 | 4.692 |
| rrt_connect | chomp | spheres/cuda | 3/3 | 3.157 | 3.062–3.226 | 3.157 |
| rrt_connect | none | spheres/cuda | 3/3 | 2.349 | 2.184–2.444 | 2.349 |
| rrt_star | chomp | spheres/cuda | 2/3 | 5.771 | 4.103–6.166 | 5.969 |
| rrt_star | none | spheres/cuda | 2/3 | 5.075 | 4.097–5.158 | 5.116 |

### Combined

| Algorithm | Optimizer | Collision / device | Success | Median total (s) | Range (s) | Success-only median (s) |
| --- | --- | --- | --- | --- | --- | --- |
| prm | chomp | fcl/cpu | 1/3 | 4.205 | 4.135–15.613 | 15.613 |
| prm | none | fcl/cpu | 0/3 | 4.120 | 4.080–4.141 | — |
| rrt_connect | chomp | fcl/cpu | 2/3 | 12.515 | 4.127–12.779 | 12.647 |
| rrt_connect | none | fcl/cpu | 2/3 | 1.976 | 1.440–4.155 | 1.708 |
| rrt_star | chomp | fcl/cpu | 1/3 | 4.117 | 4.086–17.426 | 17.426 |
| rrt_star | none | fcl/cpu | 1/3 | 4.203 | 4.107–4.221 | 4.221 |
| prm | chomp | sdf/cpu | 0/3 | 4.175 | 4.159–4.223 | — |
| prm | none | sdf/cpu | 0/3 | 4.216 | 4.099–4.268 | — |
| rrt_connect | chomp | sdf/cpu | 1/3 | 4.158 | 4.110–8.111 | 8.111 |
| rrt_connect | none | sdf/cpu | 1/3 | 4.127 | 4.117–6.512 | 6.512 |
| rrt_star | chomp | sdf/cpu | 0/3 | 4.141 | 4.097–4.243 | — |
| rrt_star | none | sdf/cpu | 0/3 | 4.126 | 4.126–4.169 | — |
| prm | chomp | sdf/cuda | 0/3 | 4.211 | 4.166–4.382 | — |
| prm | none | sdf/cuda | 1/3 | 4.087 | 4.067–5.051 | 5.051 |
| rrt_connect | chomp | sdf/cuda | 2/3 | 4.180 | 4.120–6.362 | 5.271 |
| rrt_connect | none | sdf/cuda | 2/3 | 4.055 | 3.244–5.441 | 4.342 |
| rrt_star | chomp | sdf/cuda | 0/3 | 4.105 | 4.041–4.116 | — |
| rrt_star | none | sdf/cuda | 0/3 | 4.050 | 4.027–4.062 | — |
| prm | chomp | spheres/cpu | 0/3 | 4.179 | 4.175–4.349 | — |
| prm | none | spheres/cpu | 0/3 | 4.264 | 4.180–4.350 | — |
| rrt_connect | chomp | spheres/cpu | 0/3 | 4.144 | 4.130–4.179 | — |
| rrt_connect | none | spheres/cpu | 0/3 | 4.137 | 4.129–4.210 | — |
| rrt_star | chomp | spheres/cpu | 0/3 | 4.185 | 4.106–4.228 | — |
| rrt_star | none | spheres/cpu | 0/3 | 4.141 | 4.061–4.182 | — |
| prm | chomp | spheres/cuda | 0/3 | 4.140 | 4.093–4.142 | — |
| prm | none | spheres/cuda | 0/3 | 4.156 | 4.101–4.169 | — |
| rrt_connect | chomp | spheres/cuda | 0/3 | 4.059 | 4.057–4.086 | — |
| rrt_connect | none | spheres/cuda | 0/3 | 4.058 | 4.050–4.103 | — |
| rrt_star | chomp | spheres/cuda | 1/3 | 4.136 | 4.068–6.864 | 6.864 |
| rrt_star | none | spheres/cuda | 1/3 | 4.037 | 4.034–5.244 | 5.244 |

## Collision microbenchmark

201 equally spaced states on each direct joint route are checked once for warmup and classification, then replayed in five timed passes. Results include FK/transforms, collision evaluation, device transfers and synchronization where used. They exclude the planner’s joint-limit and Jacobian singularity checks. The passes reuse the same states and are not independent planning trials.

![Collision-check timings](collision_cost.png)

| Scenario | Backend | CPU µs/state | GPU µs/state | CPU/GPU ratio | CPU/GPU masks agree |
| --- | --- | --- | --- | --- | --- |
| clear | spheres | 488.6 | 165.8 | 2.95× | True |
| clear | sdf | 518.5 | 167.1 | 3.10× | True |
| environment | spheres | 1128.2 | 248.2 | 4.54× | True |
| environment | sdf | 512.9 | 193.2 | 2.65× | True |
| inter_arm | spheres | 555.4 | 168.5 | 3.30× | True |
| inter_arm | sdf | 507.1 | 165.8 | 3.06× | True |
| combined | spheres | 1119.3 | 241.9 | 4.63× | True |
| combined | sdf | 523.5 | 196.1 | 2.67× | True |

### Direct-route collision classification

| Scenario | Backend | Inter-arm states / 201 | Environment states / 201 |
| --- | --- | --- | --- |
| clear | fcl | 0 | 0 |
| clear | spheres | 0 | 0 |
| clear | sdf | 0 | 0 |
| combined | fcl | 19 | 41 |
| combined | spheres | 23 | 59 |
| combined | sdf | 23 | 47 |
| environment | fcl | 0 | 79 |
| environment | spheres | 0 | 111 |
| environment | sdf | 0 | 90 |
| inter_arm | fcl | 19 | 0 |
| inter_arm | spheres | 23 | 0 |
| inter_arm | sdf | 23 | 0 |

Sphere and SDF self/inter-arm checks use the same sphere model; their environment representations differ. FCL uses geometry. Consequently, FCL versus sphere/SDF comparisons change both representation and implementation. CPU versus GPU within one backend is the cleaner device comparison.

## Measured stage costs

The following are medians pooled over scenarios and seeds, including failed attempts. They describe this mixture of workloads, not a universal ranking. Goal IK includes the initial validity check and goal-pair filtering. Simplification includes interpolation. Refinement includes its internal acceptance checks. Validation is the pre-refinement final-path check. Validity/clearance counters are nested within these stages and must not be added to them.

| Algorithm | Optimizer | Backend/device | Goal IK (s) | Search (s) | Simplify (s) | Refine (s) | Validate (s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| rrt_connect | none | fcl/cpu | 1.159 | 0.294 | 0.004 | 0.000 | 0.001 |
| rrt_connect | none | spheres/cpu | 1.179 | 2.044 | 0.034 | 0.000 | 0.010 |
| rrt_connect | none | spheres/cuda | 1.086 | 1.705 | 0.012 | 0.000 | 0.003 |
| rrt_connect | none | sdf/cpu | 1.119 | 1.723 | 0.086 | 0.000 | 0.020 |
| rrt_connect | none | sdf/cuda | 1.102 | 0.656 | 0.037 | 0.000 | 0.007 |
| rrt_connect | chomp | fcl/cpu | 1.123 | 0.290 | 0.004 | 1.379 | 0.001 |
| rrt_connect | chomp | spheres/cpu | 1.136 | 2.041 | 0.033 | 0.053 | 0.010 |
| rrt_connect | chomp | spheres/cuda | 1.100 | 1.706 | 0.012 | 0.047 | 0.003 |
| rrt_connect | chomp | sdf/cpu | 1.201 | 1.775 | 0.085 | 0.107 | 0.020 |
| rrt_connect | chomp | sdf/cuda | 1.096 | 0.613 | 0.046 | 0.096 | 0.010 |
| rrt_star | none | fcl/cpu | 1.100 | 3.012 | 0.000 | 0.000 | 0.001 |
| rrt_star | none | spheres/cpu | 1.148 | 3.020 | 0.000 | 0.000 | 0.000 |
| rrt_star | none | spheres/cuda | 1.084 | 3.011 | 0.000 | 0.000 | 0.003 |
| rrt_star | none | sdf/cpu | 1.141 | 3.016 | 0.000 | 0.000 | 0.000 |
| rrt_star | none | sdf/cuda | 1.094 | 3.012 | 0.000 | 0.000 | 0.000 |
| rrt_star | chomp | fcl/cpu | 1.130 | 3.015 | 0.000 | 1.309 | 0.001 |
| rrt_star | chomp | spheres/cpu | 1.165 | 3.021 | 0.000 | 0.000 | 0.000 |
| rrt_star | chomp | spheres/cuda | 1.089 | 3.010 | 0.000 | 0.047 | 0.003 |
| rrt_star | chomp | sdf/cpu | 1.180 | 3.019 | 0.000 | 0.000 | 0.000 |
| rrt_star | chomp | sdf/cuda | 1.102 | 3.012 | 0.000 | 0.000 | 0.000 |
| prm | none | fcl/cpu | 1.130 | 3.021 | 0.000 | 0.000 | 0.000 |
| prm | none | spheres/cpu | 1.132 | 3.127 | 0.000 | 0.000 | 0.000 |
| prm | none | spheres/cuda | 1.121 | 3.045 | 0.000 | 0.000 | 0.000 |
| prm | none | sdf/cpu | 1.139 | 3.075 | 0.000 | 0.000 | 0.000 |
| prm | none | sdf/cuda | 1.092 | 3.051 | 0.000 | 0.000 | 0.003 |
| prm | chomp | fcl/cpu | 1.113 | 3.023 | 0.000 | 0.641 | 0.000 |
| prm | chomp | spheres/cpu | 1.152 | 3.101 | 0.000 | 0.000 | 0.000 |
| prm | chomp | spheres/cuda | 1.087 | 3.048 | 0.000 | 0.000 | 0.000 |
| prm | chomp | sdf/cpu | 1.170 | 3.094 | 0.000 | 0.000 | 0.000 |
| prm | chomp | sdf/cuda | 1.078 | 3.058 | 0.000 | 0.000 | 0.000 |

## Interpretation and limits

- **Goal IK is CPU work for every backend.** Each arm tries multiple IPOPT seeds and candidate pairs undergo full-cell validity filtering. GPU collision checking cannot eliminate this fixed portion of request latency.
- **RRTstar and PRM have different stopping behavior from RRTConnect.** Optimizing search can consume the time budget after an exact solution exists; a longer solve duration alone does not establish worse algorithm quality. This PRM instance is rebuilt for each request: no roadmap amortization is measured.
- **OMPL wall-time budgets break exact workload matching.** The same seed makes initial sampling comparable, but faster checks permit more exploration and simplification before time expires. Even none/CHOMP pairs can start refinement from different simplified paths. Do not interpret subtraction of their total times as pure optimizer cost; use the measured refinement stage.
- **CHOMP remains CPU-heavy.** Scalar clearance costs run on CPU for all backends. Central differences can require two clearance evaluations per joint, or 24 per affected 12-joint path sample, per iteration. Backtracking adds validity calls. A returned refinement can be unchanged; `refined=true` means accepted, not necessarily improved.
- **GPU checking is synchronous and per state.** The implementation copies transforms/data, launches kernels, synchronizes, and returns results to CPU. The collision microbenchmark measures whether the GPU saves time for these actual workloads; total planning time also depends on random search, conservative geometry and CPU stages.
- **The pillar-only fixture still searches 12 dimensions.** Its second arm has the same start/goal pose, but the production dual planner does not freeze that arm during sampling. This may contribute to difficulty compared with a dedicated single-moving-arm search; that causal hypothesis was not isolated in this study.
- **Only three seeds per exact configuration.** Ranges are reported; no meaningful tail-latency estimate or strong statistical ranking is claimed. Three successes do not establish production reliability. Longer-budget and more-seed studies are needed before deployment decisions.
- **Clearance/quality metrics have limited scope.** `joint_length` is summed 12-joint Euclidean distance; `roughness` is discrete joint second-difference energy. Minimum FCL clearance is measured at returned waypoints only, not a continuous minimum. These are joint-space metrics, not weld quality or Cartesian travel length.
- The 3-second budget differs from the earlier 30-second recording budget, and this direct-library benchmark excludes ROS service overhead. Its results must not be directly ranked against video service timings.

## Reproduction and evidence

See `../../scripts/benchmark/README.md` for build/run commands. `trials.jsonl` retains all paths and per-trial outcomes, `trials.csv` is a compact flat view, `summary.csv` contains configuration aggregates, and `collision_checks.json` retains classification masks and all microbenchmark timings. Fixtures and metadata are included.

## Longer search budget: separate sensitivity experiment

Thirty additional RRTConnect/no-refinement trials repeat the pillar-only and combined scenarios with a 10-second OMPL budget and the same three seeds. These results are excluded from the main 360-trial aggregates. The total time includes goal IK and post-search work, so it can exceed the search budget.

| Scenario | Backend/device | 3 s successes | 10 s successes | 10 s median total (s) | 10 s success-only median (s) |
| --- | --- | --- | --- | --- | --- |
| environment | fcl/cpu | 0/3 | 0/3 | 11.241 | — |
| environment | spheres/cpu | 0/3 | 0/3 | 11.245 | — |
| environment | spheres/cuda | 0/3 | 0/3 | 11.140 | — |
| environment | sdf/cpu | 0/3 | 0/3 | 11.292 | — |
| environment | sdf/cuda | 0/3 | 0/3 | 11.156 | — |
| combined | fcl/cpu | 2/3 | 3/3 | 1.996 | 1.996 |
| combined | spheres/cpu | 0/3 | 0/3 | 11.179 | — |
| combined | spheres/cuda | 0/3 | 1/3 | 11.087 | 5.826 |
| combined | sdf/cpu | 1/3 | 2/3 | 11.131 | 10.054 |
| combined | sdf/cuda | 2/3 | 2/3 | 5.259 | 4.175 |

Additional successful paths passing both selected-backend and FCL checks: 8/8.

## Supplied detour feasibility checks

These lift/rotate/lower joint routes are supplied explicitly and validated at 0.01 rad. They are not generated by OMPL and are not counted as planning successes. Three valid connecting segments establish a sampled feasible reference route for that scenario/backend, which helps distinguish a short-budget search failure from an impossible fixture.

| Scenario | Backend/device | Valid reference segments |
| --- | --- | --- |
| environment | fcl/cpu | 3/3 |
| environment | spheres/cpu | 3/3 |
| environment | spheres/cuda | 3/3 |
| environment | sdf/cpu | 3/3 |
| environment | sdf/cuda | 3/3 |
| inter_arm | fcl/cpu | 3/3 |
| inter_arm | spheres/cpu | 3/3 |
| inter_arm | spheres/cuda | 3/3 |
| inter_arm | sdf/cpu | 3/3 |
| inter_arm | sdf/cuda | 3/3 |
| combined | fcl/cpu | 3/3 |
| combined | spheres/cpu | 3/3 |
| combined | spheres/cuda | 3/3 |
| combined | sdf/cpu | 3/3 |
| combined | sdf/cuda | 3/3 |

## Refinement cost detail

These values use successful CHOMP requests only. Clearance mean cost is total measured clearance time divided by total clearance calls; it is not a GPU kernel timing. Workload/path distributions differ across rows.

| Backend/device | Successful CHOMP runs | Median refinement (s) | Mean clearance call (ms) | Clearance share of refinement |
| --- | --- | --- | --- | --- |
| fcl/cpu | 21 | 6.983 | 16.684 | 99.7% |
| spheres/cpu | 14 | 0.110 | 1.160 | 45.7% |
| spheres/cuda | 16 | 0.098 | 1.255 | 72.4% |
| sdf/cpu | 14 | 0.108 | 1.147 | 50.8% |
| sdf/cuda | 18 | 0.418 | 1.154 | 70.3% |

Fast FCL collision validity does not imply cheap FCL clearance. CHOMP requests minimum-distance queries across the scene; the CPU distance computation can dominate refinement even when binary collision checks are fast. Sphere/SDF clearance also stays on CPU in CUDA configurations.

## Practical conclusions

For a low-latency baseline in this cell, start with RRTConnect without refinement and evaluate collision representation separately. In the inter-arm scenario, all five backend/device variants solved all three seeds; their total-time medians are shown below. These are small-sample observations, not universal rankings.

| Collision/device | RRTConnect (s) | RRTConnect + CHOMP (s) | Measured CHOMP stage (s) |
| --- | --- | --- | --- |
| fcl/cpu | 1.278 | 8.872 | 7.197 |
| spheres/cpu | 4.894 | 6.247 | 1.293 |
| spheres/cuda | 2.349 | 3.157 | 0.786 |
| sdf/cpu | 4.755 | 5.805 | 1.231 |
| sdf/cuda | 2.302 | 3.278 | 0.814 |

- Use GPU checking when the sphere/SDF representation is required: it improved the controlled check cost and approximately halved the observed inter-arm RRTConnect latency relative to the same CPU backend.
- Make CHOMP an explicit quality-versus-latency choice. FCL clearance is the main measured refinement bottleneck here; optimizing scalar clearance queries or providing gradients is a more targeted follow-up than accelerating binary checks alone.
- For repeatedly requested target poses, investigate reusing per-arm IK candidates with full scene revalidation. The roughly 1.1-second goal stage limits how much collision acceleration can improve simple requests.
- The pillar-only failure needs search guidance or a different decomposition, not weaker safety checks. Test obstacle-aware seeds/waypoints and holding an unchanged arm fixed. Both are follow-up experiments; this study does not silently alter the planner to make the case succeed.
- Extend to more seeds, obstacle positions, start/goal poses and search budgets before choosing deployment defaults. The current results characterize four specific fixtures on one machine.

## Source locations

- [Paired goal IK and full-cell validation](../../src/dual/planner.cpp)
- [OMPL search, stage timing and refinement acceptance](../../src/point_to_point/joint_sampling.cpp)
- [CHOMP-style gradient and backtracking implementation](../../src/point_to_point/chomp_refinement.cpp)
- [Collision dispatch and CPU clearance implementation](../../../roscon_collision/src/scene_checker.cpp)
- [GPU sphere transfers and synchronization](../../../roscon_collision/src/gpu_spheres.cu)
- [GPU SDF transfers and synchronization](../../../roscon_collision/src/gpu_sdf.cu)
