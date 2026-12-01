# Traditional RRTConnect: increased search allowance

RRTConnect already samples continuously. The normal demo configuration now gives
it up to **15 seconds**, instead of 3, through `rrt_connect_seconds`. This permits
more total samples on difficult searches; it does not set or promise a sampling
frequency. Successful searches still terminate early.

The test uses the original gantry/workpiece dual-arm crossing, identical start and
goal joints, three matched seeds (301/302/303), uniform RRTConnect, and **no CHOMP
or neural inference**. Each result reports zero learned proposals. Collision
resolution remains 0.01 rad for this benchmark and the extension range is 0.4.
Every successful trajectory passed final FCL validation.

| Collision checker | Budget | Successes | Median search draws | Median draws/s | Median search time |
| --- | --- | --- | --- | --- | --- |
| FCL CPU | 3 s | 2/3 | 1,994 | 2104.3 | 1.036 s |
| FCL CPU | 15 s | 3/3 | 1,994 | 2332.2 | 1.006 s |
| Spheres GPU | 3 s | 0/3 | 398 | 131.1 | 3.036 s |
| Spheres GPU | 15 s | 1/3 | 3,119 | 207.3 | 15.045 s |
| SDF GPU | 3 s | 0/3 | 1,657 | 549.6 | 3.018 s |
| SDF GPU | 15 s | 3/3 | 2,772 | 599.7 | 4.622 s |

The longer allowance recovered sphere/SDF cases that exceeded the short budget.
Two sphere-GPU runs still timed out. FCL median draw counts are unchanged because
two seeds already found solutions quickly. Rates vary with the states/edges being
checked and host scheduling: the FCL seed-302 long-budget run even finished in
less than three seconds although its separately executed short-budget run timed
out. Thus these are small stochastic experiments, not proof that the time limit
alone caused every change in success rate.

Counters measure search sampler calls, not tree nodes or collision-validation
samples. Simplification draws are excluded. Search time is measured around OMPL
solve; a deadline can be exceeded slightly while a collision/edge check finishes.
The normal demo's existing collision resolution is unchanged (0.03 rad).

For the GUI test, select **RRTConnect → None (OMPL only)** in the ordinary planner
panel. Restart the demo
to load the new configuration. Other planners retain the general 3-second budget;
set `rrt_connect_seconds: 0.0` to disable the override.

[All 18 trials, geometry, seeds and counters](traditional_sampling_budget.json).
Reproduce with `scripts/benchmark/run_sampling_budget.py --output /tmp/rrt.json`.
The existing C++ teacher executable is reused solely as a joint-query test harness;
this script neither imports PyTorch nor loads a neural checkpoint.
