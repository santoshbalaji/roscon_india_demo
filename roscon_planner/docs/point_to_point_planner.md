# Point-to-point planner

## Planning and acceptance, step by step

1. Load bounded revolute-joint kinematics from `roscon_description`, and load
   collision geometry and static obstacles through `roscon_collision::SceneChecker`.
   The configured base must be the URDF root/environment frame.
2. Check the start configuration's joint bounds, scaled Jacobian singular-value
   margin, and collisions. Invalid starts stop planning immediately.
3. Try the current joints, up to 24 nearby seeds (each joint offset by +/-0.5
   or +/-1.0 rad if inside its limits), and 16 global predefined IPOPT seeds for
   the requested full pose. Nearby seeds help find the current wrist/elbow branch
   instead of only a branch separated from the start by singularities. Keep
   distinct candidates that meet pose tolerances and pass the same
   validity checks. Sort them by joint distance from the start before adding
   them as OMPL goal states. If none are found, report a
   failed search; this does not prove the target is globally infeasible.
4. The selected OMPL planner searches bounded real-valued joint space.
   RRTConnect emphasizes finding a feasible path; RRTstar improves joint-space
   path length during its time budget; PRM constructs a roadmap for this request.
   The RRT variants use a 0.4 rad Euclidean extension range. Both states and the edges
   between them are checked. Approximate OMPL solutions are rejected. Simplification
   uses the same validity checker. The path is interpolated to at least 40 points.
5. Optional **STOMP** refinement uses the actual `stomp::Stomp` implementation.
   `CollisionTask` supplies temporally correlated Gaussian noise in positive/negative
   pairs, hard validity penalties, and the same discrete joint-acceleration energy
   and quadratic clearance penalty as CHOMP below. STOMP computes rollout
   probabilities and weighted updates; its additional control cost is disabled
   to keep the objective consistent with the task's acceptance filter. Updates
   are smoothed with the normalized noise covariance and capped at 0.1 rad per
   joint. Backtracking accepts only lower-cost paths whose edges pass validation
   at `validation_joint_step`; otherwise the current path is retained.
   Noise and updates are zero at both endpoints. Joint limits are checked, not
   silently clipped. The task noise uses a fixed seed; OMPL remains stochastic.
   Defaults remain 12 iterations, 6 rollouts, and 0.04 rad noise standard deviation.
   `clearance_margin` (default 0.03 m) now applies to both optimizers. More
   iterations/rollouts increase search effort and collision-checking cost;
   increasing noise alone does not guarantee a better trajectory.
   **CHOMP-style covariant** refinement instead minimizes joint acceleration
   energy plus a quadratic penalty inside `clearance_margin`. Clearance comes
   from the selected FCL/sphere/SDF model. Central differences estimate obstacle
   gradients; an acceleration-based metric conditions the update. Endpoints
   stay fixed, and backtracking accepts only lower-cost, validated paths.
   This is an educational covariant optimizer, not the upstream MoveIt CHOMP
   implementation: it omits workspace arc-length integration and momentum/HMC.
   Minimum-distance gradients are approximate at changing closest features;
   FCL penetration distances are not treated as exact signed distances. The
   hard collision checker decides final acceptance, regardless of optimizer costs.
6. Independently validate every output edge. An optimizer's waypoint cost alone is not
   sufficient: intermediate collisions can exist between waypoints. Invalid or
   failed refinement retains the already-validated OMPL path and reports this.
   Paths over 200 points skip optimization and report that choice.
7. Recheck the final Cartesian position and orientation. Publish only an accepted
   path. Failed requests clear the old path, preventing stale-plan playback.
8. Playback revalidates the stored path under the active backend before starting.
   It interpolates the validated joint-space segments with display timestamps.

No shortest-path guarantee is made. RRTConnect can choose any reachable IK goal,
and a local STOMP refinement does not guarantee a globally optimal path.

## Collision methods and validation resolution

| Backend | Robot self-collision | Robot against environment |
| --- | --- | --- |
| `fcl` | URDF collision geometry through FCL | Collision geometry through FCL |
| `spheres` | Sphere pairs | Robot spheres against environment spheres |
| `sdf` | Sphere pairs | Robot sphere centres evaluated against obstacle signed-distance fields, accounting for sphere radius |

All three share URDF transforms, static obstacle definitions, adjacent-link
exclusions, and the existing explicit `[link_4, link_6]` wrist-mesh exclusion.
The sphere cover conservatively fills collision-geometry bounding boxes at a
0.06 m requested radius. It can reject close configurations accepted by FCL.
Primitive SDFs are analytic; mesh SDFs use the existing closed-mesh evaluator.
Environment assets must support all three methods; mesh obstacles must be closed
and consistently oriented. Sphere/SDF validity checks run on the selected device;
FCL and STOMP/CHOMP clearance evaluation remain on CPU.

`validation_joint_step` defaults to **0.03 rad maximum change of any joint per
final validation sample**. OMPL's Euclidean edge resolution is set at least as
fine. This is discrete validation, not continuous collision detection: very thin
obstacles may lie between samples. Smaller steps improve coverage at increased
cost. The allowed range is 0.001–0.1 rad. Singularity and joint bounds are also
checked at sampled configurations. There is no guarantee about unsampled states.

The emitted `JointTrajectory` times are for visualization (approximately
0.4 rad/s maximum joint increment, at least 0.02 s per stored segment). They are
not hardware-ready timing: no acceleration, jerk, controller, or certified
velocity-limit validation is performed. No hardware commands are sent.


See the [package README](../README.md) for setup and the RViz workflow.
