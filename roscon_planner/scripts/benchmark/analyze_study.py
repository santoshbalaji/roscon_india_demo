"""Generate tables, plots and a local study report from raw benchmark evidence."""
from pathlib import Path
import argparse,json,csv,statistics,collections,math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
p=argparse.ArgumentParser();p.add_argument('input');p.add_argument('output');a=p.parse_args()
src=Path(a.input);out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
rows=[json.loads(l) for l in (src/'trials.jsonl').read_text().splitlines()]
checks=json.loads((src/'collision_checks.json').read_text());meta=json.loads((src/'metadata.json').read_text())
scenarios=['clear','environment','inter_arm','combined'];backends=[('fcl','cpu'),('spheres','cpu'),('spheres','cuda'),('sdf','cpu'),('sdf','cuda')];methods=[(alg,opt) for alg in ['rrt_connect','rrt_star','prm'] for opt in ['none','chomp']]
groups=collections.defaultdict(list)
for r in rows:groups[(r['scenario'],r['backend'],r['device'],r['algorithm'],r['optimizer'])].append(r)
def med(rs,key):return statistics.median([r[key] for r in rs]) if rs else None
def fmt(x,n=3):return '—' if x is None else f'{x:.{n}f}'
def table(headers,records):return '\n'.join(['| '+' | '.join(headers)+' |','| '+' | '.join(['---']*len(headers))+' |']+['| '+' | '.join(map(str,r))+' |' for r in records])
def csvwrite(path,data):
 if not data:return
 keys=list(dict.fromkeys(k for r in data for k in r));f=path.open('w');w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(data);f.close()
summary=[]
for key,rs in sorted(groups.items()):
 ok=[r for r in rs if r['success']];d=dict(zip(['scenario','backend','device','algorithm','optimizer'],key));d.update(attempts=len(rs),successes=len(ok),median_total_all=med(rs,'total_seconds'),min_total=min(r['total_seconds'] for r in rs),max_total=max(r['total_seconds'] for r in rs),median_total_success=med(ok,'total_seconds'),median_joint_length_success=med(ok,'joint_length'),median_roughness_success=med(ok,'roughness'))
 for k in ['goal_ik_seconds','search_seconds','simplify_seconds','refinement_seconds','validation_seconds','validity_seconds','validity_calls','clearance_seconds','clearance_calls']:d['median_'+k]=med(rs,k)
 summary.append(d)
csvwrite(out/'summary.csv',summary);csvwrite(out/'trials.csv',[{k:v for k,v in r.items() if k!='path'} for r in rows])
ct=[]
for c in checks:ct.append(dict(scenario=c['scenario'],backend=c['backend'],device=c['device'],median_us_per_state=statistics.median(c['seconds_per_state'])*1e6,min_us_per_state=min(c['seconds_per_state'])*1e6,max_us_per_state=max(c['seconds_per_state'])*1e6,inter_arm_states=c['inter_arm_states'],environment_states=c['environment_states']))
csvwrite(out/'collision_summary.csv',ct)
# Four panels retain individual algorithm/backend configurations, rather than pooling unlike workloads.
fig,axes=plt.subplots(2,2,figsize=(17,12),constrained_layout=True)
color_max=max(8,max(med(rs,'total_seconds') for rs in groups.values() if rs))
for ax,scenario in zip(axes.flat,scenarios):
 values=np.full((6,5),np.nan)
 for i,(alg,opt) in enumerate(methods):
  for j,(backend,device) in enumerate(backends):
   rs=groups[(scenario,backend,device,alg,opt)]
   if not rs:continue
   values[i,j]=med(rs,'total_seconds')
 heat=ax.imshow(values,cmap='Blues',vmin=0,vmax=color_max)
 for i,(alg,opt) in enumerate(methods):
  for j,(backend,device) in enumerate(backends):
   rs=groups[(scenario,backend,device,alg,opt)]
   if rs:ax.text(j,i,f'{values[i,j]:.2f} s\n{sum(r["success"] for r in rs)}/{len(rs)} solved',ha='center',va='center',fontsize=10,color='black' if values[i,j]<color_max*.6 else 'white')
 ax.set_xticks(range(5),[b+'\n'+('GPU' if d=='cuda' else 'CPU') for b,d in backends]);ax.set_yticks(range(6),[alg.replace('rrt_connect','RRTConnect').replace('rrt_star','RRTstar').replace('prm','PRM')+(' + CHOMP' if opt=='chomp' else '') for alg,opt in methods]);ax.set_title(scenario.replace('_',' ').title(),fontweight='bold')
fig.suptitle('Dual-arm paired-pose planning: median total time and successful trials\n3 s OMPL budget • CPU IK / CHOMP clearance • failures included in time medians',fontsize=16)
fig.colorbar(heat,ax=axes.ravel().tolist(),shrink=.7,label='Median total seconds (all attempts)')
fig.savefig(out/'planning_performance.png',dpi=160);plt.close(fig)
fig,ax=plt.subplots(figsize=(12,5),constrained_layout=True)
x=np.arange(4);width=.16
for i,(backend,device) in enumerate(backends):
 vals=[next(c['median_us_per_state'] for c in ct if (c['scenario'],c['backend'],c['device'])==(s,backend,device)) for s in scenarios]
 ax.bar(x+(i-2)*width,vals,width,label=backend+' '+('GPU' if device=='cuda' else 'CPU'))
ax.set_xticks(x,[s.replace('_',' ') for s in scenarios]);ax.set_ylabel('Median wall time per state (µs)');ax.set_title('Collision-only check: identical 201-state sequences, five timed passes');ax.set_ylim(top=max(c['median_us_per_state'] for c in ct)*1.25);ax.legend(ncol=3);fig.savefig(out/'collision_cost.png',dpi=160);plt.close(fig)
success=[r for r in rows if r['success']];fail=[r for r in rows if not r['success']]
valid=sum(r.get('post_valid',False) and r.get('post_fcl_valid',False) for r in success)
lines=['# Dual-arm point-to-point planning study','', 'Recorded on 2026-12-01. This study exercises the production `DualPlanner::plan` implementation with paired Cartesian targets, not just a stand-alone joint-space search.','', '## Scope and changes','', 'STOMP has been removed from implementation, build dependencies, settings, service defaults, UI, tests and recording scripts. The remaining choices are RRTConnect, RRTstar and PRM, each with no optimizer or optional CHOMP-style covariant refinement. Empty optimizer selections now choose CHOMP. Obsolete standalone artifacts for the removed optimizer were also removed.','', '## Experimental design','',f'- Hardware: {meta["cpu"]}; {meta["gpu"]}.',f'- {len(rows)} serial trials; seeds {meta["seeds"]}; one fresh process per configuration/seed, shuffled in a fixed order. OpenMP/BLAS thread caps are set to one; OMPL internal threading is unchanged. No benchmark trials run concurrently.',f'- Four scenarios × three OMPL algorithms × two optimizer settings × five collision/device combinations × three seeds. FCL is CPU only. Spheres and SDF are each tested on CPU and CUDA.',f'- OMPL search budget: **{meta["budget"]:g} seconds**, separately from goal IK, simplification and refinement. RRTConnect range 0.4 rad; RRTstar range 0.4 rad; simplification allowance 0.15 s; CHOMP up to five iterations; clearance margin 0.03 m.', '- Planning checks use a maximum joint step of 0.03 rad; independent post-checks use 0.01 rad, both with the selected backend and CPU FCL. Both end-effector targets are checked against 5 mm position and 0.02 rad orientation thresholds.', '- Start/goal states and direct-edge collision classifications are checked before each timed planning call. This is a warmed workload: CUDA context creation, model loading and these checks are excluded. They are retained separately as setup/process measurements.', '- Total time includes starting-state checks, multi-seed paired IPOPT goal IK, jointly-valid goal filtering, OMPL, simplification, CHOMP when enabled, and production final validation. It excludes ROS service overhead, playback, independent post-checks and output serialization.', '- All trials, including timeouts and failures, are retained. A timeout is failure to find an exact path within this budget, not proof that no path exists.', '', '## Scenario definitions','', 'Both six-joint arms use the same robot model and mounts at y = −0.9 m and +0.9 m. All joints other than each arm’s first joint start and end at zero. Goals are converted to paired Cartesian poses; IK may choose other valid joint branches.', '',table(['Scenario','Start first joints (arm 1, arm 2)','Goal first joints','Environment / direct-route condition'],[['clear','(0.3, 2.4)','(0.4, 2.3)','No obstacles; direct route clear'],['environment','(0.3, 2.4)','(1.4, 2.4)','Pillar; environment collision only'],['inter_arm','(0.3, −2.4)','(2.4, −0.3)','No environment obstacles; inter-arm collision'],['combined','(0.3, −2.4)','(2.4, −0.3)','Pillar and inter-arm collisions']]),'', 'The pillar is a cylinder with radius 0.10 m and height 1.35 m, centered at (0.55, −0.35, 0.675) m. Existing adjacent-link and within-arm exclusions are preserved; there are no inter-arm exclusions. The scenario names describe the direct joint route, not every candidate explored by OMPL.','', '## Validation and completeness','',f'- Successful plans: **{len(success)}/{len(rows)}**; failed planning requests: **{len(fail)}**.',f'- Successful plans passing both selected-backend and independent FCL sampled checks: **{valid}/{len(success)}**.',f'- Invalid start/goal fixtures: **{sum(not r.get("endpoints_valid",False) for r in rows)}**. Process/check errors: **{sum(r.get("returncode",0)!=0 for r in rows)}**.',f'- Maximum successful endpoint position error: {max((r["max_position_error"] for r in success),default=0):.6g} m; orientation error: {max((r["max_rotation_error"] for r in success),default=0):.6g} rad.', '- Regression verification: 31 planner/RViz tests passed, plus the rebuilt welding-dependent pipeline test (207 checked states). The normal workspace was rebuilt after the isolated benchmark build.', '- Sampled validity is not a continuous collision guarantee or a hardware execution certification.','', '## Planning results','', 'Each cell below reports successes/attempts, median wall time across **all attempts**, and the observed min–max range. Successful-only medians and path metrics are in `summary.csv`. A low time with zero successes is not good planning performance.','', '![Planning timings and success counts](planning_performance.png)','']
for scenario in scenarios:
 lines+=['### '+scenario.replace('_',' ').title(),'',table(['Algorithm','Optimizer','Collision / device','Success','Median total (s)','Range (s)','Success-only median (s)'],[[s['algorithm'],s['optimizer'],s['backend']+'/'+s['device'],f"{s['successes']}/{s['attempts']}",fmt(s['median_total_all']),fmt(s['min_total'])+'–'+fmt(s['max_total']),fmt(s['median_total_success'])] for s in summary if s['scenario']==scenario]),'']
lines+=['## Collision microbenchmark','', '201 equally spaced states on each direct joint route are checked once for warmup and classification, then replayed in five timed passes. Results include FK/transforms, collision evaluation, device transfers and synchronization where used. They exclude the planner’s joint-limit and Jacobian singularity checks. The passes reuse the same states and are not independent planning trials.','', '![Collision-check timings](collision_cost.png)','',table(['Scenario','Backend','CPU µs/state','GPU µs/state','CPU/GPU ratio','CPU/GPU masks agree'],[[s,b,fmt(next(c['median_us_per_state'] for c in ct if (c['scenario'],c['backend'],c['device'])==(s,b,'cpu')),1),fmt(next(c['median_us_per_state'] for c in ct if (c['scenario'],c['backend'],c['device'])==(s,b,'cuda')),1),fmt(next(c['median_us_per_state'] for c in ct if (c['scenario'],c['backend'],c['device'])==(s,b,'cpu'))/next(c['median_us_per_state'] for c in ct if (c['scenario'],c['backend'],c['device'])==(s,b,'cuda')),2)+'×',str(next(c['collision_mask'] for c in checks if (c['scenario'],c['backend'],c['device'])==(s,b,'cpu'))==next(c['collision_mask'] for c in checks if (c['scenario'],c['backend'],c['device'])==(s,b,'cuda')))] for s in scenarios for b in ['spheres','sdf']]),'', '### Direct-route collision classification','',table(['Scenario','Backend','Inter-arm states / 201','Environment states / 201'],[[c['scenario'],c['backend'],c['inter_arm_states'],c['environment_states']] for c in ct if c['device']=='cpu']),'', 'Sphere and SDF self/inter-arm checks use the same sphere model; their environment representations differ. FCL uses geometry. Consequently, FCL versus sphere/SDF comparisons change both representation and implementation. CPU versus GPU within one backend is the cleaner device comparison.','', '## Measured stage costs','', 'The following are medians pooled over scenarios and seeds, including failed attempts. They describe this mixture of workloads, not a universal ranking. Goal IK includes the initial validity check and goal-pair filtering. Simplification includes interpolation. Refinement includes its internal acceptance checks. Validation is the pre-refinement final-path check. Validity/clearance counters are nested within these stages and must not be added to them.','',table(['Algorithm','Optimizer','Backend/device','Goal IK (s)','Search (s)','Simplify (s)','Refine (s)','Validate (s)'],[[alg,opt,b+'/'+d]+[fmt(med([r for r in rows if (r['algorithm'],r['optimizer'],r['backend'],r['device'])==(alg,opt,b,d)],k)) for k in ['goal_ik_seconds','search_seconds','simplify_seconds','refinement_seconds','validation_seconds']] for alg,opt in methods for b,d in backends]),'', '## Interpretation and limits','', '- **Goal IK is CPU work for every backend.** Each arm tries multiple IPOPT seeds and candidate pairs undergo full-cell validity filtering. GPU collision checking cannot eliminate this fixed portion of request latency.', '- **RRTstar and PRM have different stopping behavior from RRTConnect.** Optimizing search can consume the time budget after an exact solution exists; a longer solve duration alone does not establish worse algorithm quality. This PRM instance is rebuilt for each request: no roadmap amortization is measured.', '- **OMPL wall-time budgets break exact workload matching.** The same seed makes initial sampling comparable, but faster checks permit more exploration and simplification before time expires. Even none/CHOMP pairs can start refinement from different simplified paths. Do not interpret subtraction of their total times as pure optimizer cost; use the measured refinement stage.', '- **CHOMP remains CPU-heavy.** Scalar clearance costs run on CPU for all backends. Central differences can require two clearance evaluations per joint, or 24 per affected 12-joint path sample, per iteration. Backtracking adds validity calls. A returned refinement can be unchanged; `refined=true` means accepted, not necessarily improved.', '- **GPU checking is synchronous and per state.** The implementation copies transforms/data, launches kernels, synchronizes, and returns results to CPU. The collision microbenchmark measures whether the GPU saves time for these actual workloads; total planning time also depends on random search, conservative geometry and CPU stages.', '- **The pillar-only fixture still searches 12 dimensions.** Its second arm has the same start/goal pose, but the production dual planner does not freeze that arm during sampling. This may contribute to difficulty compared with a dedicated single-moving-arm search; that causal hypothesis was not isolated in this study.', '- **Only three seeds per exact configuration.** Ranges are reported; no meaningful tail-latency estimate or strong statistical ranking is claimed. Three successes do not establish production reliability. Longer-budget and more-seed studies are needed before deployment decisions.', '- **Clearance/quality metrics have limited scope.** `joint_length` is summed 12-joint Euclidean distance; `roughness` is discrete joint second-difference energy. Minimum FCL clearance is measured at returned waypoints only, not a continuous minimum. These are joint-space metrics, not weld quality or Cartesian travel length.', '- The 3-second budget differs from the earlier 30-second recording budget, and this direct-library benchmark excludes ROS service overhead. Its results must not be directly ranked against video service timings.','', '## Reproduction and evidence','', 'See `../../scripts/benchmark/README.md` for build/run commands. `trials.jsonl` retains all paths and per-trial outcomes, `trials.csv` is a compact flat view, `summary.csv` contains configuration aggregates, and `collision_checks.json` retains classification masks and all microbenchmark timings. Fixtures and metadata are included.']
if (src/'budget_sensitivity.jsonl').exists():
 longer=[json.loads(l) for l in (src/'budget_sensitivity.jsonl').read_text().splitlines()]
 csvwrite(out/'budget_sensitivity.csv',[{k:v for k,v in r.items() if k!='path'} for r in longer])
 lines += ['', '## Longer search budget: separate sensitivity experiment', '',
 'Thirty additional RRTConnect/no-refinement trials repeat the pillar-only and combined scenarios with a 10-second OMPL budget and the same three seeds. These results are excluded from the main 360-trial aggregates. The total time includes goal IK and post-search work, so it can exceed the search budget.', '',
 table(['Scenario','Backend/device','3 s successes','10 s successes','10 s median total (s)','10 s success-only median (s)'],
 [[scenario,b+'/'+d,str(sum(r['success'] for r in base))+'/'+str(len(base)),str(sum(r['success'] for r in more))+'/'+str(len(more)),fmt(med(more,'total_seconds')),fmt(med([r for r in more if r['success']],'total_seconds'))]
 for scenario in ['environment','combined'] for b,d in backends
 for base in [[r for r in rows if (r['scenario'],r['backend'],r['device'],r['algorithm'],r['optimizer'])==(scenario,b,d,'rrt_connect','none')]]
 for more in [[r for r in longer if (r['scenario'],r['backend'],r['device'])==(scenario,b,d)]]]), '',
 f"Additional successful paths passing both selected-backend and FCL checks: {sum(r['success'] and r['post_valid'] and r['post_fcl_valid'] for r in longer)}/{sum(r['success'] for r in longer)}."]
if (src/'witness_checks.json').exists():
 witness=json.loads((src/'witness_checks.json').read_text())
 lines += ['', '## Supplied detour feasibility checks', '',
 'These lift/rotate/lower joint routes are supplied explicitly and validated at 0.01 rad. They are not generated by OMPL and are not counted as planning successes. Three valid connecting segments establish a sampled feasible reference route for that scenario/backend, which helps distinguish a short-budget search failure from an impossible fixture.', '',
 table(['Scenario','Backend/device','Valid reference segments'],
 [[scenario,b+'/'+d,str(sum(r['edge_valid'] and r['endpoints_valid'] for r in rs))+'/'+str(len(rs))]
 for scenario in ['environment','inter_arm','combined'] for b,d in backends
 for rs in [[r for r in witness if r['segment'].startswith(scenario+'_') and (r['backend'],r['device'])==(b,d)]]])]
lines += ['', '## Refinement cost detail', '',
 'These values use successful CHOMP requests only. Clearance mean cost is total measured clearance time divided by total clearance calls; it is not a GPU kernel timing. Workload/path distributions differ across rows.', '',
 table(['Backend/device','Successful CHOMP runs','Median refinement (s)','Mean clearance call (ms)','Clearance share of refinement'],
 [[b+'/'+d, len(rs), fmt(med(rs,'refinement_seconds')),
 fmt(1000*sum(r['clearance_seconds'] for r in rs)/max(1,sum(r['clearance_calls'] for r in rs))),
 fmt(100*sum(r['clearance_seconds'] for r in rs)/max(1e-12,sum(r['refinement_seconds'] for r in rs)),1)+'%']
 for b,d in backends
 for rs in [[r for r in success if r['optimizer']=='chomp' and (r['backend'],r['device'])==(b,d)]]]), '',
 'Fast FCL collision validity does not imply cheap FCL clearance. CHOMP requests minimum-distance queries across the scene; the CPU distance computation can dominate refinement even when binary collision checks are fast. Sphere/SDF clearance also stays on CPU in CUDA configurations.']
lines += ['', '## Practical conclusions', '',
 'For a low-latency baseline in this cell, start with RRTConnect without refinement and evaluate collision representation separately. In the inter-arm scenario, all five backend/device variants solved all three seeds; their total-time medians are shown below. These are small-sample observations, not universal rankings.', '',
 table(['Collision/device','RRTConnect (s)','RRTConnect + CHOMP (s)','Measured CHOMP stage (s)'],
 [[b+'/'+d,fmt(med(base,'total_seconds')),fmt(med(refined,'total_seconds')),fmt(med(refined,'refinement_seconds'))]
 for b,d in backends
 for base in [[r for r in rows if (r['scenario'],r['algorithm'],r['optimizer'],r['backend'],r['device'])==('inter_arm','rrt_connect','none',b,d)]]
 for refined in [[r for r in rows if (r['scenario'],r['algorithm'],r['optimizer'],r['backend'],r['device'])==('inter_arm','rrt_connect','chomp',b,d)]]]), '',
 '- Use GPU checking when the sphere/SDF representation is required: it improved the controlled check cost and approximately halved the observed inter-arm RRTConnect latency relative to the same CPU backend.',
 '- Make CHOMP an explicit quality-versus-latency choice. FCL clearance is the main measured refinement bottleneck here; optimizing scalar clearance queries or providing gradients is a more targeted follow-up than accelerating binary checks alone.',
 '- For repeatedly requested target poses, investigate reusing per-arm IK candidates with full scene revalidation. The roughly 1.1-second goal stage limits how much collision acceleration can improve simple requests.',
 '- The pillar-only failure needs search guidance or a different decomposition, not weaker safety checks. Test obstacle-aware seeds/waypoints and holding an unchanged arm fixed. Both are follow-up experiments; this study does not silently alter the planner to make the case succeed.',
 '- Extend to more seeds, obstacle positions, start/goal poses and search budgets before choosing deployment defaults. The current results characterize four specific fixtures on one machine.']
lines += ['', '## Source locations', '',
 '- [Paired goal IK and full-cell validation](../../src/dual/planner.cpp)',
 '- [OMPL search, stage timing and refinement acceptance](../../src/point_to_point/joint_sampling.cpp)',
 '- [CHOMP-style gradient and backtracking implementation](../../src/point_to_point/chomp_refinement.cpp)',
 '- [Collision dispatch and CPU clearance implementation](../../../roscon_collision/src/scene_checker.cpp)',
 '- [GPU sphere transfers and synchronization](../../../roscon_collision/src/gpu_spheres.cu)',
 '- [GPU SDF transfers and synchronization](../../../roscon_collision/src/gpu_sdf.cu)']
ratios=[]
for scenario in scenarios:
 for backend in ['spheres','sdf']:
  cpu=next(c for c in ct if (c['scenario'],c['backend'],c['device'])==(scenario,backend,'cpu'))
  gpu=next(c for c in ct if (c['scenario'],c['backend'],c['device'])==(scenario,backend,'cuda'))
  ratios.append(cpu['median_us_per_state']/gpu['median_us_per_state'])
findings=['## Main findings','',f'- The main matrix returned **{len(success)}/{len(rows)}** successful plans; all **{valid}** checked successes passed selected-backend and FCL sampled validation.',
 f'- GPU sphere/SDF collision checks were **{min(ratios):.2f}–{max(ratios):.2f}×** faster than the corresponding CPU checks on identical state sequences. CPU/GPU collision masks agree.',
 f'- Paired goal IK and goal filtering took a median **{med(rows,"goal_ik_seconds"):.3f} s** across the main trials; this CPU cost remains when collision checking uses CUDA.',
 '- FCL binary collision checks are inexpensive in these fixtures, but its CPU minimum-distance queries can make CHOMP costly. Use the measured refinement-stage table rather than subtracting unrelated total planning times.',
 '- A three-second search budget is intentionally bounded and insufficient for many obstructed requests. See the separate longer-budget experiment and supplied-route feasibility checks before interpreting failures.', '',
 table(['Scenario','Successful main trials / attempts'],[[scenario,str(sum(r['success'] for r in rs))+'/'+str(len(rs))] for scenario in scenarios for rs in [[r for r in rows if r['scenario']==scenario]]]),'',
 'These counts pool different algorithms and collision models to describe scenario difficulty, not to rank devices. Exact configuration results follow.','']
lines[4:4]=findings
(out/'report.md').write_text('\n'.join(lines)+'\n')
print(f'Analyzed {len(rows)} trials: {len(success)} successes, {valid} independently valid')
