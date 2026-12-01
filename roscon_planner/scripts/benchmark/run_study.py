"""Serial, resumable benchmark: fresh processes, fixed seeds, shuffled configurations."""
from pathlib import Path
import argparse,itertools,json,random,subprocess,time,os,platform,csv
import yaml
p=argparse.ArgumentParser();p.add_argument('--fixtures',required=True);p.add_argument('--output',required=True);p.add_argument('--bin-dir',required=True);p.add_argument('--seeds',default='11,29,47');p.add_argument('--budget',type=float,default=3.0);p.add_argument('--pilot',action='store_true');p.add_argument('--scenarios');p.add_argument('--algorithms',default='rrt_connect,rrt_star,prm');p.add_argument('--optimizers',default='none,chomp');a=p.parse_args()
out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
backends=[('fcl','cpu'),('spheres','cpu'),('spheres','cuda'),('sdf','cpu'),('sdf','cuda')]
scenarios=list(yaml.safe_load((Path(a.fixtures)/'scenarios.yaml').read_text()))
if a.scenarios:scenarios=[s for s in scenarios if s in a.scenarios.split(',')]
metadata=dict(platform=platform.platform(),cpu=Path('/proc/cpuinfo').read_text().split('model name\t: ')[1].splitlines()[0],gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version','--format=csv,noheader'],text=True).strip(),budget=a.budget,seeds=a.seeds,serial=True,scenarios=scenarios,algorithms=a.algorithms,optimizers=a.optimizers,environment={k:os.environ.get(k) for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']})
(out/'metadata.json').write_text(json.dumps(metadata,indent=2))
if not (out/'collision_checks.json').exists():
 checks=[]
 for scenario,(backend,device) in itertools.product(scenarios,backends):
  r=subprocess.run([str(Path(a.bin_dir)/'collision_benchmark'),a.fixtures,scenario,backend,device],capture_output=True,text=True,timeout=120,check=True)
  checks.append(yaml.safe_load(r.stdout))
 (out/'collision_checks.json').write_text(json.dumps(checks,indent=2))
 for c in checks: print('COLLISION',c['scenario'],c['backend'],c['device'],'inter',c['inter_arm_states'],'env',c['environment_states'],flush=True)
trials=list(itertools.product(scenarios,backends,['rrt_connect'] if a.pilot else a.algorithms.split(','),['none'] if a.pilot else a.optimizers.split(','),[11] if a.pilot else [int(s) for s in a.seeds.split(',')]))
random.Random(20261201).shuffle(trials)
file=out/'trials.jsonl';completed={}
if file.exists():
 for line in file.read_text().splitlines():
  r=json.loads(line);completed[(r['scenario'],r['backend'],r['device'],r['algorithm'],r['optimizer'],r['seed'])]=r
for index,(scenario,(backend,device),algorithm,optimizer,seed) in enumerate(trials,1):
 key=(scenario,backend,device,algorithm,optimizer,seed)
 if key in completed:continue
 cmd=[str(Path(a.bin_dir)/'dual_benchmark'),a.fixtures,scenario,backend,device,algorithm,optimizer,str(seed),str(a.budget)]
 t=time.monotonic()
 try:
  run=subprocess.run(cmd,capture_output=True,text=True,timeout=120)
  stem='_'.join(map(str,key));(out/(stem+'.log')).write_text(run.stdout+'\n'+run.stderr)
  if 'BENCHMARK_RESULT\n' in run.stdout:
   row=yaml.safe_load(run.stdout.split('BENCHMARK_RESULT\n')[-1]);row['returncode']=run.returncode
  else:row=dict(zip(['scenario','backend','device','algorithm','optimizer','seed'],key),success=False,error=run.stderr,returncode=run.returncode)
 except subprocess.TimeoutExpired:
  row=dict(zip(['scenario','backend','device','algorithm','optimizer','seed'],key),success=False,error='120-second process timeout',returncode=-1)
 row['process_seconds']=time.monotonic()-t
 with file.open('a') as f:f.write(json.dumps(row)+'\n')
 print(f"{index}/{len(trials)} {key} success={row['success']} total={row.get('total_seconds',0):.3f}s exit={row['returncode']}",flush=True)
 if row['returncode'] not in [0,3]:raise RuntimeError('Benchmark process failed; inspect log')
