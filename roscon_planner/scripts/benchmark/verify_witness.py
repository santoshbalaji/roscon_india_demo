"""Verify supplied joint-space detours; these are NOT generated planner results."""
from pathlib import Path
import argparse,shutil,json,subprocess,yaml
p=argparse.ArgumentParser();p.add_argument('--fixtures',required=True);p.add_argument('--output',required=True);p.add_argument('--binary',required=True);a=p.parse_args()
src=Path(a.fixtures);out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
for name in ['arm.urdf','cell.urdf','obstacle.yaml','clear.yaml']:shutil.copyfile(src/name,out/name)
original=yaml.safe_load((src/'scenarios.yaml').read_text());cases={}
def lift(q,both):
 q=list(q)
 for offset in ([0,6] if both else [0]):q[offset+1:offset+6]=[-.2,-.6,-1.,1.,0.]
 return q
for name,c in original.items():
 if name=='clear':continue
 path=[c['start'],lift(c['start'],name!='environment'),lift(c['goal'],name!='environment'),c['goal']]
 for i,(start,goal) in enumerate(zip(path,path[1:])):cases[name+'_'+str(i)]=dict(start=start,goal=goal,environment=c['environment'])
(out/'scenarios.yaml').write_text(yaml.safe_dump(cases));results=[]
for name in cases:
 for backend,device in [('fcl','cpu'),('spheres','cpu'),('spheres','cuda'),('sdf','cpu'),('sdf','cuda')]:
  # The benchmark always validates the supplied direct edge before the plan call.
  # An unknown algorithm then returns immediately, without a planning search.
  r=subprocess.run([a.binary,str(out),name,backend,device,'validation_only','none','11','3'],capture_output=True,text=True,timeout=30)
  data=yaml.safe_load(r.stdout.split('BENCHMARK_RESULT\n')[-1])
  results.append(dict(segment=name,backend=backend,device=device,endpoints_valid=data['endpoints_valid'],edge_valid=data['direct_valid'],message=data['direct_reason']))
(out/'witness_checks.json').write_text(json.dumps(results,indent=2))
print('Supplied detour segments valid:',sum(x['edge_valid'] for x in results),'/',len(results))
