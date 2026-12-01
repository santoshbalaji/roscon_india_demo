"""Three distinct scenes for a 25-second dual-arm collision showcase."""
from pathlib import Path
import os,runpy,yaml
out=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-scenarios'))
runpy.run_path(str(Path(__file__).with_name('prepare_dual_recording.py')))
base=yaml.safe_load((out/'parameters.yaml').read_text())
scene=yaml.safe_load((out/'scene.yaml').read_text())
def q(a,b):return [a,0.,0.,0.,0.,0.,b,0.,0.,0.,0.,0.]
cases=[dict(name='environment',title='ROBOT–ENVIRONMENT',backend='fcl',start=q(-.8,2.4),goal=q(.8,2.4),hazards=['robot_environment'],motion_seconds=6.5,ghost_seconds=1.5),dict(name='inter_arm',title='ROBOT–ROBOT',backend='sdf',start=q(.3,-2.4),goal=q(2.4,-.3),hazards=['robot_robot'],motion_seconds=6.5,ghost_seconds=1.5),dict(name='combined',title='ROBOT–ROBOT + ENVIRONMENT',backend='spheres',start=q(.3,-2.4),goal=q(2.4,-.3),hazards=['robot_environment','robot_robot'],motion_seconds=7.,ghost_seconds=1.)]
for c in cases:
 d=yaml.safe_load(yaml.safe_dump(scene))
 if c['name']=='inter_arm':d['objects']=[]
 if c['name']=='environment':d['objects']=[dict(name='blocking_pillar',type='cylinder',radius=.10,length=1.60,position=[.85,-.9,.80])]
 (out/(c['name']+'_scene.yaml')).write_text(yaml.safe_dump(d))
 params=yaml.safe_load(yaml.safe_dump(base));p=params['roscon_planner']['ros__parameters'];p['dual_environment_file']=str(out/(c['name']+'_scene.yaml'));p['initial_joints']=c['start'];p['collision_backend']=c['backend']
 (out/(c['name']+'_parameters.yaml')).write_text(yaml.safe_dump(params))
(out/'scenarios.yaml').write_text(yaml.safe_dump(cases))
