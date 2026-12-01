"""Launch isolated ROS/RViz scenes, capture real playback, then replace the old edit."""
from pathlib import Path
import os,subprocess,time,signal,yaml
scripts=Path(__file__).resolve().parent
out=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-scenarios'));out.mkdir(parents=True,exist_ok=True)
os.environ.update(SHOWCASE_CAPTURE_DIR=str(out),SHOWCASE_COLLISION_DEVICE='cuda',ROS_DOMAIN_ID=os.environ.get('SHOWCASE_ROS_DOMAIN','137'),ROS_LOG_DIR=str(out/'ros'))
subprocess.run(['/usr/bin/python3',str(scripts/'prepare_dual_scenarios.py')],check=True)
shared=os.environ.get('SHARED_DUAL_RECORDING')=='1'
children=[]
def launch(cmd,log):
 f=open(out/log,'w');p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append((p,f));return p
def stop(p):
 if p.poll() is None:
  os.killpg(p.pid,signal.SIGINT)
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
try:
 display=os.environ.get('SHOWCASE_DISPLAY',':106');x=launch(['Xephyr',display,'-screen','1280x720','-ac','-noreset','-nolisten','tcp'],'display.log');os.environ['DISPLAY']=display;time.sleep(2)
 for case in yaml.safe_load((out/'scenarios.yaml').read_text()):
  name=case['name']
  if shared and name!='combined':continue
  if not shared and (out/(name+'_motion.mp4')).exists() and (out/(name+'_results.json')).exists():
   import json
   if json.loads((out/(name+'_results.json')).read_text()).get('full_path_valid'):continue
  node=launch(['ros2','run','roscon_planner','planning_node','--ros-args','--params-file',str(out/(name+'_parameters.yaml'))],name+'_node.log')
  state=launch(['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','--params-file',str(out/'state_publisher.yaml')],name+'_state.log')
  time.sleep(3);rviz=launch(['rviz2','-d',str(scripts/'dual_avoidance.rviz')],name+'_rviz.log');time.sleep(4)
  subprocess.run(['/usr/bin/python3',str(scripts/'capture_dual_scenarios.py'),name],check=True)
  if shared:
   os.environ['SHARED_CAPTURE_RESULTS']=str(out/(name+'_results.json'))
   os.environ['SHARED_MOTION_VIDEO']=str(out/(name+'_motion.mp4'))
   subprocess.run(['/usr/bin/python3',str(scripts/'validate_shared_dual.py')],check=True)
  for p in [rviz,node,state]:stop(p)
  time.sleep(2)
 if os.environ.get('SKIP_RECORDING_RENDER')!='1':
  subprocess.run(['/usr/bin/python3',str(scripts/('render_shared_dual.py' if shared else 'render_dual_scenarios.py'))],check=True)
finally:
 for p,f in reversed(children):stop(p);f.close()
