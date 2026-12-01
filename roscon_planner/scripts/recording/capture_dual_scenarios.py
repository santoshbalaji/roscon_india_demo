"""Capture real RViz playback and rejected pose ghosts; run on isolated ROS domain/display."""
from planner_client import *
import subprocess, os, sys
from visualization_msgs.msg import Marker, MarkerArray
from rosidl_runtime_py.convert import message_to_ordereddict
from recording_runtime import inspect_runtime,verify_gpu_context
RUNTIME=inspect_runtime(node)
OUT=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-scenarios'))
pub=node.create_publisher(MarkerArray,'/showcase/ghost',10)
def wait(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
def record(name,duration,play=False):
 p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','x11grab','-draw_mouse','0','-video_size','1280x720','-framerate','30','-i',os.environ['DISPLAY'],'-t',str(duration),'-c:v','libx264','-preset','ultrafast','-crf','18','-pix_fmt','yuv420p',str(OUT/(name+'.mp4'))])
 wait(.3)
 if play:
  r=call(Trigger,'play',Trigger.Request());assert r.success,r.message
 p.wait();assert p.returncode==0

def ghost(q):
 marks=[]
 for arm,offset in enumerate([-.9,.9]):
  ts=transforms(q[6*arm:6*arm+6])
  for link in ET.parse(URDF).getroot().findall('link'):
   for visual in link.findall('visual'):
    mesh=visual.find('geometry/mesh')
    if mesh is None:continue
    t=ts[link.get('name')].copy();t[1,3]+=offset;o=visual.find('origin')
    if o is not None:
     a=np.eye(4);a[:3,3]=list(map(float,o.get('xyz','0 0 0').split()));a[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix();t=t@a
    m=Marker();m.header.frame_id='world';m.ns='rejected_pair';m.id=len(marks);m.type=Marker.MESH_RESOURCE;m.mesh_resource=mesh.get('filename');m.scale.x,m.scale.y,m.scale.z=map(float,mesh.get('scale','1 1 1').split());m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,t[:3,3]);m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=map(float,Rotation.from_matrix(t[:3,:3]).as_quat());m.color.r=1.;m.color.g=.12;m.color.b=.25;m.color.a=.65;marks.append(m)
 for _ in range(8):pub.publish(MarkerArray(markers=marks));wait(.1)

def validate(qs,b):
 req=ValidateTrajectory.Request(backend=b)
 req.trajectory.joint_names=['robot_'+str(a)+'_joint_'+str(i) for a in [1,2] for i in range(1,7)]
 req.trajectory.points=[JointTrajectoryPoint(positions=list(q)) for q in qs]
 return call(ValidateTrajectory,'validate',req)
def hazards(first,last,b):
 result={}
 for alpha in np.linspace(.05,.95,19):
  q=(1-alpha)*np.array(first)+alpha*np.array(last)
  v=validate([q,q],b)
  if 'ENVIRONMENT:' in v.message and 'blocking_pillar' in v.message:
   result.setdefault('robot_environment',dict(alpha=float(alpha),joints=list(q),message=v.message))
  if 'SELF:' in v.message and 'robot_1_' in v.message and 'robot_2_' in v.message:
   result.setdefault('robot_robot',dict(alpha=float(alpha),joints=list(q),message=v.message))
 return result

import yaml
case=next(c for c in yaml.safe_load((OUT/'scenarios.yaml').read_text()) if c['name']==sys.argv[1])
name=case['name'];backend=case['backend'];START=case['start'];GOAL=case['goal']
result=dict(case=case,runtime=RUNTIME,attempts=[])
def save(): (OUT/(name+'_results.json')).write_text(json.dumps(result,indent=2))
assert call(SetCollisionBackend,'set_backend',SetCollisionBackend.Request(backend=backend)).success
call(Trigger,'reset',Trigger.Request())
for q in [START,GOAL]:
 v=validate([q,q],backend);assert v.valid,v.message
intro=hazards(START,GOAL,backend)
assert all(h in intro for h in case['hazards']),intro
if name=='environment':assert 'robot_robot' not in intro
if name=='inter_arm':assert 'robot_environment' not in intro
result['direct_hazards']=intro
if backend!='fcl':verify_gpu_context(RUNTIME)
for hazard in case['hazards']:
 ghost(intro[hazard]['joints']);record(name+'_'+hazard,2.)
 pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]));wait(.2)
for attempt in range(1,9):
 call(Trigger,'reset',Trigger.Request());wait(.2)
 p1=fk(GOAL[:6]);p2=fk(GOAL[6:]);p2.header.frame_id='robot_2_base_link'
 t=time.monotonic();r=call(PlanPointToPoint,'plan_point_to_point',PlanPointToPoint.Request(target=p1,second_target=p2,ompl_planner='rrt_connect',optimizer='chomp'));elapsed=time.monotonic()-t
 trial=dict(attempt=attempt,success=r.success,message=r.message,planning_seconds=elapsed)
 result['attempts'].append(trial);save();print(name,trial,flush=True)
 if not r.success:continue
 qs=[p.positions for p in r.trajectory.points];evidence=hazards(qs[0],qs[-1],backend)
 if not all(h in evidence for h in case['hazards']):trial['recording_rejected']='Returned IK branch has different direct-route hazards';save();continue
 full=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend=backend,trajectory=r.trajectory));assert full.valid,full.message
 fcl=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend='fcl',trajectory=r.trajectory));assert fcl.valid,fcl.message
 stored=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend=backend));assert stored.valid,stored.message
 # Verify both full-pose endpoints independently with FK.
 for arm in range(2):
  actual=transforms(qs[-1][arm*6:arm*6+6])['flange'];expected=transforms(GOAL[arm*6:arm*6+6])['flange']
  assert np.linalg.norm(actual[:3,3]-expected[:3,3])<.005
  assert Rotation.from_matrix(actual[:3,:3].T@expected[:3,:3]).magnitude()<.02
 duration=r.trajectory.points[-1].time_from_start.sec+r.trajectory.points[-1].time_from_start.nanosec/1e9
 result.update(planning_seconds=elapsed,selected_attempt=attempt,message=r.message,playback_seconds=duration,full_path_valid=full.valid,full_checked_states=full.checked_states,fcl_checked_states=fcl.checked_states,direct_hazards_for_returned_goal=evidence,trajectory=message_to_ordereddict(r.trajectory),optimizer='chomp',algorithm='rrt_connect')
 record(name+'_motion',duration+1.5,True);save();break
else:raise RuntimeError('No verified recording for '+name)
node.destroy_node();rclpy.shutdown()
