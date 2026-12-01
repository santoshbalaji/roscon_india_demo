"""Capture real RViz playback and rejected pose ghosts; run on isolated ROS domain/display."""
from planner_client import *
import subprocess, os
from visualization_msgs.msg import Marker, MarkerArray
from rosidl_runtime_py.convert import message_to_ordereddict
from recording_runtime import inspect_runtime,verify_gpu_context
RUNTIME=inspect_runtime(node)
OUT=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/planner-avoidance')); rows=[]; attempts=[]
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
 ts=transforms(q); marks=[]
 for link in ET.parse(URDF).getroot().findall('link'):
  for visual in link.findall('visual'):
   mesh=visual.find('geometry/mesh')
   if mesh is None:continue
   t=ts[link.get('name')].copy();o=visual.find('origin')
   if o is not None:
    a=np.eye(4);a[:3,3]=list(map(float,o.get('xyz','0 0 0').split()));a[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix();t=t@a
   m=Marker();m.header.frame_id='base_link';m.ns='rejected_pose';m.id=len(marks);m.type=Marker.MESH_RESOURCE;m.mesh_resource=mesh.get('filename');m.scale.x,m.scale.y,m.scale.z=map(float,mesh.get('scale','1 1 1').split());m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,t[:3,3]);m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=map(float,Rotation.from_matrix(t[:3,:3]).as_quat());m.color.r=1.;m.color.g=.12;m.color.b=.25;m.color.a=.65;marks.append(m)
 for _ in range(8):pub.publish(MarkerArray(markers=marks));wait(.1)

START=[-.8,0.,0.,0.,0.,0.]
GOAL=[.8,0.,0.,0.,0.,0.]
def validate(qs,b):
 req=ValidateTrajectory.Request(backend=b)
 req.trajectory.joint_names=['joint_'+str(i) for i in range(1,7)]
 req.trajectory.points=[JointTrajectoryPoint(positions=list(q)) for q in qs]
 return call(ValidateTrajectory,'validate',req)
def save():
 (OUT/'recording.json').write_text(json.dumps(dict(trials=rows,attempts=attempts,**RUNTIME),indent=2))
# Show a measured collision on the rejected direct joint interpolation.
call(Trigger,'reset',Trigger.Request())
intro=[]
for b in ['fcl','spheres','sdf']:
 for q in [START,GOAL]:
  v=validate([q,q],b);assert v.valid,v.message
 v=validate([START,GOAL],b);assert not v.valid and 'blocking_pillar' in v.message,v.message
 intro.append(dict(backend=b,message=v.message,checked_states=v.checked_states))
verify_gpu_context(RUNTIME)
print('DIRECT PATH REJECTED',intro,flush=True)
ghost([0.]*6);record('blocked_direct',2.0)
pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]));wait(.3)
for b in ['fcl','spheres','sdf']:
 assert call(SetCollisionBackend,'set_backend',SetCollisionBackend.Request(backend=b)).success
 for opt in ['none','chomp']:
  for attempt in range(1,7):
   call(Trigger,'reset',Trigger.Request());wait(.2)
   start=time.monotonic()
   r=call(PlanPointToPoint,'plan_point_to_point',PlanPointToPoint.Request(target=fk(GOAL),ompl_planner='rrt_connect',optimizer=opt))
   elapsed=time.monotonic()-start
   attempt_row=dict(backend=b,optimizer=opt,attempt=attempt,success=r.success,message=r.message,planning_seconds=elapsed)
   attempts.append(attempt_row);save()
   print(attempt_row,flush=True)
   if not r.success:continue
   qs=[p.positions for p in r.trajectory.points]
   direct=validate([qs[0],qs[-1]],b)
   full=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend=b,trajectory=r.trajectory))
   if direct.valid or 'blocking_pillar' not in direct.message or not full.valid:
    attempt_row['recording_rejected']='Direct endpoint path must hit pillar and full path must validate';save();continue
   # Validate the stored plan after explicit trajectory tests before playback.
   stored=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend=b));assert stored.valid,stored.message
   break
  else:raise RuntimeError('No accepted detour for '+b+' '+opt)
  duration=r.trajectory.points[-1].time_from_start.sec+r.trajectory.points[-1].time_from_start.nanosec/1e9
  direct_length=float(np.linalg.norm(np.array(qs[-1])-qs[0]))
  path_length=float(sum(np.linalg.norm(np.array(c)-a) for a,c in zip(qs,qs[1:])))
  rows.append(dict(name=b+'_'+opt,backend=b,optimizer=opt,message=r.message,planning_seconds=elapsed,attempt=attempt,playback_seconds=duration,direct_path_valid=direct.valid,direct_path_message=direct.message,direct_checked_states=direct.checked_states,full_path_valid=full.valid,full_path_message=full.message,full_checked_states=full.checked_states,joint_path_length=path_length,direct_joint_distance=direct_length,trajectory=message_to_ordereddict(r.trajectory)))
  wait(.4);record(b+'_'+opt,duration+1.1,True);save()
(OUT/'direct_checks.json').write_text(json.dumps(intro,indent=2))
node.destroy_node();rclpy.shutdown()
