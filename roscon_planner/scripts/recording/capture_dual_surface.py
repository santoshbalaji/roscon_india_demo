"""Capture real RViz playback and rejected pose ghosts; run on isolated ROS domain/display."""
from planner_client import *
import subprocess, os, re
from visualization_msgs.msg import Marker, MarkerArray
from rosidl_runtime_py.convert import message_to_ordereddict
from recording_runtime import inspect_runtime,verify_gpu_context
RUNTIME=inspect_runtime(node)
OUT=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-surface-gpu'))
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

from roscon_msgs.srv import PlanSurface
from geometry_msgs.msg import Point
from surface_scenarios import START,GOAL,BLOCKED_ENV,BLOCKED_ROBOT,REVISED,MID

def request(qs,method):
 req=PlanSurface.Request(ik_method=method)
 req.waypoints.header.frame_id='base_link';req.second_waypoints.header.frame_id='robot_2_base_link'
 for q in qs:
  req.waypoints.poses.append(fk(q[:6]).pose);req.second_waypoints.poses.append(fk(q[6:]).pose)
 return req

def guide(qs,rejected=False):
 marks=[]
 for arm,offset in enumerate([-.9,.9]):
  m=Marker();m.header.frame_id='world';m.ns='requested_waypoints';m.id=arm;m.type=Marker.SPHERE_LIST;m.pose.orientation.w=1.;m.scale.x=m.scale.y=m.scale.z=.045;m.color.a=.95
  m.color.r=1. if rejected else .3;m.color.g=.12 if rejected else 1.;m.color.b=.3 if rejected else 1.
  for q in qs:
   t=transforms(q[6*arm:6*arm+6])['flange'];m.points.append(Point(x=float(t[0,3]),y=float(t[1,3]+offset),z=float(t[2,3])))
  marks.append(m)
 for _ in range(5):pub.publish(MarkerArray(markers=marks));wait(.1)

def validate(qs):
 req=ValidateTrajectory.Request(backend='sdf');req.trajectory.joint_names=['robot_'+str(a)+'_joint_'+str(i) for a in [1,2] for i in range(1,7)];req.trajectory.points=[JointTrajectoryPoint(positions=list(q)) for q in qs]
 return call(ValidateTrajectory,'validate',req)

results=dict(**RUNTIME,trials=[],rejections=[],methodology='Blocked requests are rejected. Revised waypoints are explicitly supplied by the recording client; the surface planner does not compute obstacle detours.')
results.pop('ompl_search_budget_seconds',None)
results.update(mdn_inference_device='cuda',correction_device='cpu',ompl_used=False,chomp_used=False)
def save():
 (OUT/'surface_recording.json').write_text(json.dumps(results,indent=2))

call(SetCollisionBackend,'set_backend',SetCollisionBackend.Request(backend='sdf'))
for name,qs,hazard in [('robot_environment',BLOCKED_ENV,'ENVIRONMENT:'),('robot_robot',BLOCKED_ROBOT,'SELF:')]:
 call(Trigger,'reset',Trigger.Request());req=request(qs,'ipopt');t=time.monotonic();r=call(PlanSurface,'plan_surface',req);elapsed=time.monotonic()-t
 assert not r.success and hazard in r.message and not r.trajectory.points,r.message
 if hazard=='SELF:':assert 'robot_1_' in r.message and 'robot_2_' in r.message
 end=validate([qs[-1],qs[-1]]);assert not end.valid and hazard in end.message,end.message
 verify_gpu_context(results)
 results['rejections'].append(dict(name=name,method='ipopt',backend='sdf',planning_seconds=elapsed,message=r.message,failed_waypoint=r.failed_waypoint,returned_points=len(r.trajectory.points),endpoint_check=end.message,requested_joints=[list(q) for q in qs],request=message_to_ordereddict(req)))
 print(name,r.message,elapsed,flush=True)
 ghost(qs[-1]);guide(qs,True);record(name,3.);pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]));wait(.3);save()
for method in ['ipopt','mdn']:
 call(Trigger,'reset',Trigger.Request());req=request(REVISED,method)
 logfile=OUT/'node.log';offset=logfile.stat().st_size
 t=time.monotonic();r=call(PlanSurface,'plan_surface',req);elapsed=time.monotonic()-t
 assert r.success,r.message
 full=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend='sdf',trajectory=r.trajectory));assert full.valid,full.message
 stored=call(ValidateTrajectory,'validate',ValidateTrajectory.Request(backend='sdf'));assert stored.valid,stored.message
 duration=r.trajectory.points[-1].time_from_start.sec+r.trajectory.points[-1].time_from_start.nanosec/1e9
 request_log=logfile.read_bytes()[offset:].decode(errors='replace')
 if method=='mdn':assert 'MDN (cuda)' in request_log
 row=dict(ik_calls=int(re.search(r'(\d+) IK calls',r.message).group(1)),name=method,method=method,backend='sdf',planning_seconds=elapsed,message=r.message,waypoint_pairs=len(REVISED),playback_seconds=duration,full_path_valid=full.valid,full_checked_states=full.checked_states,mdn_proposal_batches=request_log.count('[Surface MDN] Generated'),request_log=request_log,request=message_to_ordereddict(req),requested_joints=[list(q) for q in REVISED],trajectory=message_to_ordereddict(r.trajectory))
 print(method,'SUCCESS',elapsed,'s',len(r.trajectory.points),'samples; playback',duration,'s',flush=True)
 guide(REVISED);record(method,duration+2.5,True);results['trials'].append(row);save();pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]));wait(.3)
node.destroy_node();rclpy.shutdown()
