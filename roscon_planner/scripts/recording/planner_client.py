import rclpy, numpy as np, xml.etree.ElementTree as ET, json, time
from pathlib import Path
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from roscon_msgs.srv import PlanPointToPoint, SetCollisionBackend, ValidateTrajectory
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory
URDF=Path(get_package_share_directory('roscon_description'))/'urdf/irb1300.urdf'
def transforms(q):
 t=ET.parse(URDF).getroot(); out={'base_link':np.eye(4)}; k=0
 for j in t.findall('joint'):
  p=j.find('parent').get('link'); c=j.find('child').get('link'); a=np.eye(4); o=j.find('origin')
  if o is not None:
   a[:3,3]=list(map(float,o.get('xyz','0 0 0').split())); a[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix()
  if j.get('type')!='fixed':
   b=np.eye(4); b[:3,:3]=Rotation.from_rotvec(np.array(list(map(float,j.find('axis').get('xyz').split())))*q[k]).as_matrix();a=a@b;k+=1
  out[c]=out[p]@a
 return out
def fk(q):
 t=transforms(q)['flange']; p=PoseStamped();p.header.frame_id='base_link';p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,t[:3,3]);p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=map(float,Rotation.from_matrix(t[:3,:3]).as_quat());return p
rclpy.init(); node=rclpy.create_node('showcase_director')
def call(kind,name,req):
 c=node.create_client(kind,'/planner/'+name)
 if not c.wait_for_service(timeout_sec=15):raise RuntimeError(name)
 f=c.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=180)
 if not f.done():raise RuntimeError('timeout '+name)
 r=f.result();node.destroy_client(c);return r
