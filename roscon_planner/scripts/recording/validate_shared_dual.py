"""Measure all three collision backends against one immutable recorded trajectory."""
from planner_client import *
from rosidl_runtime_py.set_message import set_message_fields
from trajectory_msgs.msg import JointTrajectory
from recording_runtime import inspect_runtime,verify_gpu_context
from rcl_interfaces.srv import GetParameters
import os,statistics,hashlib,yaml,copy
ROOT=Path(__file__).resolve().parents[2]
OUT=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-shared-path'));OUT.mkdir(parents=True,exist_ok=True)
if os.environ.get('SHARED_CAPTURE_RESULTS'):
 canonical=json.loads(Path(os.environ['SHARED_CAPTURE_RESULTS']).read_text())
else:
 source=json.loads((ROOT/'docs/videos/dual_robot_scenarios_gpu_results.json').read_text())
 canonical=next(r for r in source['scenarios'] if r['case']['name']=='combined')
trajectory=JointTrajectory();set_message_fields(trajectory,copy.deepcopy(canonical['trajectory']))
runtime=inspect_runtime(node)
client=node.create_client(GetParameters,'/roscon_planner/get_parameters');assert client.wait_for_service(timeout_sec=15)
f=client.call_async(GetParameters.Request(names=['dual_environment_file','cell_urdf_file']));rclpy.spin_until_future_complete(node,f,timeout_sec=15)
values=f.result().values;node.destroy_client(client)
environment=Path(values[0].string_value);cell=Path(values[1].string_value)
results=dict(runtime=runtime,trajectory=canonical['trajectory'],trajectory_sha256=hashlib.sha256(json.dumps(canonical['trajectory'],sort_keys=True).encode()).hexdigest(),scene=yaml.safe_load(environment.read_text()),scene_sha256=hashlib.sha256(environment.read_bytes()).hexdigest(),cell_sha256=hashlib.sha256(cell.read_bytes()).hexdigest(),source_planning_method='RRTConnect + CHOMP, spheres GPU',source_planning_seconds=canonical['planning_seconds'],source_case=canonical['case'],trials=[])
for backend in ['fcl','sdf','spheres']:
 assert call(SetCollisionBackend,'set_backend',SetCollisionBackend.Request(backend=backend)).success
 request=ValidateTrajectory.Request(backend=backend,trajectory=trajectory)
 warm=call(ValidateTrajectory,'validate',request);assert warm.valid,warm.message
 times=[]
 for _ in range(5):
  t=time.monotonic();r=call(ValidateTrajectory,'validate',request);times.append(time.monotonic()-t);assert r.valid,r.message
 results['trials'].append(dict(backend=backend,device='cpu' if backend=='fcl' else 'cuda',valid=True,checked_states=r.checked_states,validation_seconds=times,median_validation_seconds=statistics.median(times),trajectory_sha256=results['trajectory_sha256'],scene_sha256=results['scene_sha256']))
 print(backend,'valid',r.checked_states,'states; median',statistics.median(times),flush=True)
verify_gpu_context(runtime)
results['timing_definition']='Median of five warmed ROS validation service calls on the identical recorded trajectory. Includes joint limits, singularity checks, collision checks and ROS overhead; excludes planning and playback.'
(OUT/'shared_validation.json').write_text(json.dumps(results,indent=2))
node.destroy_node();rclpy.shutdown()
