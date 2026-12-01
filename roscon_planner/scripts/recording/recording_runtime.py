"""Verify the running planner device instead of trusting recording labels."""
import os,subprocess
import rclpy
from rcl_interfaces.srv import GetParameters

def inspect_runtime(node):
 client=node.create_client(GetParameters,'/roscon_planner/get_parameters')
 if not client.wait_for_service(timeout_sec=30):raise RuntimeError('Planner parameter service unavailable')
 names=['collision_device','planning_seconds','validation_joint_step','surface_validation_joint_step']
 future=client.call_async(GetParameters.Request(names=names))
 rclpy.spin_until_future_complete(node,future,timeout_sec=30)
 if not future.done():raise RuntimeError('Cannot verify collision device')
 values=future.result().values;node.destroy_client(client)
 actual=values[0].string_value;expected=os.environ.get('SHOWCASE_COLLISION_DEVICE','cuda')
 if actual!=expected:raise RuntimeError(f'Expected collision_device={expected}, got {actual}')
 runtime=dict(collision_device=actual,backend_devices={'fcl':'cpu','spheres':actual,'sdf':actual},clearance_device='cpu',ompl_search_budget_seconds=values[1].double_value,planning_validation_joint_step_radians=values[2].double_value,surface_validation_joint_step_radians=values[3].double_value)
 if actual=='cuda':
  runtime['gpu']=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version','--format=csv,noheader'],text=True).strip()
 return runtime

def verify_gpu_context(runtime):
 if runtime['collision_device']=='cuda':
  processes=subprocess.check_output(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],text=True).strip()
  if 'planning_node' not in processes:raise RuntimeError('No planning_node CUDA context after sphere/SDF validation')
  runtime['gpu_processes_after_collision_checks']=processes
