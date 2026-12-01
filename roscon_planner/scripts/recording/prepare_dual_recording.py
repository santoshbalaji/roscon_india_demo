"""Generate a standalone coordinated-planner recording configuration."""
from pathlib import Path
import os,sys,yaml,xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from dual_robot_model import visual_model,world_environment,mount
ROOT=Path(__file__).resolve().parents[2];OUT=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-avoidance'));OUT.mkdir(exist_ok=True)
urdf=Path(get_package_share_directory('roscon_description'))/'urdf/irb1300.urdf'
xml=visual_model(urdf.read_text());(OUT/'cell.urdf').write_text(xml)
scene_file=Path(os.environ.get('DUAL_RECORDING_ENVIRONMENT',str(Path(__file__).parent/'dual_avoidance_environment.yaml')))
scene=yaml.safe_load(scene_file.read_text())
(OUT/'scene.yaml').write_text(yaml.safe_dump(world_environment(scene)))
(OUT/'arm_scene.yaml').write_text(yaml.safe_dump(dict(scene,objects=[])))
p=yaml.safe_load((ROOT/'config/point_to_point.yaml').read_text())['roscon_planner']['ros__parameters']
p.update(urdf_file=str(urdf),environment_file=str(OUT/'arm_scene.yaml'),dual_environment_file=str(OUT/'scene.yaml'),cell_urdf_file=str(OUT/'cell.urdf'),dual_robot=True,surface_validation_joint_step=0.01,collision_device=os.environ.get('SHOWCASE_COLLISION_DEVICE','cuda'),mdn_device='cpu',initial_joints=[.3,0.,0.,0.,0.,0.,-2.4,0.,0.,0.,0.,0.],planning_seconds=float(os.environ.get("DUAL_SEARCH_SECONDS","30")))
(OUT/'parameters.yaml').write_text(yaml.safe_dump({'roscon_planner':{'ros__parameters':p}}))
# Display-only color and canonical first-arm TF alias; collision geometry is unchanged.
display=ET.fromstring(xml)
ET.SubElement(display,'link',name='base_link')
mount(display,'recording_base_alias','robot_1_base_link','base_link',[0,0,0])
for link in display.findall('link'):
 if link.get('name','').startswith('robot_2_'):
  for material in link.findall('visual/material'):
   material.set('name','recording_cyan');material.find('color').set('rgba','0.10 0.72 0.90 1')
xml=ET.tostring(display,encoding='unicode')
(OUT/'state_publisher.yaml').write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':xml}}}))
