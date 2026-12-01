"""Generate reproducible full-cell fixtures for the paired-pose planning study."""
from pathlib import Path
import sys,yaml
from ament_index_python.packages import get_package_share_directory
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from dual_robot_model import visual_model,world_environment
out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
arm=(Path(get_package_share_directory('roscon_description'))/'urdf/irb1300.urdf').read_text()
(out/'arm.urdf').write_text(arm);(out/'cell.urdf').write_text(visual_model(arm))
scene=yaml.safe_load((Path(__file__).resolve().parents[1]/'recording/dual_avoidance_environment.yaml').read_text())
(out/'obstacle.yaml').write_text(yaml.safe_dump(world_environment(scene)))
scene['objects']=[];(out/'clear.yaml').write_text(yaml.safe_dump(world_environment(scene)))
def pair(a,b):return [a,0.,0.,0.,0.,0.,b,0.,0.,0.,0.,0.]
scenarios={
 'clear':dict(start=pair(.3,2.4),goal=pair(.4,2.3),environment='clear.yaml'),
 'environment':dict(start=pair(.3,2.4),goal=pair(1.4,2.4),environment='obstacle.yaml'),
 'inter_arm':dict(start=pair(.3,-2.4),goal=pair(2.4,-.3),environment='clear.yaml'),
 'combined':dict(start=pair(.3,-2.4),goal=pair(2.4,-.3),environment='obstacle.yaml')}
(out/'scenarios.yaml').write_text(yaml.safe_dump(scenarios))
