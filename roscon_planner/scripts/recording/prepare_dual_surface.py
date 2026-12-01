"""Prepare the shared two-arm cell for paired surface-waypoint recording."""
import os,runpy,yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
os.environ.setdefault('SHOWCASE_CAPTURE_DIR','/tmp/dual-surface-gpu')
runpy.run_path(str(Path(__file__).with_name('prepare_dual_recording.py')))
out=Path(os.environ['SHOWCASE_CAPTURE_DIR']);p=out/'parameters.yaml'
d=yaml.safe_load(p.read_text());d['roscon_planner']['ros__parameters'].update(mdn_device='cuda',learned_model=str(Path(get_package_share_directory('roscon_kinematics'))/'models/seed_mdn.json'))
p.write_text(yaml.safe_dump(d))
