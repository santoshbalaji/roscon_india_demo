"""Record two complex scenes; each shares one trajectory across all collision backends."""
from pathlib import Path
import os,subprocess,json,hashlib
scripts=Path(__file__).resolve().parent
out=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-complex'));out.mkdir(parents=True,exist_ok=True)
scenes=[dict(name='twin_pillars',title='TWO-PILLAR CROSSING',file='dual_twin_pillars.yaml',obstacles=2),dict(name='cluttered_cell',title='GANTRY + CENTRAL WORKPIECE',file='dual_cluttered_cell.yaml',obstacles=4)]
for index,scene in enumerate(scenes):
 folder=out/scene['name'];folder.mkdir(exist_ok=True);scene['capture_dir']=str(folder)
 scene_hash=hashlib.sha256((scripts/scene['file']).read_bytes()).hexdigest()
 stamp=folder/'source_scene.sha256'
 reusable=(folder/'shared_validation.json').exists() and (folder/'combined_motion.mp4').exists() and stamp.exists() and stamp.read_text()==scene_hash
 if not reusable:
  env=dict(os.environ,SHOWCASE_CAPTURE_DIR=str(folder),SHARED_DUAL_RECORDING='1',SKIP_RECORDING_RENDER='1',DUAL_RECORDING_ENVIRONMENT=str(scripts/scene['file']),SHOWCASE_ROS_DOMAIN=str(141+index))
  subprocess.run(['/usr/bin/python3',str(scripts/'record_dual_scenarios.py')],env=env,check=True)
  stamp.write_text(scene_hash)
(out/'complex_manifest.json').write_text(json.dumps(scenes,indent=2))
subprocess.run(['/usr/bin/python3',str(scripts/'render_complex_dual.py')],env=dict(os.environ,SHOWCASE_CAPTURE_DIR=str(out)),check=True)
