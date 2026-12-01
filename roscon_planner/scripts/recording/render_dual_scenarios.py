"""Render three real ROS/RViz scenarios into a verified 25-second replacement."""
from pathlib import Path
import os,json,subprocess,yaml
from PIL import Image,ImageDraw,ImageFont
ROOT=Path(__file__).resolve().parents[2]
TMP=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-scenarios'))
OUT=ROOT/'docs/videos';OUT.mkdir(parents=True,exist_ok=True)
BG='#0c1423';WHITE='#edf4fc';MUTED='#aebed2';TEAL='#4ce1cf';RED='#ff647c';CARD='#162338'
def font(n,bold=False):return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf',n)
def text(d,xy,s,n=24,color=WHITE,bold=False):d.text(xy,s,font=font(n,bold),fill=color)
def encode(stem,duration,overlay):
 op=TMP/(stem+'_overlay.png');overlay.save(op)
 raw=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','csv=p=0',str(TMP/(stem+'.mp4'))]))
 target=TMP/(stem+'_edit.mp4')
 subprocess.run(['ffmpeg','-y','-v','error','-i',str(TMP/(stem+'.mp4')),'-i',str(op),'-filter_complex',f'[0:v]crop=1248:628:16:62,scale=948:476,pad=1280:720:266:188:color=0x23262d,setpts={duration/raw}*PTS,fps=30[v];[v][1:v]overlay=0:0,format=yuv420p[out]','-map','[out]','-frames:v',str(round(duration*30)),'-c:v','libx264','-crf','18','-preset','fast',str(target)],check=True)
 return target
clips=[];rows=[]
for index,c in enumerate(yaml.safe_load((TMP/'scenarios.yaml').read_text()),1):
 r=json.loads((TMP/(c['name']+'_results.json')).read_text());assert r['full_path_valid'];rows.append(r)
 for hazard in c['hazards']+[None]:
  moving=hazard is None;accent=TEAL if moving else RED
  overlay=Image.new('RGBA',(1280,720),(0,0,0,0));d=ImageDraw.Draw(overlay);d.rectangle((0,0,1280,132),fill=BG)
  text(d,(26,14),f'DUAL ARM / SCENARIO {index} OF 3',19,MUTED,True)
  text(d,(26,49),c['title'],29,WHITE,True)
  text(d,(26,94),'RRTConnect + CHOMP • validated detour' if moving else 'Direct path blocked • red ghosts are rejected configurations',20,accent)
  for j,(b,label) in enumerate([('fcl','FCL CPU'),('sdf','SDF GPU'),('spheres','SPHERES GPU')]):
   x=797+j*155;active=c['backend']==b
   d.rounded_rectangle((x,23,x+146,68),9,fill=TEAL if active else CARD)
   text(d,(x+9,36),label,17,BG if active else MUTED,True)
  text(d,(805,88),'IK / search / CHOMP clearance: CPU',16,MUTED)
  d.rounded_rectangle((20,170,340,470 if moving else 400),14,fill=BG,outline='#30445e',width=2)
  if moving:
   text(d,(38,191),'PLANNING WALL TIME',18,MUTED,True)
   text(d,(38,223),f"{r['planning_seconds']:.3f} s",41,TEAL,True)
   text(d,(38,287),'Collision-free path',23,TEAL,True)
   text(d,(38,328),f"{r['full_checked_states']} checked states",20)
   text(d,(38,365),'FCL cross-check passed',19)
   text(d,(38,401),f"Attempt {r['selected_attempt']} • {r['runtime']['ompl_search_budget_seconds']:g} s search budget",16,MUTED)
   text(d,(38,436),'Playback time-compressed',17,MUTED)
   stem=c['name']+'_motion';duration=c['motion_seconds']
  else:
   text(d,(38,192),'DIRECT MOTION',20,MUTED,True)
   text(d,(38,230),'COLLISION',31,RED,True)
   text(d,(38,290),'Robot–pillar' if hazard=='robot_environment' else 'Robot–robot',23,RED,True)
   text(d,(38,339),'Ghost pose never executed',18,MUTED)
   stem=c['name']+'_'+hazard;duration=c['ghost_seconds']
  clips.append(encode(stem,duration,overlay))
(TMP/'scenarios_concat.txt').write_text(''.join("file '"+str(p)+"'\n" for p in clips))
finished=TMP/'dual_robot_scenarios_final.mp4'
subprocess.run(['ffmpeg','-y','-v','error','-f','concat','-safe','0','-i',str(TMP/'scenarios_concat.txt'),'-c','copy','-movflags','+faststart',str(finished)],check=True)
info=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration:stream=width,height,nb_frames','-of','json',str(finished)]))
assert float(info['format']['duration'])==25. and int(info['streams'][0]['nb_frames'])==750,info
subprocess.run(['ffmpeg','-v','error','-i',str(finished),'-f','null','-'],check=True)
# Replace only after the complete new file has passed duration and decode checks.
import shutil
replacement=OUT/'dual_robot_chomp_avoidance_gpu.new.mp4';shutil.copyfile(finished,replacement);replacement.replace(OUT/'dual_robot_chomp_avoidance_gpu.mp4')
(OUT/'dual_robot_scenarios_gpu_results.json').write_text(json.dumps(dict(duration_seconds=25,frames=750,closing_flowchart_included=False,bottom_caption_bar_included=False,method='RRTConnect + CHOMP-style covariant refinement',timing_definition='Client wall time of the displayed successful planning service call; includes paired goal IK, OMPL, CHOMP, production validation and ROS overhead. Excludes independent selected-backend/FCL checks and playback. Selected successful examples, not a benchmark.',scenarios=rows),indent=2))
print('Replaced dual_robot_chomp_avoidance_gpu.mp4: 25 seconds, 750 frames',flush=True)
