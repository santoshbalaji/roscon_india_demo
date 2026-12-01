"""Produce the methodology diagram and captioned 22.5-second edit from RViz captures."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import subprocess, json, os
ROOT=Path(__file__).resolve().parents[2];TMP=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/planner-avoidance'));OUT=ROOT/'docs/videos';IMG=ROOT/'docs/images'
if not (TMP/'recording.json').exists():raise SystemExit('Waiting for recordings.')
results=json.loads((TMP/'recording.json').read_text());rows=results['trials']
if len(rows)!=6 or not (TMP/'direct_checks.json').exists():raise SystemExit('Waiting for six completed recordings.')
DEVICE=results['collision_device']; GPU=DEVICE=='cuda'
BG='#0c1423';CARD='#162338';WHITE='#edf4fc';MUTED='#aebed2';TEAL='#4ce1cf';PURPLE='#ba9aff';RED='#ff647c'
def font(n,bold=False):return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf',n)
def txt(d,xy,s,n=26,c=WHITE,b=False):d.text(xy,s,font=font(n,b),fill=c)
def card(d,box,title,lines,accent=TEAL):
 d.rounded_rectangle(box,18,fill=CARD,outline='#30445e',width=2);x,y=box[:2];d.rounded_rectangle((x,y,x+6,box[3]),3,fill=accent);size=29
 while d.textbbox((0,0),title,font=font(size,True))[2]>box[2]-x-44:size-=1
 txt(d,(x+24,y+21),title,size,accent,True)
 for i,s in enumerate(lines):txt(d,(x+24,y+68+i*34),s,23)
def arrow(d,points,color=TEAL,width=4):
 d.line(points,fill=color,width=width);x,y=points[-1];x0,y0=points[-2]
 if x>x0:d.polygon([(x,y),(x-13,y-7),(x-13,y+7)],fill=color)
 elif x<x0:d.polygon([(x,y),(x+13,y-7),(x+13,y+7)],fill=color)
 elif y>y0:d.polygon([(x,y),(x-7,y-13),(x+7,y-13)],fill=color)
 elif y<y0:d.polygon([(x,y),(x-7,y+13),(x+7,y+13)],fill=color)
im=Image.new('RGB',(1920,1080),BG);d=ImageDraw.Draw(im)
txt(d,(62,40),'SINGLE-ARM MOTION PLANNING',48,WHITE,True)
txt(d,(64,107),'Point-to-point: sampling + optional refinement, connected to one shared collision framework',25,MUTED)
card(d,(60,190,440,365),'01  Inputs + start checks',['Target pose + current joints','URDF, joint limits, Jacobian','Reject invalid start states'])
card(d,(500,190,880,365),'02  IPOPT goal IK',['Multi-seed full-pose solve','Filter invalid IK candidates','Order by joint distance'])
card(d,(940,190,1320,365),'03  OMPL global search',['RRTConnect / RRTstar / PRM','Validate states and edges','Simplify + interpolate'])
card(d,(1380,190,1860,365),'04  Optional hybrid stage',['CHOMP-style covariant refinement','Smoothness + clearance objective','Accept only valid lower-cost updates'],PURPLE)
for x in [440,880,1320]:arrow(d,[(x,275),(x+60,275)])
card(d,(1380,440,1860,610),'05  Final validation + preview',['Check all edges + goal pose','Revalidate on backend changes','Publish trajectory → RViz playback'])
arrow(d,[(1620,365),(1620,440)])
txt(d,(1380,641),'OFF: use validated OMPL path',23,MUTED)
txt(d,(1380,677),'ON: refine; retain OMPL if rejected',23,PURPLE)
# All stages query a common checker; feedback bus is drawn explicitly.
d.rounded_rectangle((60,480,1320,910),22,fill='#101e30',outline='#3d6475',width=3)
txt(d,(88,502),'SHARED COLLISION API  /  SceneChecker',32,TEAL,True)
txt(d,(88,552),'URDF transforms + static scene + adjacent-link / configured pair exclusions',23,MUTED)
for x in [250,690,1130]:arrow(d,[(x,365),(x,480)])
# Refinement consumes clearance and validity from shared API.
arrow(d,[(1440,365),(1440,408),(1250,408),(1250,480)],PURPLE)
arrow(d,[(1380,525),(1320,525)])
card(d,(88,610,462,799),'FCL',['Self: collision geometry','World: meshes / shapes','CPU checks + clearance'])
card(d,(502,610,876,799),'SPHERES',['Self: sphere pairs','World: sphere covers','CUDA validity checks' if GPU else 'CPU validity checks'])
card(d,(916,610,1292,799),'SDF',['Self: sphere pairs','World: sphere-to-field','CUDA validity checks' if GPU else 'CPU validity checks'])
txt(d,(90,838),'check(q, backend) → validity     |     clearance(q, backend) → cost (always CPU)',24,TEAL)
card(d,(1380,747,1860,925),'Acceptance safeguards',['Joint bounds + singularity margin','Collision checks at sampled states','Invalid candidates are rejected'],RED)
txt(d,(64,958),'THIS RECORDING',20,TEAL,True)
txt(d,(64,995),'ABB IRB 1300 • RRTConnect ± CHOMP • FCL → spheres → SDF • '+('FCL CPU / spheres + SDF GPU' if GPU else 'all checks CPU'),25)
txt(d,(64,1038),'Discrete validation (0.03 rad max joint step). Visualization timing only; no continuous-collision or hardware guarantee.',19,MUTED)
IMG.mkdir(parents=True,exist_ok=True);im.save(IMG/'single_arm_avoidance_methodology.png')
if not (TMP/'recording.json').exists():raise SystemExit('Waiting for recordings.')
results=json.loads((TMP/'recording.json').read_text());rows=results['trials']
if len(rows)!=6 or not (TMP/'direct_checks.json').exists():raise SystemExit('Waiting for six completed recordings.')
clips=[]
for row in [dict(name='blocked_direct')]+rows:
 name=row['name'];motion='optimizer' in row;duration=3.5 if motion else 1.5
 overlay=Image.new('RGBA',(1280,720),(0,0,0,0));d=ImageDraw.Draw(overlay)
 d.rectangle((0,0,1280,132),fill=BG);d.rectangle((0,608,1280,720),fill=BG)
 txt(d,(30,16),'SINGLE ARM  /  OBSTACLE AVOIDANCE',20,MUTED,True)
 if motion:
  hybrid=row['optimizer']=='chomp';accent=PURPLE if hybrid else TEAL
  txt(d,(30,48),'WITH CHOMP OPTIMIZER' if hybrid else 'WITHOUT HYBRID OPTIMIZER',31,accent,True)
  txt(d,(30,91),'RRTConnect + CHOMP-style covariant refinement' if hybrid else 'RRTConnect • sampling planner only',20)
  d.rounded_rectangle((26,170,355,435),14,fill=BG,outline='#30445e',width=2)
  txt(d,(46,190),'PLANNING WALL TIME',18,MUTED,True)
  txt(d,(46,223),f"{row['planning_seconds']:.3f} s",41,accent,True)
  txt(d,(46,285),'Direct route: BLOCKED',20,RED,True)
  txt(d,(46,321),'Planned detour: VALID',20,TEAL,True)
  txt(d,(46,357),f"{row['full_checked_states']} validation samples",18)
  txt(d,(46,397),f"Recorded attempt {row['attempt']}",16,MUTED)
  txt(d,(30,625),'GREEN: planned tool path  •  all arm links checked against the pillar',22,TEAL,True)
  txt(d,(30,666),'Same start + target • planning wait removed • playback time compressed',18,MUTED)
 else:
  accent=RED
  txt(d,(30,48),'DIRECT MOTION HITS THE PILLAR',31,RED,True)
  txt(d,(30,91),'Valid endpoints • blocked joint-space interpolation • detour required',20)
  txt(d,(30,625),'RED GHOST: colliding midpoint of the direct motion • never executed',22,RED,True)
  txt(d,(30,666),'Direct interpolation rejected by FCL, spheres, and SDF',18,MUTED)
 for j,(b,label) in enumerate([('fcl','FCL'),('spheres','SPHERES'),('sdf','SDF')]):
  x=840+j*140;active=not motion or row['backend']==b
  d.rounded_rectangle((x,27,x+128,72),10,fill=accent if active else CARD)
  txt(d,(x+13,38),label,20,BG if active else MUTED,True)
 txt(d,(842,88),('COLLISION CHECKS  /  GPU (CUDA)' if GPU and motion and row['backend']!='fcl' else 'COLLISION CHECKS  /  CPU' if motion else 'FCL: CPU  /  SPHERES + SDF: '+('GPU' if GPU else 'CPU')),16,MUTED)
 txt(d,(842,112),'IK + OMPL + CHOMP clearance: CPU',13,MUTED)
 overlay.save(TMP/(name+'_overlay.png'))
 raw=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','csv=p=0',str(TMP/(name+'.mp4'))]))
 dest=TMP/(name+'_edit.mp4');clips.append(dest)
 # Preserve the entire RViz viewport, clear of the title and caption bands.
 subprocess.run(['ffmpeg','-y','-loglevel','error','-i',str(TMP/(name+'.mp4')),'-i',str(TMP/(name+'_overlay.png')),'-filter_complex',f'[0:v]crop=1248:628:16:62,scale=948:476,pad=1280:720:266:132:color=0x23262d,setpts={duration/raw}*PTS,fps=30[v];[v][1:v]overlay=0:0,format=yuv420p[out]','-map','[out]','-t',str(duration),'-c:v','libx264','-crf','18','-preset','fast',str(dest)],check=True)
(TMP/'concat.txt').write_text(''.join("file '"+str(p)+"'\n" for p in clips))
subprocess.run(['ffmpeg','-y','-loglevel','error','-f','concat','-safe','0','-i',str(TMP/'concat.txt'),'-c','copy','-movflags','+faststart',str(OUT/('single_arm_chomp_avoidance_gpu.mp4' if GPU else 'single_arm_chomp_avoidance_cpu.mp4'))],check=True)
results.update(collision_device=DEVICE,ompl_stochastic=True,edited_duration_seconds=22.5,initial_joints=[-.8,0.,0.,0.,0.,0.],target_from_joints=[.8,0.,0.,0.,0.,0.],environment='scripts/recording/avoidance_environment.yaml',direct_checks=json.loads((TMP/'direct_checks.json').read_text()),timing_definition='Client monotonic wall time for each planning service call, including ROS overhead, goal IK, OMPL, CHOMP when enabled, and final validation. Excludes launch, extra post-plan verification, and playback. Separate stochastic OMPL run for every combination. Failed capture attempts, if any, are retained. This is not an isolated optimizer or collision-kernel benchmark.',optimizer='Educational CHOMP-style covariant refinement, not upstream MoveIt CHOMP')
if (TMP/'probe.log').exists():results['exploratory_probe_log']=(TMP/'probe.log').read_text()
(OUT/('single_arm_avoidance_gpu_results.json' if GPU else 'single_arm_avoidance_cpu_results.json')).write_text(json.dumps(results,indent=2))
