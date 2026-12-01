"""Render an evidence-backed 21-second dual surface-planning demonstration."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import subprocess, json, os
ROOT=Path(__file__).resolve().parents[2]
TMP=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-surface-gpu'))
OUT=ROOT/'docs/videos'; IMG=ROOT/'docs/images'
results=json.loads((TMP/'surface_recording.json').read_text())
assert len(results['trials'])==2 and len(results['rejections'])==2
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
txt(d,(60,35),'DUAL-ARM SURFACE PLANNER',48,WHITE,True)
txt(d,(62,105),'Paired Cartesian tracking • synchronized 12-joint motion • collision-aware acceptance',26,MUTED)
card(d,(60,180,470,370),'1  Paired waypoints',['Two pose sequences + current q','Designer supplies surface route','Previous accepted q seeds IK'])
card(d,(530,180,940,370),'2  Cartesian sampling',['Shared progress for both arms','Linear XYZ + quaternion SLERP','Solve both arms at each sample'])
card(d,(1000,180,1410,370),'3  IK method',['IPOPT: CPU constrained solve','OR DLS continuation: CPU','MDN seeds: CUDA, if needed'])
card(d,(1470,180,1860,370),'4  Paired acceptance',['Limits + singularities','Joint jump + pose tolerance','Sampled whole-cell edges'])
for x in [470,940,1410]:arrow(d,[(x,270),(x+60,270)])
card(d,(60,460,670,690),'Failure: subdivide the same segment',['Retry with smaller Cartesian steps','Bounded recursion and IK call budget','Still blocked? Return failure + empty trajectory'],RED)
arrow(d,[(1665,370),(1665,410),(365,410),(365,460)],RED)
arrow(d,[(670,545),(735,545),(735,370)],RED)
card(d,(780,470,1330,690),'Shared collision API / SceneChecker',['Full-cell URDF + environment + exclusions','Self + inter-arm + robot–environment','FCL: CPU geometry','Spheres / SDF: CUDA validity'],TEAL)
arrow(d,[(1570,370),(1570,440),(1055,440),(1055,470)])
card(d,(1440,500,1860,690),'5  Accepted path',['Quintic C2 time parameterization','Stops at accepted IK samples','Both arms share one clock'])
arrow(d,[(1795,370),(1795,500)])
card(d,(60,780,670,965),'Explicit waypoint revision',['User changes the blocked Cartesian route','Resubmit paired waypoints, then solve again','This is external recovery, not an auto-detour'],RED)
arrow(d,[(365,690),(365,780)],RED)
arrow(d,[(60,865),(28,865),(28,270),(60,270)],RED)
card(d,(780,780,1330,965),'GPU SDF connectivity in this demo',['Self / inter-arm: sphere pairs on CUDA','Environment: spheres queried against SDF','Final sampled validation: 0.01 rad joint step'])
arrow(d,[(1055,690),(1055,780)])
card(d,(1440,780,1860,965),'6  Validate and preview',['Recheck the timed trajectory','Publish one 12-joint trajectory','RViz synchronized playback'])
arrow(d,[(1650,690),(1650,780)])
arrow(d,[(1440,870),(1330,870)])
txt(d,(62,1010),'Recording: IPOPT and MDN+DLS • DLS continuation succeeds without MDN proposals • No OMPL or CHOMP in this pipeline',23,MUTED)
IMG.mkdir(parents=True,exist_ok=True);OUT.mkdir(parents=True,exist_ok=True)
im.save(IMG/'dual_robot_surface_architecture.png')
clips=[]
for row in [dict(name='robot_environment'),dict(name='robot_robot')]+results['trials']:
 name=row['name']; motion='method' in row; duration=7.5 if motion else 3
 overlay=Image.new('RGBA',(1280,720),(0,0,0,0));d=ImageDraw.Draw(overlay)
 d.rectangle((0,0,1280,132),fill=BG)
 txt(d,(30,15),'DUAL ARM / SURFACE PLANNING',20,MUTED,True)
 accent=TEAL if motion else RED
 title=('REVISED WAYPOINTS / '+('IPOPT' if name=='ipopt' else 'MDN + DLS')) if motion else ('REJECTED / ROBOT–ENVIRONMENT' if name=='robot_environment' else 'REJECTED / ROBOT–ROBOT')
 txt(d,(30,50),title,30,accent,True)
 txt(d,(30,94),'Paired Cartesian tracking • synchronized 12-joint motion',20)
 d.rounded_rectangle((1000,24,1248,70),10,fill=TEAL)
 txt(d,(1018,36),'SDF / GPU (CUDA)',21,BG,True)
 txt(d,(1000,88),'IK correction: CPU',18,MUTED)
 if motion:
  d.rounded_rectangle((20,166,340,480),14,fill=BG,outline='#30445e',width=2)
  txt(d,(38,187),'TOTAL PLANNING TIME',18,MUTED,True)
  txt(d,(38,220),f"{row['planning_seconds']:.3f} s",42,TEAL,True)
  txt(d,(38,286),'Collision-free path',24,TEAL,True)
  txt(d,(38,330),'12 paired waypoints',21)
  txt(d,(38,367),f"{row['ik_calls']} IK calls",21)
  txt(d,(38,404),f"{row['full_checked_states']} checked states",21)
  txt(d,(38,449),'Robot–robot + robot–env',18,MUTED)
 overlay.save(TMP/(name+'_overlay.png'))
 raw=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','csv=p=0',str(TMP/(name+'.mp4'))]))
 dest=TMP/(name+'_edit.mp4');clips.append(dest)
 subprocess.run(['ffmpeg','-y','-loglevel','error','-i',str(TMP/(name+'.mp4')),'-i',str(TMP/(name+'_overlay.png')),'-filter_complex',f'[0:v]crop=1248:628:16:62,scale=948:476,pad=1280:720:266:188:color=0x23262d,setpts={duration/raw}*PTS,fps=30[v];[v][1:v]overlay=0:0,format=yuv420p[out]','-map','[out]','-t',str(duration),'-c:v','libx264','-crf','18','-preset','fast',str(dest)],check=True)
(TMP/'surface_concat.txt').write_text(''.join("file '"+str(p)+"'\n" for p in clips))
subprocess.run(['ffmpeg','-y','-loglevel','error','-f','concat','-safe','0','-i',str(TMP/'surface_concat.txt'),'-c','copy','-movflags','+faststart',str(OUT/'dual_robot_surface_planning_gpu.mp4')],check=True)
results.update(edited_duration_seconds=21,closing_flowchart_included=False,bottom_caption_bar_included=False,timing_definition='Client monotonic wall time for the surface planning service, including paired IK, collision checks, timing and final validation. Excludes independent post-checks and playback. Separate calls, not an isolated solver or GPU benchmark.',playback_time_compressed=True,automatic_detour=False)
(OUT/'dual_robot_surface_results.json').write_text(json.dumps(results,indent=2))
