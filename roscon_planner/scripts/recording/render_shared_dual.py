"""Compare collision validation while replaying byte-identical source motion."""
from pathlib import Path
import json,os,subprocess,shutil,hashlib
from PIL import Image,ImageDraw,ImageFont
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'docs/videos'
TMP=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-shared-path'))
SOURCE=Path(os.environ.get('SHARED_MOTION_VIDEO','/tmp/dual-scenarios-v2/combined_motion.mp4'))
data=json.loads((TMP/'shared_validation.json').read_text())
BG='#0c1423';WHITE='#edf4fc';MUTED='#aebed2';TEAL='#4ce1cf';CARD='#162338'
def font(n,b=False):return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if b else '')+'.ttf',n)
def txt(d,xy,s,n=22,c=WHITE,b=False):d.text(xy,s,font=font(n,b),fill=c)
raw=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','csv=p=0',str(SOURCE)]))
clips=[]
for index,row in enumerate(data['trials'],1):
 assert row['valid'] and row['trajectory_sha256']==data['trajectory_sha256'] and row['scene_sha256']==data['scene_sha256']
 layer=Image.new('RGBA',(1280,720),(0,0,0,0));d=ImageDraw.Draw(layer);d.rectangle((0,0,1280,132),fill=BG)
 txt(d,(26,14),f'DUAL ARM / COMPARISON {index} OF 3',19,MUTED,True)
 txt(d,(26,49),'SAME PATH / SAME OBSTACLES',29,WHITE,True)
 txt(d,(26,94),'Shared RRTConnect + CHOMP trajectory',20,TEAL)
 for j,(b,label) in enumerate([('fcl','FCL CPU'),('sdf','SDF GPU'),('spheres','SPHERES GPU')]):
  x=797+j*155;active=row['backend']==b;d.rounded_rectangle((x,23,x+146,68),9,fill=TEAL if active else CARD);txt(d,(x+9,36),label,17,BG if active else MUTED,True)
 txt(d,(805,88),'Collision validation • identical input',16,MUTED)
 d.rounded_rectangle((20,170,340,490),14,fill=BG,outline='#30445e',width=2)
 txt(d,(38,191),'VALIDATION WALL TIME',17,MUTED,True)
 txt(d,(38,226),f"{row['median_validation_seconds']*1000:.1f} ms",39,TEAL,True)
 txt(d,(38,286),'Collision-free path',23,TEAL,True)
 txt(d,(38,327),f"{row['checked_states']} checked states",20)
 txt(d,(38,363),'Median of 5 warm checks',18,MUTED)
 txt(d,(38,400),'Same joints + timestamps',18)
 txt(d,(38,436),'Replay time-compressed',18,MUTED)
 txt(d,(38,464),'Validation time, not planning time',14,MUTED)
 op=TMP/(row['backend']+'_shared_overlay.png');layer.save(op);clip=TMP/(row['backend']+'_shared_edit.mp4');clips.append(clip)
 subprocess.run(['ffmpeg','-y','-v','error','-i',str(SOURCE),'-i',str(op),'-filter_complex',f'[0:v]crop=1248:628:16:62,scale=948:476,pad=1280:720:266:188:color=0x23262d,setpts={(25/3)/raw}*PTS,fps=30[v];[v][1:v]overlay=0:0,format=yuv420p[out]','-map','[out]','-frames:v','250','-c:v','libx264','-crf','18','-preset','fast',str(clip)],check=True)
(TMP/'shared_concat.txt').write_text(''.join("file '"+str(p)+"'\n" for p in clips))
video=TMP/'dual_robot_same_path.mp4'
subprocess.run(['ffmpeg','-y','-v','error','-f','concat','-safe','0','-i',str(TMP/'shared_concat.txt'),'-c','copy','-movflags','+faststart',str(video)],check=True)
info=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration:stream=width,height,nb_frames','-of','json',str(video)]))
assert float(info['format']['duration'])==25 and int(info['streams'][0]['nb_frames'])==750
subprocess.run(['ffmpeg','-v','error','-i',str(video),'-f','null','-'],check=True)
dest=OUT/'dual_robot_chomp_avoidance_gpu.new.mp4';shutil.copy2(video,dest);dest.replace(OUT/'dual_robot_chomp_avoidance_gpu.mp4')
data.update(duration_seconds=25,identical_trajectory_replay=True,source_motion_sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),frames_per_backend=250,closing_flowchart_included=False,bottom_caption_bar_included=False)
(OUT/'dual_robot_shared_path_results.json').write_text(json.dumps(data,indent=2))
print('Replaced video: identical trajectory and scene, 25 seconds, 750 frames')
