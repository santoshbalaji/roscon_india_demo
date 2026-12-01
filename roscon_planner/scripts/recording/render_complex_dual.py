"""25-second two-scene edit: identical motion for every backend within each scene."""
from pathlib import Path
import os,json,subprocess,hashlib,shutil
from PIL import Image,ImageDraw,ImageFont
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'docs/videos'
TMP=Path(os.environ.get('SHOWCASE_CAPTURE_DIR','/tmp/dual-complex'))
manifest=json.loads((TMP/'complex_manifest.json').read_text())
BG='#0c1423';WHITE='#edf4fc';MUTED='#aebed2';TEAL='#4ce1cf';CARD='#162338'
def font(n,b=False):return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if b else '')+'.ttf',n)
def txt(d,xy,s,n=22,c=WHITE,b=False):d.text(xy,s,font=font(n,b),fill=c)
clips=[];evidence=[]
for scene_index,scene in enumerate(manifest,1):
 folder=Path(scene['capture_dir']);source=folder/'combined_motion.mp4';data=json.loads((folder/'shared_validation.json').read_text());capture=json.loads((folder/'combined_results.json').read_text())
 assert len(data['scene']['objects'])==scene['obstacles']
 planning_all_attempts=sum(a['planning_seconds'] for a in capture['attempts'])
 failed_attempts=sum(not a['success'] for a in capture['attempts'])
 raw=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','csv=p=0',str(source)]))
 for backend_index,row in enumerate(data['trials'],1):
  assert row['valid'] and row['trajectory_sha256']==data['trajectory_sha256'] and row['scene_sha256']==data['scene_sha256']
  layer=Image.new('RGBA',(1280,720),(0,0,0,0));d=ImageDraw.Draw(layer);d.rectangle((0,0,1280,132),fill=BG)
  txt(d,(26,14),f'COMPLEX DUAL ARM / SCENE {scene_index} OF 2',19,MUTED,True)
  txt(d,(26,49),scene['title'],28,WHITE,True)
  txt(d,(26,94),f"{scene['obstacles']} obstacles + inter-arm avoidance • same path for every backend",18,TEAL)
  for j,(b,label) in enumerate([('fcl','FCL CPU'),('sdf','SDF GPU'),('spheres','SPHERES GPU')]):
   x=797+j*155;active=row['backend']==b;d.rounded_rectangle((x,23,x+146,68),9,fill=TEAL if active else CARD);txt(d,(x+9,36),label,17,BG if active else MUTED,True)
  txt(d,(805,88),'Shared plan: spheres GPU + CHOMP',16,MUTED)
  total=planning_all_attempts+row['median_validation_seconds']
  row['total_processing_seconds']=total
  row['shared_planning_all_attempts_seconds']=planning_all_attempts
  row['successful_attempt_plus_validation_seconds']=data['source_planning_seconds']+row['median_validation_seconds']
  d.rounded_rectangle((20,170,350,550),14,fill=BG,outline='#30445e',width=2)
  txt(d,(38,191),'TOTAL PROCESSING TIME',17,MUTED,True)
  txt(d,(38,226),f"{total:.3f} s",38,TEAL,True)
  txt(d,(38,283),'Shared plan + backend check',17,WHITE,True)
  txt(d,(38,320),f"Planning: {planning_all_attempts:.3f} s",20)
  txt(d,(38,353),f"Includes {failed_attempts} failed attempts",17,MUTED)
  txt(d,(38,390),f"Validation: {row['median_validation_seconds']*1000:.1f} ms",20)
  txt(d,(38,422),'Median of 5 warm checks',16,MUTED)
  txt(d,(38,458),f"{row['checked_states']} states • collision-free",18,TEAL,True)
  txt(d,(38,493),'Same path + obstacles per scene',16,MUTED)
  txt(d,(38,523),'Replay time-compressed',15,MUTED)
  op=folder/(row['backend']+'_complex_overlay.png');layer.save(op);clip=folder/(row['backend']+'_complex_edit.mp4');clips.append(clip)
  subprocess.run(['ffmpeg','-y','-v','error','-i',str(source),'-i',str(op),'-filter_complex',f'[0:v]crop=1248:628:16:62,scale=948:476,pad=1280:720:266:188:color=0x23262d,setpts={(25/6)/raw}*PTS,fps=30[v];[v][1:v]overlay=0:0,format=yuv420p[out]','-map','[out]','-frames:v','125','-c:v','libx264','-crf','18','-preset','fast',str(clip)],check=True)
  row['video_frame_interval']=[(scene_index-1)*375+(backend_index-1)*125,(scene_index-1)*375+backend_index*125-1]
 data.update(name=scene['name'],title=scene['title'],obstacle_count=scene['obstacles'],source_motion_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),planning_attempts=capture['attempts'],direct_hazards=capture['direct_hazards'],direct_hazards_for_returned_goal=capture['direct_hazards_for_returned_goal'])
 evidence.append(data)
(TMP/'complex_concat.txt').write_text(''.join("file '"+str(p)+"'\n" for p in clips))
video=TMP/'dual_robot_complex_comparison.mp4'
subprocess.run(['ffmpeg','-y','-v','error','-f','concat','-safe','0','-i',str(TMP/'complex_concat.txt'),'-c','copy','-movflags','+faststart',str(video)],check=True)
info=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration:stream=width,height,nb_frames','-of','json',str(video)]))
assert float(info['format']['duration'])==25 and int(info['streams'][0]['nb_frames'])==750
subprocess.run(['ffmpeg','-v','error','-i',str(video),'-f','null','-'],check=True)
dest=OUT/'dual_robot_chomp_avoidance_gpu.new.mp4';shutil.copy2(video,dest);dest.replace(OUT/'dual_robot_chomp_avoidance_gpu.mp4')
(OUT/'dual_robot_complex_results.json').write_text(json.dumps(dict(duration_seconds=25,identical_trajectory_per_scene=True,frames_per_backend_per_scene=125,total_processing_definition='Computed sum of all recorded source planning service-call times (including failed attempts, using spheres GPU with RRTConnect + CHOMP) and the median of five warmed validation service calls for the indicated backend. Shared planning cost is reused for comparison, not independently measured planning under each backend. Excludes setup, recording, playback, unmeasured gaps and extra verification calls.',closing_flowchart_included=False,bottom_caption_bar_included=False,scenes=evidence),indent=2))
print('Replaced video: two complex scenes, three backends each, 25 seconds / 750 frames',flush=True)
