"""Create 15 s showcase and 20 s annotated edits from the recorded, validated cycle."""
import json
from pathlib import Path
import subprocess
import sys

source = Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/welding-recording')
out = Path(__file__).resolve().parents[2] / 'docs/videos'
out.mkdir(parents=True, exist_ok=True)
events = json.loads((source / 'events.json').read_text())
font = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'

def interval(name):
    index = next(i for i, e in enumerate(events) if e['status'] == name)
    return events[index]['time'] + .15, events[index+1]['time'] - .1

def render(name, shots, annotated):
    clips = []
    for index, (phase, duration, caption) in enumerate(shots):
        begin, end = interval(phase)
        # Keep a 16:9 view and remove menus/status bars from the actual RViz capture.
        filters = [f'trim=start={begin}:end={end}',
                   f'setpts=(PTS-STARTPTS)*{duration/(end-begin)}',
                   'crop=1368:770:16:62', 'scale=1280:720', 'fps=30',
                   'tpad=stop_mode=clone:stop_duration=1', f'trim=duration={duration}']
        if annotated:
            filters += ['scale=1080:608', 'pad=1280:720:100:0:color=0x23262d', 'drawbox=x=0:y=0:w=iw:h=84:color=0x102030@0.92:t=fill',
                        'drawbox=x=0:y=594:w=iw:h=126:color=0x102030@0.94:t=fill']
            labels = [
                (24, 16, 29, 'DUAL-ARM WELDING  |  LEARNED IK + GPU COLLISION'),
                (24, 53, 20, caption),
                (24, 607, 23, 'Goal IK: trained MDN (GPU) + DLS correction (CPU)'),
                (24, 640, 21, 'SDF collision checks: GPU  |  Final FCL validation: CPU'),
                (24, 677, 18, 'Accelerated playback  |  Torch geometry excluded from collision checks')]
            for j, (x, y, size, text) in enumerate(labels):
                textfile = source / f'label-{index}-{j}.txt'
                textfile.write_text(text)
                filters.append(f'drawtext=fontfile={font}:textfile={textfile}:x={x}:y={y}:fontsize={size}:fontcolor=white')
        clip = source / f'{name}-{index}.mp4'
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(source / 'raw.mp4'),
            '-vf', ','.join(filters), '-an', '-c:v', 'libx264', '-preset', 'medium',
            '-crf', '18', '-pix_fmt', 'yuv420p', str(clip)], check=True)
        clips.append(clip)
    listing = source / (name + '.txt')
    listing.write_text(''.join(f"file '{p}'\n" for p in clips))
    target = out / (name + '.mp4')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0',
        '-i', str(listing), '-c', 'copy', '-movflags', '+faststart', str(target)], check=True)
    print(target, flush=True)

welds = [(f'Round {i} weld / surface', 5, '') for i in (1, 2, 3)]
render('welding_showcase_15s', welds, False)
render('welding_planners_20s', [
    ('Round 1 transfer / point_to_point', 4, 'Transfer planner: OMPL RRTConnect (CPU), coordinated 12-joint motion'),
    ('Round 1 weld / surface', 5, 'Straight joints: surface planner with continuous DLS IK (CPU)'),
    ('Round 2 weld / surface', 5, 'Curved joints: surface planner with continuous DLS IK (CPU)'),
    ('Round 3 weld / surface', 6, 'Corner joints: surface planner with continuous DLS IK (CPU)')], True)

(out / 'welding_planning_report.yaml').write_text((source / 'report.yaml').read_text())
