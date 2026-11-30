#!/usr/bin/env python3
"""Fit a captured demo into 24 seconds and label accelerated playback."""
import json
from pathlib import Path
import subprocess
import sys


def shorten(path):
    path = Path(path)
    info = json.loads(subprocess.check_output([
        'ffprobe', '-v', 'error', '-show_entries', 'format=duration',
        '-of', 'json', str(path)]))
    duration = float(info['format']['duration'])
    speed = max(1.0, duration / 24.0)
    output = path.with_name(path.stem + '.short.mp4')
    caption = (f'{speed:.2f}x playback  |  Displayed solver timings are measured wall-clock times'
               '  |  7 DOF track  |  FCL / spheres / SDF')
    filters = (f'setpts=(PTS-STARTPTS)/{speed},fps=30,'
               'drawbox=x=0:y=870:w=iw:h=30:color=0x121e31:t=fill,'
               'drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:'
               f'text={caption}:x=28:y=877:fontsize=15:fontcolor=0x9facbf')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(path),
                    '-vf', filters, '-an', '-t', '24.0', '-c:v', 'libx264',
                    '-preset', 'medium', '-crf', '20', '-pix_fmt', 'yuv420p',
                    '-movflags', '+faststart', str(output)], check=True)
    output.replace(path)


if __name__ == '__main__':
    for filename in sys.argv[1:]:
        shorten(filename)
