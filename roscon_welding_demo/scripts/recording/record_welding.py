"""Record one actually planned MDN/DLS + SDF/CUDA cycle in an isolated RViz display."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))
from dual_welding_cell import build_cell

out = Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/welding-recording')
out.mkdir(parents=True, exist_ok=True)
os.environ['ROS_DOMAIN_ID'] = '149'
processes = []
logs = []

def launch(command, name, env=None):
    log = (out / (name + '.log')).open('w')
    logs.append(log)
    process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    processes.append(process)
    return process

try:
    cell = build_cell(get_package_share_directory('roscon_description'), ROOT, out / 'cell')
    settings = yaml.safe_load((ROOT / 'config/dual.rviz').read_text())
    settings['Panels'] = []
    settings['Window Geometry'] = {'Width': 1400, 'Height': 900}
    settings['Visualization Manager']['Views']['Current']['Distance'] = 3.3
    (out / 'recording.rviz').write_text(yaml.safe_dump(settings))
    (out / 'robot.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'robot_description': (cell / 'cell.urdf').read_text()}}}))
    launch(['Xephyr', ':119', '-screen', '1400x900', '-ac', '-noreset', '-nolisten', 'tcp'], 'display')
    time.sleep(2)
    env = dict(os.environ, DISPLAY=':119')
    launch(['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', '--ros-args',
            '--params-file', str(out / 'robot.yaml')], 'robot', env)
    binary = Path(get_package_prefix('roscon_welding_demo')) / 'lib/roscon_welding_demo/dual_welding_demo'
    demo = launch([str(binary), '--ros-args', '-p', 'cell_directory:=' + str(cell),
        '-p', 'play:=true', '-p', 'playback_speed:=4.0', '-p', 'backend:=sdf',
        '-p', 'collision_device:=cuda', '-p', 'ik_method:=mdn_dls',
        '-p', 'report_file:=' + str(out / 'report.yaml')], 'demo', env)
    launch(['rviz2', '-d', str(out / 'recording.rviz')], 'rviz', env)
    rclpy.init()
    node = rclpy.create_node('welding_video_recorder')
    events = []
    state = {'status': ''}
    capture_start = None
    def status(msg):
        if msg.data != state['status']:
            state['status'] = msg.data
            if capture_start is not None:
                events.append({'time': time.monotonic() - capture_start, 'status': msg.data})
    node.create_subscription(String, 'welding/status', status, 10)
    def call(service, timeout=180):
        client = node.create_client(Trigger, service)
        assert client.wait_for_service(timeout_sec=20), service
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        assert future.done() and future.result().success, future.result()
        return future.result()
    call('welding/replan')
    report = yaml.safe_load((out / 'report.yaml').read_text())
    assert report['mdn_device'] == 'cuda' and report['mdn_inference_calls'] >= 8
    assert report['collision_backend'] == 'sdf' and report['collision_device'] == 'cuda'
    assert len(report['phases']) == 13 and all(p['fcl_validated'] for p in report['phases'])
    time.sleep(2)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'x11grab', '-video_size',
        '1400x900', '-i', ':119', '-frames:v', '1', str(out / 'preview.png')], check=True)
    capture_start = time.monotonic()
    recording = launch(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'x11grab', '-framerate', '30',
        '-video_size', '1400x900', '-i', ':119', '-c:v', 'libx264', '-preset', 'ultrafast',
        '-crf', '16', '-pix_fmt', 'yuv420p', str(out / 'raw.mp4')], 'capture', env)
    time.sleep(1)
    call('welding/play')
    deadline = time.monotonic() + 180
    while time.monotonic() < deadline:
        assert demo.poll() is None, 'Demo exited'
        rclpy.spin_once(node, timeout_sec=.02)
        if state['status'] == 'Complete: six welds':
            break
    else:
        raise RuntimeError('Playback did not complete')
    time.sleep(.5)
    os.killpg(recording.pid, signal.SIGINT)
    recording.wait(timeout=15)
    (out / 'events.json').write_text(json.dumps(events, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    print(out, flush=True)
finally:
    for process in reversed(processes):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
    for log in logs:
        log.close()
