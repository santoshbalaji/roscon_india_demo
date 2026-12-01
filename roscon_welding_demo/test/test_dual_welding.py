"""Validate both cells, reject unsafe cells, and observe synchronized playback."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from dual_welding_cell import build_cell


def main():
    executable = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node('dual_welding_test')
    received = {}
    subscriptions = [node.create_subscription(JointState, 'joint_states',
        lambda message: received.update(joints=message), 10)]
    for arm in (1, 2):
        subscriptions.append(node.create_subscription(Bool, f'welding/robot_{arm}/active',
            lambda message, arm=arm: received.update({arm: message.data}), 10))
    try:
        with tempfile.TemporaryDirectory() as directory:
            for case in ('simple', 'complex'):
                folder = build_cell(get_package_share_directory('roscon_description'),
                    get_package_share_directory('roscon_welding_demo'), case, Path(directory) / case)
                command = [executable, '--ros-args', '-p', 'cell_directory:=' + str(folder)]
                result = subprocess.run(command, capture_output=True, text=True, timeout=30)
                assert result.returncode == 0, result.stdout + result.stderr
                print(result.stdout, flush=True)
                received.clear()
                with (folder / 'playback.log').open('w') as log:
                    process = subprocess.Popen(command + ['-p', 'play:=true'], stdout=log,
                                               stderr=subprocess.STDOUT, start_new_session=True)
                    try:
                        deadline = time.monotonic() + 45
                        initial = None
                        moved = simultaneous_arc = finished = False
                        while time.monotonic() < deadline:
                            assert process.poll() is None, (folder / 'playback.log').read_text()
                            rclpy.spin_once(node, timeout_sec=.05)
                            if 'joints' not in received:
                                continue
                            state = received['joints']
                            assert len(state.name) == len(state.position) == 12
                            q = list(state.position)
                            if initial is None:
                                initial = q
                            assert q[:6] == q[6:], 'Arms lost synchronization'
                            moved |= q[:6] != initial[:6] and q[6:] != initial[6:]
                            simultaneous_arc |= received.get(1, False) and received.get(2, False)
                            if moved and simultaneous_arc and max(abs(a-b) for a,b in zip(q, initial)) < 1e-6:
                                if not received.get(1, True) and not received.get(2, True):
                                    finished = True
                                    break
                        assert moved and simultaneous_arc and finished, received
                    finally:
                        os.killpg(process.pid, signal.SIGINT)
                        process.wait(timeout=10)
                # A misplaced fixture at the starting TCP must block playback.
                scene_path = folder / 'environment.yaml'
                scene = yaml.safe_load(scene_path.read_text())
                scene['objects'].append(dict(name='blocked_torch', type='box',
                    size=[.2, .2, .2], position=[.88, .25, 1.]))
                scene_path.write_text(yaml.safe_dump(scene))
                result = subprocess.run(command, capture_output=True, text=True, timeout=30)
                assert result.returncode != 0 and 'blocked_torch' in result.stderr, result.stderr
                # Put robot 2 on robot 1; all cross-arm pairs must remain enabled.
                build_cell(get_package_share_directory('roscon_description'),
                    get_package_share_directory('roscon_welding_demo'), case, folder)
                tree = ET.parse(folder / 'cell.urdf')
                tree.getroot().find("joint[@name='robot_2_mount']/origin").set('xyz', '0 0 0')
                tree.getroot().find("joint[@name='robot_2_mount']/origin").set('rpy', '0 0 0')
                tree.write(folder / 'cell.urdf')
                result = subprocess.run(command, capture_output=True, text=True, timeout=30)
                assert result.returncode != 0, 'Overlapping arms were accepted'
                assert 'robot_1_' in result.stderr and 'robot_2_' in result.stderr, result.stderr
                print(f'PASS: {case} simultaneous motion/arcs, return home, fixture and inter-arm rejection', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
