"""Plan six welds, observe both arms, and reject unsafe whole-cell geometry."""
from pathlib import Path
import os
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from roscon_msgs.srv import SetCollisionBackend
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, String
from visualization_msgs.msg import MarkerArray
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from dual_welding_cell import build_cell


def main():
    executable = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node('dual_welding_test')
    received = {}
    statuses = set()
    node.create_subscription(JointState, 'joint_states',
                             lambda msg: received.update(joints=msg), 10)
    node.create_subscription(String, 'welding/status',
                             lambda msg: statuses.add(msg.data), 10)
    node.create_subscription(MarkerArray, 'welding/markers',
                             lambda msg: received.update(markers=msg), 10)
    for arm in (1, 2):
        node.create_subscription(Bool, f'welding/robot_{arm}/active',
                                 lambda msg, arm=arm: received.update({arm: msg.data}), 10)
    settings_client = node.create_client(SetCollisionBackend, 'planner/set_backend')
    plan_client = node.create_client(Trigger, 'welding/replan')
    play_client = node.create_client(Trigger, 'welding/play')
    pause_client = node.create_client(Trigger, 'welding/pause')
    node.create_subscription(String, 'planner/device',
                             lambda msg: received.update(device=msg.data), 10)
    def call(client, request, timeout=120):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        assert future.done(), 'Service timed out'
        return future.result()
    try:
        with tempfile.TemporaryDirectory() as directory:
            folder = build_cell(get_package_share_directory('roscon_description'),
                get_package_share_directory('roscon_welding_demo'), Path(directory))
            cell = ET.parse(folder / 'cell.urdf').getroot()
            for arm in (1, 2):
                torch = cell.find(f"link[@name='robot_{arm}_torch']")
                assert torch.findall('visual') and not torch.findall('collision')
                assert cell.find(f"joint[@name='robot_{arm}_torch-tcp']") is not None
                assert cell.find(f"link[@name='robot_{arm}_link_5']/collision") is not None
            welds = yaml.safe_load((folder / 'welds.yaml').read_text())
            report = folder / 'report.yaml'
            ik_method = os.environ.get('ROSCON_TEST_IK', 'ipopt')
            command = [executable, '--ros-args', '-p', 'cell_directory:=' + str(folder),
                       '-p', 'ik_method:=' + ik_method]
            if ik_method == 'mdn_dls':
                command += ['-p', 'backend:=sdf', '-p', 'collision_device:=cuda']
            received.clear()
            statuses.clear()
            with (folder / 'playback.log').open('w') as log:
                process = subprocess.Popen(command + ['-p', 'play:=true', '-p', 'playback_speed:=10.0',
                    '-p', 'report_file:=' + str(report)], stdout=log, stderr=subprocess.STDOUT)
                try:
                    started = time.monotonic()
                    deadline = started + 180
                    first_state_time = None
                    home_states_during_planning = set()
                    home = welds['home'] * 2
                    planning = None
                    playback_started = False
                    initial = None
                    moved = [False, False]
                    simultaneous_arc = False
                    while time.monotonic() < deadline:
                        assert process.poll() is None, (folder / 'playback.log').read_text()
                        rclpy.spin_once(node, timeout_sec=.02)
                        if 'joints' not in received:
                            continue
                        state = received['joints']
                        if first_state_time is None:
                            first_state_time = time.monotonic() - started
                            assert first_state_time < 3.0, 'Initial joints must not wait for planning'
                            assert list(state.position) == home
                        if not report.exists():
                            assert list(state.position) == home, 'Robot moved before validation'
                            home_states_during_planning.add((state.header.stamp.sec, state.header.stamp.nanosec))
                        if planning is None and time.monotonic() - started > 3:
                            assert not report.exists(), 'Startup must not plan a cycle'
                            assert 'Planned Round' not in (folder / 'playback.log').read_text()
                            assert not call(play_client, Trigger.Request()).success
                            assert plan_client.wait_for_service(timeout_sec=5)
                            planning = plan_client.call_async(Trigger.Request())
                        if planning is not None and planning.done() and not playback_started:
                            assert planning.result().success, planning.result().message
                            assert list(state.position) == home
                            assert call(play_client, Trigger.Request()).success
                            playback_started = True
                        assert len(state.name) == len(state.position) == 12
                        if initial is None:
                            initial = list(state.position)
                        for arm in range(2):
                            moved[arm] |= any(abs(state.position[i] - initial[i]) > .01
                                             for i in range(arm * 6, arm * 6 + 6))
                        simultaneous_arc |= received.get(1, False) and received.get(2, False)
                        if 'Complete: six welds' in statuses:
                            break
                    assert 'Complete: six welds' in statuses, (folder / 'playback.log').read_text()
                    assert all(moved) and simultaneous_arc
                    assert len(home_states_during_planning) > 20
                    print(f"Initial home state: {first_state_time:.3f}s; {len(home_states_during_planning)} updates during planning", flush=True)
                    seams = [m for m in received['markers'].markers if m.id == 0]
                    assert len(seams) == 2
                    for seam in seams:
                        counts = [2 * (len(r['waypoints']) - 1) for r in welds['rounds']]
                        assert len(seam.points) == sum(counts)
                        curved = seam.points[counts[0]:counts[0] + counts[1]]
                        corner = seam.points[counts[0] + counts[1]:]
                        assert max(p.x for p in curved) - min(p.x for p in curved) > .039
                        assert max(p.x for p in corner) - min(p.x for p in corner) > .069
                        assert all(abs(p.z - welds['rounds'][0]['joint_points'][0][2]) < 1e-8
                                   for p in seam.points), 'Seams must be drawn on the plate joints'
                    for round_number in range(1, 4):
                        assert f'Round {round_number} weld / surface' in statuses
                    result = yaml.safe_load(report.read_text())
                    assert result['ik_method'] == ik_method
                    if ik_method == 'mdn_dls':
                        assert result['mdn_device'] == 'cuda'
                        assert result['mdn_inference_calls'] >= 8
                        assert result['dls_tracking_calls'] > 600
                        assert result['collision_backend'] == 'sdf'
                        assert result['collision_device'] == 'cuda'
                    phases = result['phases']
                    assert result['segments_per_robot'] == 3
                    assert [s['shape'] for s in result['seams']] == ['straight', 'bow_curve', 'corner']
                    assert all(min(s['lengths_m']) >= .49 and s['waypoints'] >= 101
                               for s in result['seams'])
                    assert len(phases) == 13
                    assert sum(p['method'] == 'point_to_point' for p in phases) == 4
                    assert sum(p['method'] == 'surface' for p in phases) == 9
                    assert sum(p['welding'] for p in phases) == 3
                    assert all(p['fcl_validated'] and p['planning_seconds'] > 0 and
                               p['duration'] > 0 and p['samples'] > 1 for p in phases)
                    # Switching devices must invalidate playback until a fresh plan succeeds.
                    devices = ['cpu', 'cuda'] if os.environ.get('ROSCON_TEST_DEVICE') == 'cuda' else ['cpu']
                    for device in devices:
                        changed = call(settings_client, SetCollisionBackend.Request(backend='sdf', device=device))
                        assert changed.success, changed.message
                        assert not call(play_client, Trigger.Request()).success
                        for _ in range(10): rclpy.spin_once(node, timeout_sec=.02)
                        assert received['device'] == device
                    bad = call(settings_client, SetCollisionBackend.Request(backend='sdf', device='invalid'))
                    assert not bad.success
                    changed = call(settings_client, SetCollisionBackend.Request(backend='fcl', device='cpu'))
                    assert changed.success
                    planned = call(plan_client, Trigger.Request())
                    assert planned.success, planned.message
                    assert call(play_client, Trigger.Request()).success
                    assert call(pause_client, Trigger.Request()).success
                    for _ in range(10): rclpy.spin_once(node, timeout_sec=.02)
                    paused = list(received['joints'].position)
                    for _ in range(10): rclpy.spin_once(node, timeout_sec=.02)
                    assert list(received['joints'].position) == paused
                finally:
                    process.send_signal(signal.SIGINT)
                    process.wait(timeout=10)
            # Block the robot base: arm/environment checks must remain active.
            scene_path = folder / 'environment.yaml'
            scene = yaml.safe_load(scene_path.read_text())
            scene['objects'].append(dict(name='blocked_base', type='box',
                size=[.5, .5, .5], position=[0., 0., .15]))
            scene_path.write_text(yaml.safe_dump(scene))
            result = subprocess.run(command, capture_output=True, text=True, timeout=30)
            assert result.returncode != 0 and 'blocked_base' in result.stderr, result.stderr
            # All cross-arm collision pairs remain enabled.
            build_cell(get_package_share_directory('roscon_description'),
                get_package_share_directory('roscon_welding_demo'), folder)
            tree = ET.parse(folder / 'cell.urdf')
            tree.getroot().find("joint[@name='robot_2_mount']/origin").set('xyz', '0 0 0')
            tree.getroot().find("joint[@name='robot_2_mount']/origin").set('rpy', '0 0 0')
            tree.write(folder / 'cell.urdf')
            result = subprocess.run(command, capture_output=True, text=True, timeout=30)
            assert result.returncode != 0, 'Overlapping arms were accepted'
            assert 'robot_1_' in result.stderr and 'robot_2_' in result.stderr, result.stderr
            print('PASS: opposing arms, six long straight/curved welds, both planners and collision rejection', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
