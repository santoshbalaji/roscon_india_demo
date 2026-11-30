"""Exercise the RViz backend's Surface plan, path visualization and playback."""
import copy
import os
import subprocess
import time

import rclpy
import yaml
from roscon_msgs.srv import PlanSurface, SetCollisionBackend, ValidateTrajectory
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import MarkerArray


def test_surface_preview():
    process = subprocess.Popen([
        os.environ['PLANNER_EXECUTABLE'], '--ros-args',
        '-p', 'urdf_file:=' + os.environ['PLANNER_URDF'],
        '-p', 'environment_file:=' + os.environ['PLANNER_ENVIRONMENT'],
        '-p', 'learned_model:=' + os.environ['MDN_MODEL'],
        '-p', 'mdn_device:=' + os.environ.get('ROSCON_TEST_DEVICE', 'cpu'),
        '-p', 'initial_joints:=[0.0, -0.2, -0.6, -1.0, 1.0, 0.0]',
        '-p', 'collision_device:=' + os.environ.get('ROSCON_TEST_DEVICE', 'cpu'),
    ])
    rclpy.init()
    node = rclpy.create_node('surface_preview_test')
    received = {}
    latched = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions = [
        node.create_subscription(JointState, 'joint_states', lambda m: received.update(joints=m), 10),
        node.create_subscription(JointTrajectory, 'planner/trajectory', lambda m: received.update(path=m), latched),
        node.create_subscription(MarkerArray, 'planner/path_markers', lambda m: received.update(markers=m), latched),
    ]
    clients = {
        'plan': node.create_client(PlanSurface, 'planner/plan_surface'),
        'play': node.create_client(Trigger, 'planner/play'),
        'pause': node.create_client(Trigger, 'planner/stop'),
        'reset': node.create_client(Trigger, 'planner/reset'),
        'backend': node.create_client(SetCollisionBackend, 'planner/set_backend'),
        'validate': node.create_client(ValidateTrajectory, 'planner/validate'),
    }

    def wait(predicate, seconds=30):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=0.03)
            if predicate():
                return
        raise AssertionError('Surface preview timed out')

    def call(name, request):
        future = clients[name].call_async(request)
        wait(future.done)
        return future.result()

    try:
        wait(lambda: 'joints' in received and all(c.service_is_ready() for c in clients.values()))
        initial = list(received['joints'].position)
        request = PlanSurface.Request()
        with open(os.environ['SURFACE_EXAMPLE']) as stream:
            set_message_fields(request, yaml.safe_load(stream))
        # Empty start is the RViz contract: the backend uses its displayed state.
        request.start = JointState()
        request.ik_method = "mdn"
        result = call('plan', request)
        assert result.success, result.message
        assert list(result.trajectory.points[0].positions) == initial
        assert list(received['joints'].position) == initial
        assert all(len(p.velocities) == 6 and len(p.accelerations) == 6 for p in result.trajectory.points)
        wait(lambda: 'markers' in received and len(received['markers'].markers[0].points) > 2)
        assert received['markers'].markers[0].color.g == 1.0
        assert call('play', Trigger.Request()).success
        wait(lambda: abs(received['joints'].position[0] - initial[0]) > 0.015)
        assert call('pause', Trigger.Request()).success
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.03)
        paused = list(received['joints'].position)
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.03)
        assert list(received['joints'].position) == paused
        assert call('play', Trigger.Request()).success
        final = list(result.trajectory.points[-1].positions)
        wait(lambda: max(abs(a-b) for a, b in zip(received['joints'].position, final)) < 1e-5)
        # Backend changes keep the shared validation/playback gating for Surface paths.
        backend = SetCollisionBackend.Request()
        backend.backend = 'fcl'
        assert call('backend', backend).success
        assert not call('play', Trigger.Request()).success
        assert call('validate', ValidateTrajectory.Request()).valid
        assert call('reset', Trigger.Request()).success
        stale = copy.deepcopy(request)
        stale.start.name = [f'joint_{i}' for i in range(1, 7)]
        stale.start.position = final
        assert not call('plan', stale).success
        assert call('plan', request).success
        bad = copy.deepcopy(request)
        bad.waypoints.poses[1].position.x = 100.0
        failure = call('plan', bad)
        assert not failure.success
        assert failure.failed_waypoint == 1
        assert not failure.trajectory.points
        wait(lambda: 'path' in received and not received['path'].points)
        assert not call('play', Trigger.Request()).success
        wait(lambda: received['markers'].markers[0].action == 2)  # DELETE
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
