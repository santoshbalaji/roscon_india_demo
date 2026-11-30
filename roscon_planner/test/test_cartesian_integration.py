"""Exercise explicit start ordering, waypoint validation, and stale-plan clearing."""
import copy
import os
import subprocess
import time

import rclpy
import yaml
from roscon_msgs.srv import PlanCartesian
from rosidl_runtime_py.set_message import set_message_fields
from trajectory_msgs.msg import JointTrajectory


def test_cartesian_service():
    process = subprocess.Popen([
        os.environ['CARTESIAN_EXECUTABLE'], '--ros-args',
        '-p', 'urdf_file:=' + os.environ['CARTESIAN_URDF'],
        '-p', 'environment_file:=' + os.environ['CARTESIAN_ENVIRONMENT'],
    ])
    rclpy.init()
    node = rclpy.create_node('cartesian_service_test')
    client = node.create_client(PlanCartesian, 'cartesian_planner/plan')
    received = []
    qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(JointTrajectory, 'cartesian_planner/trajectory',
                                            received.append, qos)

    def wait(predicate):
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            assert process.poll() is None, 'Cartesian planner exited'
            rclpy.spin_once(node, timeout_sec=0.03)
            if predicate():
                return
        raise AssertionError('Timed out waiting for Cartesian service')

    def call(request):
        future = client.call_async(request)
        wait(future.done)
        return future.result()

    try:
        wait(client.service_is_ready)
        request = PlanCartesian.Request()
        with open(os.environ['CARTESIAN_EXAMPLE']) as stream:
            set_message_fields(request, yaml.safe_load(stream))
        # Reordered joint names are valid and must be remapped, not interpreted positionally.
        request.start.name = list(reversed(request.start.name))
        request.start.position = list(reversed(request.start.position))
        result = call(request)
        assert result.success, result.message
        assert result.failed_waypoint == -1
        assert list(result.trajectory.joint_names) == [f'joint_{i}' for i in range(1, 7)]
        assert list(result.trajectory.points[0].positions) == [0.0, -0.2, -0.6, -1.0, 1.0, 0.0]
        stamps = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                  for p in result.trajectory.points]
        assert all(b > a for a, b in zip(stamps, stamps[1:]))
        wait(lambda: received and bool(received[-1].points))
        for kind in ('frame', 'duplicate', 'quaternion', 'unreachable'):
            bad = copy.deepcopy(request)
            if kind == 'frame':
                bad.waypoints.header.frame_id = 'unknown'
            elif kind == 'duplicate':
                bad.start.name[0] = bad.start.name[1]
            elif kind == 'quaternion':
                bad.waypoints.poses[0].orientation.x = 0.0
                bad.waypoints.poses[0].orientation.y = 0.0
                bad.waypoints.poses[0].orientation.z = 0.0
                bad.waypoints.poses[0].orientation.w = 0.0
            else:
                bad.waypoints.poses[-1].position.x = 100.0
            rejected = call(bad)
            assert not rejected.success, kind
            assert not rejected.trajectory.points
            if kind == 'quaternion':
                assert rejected.failed_waypoint == 0
            if kind == 'unreachable':
                assert rejected.failed_waypoint == 2
        wait(lambda: received and not received[-1].points)
        # A rejected request must not poison the next request's seed.
        assert call(request).success
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
