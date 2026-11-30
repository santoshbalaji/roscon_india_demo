"""Verify zero startup, surface planning and reset in the combined demo."""
import os
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from roscon_msgs.srv import PlanSurface, PlanPointToPoint
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


def test_zero_start_and_reset():
    process = subprocess.Popen([
        os.environ['PLANNER_EXECUTABLE'], '--ros-args',
        '-p', 'urdf_file:=' + os.environ['PLANNER_URDF'],
        '-p', 'environment_file:=' + os.environ['PLANNER_ENVIRONMENT'],
        '-p', 'collision_device:=cpu',
    ])
    rclpy.init()
    node = rclpy.create_node('planner_zero_start_test')
    received = {}
    subscriptions = [
        node.create_subscription(JointState, 'joint_states', lambda m: received.update(joints=m), 10),
        node.create_subscription(PoseStamped, 'planner/current_pose', lambda m: received.update(pose=m), 10),
    ]
    play = node.create_client(Trigger, 'planner/play')
    reset = node.create_client(Trigger, 'planner/reset')
    surface = node.create_client(PlanSurface, 'planner/plan_surface')
    point = node.create_client(PlanPointToPoint, 'planner/plan_point_to_point')

    def wait(predicate):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=0.03)
            if predicate():
                return
        raise AssertionError('Timed out waiting for combined planner')

    def call(client, request):
        future = client.call_async(request)
        wait(future.done)
        return future.result()

    try:
        wait(lambda: len(received) == 2 and all(c.service_is_ready() for c in (reset, play, surface, point)))
        assert list(received['joints'].position) == [0.0] * 6
        request = PlanSurface.Request()
        request.waypoints.header.frame_id = received['pose'].header.frame_id
        request.waypoints.poses = [received['pose'].pose]
        request.waypoints.poses[0].position.y += 0.02
        result = call(surface, request)
        assert result.success, result.message
        assert list(result.trajectory.points[0].positions) == [0.0] * 6
        assert call(play, Trigger.Request()).success
        wait(lambda: any(abs(q) > 0.0001 for q in received['joints'].position))
        assert call(reset, Trigger.Request()).success
        wait(lambda: list(received['joints'].position) == [0.0] * 6)
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
