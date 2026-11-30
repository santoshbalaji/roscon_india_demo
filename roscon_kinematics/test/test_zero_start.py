"""The default demo displays exact zero joints and resets to that same pose."""

import os
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import InteractiveMarkerFeedback
from roscon_msgs.msg import IKSolutions
from std_srvs.srv import Trigger


def test_zero_start_and_reset():
    process = subprocess.Popen(
        [
            os.environ["IK_EXECUTABLE"],
            "--ros-args",
            "--params-file",
            os.environ["IK_PARAMETERS"],
            "-p",
            "mdn_device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            "-p",
            "collision_device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            "-p",
            "urdf_file:=" + os.environ["IK_URDF"],
            "-p",
            "environment_file:=" + os.environ["IK_ENVIRONMENT"],
        ]
    )
    rclpy.init()
    node = rclpy.create_node("test_zero_start")
    received = []
    subscription = node.create_subscription(
        JointState, "joint_states", received.append, 10
    )
    publisher = node.create_publisher(JointState, "ik_joint_command", 10)
    targets, solutions = [], []
    target_sub = node.create_subscription(
        PoseStamped, "ik_target_pose", targets.append, 10
    )
    solutions_sub = node.create_subscription(
        IKSolutions, "ik_solutions", solutions.append, 10
    )
    marker = node.create_publisher(InteractiveMarkerFeedback, "ik_target/feedback", 10)
    reset = node.create_client(Trigger, "reset_ik")

    def wait(predicate):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError("Timed out waiting for zero startup/reset")

    try:
        wait(
            lambda: received
            and reset.service_is_ready()
            and publisher.get_subscription_count() > 0
        )
        assert list(received[-1].position) == [0.0] * 6
        wait(lambda: targets and marker.get_subscription_count() > 0)
        feedback = InteractiveMarkerFeedback()
        feedback.header.frame_id = targets[-1].header.frame_id
        feedback.marker_name = "target"
        feedback.client_id = "marker_test"
        feedback.pose = targets[-1].pose
        feedback.pose.position.x += 0.1
        for event in (
            InteractiveMarkerFeedback.POSE_UPDATE,
            InteractiveMarkerFeedback.MOUSE_UP,
        ):
            feedback.event_type = event
            marker.publish(feedback)
            wait(lambda: targets[-1].pose.position.x == feedback.pose.position.x)
        # Allow timer callbacks to run: dragging/releasing must not solve or move.
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert list(received[-1].position) == [0.0] * 6
        assert solutions and solutions[-1].seeds_total == 0
        assert not solutions[-1].solutions
        command = JointState()
        command.name = received[-1].name
        command.position = [0.0, -0.2, -0.6, -1.0, 1.0, 0.0]
        publisher.publish(command)
        wait(lambda: list(received[-1].position) == list(command.position))
        future = reset.call_async(Trigger.Request())
        wait(future.done)
        assert future.result().success, future.result().message
        wait(lambda: list(received[-1].position) == [0.0] * 6)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
