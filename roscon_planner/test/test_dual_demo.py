"""Exercise both robots, both planners, GPU collision backends and safe arm switching."""

import copy
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from roscon_msgs.msg import RobotSelection
from roscon_msgs.srv import (
    PlanPointToPoint,
    PlanSurface,
    SelectRobot,
    SetCollisionBackend,
)
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


def test_dual_demo(tmp_path):
    initial = [0.0, -0.1, -0.15, 0.0, 0.15, 0.0]
    device = os.environ.get("ROSCON_TEST_DEVICE", "cpu")
    with (tmp_path / "dual.log").open("w") as log:
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                "roscon_planner",
                "dual_demo.launch.py",
                "rviz:=false",
                "collision_device:=" + device,
                "mdn_device:=" + device,
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        rclpy.init()
        node = rclpy.create_node("dual_demo_test")
        received = {}
        latched = rclpy.qos.QoSProfile(
            depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        )
        subscriptions = [
            node.create_subscription(
                JointState, "joint_states", lambda m: received.update(joints=m), 10
            ),
            node.create_subscription(
                PoseStamped,
                "planner/second_current_pose",
                lambda m: received.update(second_pose=m),
                10,
            ),
            node.create_subscription(
                PoseStamped,
                "planner/second_demo_target",
                lambda m: received.update(second_demo=m),
                latched,
            ),
            node.create_subscription(
                RobotSelection,
                "planner/robots",
                lambda m: received.update(selection=m),
                latched,
            ),
            node.create_subscription(
                PoseStamped,
                "planner/current_pose",
                lambda m: received.update(pose=m),
                10,
            ),
            node.create_subscription(
                PoseStamped,
                "planner/demo_target",
                lambda m: received.update(demo=m),
                latched,
            ),
        ]
        clients = {
            name: node.create_client(kind, topic)
            for name, kind, topic in [
                ("select", SelectRobot, "planner/select_robot"),
                ("point", PlanPointToPoint, "planner/plan_point_to_point"),
                ("surface", PlanSurface, "planner/plan_surface"),
                ("backend", SetCollisionBackend, "planner/set_backend"),
                ("play", Trigger, "planner/play"),
                ("reset", Trigger, "planner/reset"),
            ]
        }

        def wait(predicate, seconds=30):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                assert process.poll() is None, (tmp_path / "dual.log").read_text()
                rclpy.spin_once(node, timeout_sec=0.02)
                if predicate():
                    return
            raise AssertionError((tmp_path / "dual.log").read_text())

        def stamp(value):
            return value.sec * 1000000000 + value.nanosec

        def ready(robot):
            return (
                all(k in received for k in ("selection", "joints", "pose", "demo"))
                and received["selection"].active_robot == robot
                and stamp(received["pose"].header.stamp)
                >= stamp(received["selection"].changed_at)
                and stamp(received["demo"].header.stamp)
                >= stamp(received["selection"].changed_at)
                and (
                    robot != "both"
                    or (
                        all(k in received for k in ("second_pose", "second_demo"))
                        and stamp(received["second_pose"].header.stamp)
                        >= stamp(received["selection"].changed_at)
                        and stamp(received["second_demo"].header.stamp)
                        >= stamp(received["selection"].changed_at)
                    )
                )
                and all(c.service_is_ready() for c in clients.values())
            )

        def joints(robot):
            values = dict(zip(received["joints"].name, received["joints"].position))
            return [values[f"{robot}_joint_{i}"] for i in range(1, 7)]

        def call(name, request):
            future = clients[name].call_async(request)
            wait(future.done, 60)
            return future.result()

        def select(robot):
            result = call("select", SelectRobot.Request(robot=robot))
            assert result.success, result.message
            wait(lambda: ready(robot))

        def preview(result, robot, other):
            before = joints(other)
            final = list(result.trajectory.points[-1].positions)
            assert call("play", Trigger.Request()).success
            wait(lambda: max(abs(a - b) for a, b in zip(joints(robot), final)) < 1e-6)
            assert joints(other) == before, "The inactive robot moved"

        try:
            wait(lambda: ready("robot_1"))
            assert len(received["joints"].name) == 12
            assert list(received["joints"].position) == initial * 2
            assert not call("select", SelectRobot.Request(robot="unknown")).success
            # Plan from the near-zero starting pose using point-to-point planning and FCL.
            for robot, other in [("robot_1", "robot_2"), ("robot_2", "robot_1")]:
                select(robot)
                assert not call(
                    "play", Trigger.Request()
                ).success, "A stale plan survived switching"
                request = PlanPointToPoint.Request(
                    target=received["demo"],
                    ompl_planner="rrt_connect",
                    optimizer="none",
                )
                before = list(received["joints"].position)
                result = call("point", request)
                assert result.success, result.message
                assert (
                    list(received["joints"].position) == before
                ), "Planning moved a robot"
                preview(result, robot, other)
            # Both valid, displayed configurations participate in every collision check.
            for robot, other in [("robot_1", "robot_2"), ("robot_2", "robot_1")]:
                select(robot)
                for backend in ("fcl", "spheres", "sdf"):
                    assert call(
                        "backend", SetCollisionBackend.Request(backend=backend)
                    ).success
                    for method in ("ipopt", "mdn"):
                        request = PlanSurface.Request(ik_method=method)
                        request.waypoints.header.frame_id = "base_link"
                        for offset in (0.01, 0.02):
                            pose = copy.deepcopy(received["pose"].pose)
                            pose.position.y += offset
                            request.waypoints.poses.append(pose)
                        result = call("surface", request)
                        assert (
                            result.success
                        ), f"{robot} {backend} {method}: {result.message}"
                preview(result, robot, other)
            # Switching while a stored plan exists clears playback and preserves both poses.
            positions = list(received["joints"].position)
            select("robot_1")
            assert list(received["joints"].position) == positions
            assert not call("play", Trigger.Request()).success
            other = joints("robot_2")
            assert call("reset", Trigger.Request()).success
            wait(lambda: ready("robot_1") and joints("robot_1") == initial)
            assert joints("robot_2") == other
            # Coordinated mode has one authoritative 12-joint trajectory.
            select("both")
            assert call("reset", Trigger.Request()).success
            wait(
                lambda: ready("both")
                and list(received["joints"].position) == initial * 2
            )
            request = PlanPointToPoint.Request(
                target=received["demo"], optimizer="none"
            )
            assert not call(
                "point", request
            ).success, "Missing second target must be rejected"
            request.second_target = received["second_demo"]
            before = list(received["joints"].position)
            result = call("point", request)
            assert result.success, result.message
            assert len(result.trajectory.joint_names) == 12
            assert (
                list(received["joints"].position) == before
            ), "Planning moved the cell"
            assert call("play", Trigger.Request()).success
            # Both arms must change during the same playback interval.
            wait(lambda: joints("robot_1") != initial and joints("robot_2") != initial)
            final = list(result.trajectory.points[-1].positions)
            wait(
                lambda: max(
                    abs(a - b) for a, b in zip(received["joints"].position, final)
                )
                < 1e-6
            )
            for backend in ("fcl", "spheres", "sdf"):
                assert call(
                    "backend", SetCollisionBackend.Request(backend=backend)
                ).success
                for method in ("ipopt", "mdn"):
                    request = PlanSurface.Request(ik_method=method)
                    request.waypoints.header.frame_id = "base_link"
                    request.second_waypoints.header.frame_id = "robot_2_base_link"
                    for offset in (0.01, 0.02):
                        first = copy.deepcopy(received["pose"].pose)
                        second = copy.deepcopy(received["second_pose"].pose)
                        first.position.y += offset
                        second.position.y -= offset
                        request.waypoints.poses.append(first)
                        request.second_waypoints.poses.append(second)
                    result = call("surface", request)
                    assert (
                        result.success
                    ), f"12 DOF {backend} {method}: {result.message}"
                    assert all(len(p.positions) == 12 for p in result.trajectory.points)
            assert call("play", Trigger.Request()).success
            final = list(result.trajectory.points[-1].positions)
            wait(
                lambda: max(
                    abs(a - b) for a, b in zip(received["joints"].position, final)
                )
                < 1e-6
            )
            # A malformed pair invalidates the old plan; it cannot still be played.
            request.second_waypoints.poses.pop()
            result = call("surface", request)
            assert not result.success
            assert not result.trajectory.points
            assert not call("play", Trigger.Request()).success
            select("robot_2")
            assert (
                max(abs(a - b) for a, b in zip(received["joints"].position, final))
                < 1e-6
            )
            select("both")
            assert call("reset", Trigger.Request()).success
            wait(
                lambda: ready("both")
                and list(received["joints"].position) == initial * 2
            )
        finally:
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
