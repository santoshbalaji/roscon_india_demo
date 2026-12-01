#!/usr/bin/env python3
"""Own the displayed cell and restart the backend when the planning mode changes.

Individual-arm modes freeze the other arm. Both-arms mode sends all 12 joints
through a single planner and collision checker, with one playback timeline.
"""

import os
from pathlib import Path
import signal
import subprocess
import tempfile

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from roscon_msgs.msg import RobotSelection
from roscon_msgs.srv import SelectRobot
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from dual_robot_model import (
    JOINTS,
    MOUNTS,
    ROBOTS,
    planning_snapshot,
    visual_model,
    world_environment,
)

MODES = (*ROBOTS, "both")


class DualRobotDemo(Node):
    def __init__(self):
        super().__init__("dual_robot_demo")
        values = dict(
            urdf_file="",
            environment_file="",
            planner_parameters="",
            collision_device="cuda",
        )
        self.options = {
            key: self.declare_parameter(key, value).value
            for key, value in values.items()
        }
        self.device_subscription = self.create_subscription(
            String, "planner/device", lambda msg: self.options.update(collision_device=msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.xml = Path(self.options["urdf_file"]).read_text()
        self.scene = yaml.safe_load(Path(self.options["environment_file"]).read_text())
        self.settings = yaml.safe_load(
            Path(self.options["planner_parameters"]).read_text()
        )["roscon_planner"]["ros__parameters"]
        # Slightly bend the shoulder, elbow and wrist instead of starting straight.
        self.initial_joints = np.array([0.0, -0.1, -0.15, 0.0, 0.15, 0.0])
        self.positions = [self.initial_joints.copy(), self.initial_joints.copy()]
        initial_robot = self.declare_parameter("initial_robot", "robot_1").value
        if initial_robot not in MODES:
            raise ValueError("initial_robot must be robot_1, robot_2 or both")
        self.active = MODES.index(initial_robot)
        self.generation = 0
        self.process = None
        self.subscription = None
        self.backend_failed = False
        self.directory = tempfile.TemporaryDirectory(prefix="roscon_dual_")
        self.executable = str(
            Path(get_package_prefix("roscon_planner"))
            / "lib/roscon_planner/planning_node"
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.selection_pub = self.create_publisher(
            RobotSelection, "planner/robots", latched
        )
        self.labels_pub = self.create_publisher(
            MarkerArray, "dual/robot_labels", latched
        )
        self.joints_pub = self.create_publisher(JointState, "joint_states", 10)
        self.status_pub = self.create_publisher(String, "planner/status", 10)
        self.transforms = TransformBroadcaster(self)
        self.select_service = self.create_service(
            SelectRobot, "planner/select_robot", self.select
        )
        self.reset_service = self.create_service(Trigger, "planner/reset", self.reset)
        self.timer = self.create_timer(0.05, self.publish)
        self.start_backend()

    def stop_backend(self):
        self.generation += 1  # Ignore any queued messages from the previous backend.
        if self.subscription is not None:
            self.destroy_subscription(self.subscription)
            self.subscription = None
        if self.process is not None:
            if self.process.poll() is None:
                try:
                    os.killpg(self.process.pid, signal.SIGINT)
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait(timeout=5)
                except ProcessLookupError:
                    pass
            self.process = None

    def start_backend(self):
        together = self.active == 2
        if together:
            xml, scene = self.xml, world_environment(self.scene)
        else:
            xml, scene = planning_snapshot(
                self.xml, self.scene, self.active, self.positions
            )
        directory = Path(self.directory.name)
        (directory / "robot.urdf").write_text(xml)
        (directory / "cell.urdf").write_text(visual_model(self.xml))
        (directory / "scene.yaml").write_text(yaml.safe_dump(scene))
        # The canonical six-joint models supply IK only in coordinated mode.
        arm_scene = dict(self.scene, objects=[])
        (directory / "arm_scene.yaml").write_text(yaml.safe_dump(arm_scene))
        settings = dict(self.settings)
        settings.update(
            collision_device=self.options["collision_device"],
            urdf_file=str(directory / "robot.urdf"),
            environment_file=str(
                directory / ("arm_scene.yaml" if together else "scene.yaml")
            ),
            dual_environment_file=str(directory / "scene.yaml"),
            dual_robot=together,
            cell_urdf_file=str(directory / "cell.urdf"),
            initial_joints=(
                np.concatenate(self.positions)
                if together
                else self.positions[self.active]
            ).tolist(),
            demo_joints=[
                0.35 if self.active == 0 else -0.35,
                -0.2,
                -0.6,
                -1.0,
                1.0,
                0.0,
            ],
        )
        if together:
            settings["demo_joints"] = [
                0.35,
                -0.2,
                -0.6,
                -1.0,
                1.0,
                0.0,
                -0.35,
                -0.2,
                -0.6,
                -1.0,
                1.0,
                0.0,
            ]
        (directory / "parameters.yaml").write_text(
            yaml.safe_dump({"roscon_planner": {"ros__parameters": settings}})
        )
        generation = self.generation
        active = self.active

        expected = (
            [robot + "_" + joint for robot in ROBOTS for joint in JOINTS]
            if together
            else list(JOINTS)
        )

        def receive(message):
            if generation != self.generation or set(message.name) != set(expected):
                return
            if len(message.name) != len(expected) or len(message.position) != len(
                expected
            ):
                return
            values = dict(zip(message.name, message.position))
            joints = np.array([values[name] for name in expected])
            if np.isfinite(joints).all():
                if together:
                    self.positions = [joints[:6].copy(), joints[6:].copy()]
                else:
                    self.positions[active] = joints

        self.subscription = self.create_subscription(
            JointState, "dual/active_joint_states", receive, 10
        )
        self.selection = RobotSelection(
            robots=list(MODES),
            active_robot=MODES[self.active],
            changed_at=self.get_clock().now().to_msg(),
        )
        self.selection_pub.publish(self.selection)
        labels = MarkerArray()
        for index, (robot, position) in enumerate(zip(ROBOTS, MOUNTS)):
            label = Marker()
            label.header.frame_id = "world"
            label.ns, label.id, label.type = (
                "robot_labels",
                index,
                Marker.TEXT_VIEW_FACING,
            )
            label.pose.position.x, label.pose.position.y = float(
                position[0] - 0.25
            ), float(position[1])
            label.pose.position.z = 0.5
            label.pose.orientation.w = 1.0
            label.scale.z = 0.12
            label.color.r, label.color.g, label.color.b, label.color.a = (
                0.3,
                1.0,
                0.5,
                1.0,
            )
            label.text = robot + (
                " (selected)" if together or index == self.active else ""
            )
            labels.markers.append(label)
        self.labels_pub.publish(labels)
        self.publish_state()
        self.backend_failed = False
        self.process = subprocess.Popen(
            [
                self.executable,
                "--ros-args",
                "--params-file",
                str(directory / "parameters.yaml"),
                "-r",
                "joint_states:=dual/active_joint_states",
                "-r",
                "planner/reset:=dual/backend_reset",
            ],
            start_new_session=True,
        )
        self.get_logger().info(
            "Both arms selected: coordinated 12-DOF planning"
            if together
            else f"{ROBOTS[self.active]} selected; other robot is fixed collision geometry"
        )

    def select(self, request, response):
        if request.robot not in MODES:
            response.message = "Choose robot_1, robot_2 or both"
            return response
        selected = MODES.index(request.robot)
        if (
            selected == self.active
            and self.process is not None
            and self.process.poll() is None
        ):
            response.success = True
            response.message = "Robot is already selected"
            return response
        self.stop_backend()
        self.active = selected
        try:
            self.start_backend()
            response.success = True
            response.message = f"{request.robot} selected; previous plan cleared"
        except Exception as error:
            response.message = str(error)
            self.get_logger().error(response.message)
        return response

    def reset(self, request, response):
        self.stop_backend()
        if self.active == 2:
            self.positions = [self.initial_joints.copy(), self.initial_joints.copy()]
        else:
            self.positions[self.active] = self.initial_joints.copy()
        try:
            self.start_backend()
            response.success = True
            response.message = "Selected arm(s) reset to the near-zero starting pose (visualization only)"
        except Exception as error:
            response.message = str(error)
            self.get_logger().error(response.message)
        return response

    def publish_state(self):
        stamp = self.get_clock().now().to_msg()
        message = JointState()
        message.header.stamp = stamp
        for robot, positions in zip(ROBOTS, self.positions):
            message.name.extend(robot + "_" + name for name in JOINTS)
            message.position.extend(positions.tolist())
        self.joints_pub.publish(message)
        # The planner uses canonical base_link coordinates. RViz displays
        # that moving reference frame at the selected robot's fixed world mount.
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = "world"
        transform.child_frame_id = "base_link"
        (
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ) = MOUNTS[0 if self.active == 2 else self.active].tolist()
        transform.transform.rotation.w = 1.0
        self.transforms.sendTransform(transform)

    def publish(self):
        self.publish_state()
        if (
            self.process is not None
            and self.process.poll() is not None
            and not self.backend_failed
        ):
            self.backend_failed = True
            message = f"Planning backend exited ({self.process.returncode}); select another robot to restart"
            self.status_pub.publish(String(data=message))
            self.get_logger().error(message)

    def destroy_node(self):
        self.stop_backend()
        self.directory.cleanup()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = DualRobotDemo()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Launch may send SIGINT again while the child backend is stopping.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
