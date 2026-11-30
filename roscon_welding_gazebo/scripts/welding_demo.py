#!/usr/bin/env python3
"""Both ABB robots follow the same taught path in their own base frames."""
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
import yaml

ARMS = ('left_arm', 'right_arm')
JOINTS = tuple(f'joint_{i}' for i in range(1, 7))


class WeldingDemo(Node):
    def __init__(self):
        super().__init__('welding_demo')
        default = Path(get_package_share_directory('roscon_welding_gazebo')) / 'config/weld_path.yaml'
        path = self.declare_parameter('path_file', str(default)).value
        self.steps = yaml.safe_load(Path(path).read_text())['waypoints']
        self.commands = {arm: [self.create_publisher(Float64, f'/{arm}/{j}/command', 10)
                               for j in JOINTS] for arm in ARMS}
        self.active = self.create_publisher(Bool, '/welding/active', 10)
        self.arc_service = self.create_client(SetEntityPose, '/world/welding/set_pose')
        self.arc_pending = {}
        self.positions, self.received_at = {}, {}
        for arm in ARMS:
            self.create_subscription(JointState, f'/{arm}/joint_states',
                                     lambda msg, arm=arm: self.receive(arm, msg), qos_profile_sensor_data)
        self.index = 0
        self.started = None
        self.wait_started = time.monotonic()
        self.done = self.failed = False
        self.timer = self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Waiting for both ABB robots and Gazebo...')

    def receive(self, arm, message):
        values = dict(zip(message.name, message.position))
        if all(j in values for j in JOINTS):
            self.positions[arm] = [values[j] for j in JOINTS]
            self.received_at[arm] = time.monotonic()

    def show_arcs(self, enabled, tcp):
        """Move two non-physical glow markers to the seam, or hide below the floor."""
        self.active.publish(Bool(data=enabled))
        if not self.arc_service.service_is_ready():
            return
        for arm, sign in [('left_arm', 1), ('right_arm', -1)]:
            pending = self.arc_pending.get(arm)
            if pending is not None and not pending.done():
                continue
            request = SetEntityPose.Request()
            request.entity.name = arm + '_arc'
            request.entity.type = 2  # Gazebo MODEL
            request.pose.orientation.w = 1.0
            request.pose.position.x = sign * (tcp[0] - 1.0)
            request.pose.position.y = sign * (tcp[1] - 0.45)
            request.pose.position.z = tcp[2] if enabled else -1.0
            self.arc_pending[arm] = self.arc_service.call_async(request)

    def fail(self, reason):
        self.get_logger().error(reason + ' Stop and relaunch the simulation to retry.')
        self.show_arcs(False, [0.0, 0.0, 0.0])
        self.failed = True
        self.timer.cancel()

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0 or len(self.positions) != 2 or not self.arc_service.service_is_ready():
            if time.monotonic() - self.wait_started > 60:
                self.fail('Simulation clock, joint feedback, or arc service is missing.')
            return
        if any(time.monotonic() - stamp > 10 for stamp in self.received_at.values()):
            self.fail('Joint feedback stopped for more than 10 wall seconds.')
            return
        step = self.steps[self.index]
        previous = self.steps[max(0, self.index - 1)]
        if self.started is None:
            self.started = now
            if not step['weld'] or not previous['weld']:
                self.get_logger().info(step['label'])
        fraction = min(1.0, (now - self.started) / step['seconds'])
        target = [a + fraction*(b-a) for a, b in zip(previous['joints'], step['joints'])]
        tcp = [a + fraction*(b-a) for a, b in zip(previous['tcp'], step['tcp'])]
        for arm in ARMS:
            for publisher, value in zip(self.commands[arm], target):
                publisher.publish(Float64(data=value))
        error = max(abs(q - goal) for arm in ARMS for q, goal in zip(self.positions[arm], target))
        self.show_arcs(step['weld'] and error < 0.01, tcp)
        if step['weld'] and error > 0.05:
            self.fail('A robot lost the weld trajectory.')
        elif fraction >= 1.0 and error < 0.001:
            self.index += 1
            self.started = None
            if self.index == len(self.steps):
                self.show_arcs(False, tcp)
                self.get_logger().info('Welding complete. Both robots returned home.')
                self.done = True
                self.timer.cancel()
        elif now - self.started > step['seconds'] + 15:
            self.fail('A robot did not reach the next waypoint.')


def main():
    rclpy.init()
    node = WeldingDemo()
    try:
        while rclpy.ok() and not node.done and not node.failed:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.show_arcs(False, [0.0, 0.0, 0.0])
    finally:
        failed = node.failed
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
