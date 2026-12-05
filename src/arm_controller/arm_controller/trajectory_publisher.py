"""Python ROS 2 node that publishes JointTrajectory commands to /arm_controller/joint_trajectory."""

from __future__ import annotations

import math
from typing import List, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_controller.trajectory_interpolator import DEFAULT_JOINT_NAMES


# Expressive demonstration sequence: (label, [joint1, joint2, joint3, joint4], duration_sec)
DEMO_SEQUENCE: List[Tuple[str, List[float], float]] = [
    ('Home (upright)', [0.0, 0.0, 0.0, 0.0], 2.0),
    ('Reach forward', [0.0, 0.65, 0.55, 0.35], 2.0),
    ('Sweep right', [1.0, 0.50, 0.45, -0.30], 2.0),
    ('Dip end effector', [1.0, 0.85, 0.70, 0.40], 1.5),
    ('Lift and sweep left', [-1.0, 0.50, 0.45, -0.25], 2.5),
    ('Return home', [0.0, 0.0, 0.0, 0.0], 2.0),
]


def build_joint_trajectory(
    joint_names: List[str],
    positions: List[float],
    duration_sec: float,
) -> JointTrajectory:
    """Create a single-waypoint JointTrajectory message."""
    msg = JointTrajectory()
    msg.joint_names = list(joint_names)

    point = JointTrajectoryPoint()
    point.positions = [float(p) for p in positions]

    sec = int(math.floor(max(0.0, duration_sec)))
    nanosec = int(round((max(0.0, duration_sec) - sec) * 1e9))
    point.time_from_start = Duration(sec=sec, nanosec=nanosec)

    msg.points.append(point)
    return msg


class TrajectoryPublisherNode(Node):
    """Publishes JointTrajectory messages to /arm_controller/joint_trajectory."""

    def __init__(self) -> None:
        super().__init__('trajectory_publisher')

        self.declare_parameter('trajectory_topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('joint_names', list(DEFAULT_JOINT_NAMES))
        self.declare_parameter('mode', 'demo')  # 'demo' or 'single'
        self.declare_parameter('positions', [1.0, 0.5, -0.4, 0.3])
        self.declare_parameter('duration', 2.0)

        topic = str(self.get_parameter('trajectory_topic').value)
        self.joint_names = list(self.get_parameter('joint_names').value)
        self.mode = str(self.get_parameter('mode').value).lower()
        self.single_positions = [float(x) for x in self.get_parameter('positions').value]
        self.single_duration = float(self.get_parameter('duration').value)

        self.publisher = self.create_publisher(JointTrajectory, topic, 10)
        self._step_index = 0
        self._single_sent = False

        if self.mode == 'single':
            # Short startup delay so DDS discovery completes before publishing once
            self.timer = self.create_timer(0.6, self._publish_single)
            self.get_logger().info(
                f'Single-shot mode: will publish {self.single_positions} '
                f'(duration={self.single_duration:.2f}s) to {topic}'
            )
        else:
            self.timer = self.create_timer(3.0, self._publish_demo_step)
            self.get_logger().info(
                f'Demo mode: cycling {len(DEMO_SEQUENCE)} waypoints on {topic} every 3.0s'
            )

    def _publish_single(self) -> None:
        if self._single_sent:
            return
        msg = build_joint_trajectory(
            self.joint_names,
            self.single_positions[: len(self.joint_names)],
            self.single_duration,
        )
        self.publisher.publish(msg)
        self._single_sent = True
        self.get_logger().info(
            f'Published single JointTrajectory: {dict(zip(msg.joint_names, msg.points[0].positions))}'
        )
        self.timer.cancel()

    def _publish_demo_step(self) -> None:
        label, positions, duration_sec = DEMO_SEQUENCE[self._step_index]
        msg = build_joint_trajectory(
            self.joint_names,
            positions[: len(self.joint_names)],
            duration_sec,
        )
        self.publisher.publish(msg)
        self.get_logger().info(
            f'[{self._step_index + 1}/{len(DEMO_SEQUENCE)}] {label}: '
            f'positions={[round(p, 2) for p in msg.points[0].positions]} (t={duration_sec:.1f}s)'
        )
        self._step_index = (self._step_index + 1) % len(DEMO_SEQUENCE)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryPublisherNode()
    try:
        if node.mode == 'single':
            while rclpy.ok() and not node._single_sent:
                rclpy.spin_once(node, timeout_sec=0.1)
            # Brief spin to flush outgoing message
            rclpy.spin_once(node, timeout_sec=0.2)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
