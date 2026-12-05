"""ROS 2 node that bridges /arm_controller/joint_trajectory to Gazebo joint position topics."""

from __future__ import annotations

import time
from typing import Dict

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory

from arm_controller.trajectory_interpolator import (
    DEFAULT_JOINT_NAMES,
    TrajectoryInterpolator,
)


class TrajectoryToGzNode(Node):
    """Subscribes to JointTrajectory commands and drives Gazebo JointPositionController topics."""

    def __init__(self) -> None:
        super().__init__('trajectory_to_gz')

        self.declare_parameter('joint_names', list(DEFAULT_JOINT_NAMES))
        self.declare_parameter('trajectory_topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('gz_topic_prefix', '/arm')
        self.declare_parameter('update_rate_hz', 50.0)
        self.declare_parameter('publish_joint_states', False)

        self.joint_names = list(self.get_parameter('joint_names').value)
        trajectory_topic = str(self.get_parameter('trajectory_topic').value)
        gz_prefix = str(self.get_parameter('gz_topic_prefix').value).rstrip('/')
        rate_hz = float(self.get_parameter('update_rate_hz').value)
        self.publish_joint_states = bool(self.get_parameter('publish_joint_states').value)

        self.interpolator = TrajectoryInterpolator(joint_names=self.joint_names)

        # Publishers to Gazebo joint position controllers (bridged via ros_gz_bridge)
        self.gz_pubs: Dict[str, object] = {}
        for name in self.joint_names:
            topic = f'{gz_prefix}/{name}/cmd_pos'
            self.gz_pubs[name] = self.create_publisher(Float64, topic, 10)

        # Optional fallback /joint_states publisher (for RViz-only testing without Gazebo)
        self.joint_state_pub = None
        if self.publish_joint_states:
            self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.subscription = self.create_subscription(
            JointTrajectory,
            trajectory_topic,
            self._on_trajectory,
            10,
        )

        period = 1.0 / max(1.0, rate_hz)
        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f'Listening on {trajectory_topic} -> publishing to {gz_prefix}/<joint>/cmd_pos '
            f'at {rate_hz:.1f} Hz (publish_joint_states={self.publish_joint_states})'
        )

    def _now_seconds(self) -> float:
        # Use monotonic wall time so interpolation stays responsive even before /clock ticks
        return time.monotonic()

    def _on_trajectory(self, msg: JointTrajectory) -> None:
        if not msg.joint_names or not msg.points:
            self.get_logger().warn('Received empty JointTrajectory message; ignoring.')
            return

        points = [
            (
                float(pt.time_from_start.sec) + float(pt.time_from_start.nanosec) * 1e-9,
                list(pt.positions),
            )
            for pt in msg.points
        ]
        accepted = self.interpolator.set_trajectory(
            msg_joint_names=list(msg.joint_names),
            points=points,
            start_time=self._now_seconds(),
        )
        if accepted:
            last_t, last_pos = points[-1]
            self.get_logger().info(
                f'Executing trajectory for {list(msg.joint_names)} '
                f'({len(points)} pt(s), final target={[round(p, 3) for p in last_pos]} at {last_t:.2f}s)'
            )

    def _on_timer(self) -> None:
        positions = self.interpolator.sample(self._now_seconds())

        for name, pos in positions.items():
            cmd = Float64()
            cmd.data = float(pos)
            self.gz_pubs[name].publish(cmd)

        if self.joint_state_pub is not None:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(self.joint_names)
            js.position = [float(positions[name]) for name in self.joint_names]
            self.joint_state_pub.publish(js)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryToGzNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
