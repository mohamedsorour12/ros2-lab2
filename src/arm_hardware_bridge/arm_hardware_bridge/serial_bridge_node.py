"""ROS 2 node bridging /arm_controller/joint_trajectory to 2 servos on an Arduino Nano over USB serial."""

from __future__ import annotations

import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

from arm_controller.trajectory_interpolator import TrajectoryInterpolator
from arm_hardware_bridge.protocol import (
    DEFAULT_SERVO_JOINT_NAMES,
    encode_servo_frame,
    radians_to_servo_deg,
)

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None


class SerialHardwareBridgeNode(Node):
    """Subscribes to JointTrajectory, interpolates joint1 & joint2, converts rad->deg, and writes USB serial."""

    def __init__(self) -> None:
        super().__init__('serial_bridge')

        self.declare_parameter('trajectory_topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('joint_names', list(DEFAULT_SERVO_JOINT_NAMES))
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('update_rate_hz', 20.0)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('zero_offsets_deg', [90.0, 90.0])
        self.declare_parameter('invert_joints', [False, False])
        self.declare_parameter('reset_delay_sec', 2.0)

        topic = str(self.get_parameter('trajectory_topic').value)
        self.joint_names: List[str] = list(self.get_parameter('joint_names').value)
        self.serial_port: str = str(self.get_parameter('serial_port').value)
        self.baud_rate: int = int(self.get_parameter('baud_rate').value)
        self.update_rate_hz: float = float(self.get_parameter('update_rate_hz').value)
        self.dry_run: bool = bool(self.get_parameter('dry_run').value)
        self.zero_offsets_deg: List[float] = [
            float(x) for x in self.get_parameter('zero_offsets_deg').value
        ]
        self.invert_joints: List[bool] = [
            bool(x) for x in self.get_parameter('invert_joints').value
        ]
        self.reset_delay_sec: float = float(self.get_parameter('reset_delay_sec').value)

        self.interpolator = TrajectoryInterpolator(joint_names=self.joint_names)
        self._serial: Optional[object] = None
        self._last_sent_angles: Optional[Tuple[int, ...]] = None
        self._last_reconnect_attempt: float = 0.0

        if not self.dry_run:
            self._connect_serial()
        else:
            self.get_logger().info(
                'Running in DRY-RUN mode: serial frames will be logged without opening a port.'
            )

        self.subscription = self.create_subscription(
            JointTrajectory,
            topic,
            self._on_trajectory,
            10,
        )

        period = 1.0 / max(1.0, self.update_rate_hz)
        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f'Arduino Nano 2-servo bridge subscribed to {topic} for {self.joint_names} '
            f'(port={self.serial_port}, baud={self.baud_rate}, dry_run={self.dry_run})'
        )

    def _connect_serial(self) -> None:
        if serial is None:
            self.get_logger().error(
                'pyserial is not installed. Install with: sudo apt install python3-serial '
                '(or pip install pyserial). Falling back to dry-run logging.'
            )
            self.dry_run = True
            return

        self._last_reconnect_attempt = time.monotonic()
        try:
            self._serial = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                timeout=0.05,
                write_timeout=0.1,
            )
            # Wait for Arduino Nano auto-reset bootloader before transmitting
            if self.reset_delay_sec > 0.0:
                time.sleep(self.reset_delay_sec)
            self._serial.reset_input_buffer()
            self._last_sent_angles = None
            self.get_logger().info(
                f'Connected to Arduino Nano on {self.serial_port} at {self.baud_rate} baud.'
            )
        except Exception as exc:
            self._serial = None
            self.get_logger().warn(
                f'Could not open serial port {self.serial_port}: {exc}. '
                'Will retry every 3 seconds.'
            )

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
        self.interpolator.set_trajectory(
            msg_joint_names=list(msg.joint_names),
            points=points,
            start_time=time.monotonic(),
        )

    def _positions_to_servo_degrees(self, positions: dict) -> Tuple[int, ...]:
        angles: List[int] = []
        for idx, name in enumerate(self.joint_names):
            offset = self.zero_offsets_deg[idx] if idx < len(self.zero_offsets_deg) else 90.0
            invert = self.invert_joints[idx] if idx < len(self.invert_joints) else False
            deg = radians_to_servo_deg(
                rad=positions.get(name, 0.0),
                zero_offset_deg=offset,
                invert=invert,
            )
            angles.append(deg)
        return tuple(angles)

    def _on_timer(self) -> None:
        now = time.monotonic()
        positions = self.interpolator.sample(now)
        angles_deg = self._positions_to_servo_degrees(positions)

        if angles_deg == self._last_sent_angles:
            return

        frame = encode_servo_frame(angles_deg)

        if self.dry_run:
            self.get_logger().info(f'[DRY-RUN TX] {frame.decode("ascii").strip()}')
            self._last_sent_angles = angles_deg
            return

        if self._serial is None or not getattr(self._serial, 'is_open', False):
            if now - self._last_reconnect_attempt >= 3.0:
                self._connect_serial()
            return

        try:
            self._serial.write(frame)
            self._serial.flush()
            self._last_sent_angles = angles_deg
            self.get_logger().debug(f'[TX] {frame.decode("ascii").strip()}')
        except Exception as exc:
            self.get_logger().error(f'Serial write failed ({exc}); closing port to reconnect.')
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialHardwareBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
