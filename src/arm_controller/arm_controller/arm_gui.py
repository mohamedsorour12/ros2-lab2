"""Interactive Tkinter slider GUI to command the robotic arm over /arm_controller/joint_trajectory."""

from __future__ import annotations

import math
import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

from arm_controller.trajectory_interpolator import DEFAULT_JOINT_NAMES
from arm_controller.trajectory_publisher import build_joint_trajectory

JOINT_LABELS: Dict[str, str] = {
    'joint1': 'Joint 1 — Base Yaw (Arduino Nano Servo 1 — D9)',
    'joint2': 'Joint 2 — Shoulder / L2 (Arduino Nano Servo 2 — D10)',
    'joint3': 'Joint 3 — Elbow / L3 (Simulation)',
    'joint4': 'Joint 4 — Wrist / Gripper (Simulation)',
}

PRESETS: List[Tuple[str, List[float]]] = [
    ('Home', [0.0, 0.0, 0.0, 0.0]),
    ('Reach', [0.0, 0.70, 0.55, 0.35]),
    ('Sweep Left', [-1.00, 0.50, 0.40, -0.20]),
    ('Sweep Right', [1.00, 0.50, 0.40, -0.20]),
    ('Fold', [0.0, -0.60, 1.20, 0.60]),
]


class ArmGuiNode(Node):
    """Lightweight ROS 2 publisher node embedded inside the Tkinter GUI."""

    def __init__(self) -> None:
        super().__init__('arm_gui')
        self.declare_parameter('trajectory_topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('joint_names', list(DEFAULT_JOINT_NAMES))

        self.topic = str(self.get_parameter('trajectory_topic').value)
        self.joint_names = list(self.get_parameter('joint_names').value)
        self.publisher = self.create_publisher(JointTrajectory, self.topic, 10)
        self.get_logger().info(f'Arm GUI publishing JointTrajectory commands to {self.topic}')

    def send_pose(self, positions: List[float], duration_sec: float) -> None:
        msg = build_joint_trajectory(self.joint_names, positions, duration_sec)
        self.publisher.publish(msg)


class ArmControlApp:
    """Tkinter GUI with joint sliders and presets publishing to /arm_controller/joint_trajectory."""

    MIN_RAD = -1.57
    MAX_RAD = 1.57
    MIN_LIVE_INTERVAL_SEC = 0.05  # 20 Hz max while dragging

    def __init__(self, root: tk.Tk, node: ArmGuiNode) -> None:
        self.root = root
        self.node = node
        self._last_live_publish = 0.0
        self._suppress_callback = False

        self.root.title('ROS 2 Robotic Arm Controller')
        self.root.geometry('560x500')
        self.root.resizable(False, False)

        self.joint_vars: Dict[str, tk.DoubleVar] = {}
        self.readout_labels: Dict[str, ttk.Label] = {}
        self.duration_var = tk.DoubleVar(value=0.3)
        self.live_publish_var = tk.BooleanVar(value=True)
        self.status_var = tk.StringVar(value=f'Topic: {self.node.topic}')

        self._build_ui()

    def _build_ui(self) -> None:
        container = ttk.Frame(self.root, padding=16)
        container.pack(fill=tk.BOTH, expand=True)

        header = ttk.Label(
            container,
            text='4-DOF Robotic Arm — Joint Trajectory Controller',
            font=('TkDefaultFont', 12, 'bold'),
        )
        header.pack(anchor=tk.W, pady=(0, 10))

        # Joint sliders
        for name in self.node.joint_names:
            frame = ttk.Frame(container)
            frame.pack(fill=tk.X, pady=6)

            top_row = ttk.Frame(frame)
            top_row.pack(fill=tk.X)

            label_text = JOINT_LABELS.get(name, name)
            ttk.Label(top_row, text=label_text, font=('TkDefaultFont', 10, 'bold')).pack(side=tk.LEFT)

            readout = ttk.Label(top_row, text='0.00 rad  (90 deg)', width=20, anchor=tk.E)
            readout.pack(side=tk.RIGHT)
            self.readout_labels[name] = readout

            var = tk.DoubleVar(value=0.0)
            self.joint_vars[name] = var

            slider = ttk.Scale(
                frame,
                from_=self.MIN_RAD,
                to=self.MAX_RAD,
                orient=tk.HORIZONTAL,
                variable=var,
                command=lambda _val, jn=name: self._on_slider_change(jn),
            )
            slider.pack(fill=tk.X, pady=(2, 0))

        ttk.Separator(container, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=12)

        # Duration & live mode controls
        ctrl_frame = ttk.Frame(container)
        ctrl_frame.pack(fill=tk.X)

        ttk.Label(ctrl_frame, text='Move Duration (s):').pack(side=tk.LEFT)
        self.duration_label = ttk.Label(ctrl_frame, text='0.3 s', width=6)
        self.duration_label.pack(side=tk.LEFT, padx=(4, 8))

        dur_slider = ttk.Scale(
            ctrl_frame,
            from_=0.0,
            to=4.0,
            orient=tk.HORIZONTAL,
            variable=self.duration_var,
            command=self._on_duration_change,
        )
        dur_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 12))

        ttk.Checkbutton(
            ctrl_frame,
            text='Live Publish',
            variable=self.live_publish_var,
        ).pack(side=tk.RIGHT)

        # Action button
        btn_row = ttk.Frame(container)
        btn_row.pack(fill=tk.X, pady=(12, 6))

        ttk.Button(
            btn_row,
            text='Send Trajectory Now',
            command=self._publish_current,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        # Preset pose buttons
        preset_frame = ttk.LabelFrame(container, text='Quick Presets (smooth 1.5 s move)', padding=8)
        preset_frame.pack(fill=tk.X, pady=(8, 8))

        for label, pose in PRESETS:
            ttk.Button(
                preset_frame,
                text=label,
                command=lambda p=pose, lbl=label: self._apply_preset(lbl, p),
            ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=3)

        # Status bar
        status_label = ttk.Label(container, textvariable=self.status_var, relief=tk.SUNKEN, padding=4)
        status_label.pack(fill=tk.X, side=tk.BOTTOM, pady=(6, 0))

    @staticmethod
    def _rad_to_servo_deg(rad: float) -> int:
        return max(0, min(180, int(round(math.degrees(rad) + 90.0))))

    def _update_readout(self, joint_name: str) -> None:
        rad = self.joint_vars[joint_name].get()
        deg = self._rad_to_servo_deg(rad)
        self.readout_labels[joint_name].config(text=f'{rad:+.2f} rad  ({deg:3d} deg)')

    def _on_duration_change(self, _val: str) -> None:
        self.duration_label.config(text=f'{self.duration_var.get():.1f} s')

    def _on_slider_change(self, joint_name: str) -> None:
        self._update_readout(joint_name)
        if self._suppress_callback or not self.live_publish_var.get():
            return
        now = time.monotonic()
        if now - self._last_live_publish >= self.MIN_LIVE_INTERVAL_SEC:
            self._last_live_publish = now
            self._publish_current(duration_override=min(self.duration_var.get(), 0.25))

    def _publish_current(self, duration_override: float | None = None) -> None:
        positions = [self.joint_vars[name].get() for name in self.node.joint_names]
        duration = self.duration_var.get() if duration_override is None else duration_override
        self.node.send_pose(positions, duration)
        pos_str = ', '.join(f'{p:+.2f}' for p in positions)
        self.status_var.set(f'Published [{pos_str}] rad (t={duration:.2f}s) -> {self.node.topic}')

    def _apply_preset(self, label: str, pose: List[float]) -> None:
        self._suppress_callback = True
        try:
            for name, val in zip(self.node.joint_names, pose):
                self.joint_vars[name].set(val)
                self._update_readout(name)
        finally:
            self._suppress_callback = False

        duration = max(1.0, self.duration_var.get())
        self.node.send_pose(pose[: len(self.node.joint_names)], duration)
        self.status_var.set(f'Preset "{label}" sent (t={duration:.1f}s) -> {self.node.topic}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmGuiNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    ArmControlApp(root, node)

    def _on_close() -> None:
        root.quit()
        root.destroy()

    root.protocol('WM_DELETE_WINDOW', _on_close)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
