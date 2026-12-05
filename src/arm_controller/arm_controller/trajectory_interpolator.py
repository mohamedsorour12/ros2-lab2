"""Pure-Python multi-point joint trajectory interpolator."""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Sequence, Tuple

DEFAULT_JOINT_NAMES: Tuple[str, ...] = ('joint1', 'joint2', 'joint3', 'joint4')
DEFAULT_MIN_RAD: float = -math.pi / 2.0
DEFAULT_MAX_RAD: float = math.pi / 2.0


def clamp(value: float, low: float, high: float) -> float:
    """Clamp value into the inclusive interval [low, high]."""
    return max(low, min(high, value))


class TrajectoryInterpolator:
    """Linearly interpolates JointTrajectory waypoints over time_from_start.

    Supports both full-arm trajectories and partial joint_names lists
    (unspecified joints hold their last commanded positions).
    """

    def __init__(
        self,
        joint_names: Sequence[str] = DEFAULT_JOINT_NAMES,
        min_rad: float = DEFAULT_MIN_RAD,
        max_rad: float = DEFAULT_MAX_RAD,
    ) -> None:
        self.joint_names: Tuple[str, ...] = tuple(joint_names)
        self.min_rad: float = min_rad
        self.max_rad: float = max_rad
        self._current: Dict[str, float] = {name: 0.0 for name in self.joint_names}
        self._waypoints: List[Tuple[float, Dict[str, float]]] = []
        self._start_time: float = 0.0

    @property
    def current_positions(self) -> Dict[str, float]:
        return dict(self._current)

    def set_trajectory(
        self,
        msg_joint_names: Sequence[str],
        points: Iterable[Tuple[float, Sequence[float]]],
        start_time: float,
    ) -> bool:
        """Load a new trajectory starting at start_time (seconds).

        Each item in points must be (time_from_start_sec, positions_sequence).
        Returns True if at least one valid point was accepted.
        """
        raw_points = list(points)
        if not msg_joint_names or not raw_points:
            return False

        # Snapshot current positions as the starting state at t = 0
        running_state = dict(self._current)
        parsed_waypoints: List[Tuple[float, Dict[str, float]]] = []

        for t_sec, positions in raw_points:
            if len(positions) < len(msg_joint_names):
                continue
            target_state = dict(running_state)
            for name, pos in zip(msg_joint_names, positions):
                if name in target_state:
                    target_state[name] = clamp(float(pos), self.min_rad, self.max_rad)
            t_clamped = max(0.0, float(t_sec))
            parsed_waypoints.append((t_clamped, target_state))
            running_state = target_state

        if not parsed_waypoints:
            return False

        parsed_waypoints.sort(key=lambda item: item[0])

        # If the first waypoint is at t > 0, prepend current pose at t = 0 for smooth ramp
        if parsed_waypoints[0][0] > 0.0:
            self._waypoints = [(0.0, dict(self._current))] + parsed_waypoints
        else:
            self._waypoints = parsed_waypoints
            self._current = dict(parsed_waypoints[0][1])

        self._start_time = float(start_time)
        return True

    def sample(self, now_sec: float) -> Dict[str, float]:
        """Evaluate and update joint positions at time now_sec."""
        if not self._waypoints:
            return dict(self._current)

        elapsed = max(0.0, float(now_sec) - self._start_time)

        # Past the final waypoint -> hold final target and clear active queue
        last_t, last_pose = self._waypoints[-1]
        if elapsed >= last_t:
            self._current = dict(last_pose)
            self._waypoints = []
            return dict(self._current)

        # Find enclosing segment [t0, t1]
        for idx in range(len(self._waypoints) - 1):
            t0, pose0 = self._waypoints[idx]
            t1, pose1 = self._waypoints[idx + 1]
            if t0 <= elapsed <= t1:
                dt = t1 - t0
                alpha = (elapsed - t0) / dt if dt > 1e-9 else 1.0
                for name in self.joint_names:
                    self._current[name] = pose0[name] + alpha * (pose1[name] - pose0[name])
                return dict(self._current)

        return dict(self._current)
