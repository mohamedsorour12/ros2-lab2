"""Angle conversion, clamping, and serial packet framing for the 2-servo Arduino Nano bridge.

Wire protocol (ASCII over USB serial at 115200 baud, 8N1):
    S,<servo1_deg>,<servo2_deg>\n

Where each <servoN_deg> is an integer clamped to [0, 180]:
  - servo1_deg -> joint1 (Base rotation, Arduino Nano pin D9)
  - servo2_deg -> joint2 (Shoulder / L2 pitch, Arduino Nano pin D10)

Example:
    S,147,119\n
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

SERVO_MIN_DEG: int = 0
SERVO_MAX_DEG: int = 180
FRAME_PREFIX: str = 'S'
DEFAULT_SERVO_JOINT_NAMES: Tuple[str, ...] = ('joint1', 'joint2')


def radians_to_servo_deg(
    rad: float,
    zero_offset_deg: float = 90.0,
    invert: bool = False,
    min_deg: int = SERVO_MIN_DEG,
    max_deg: int = SERVO_MAX_DEG,
) -> int:
    """Convert a URDF joint angle in radians into a clamped integer servo angle [0, 180]."""
    deg_delta = math.degrees(float(rad))
    if invert:
        deg_delta = -deg_delta
    raw_deg = zero_offset_deg + deg_delta
    clamped = max(float(min_deg), min(float(max_deg), raw_deg))
    return int(round(clamped))


def encode_servo_frame(angles_deg: Sequence[int]) -> bytes:
    """Encode clamped integer servo angles as an ASCII CSV serial packet."""
    clamped = [max(SERVO_MIN_DEG, min(SERVO_MAX_DEG, int(a))) for a in angles_deg]
    payload = FRAME_PREFIX + ',' + ','.join(str(a) for a in clamped) + '\n'
    return payload.encode('ascii')


def decode_servo_frame(line: str, expected_count: int = 2) -> Optional[Tuple[int, ...]]:
    """Parse an ASCII servo command frame (mirroring the Arduino Nano parser).

    Returns a tuple of clamped integer degrees, or None if the frame is malformed.
    """
    stripped = line.strip()
    if not stripped:
        return None
    parts = stripped.split(',')
    if parts[0] != FRAME_PREFIX or len(parts) != 1 + expected_count:
        return None
    values: List[int] = []
    for token in parts[1 : 1 + expected_count]:
        try:
            val = int(token)
        except ValueError:
            return None
        values.append(max(SERVO_MIN_DEG, min(SERVO_MAX_DEG, val)))
    return tuple(values)
