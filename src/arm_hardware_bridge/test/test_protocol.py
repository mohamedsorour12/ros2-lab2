"""Unit tests for the Arduino Nano 2-servo serial protocol and angle conversion."""

import math

from arm_hardware_bridge.protocol import (
    decode_servo_frame,
    encode_servo_frame,
    radians_to_servo_deg,
)


def test_radians_to_servo_deg_standard():
    assert radians_to_servo_deg(0.0) == 90
    assert radians_to_servo_deg(math.pi / 2.0) == 180
    assert radians_to_servo_deg(-math.pi / 2.0) == 0
    assert radians_to_servo_deg(1.0) == 147  # 90 + 57.2958 -> 147
    assert radians_to_servo_deg(0.5) == 119  # 90 + 28.6479 -> 119


def test_radians_to_servo_deg_clamping_and_invert():
    assert radians_to_servo_deg(10.0) == 180
    assert radians_to_servo_deg(-10.0) == 0
    assert radians_to_servo_deg(math.pi / 4.0, invert=True) == 45
    assert radians_to_servo_deg(-math.pi / 4.0, invert=True) == 135


def test_encode_and_decode_roundtrip():
    frame = encode_servo_frame([147, 119])
    assert frame == b'S,147,119\n'
    assert decode_servo_frame(frame.decode('ascii')) == (147, 119)


def test_encode_clamps_out_of_range():
    assert encode_servo_frame([-20, 250]) == b'S,0,180\n'


def test_decode_rejects_malformed():
    assert decode_servo_frame('') is None
    assert decode_servo_frame('X,90,90\n') is None
    assert decode_servo_frame('S,90\n') is None
    assert decode_servo_frame('S,90,90,90\n') is None
    assert decode_servo_frame('S,90,abc\n') is None
