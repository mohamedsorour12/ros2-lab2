"""Unit tests for TrajectoryInterpolator."""

import math

from arm_controller.trajectory_interpolator import TrajectoryInterpolator, clamp


def test_clamp_bounds():
    assert clamp(2.5, -1.5, 1.5) == 1.5
    assert clamp(-3.0, -1.5, 1.5) == -1.5
    assert clamp(0.4, -1.5, 1.5) == 0.4


def test_single_point_interpolation():
    interp = TrajectoryInterpolator()
    accepted = interp.set_trajectory(
        msg_joint_names=['joint1', 'joint2'],
        points=[(2.0, [1.0, 0.5])],
        start_time=10.0,
    )
    assert accepted is True

    # Halfway through the 2s move
    mid = interp.sample(11.0)
    assert math.isclose(mid['joint1'], 0.5, abs_tol=1e-6)
    assert math.isclose(mid['joint2'], 0.25, abs_tol=1e-6)
    assert math.isclose(mid['joint3'], 0.0, abs_tol=1e-6)
    assert math.isclose(mid['joint4'], 0.0, abs_tol=1e-6)

    # At completion
    end = interp.sample(12.0)
    assert math.isclose(end['joint1'], 1.0, abs_tol=1e-6)
    assert math.isclose(end['joint2'], 0.5, abs_tol=1e-6)


def test_multi_point_interpolation_and_clamping():
    interp = TrajectoryInterpolator()
    interp.set_trajectory(
        msg_joint_names=['joint1', 'joint2', 'joint3', 'joint4'],
        points=[
            (1.0, [0.8, 0.4, -0.4, 3.0]),  # joint4 exceeds pi/2 -> clamped
            (2.0, [0.0, 0.8, 0.4, -3.0]),  # joint4 below -pi/2 -> clamped
        ],
        start_time=0.0,
    )

    at_1s = interp.sample(1.0)
    assert math.isclose(at_1s['joint1'], 0.8, abs_tol=1e-6)
    assert math.isclose(at_1s['joint4'], math.pi / 2.0, abs_tol=1e-6)

    at_1_5s = interp.sample(1.5)
    assert math.isclose(at_1_5s['joint1'], 0.4, abs_tol=1e-6)
    assert math.isclose(at_1_5s['joint2'], 0.6, abs_tol=1e-6)
    assert math.isclose(at_1_5s['joint3'], 0.0, abs_tol=1e-6)
    assert math.isclose(at_1_5s['joint4'], 0.0, abs_tol=1e-6)

    at_3s = interp.sample(3.0)
    assert math.isclose(at_3s['joint4'], -math.pi / 2.0, abs_tol=1e-6)


def test_zero_time_immediate_jump():
    interp = TrajectoryInterpolator()
    interp.set_trajectory(
        msg_joint_names=['joint1', 'joint3'],
        points=[(0.0, [0.75, -0.25])],
        start_time=5.0,
    )
    pos = interp.sample(5.0)
    assert math.isclose(pos['joint1'], 0.75, abs_tol=1e-6)
    assert math.isclose(pos['joint3'], -0.25, abs_tol=1e-6)
