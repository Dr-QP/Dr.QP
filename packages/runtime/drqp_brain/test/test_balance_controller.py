#!/usr/bin/env python3
#
# Copyright (c) 2017-2026 Anton Matosov
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

from drqp_brain.balance_controller import (
    apply_imu_balance,
    BASE_CENTER_TO_IMU_ROTATION,
    body_tilt_from_imu,
    smooth_balance_correction,
)
from drqp_kinematics.geometry import Point3D
from geometry_msgs.msg import Quaternion
import pytest
from scipy.spatial.transform import Rotation as R


def make_quaternion_msg(rotation: R) -> Quaternion:
    x, y, z, w = rotation.as_quat()
    return Quaternion(x=x, y=y, z=z, w=w)


def imu_orientation_for_body(body_in_world: R) -> Quaternion:
    """Build the raw IMU sensor-frame quaternion for a given body attitude."""
    return make_quaternion_msg(body_in_world * BASE_CENTER_TO_IMU_ROTATION)


def test_body_tilt_from_imu_returns_base_center_roll_and_pitch():
    base_in_world = R.from_euler('xyz', [0.18, -0.12, 0.41], degrees=False)

    tilt = body_tilt_from_imu(imu_orientation_for_body(base_in_world))

    assert tilt.x == pytest.approx(0.18)
    assert tilt.y == pytest.approx(-0.12)
    assert tilt.z == pytest.approx(0.0)


def test_body_tilt_from_imu_is_zero_for_level_body():
    tilt = body_tilt_from_imu(imu_orientation_for_body(R.identity()))

    assert tilt.x == pytest.approx(0.0)
    assert tilt.y == pytest.approx(0.0)
    assert tilt.z == pytest.approx(0.0)


def test_body_tilt_from_imu_ignores_yaw_when_extracting_body_tilt():
    tilt = body_tilt_from_imu(
        imu_orientation_for_body(R.from_euler('xyz', [0.07, -0.09, 0.2], degrees=False))
    )

    assert tilt.x == pytest.approx(0.07)
    assert tilt.y == pytest.approx(-0.09)
    assert tilt.z == pytest.approx(0.0)


def test_apply_imu_balance_cancels_tilt_and_preserves_yaw():
    balanced = apply_imu_balance(
        Point3D([0.0, 0.0, 0.20]),
        Point3D([0.10, -0.15, 0.30]),
    )
    balanced_rotation = R.from_rotvec(balanced.numpy())
    expected_rotation = R.from_euler('xyz', [-0.10, 0.15, 0.0], degrees=False) * R.from_rotvec(
        [0.0, 0.0, 0.20]
    )

    assert balanced_rotation.as_matrix() == pytest.approx(expected_rotation.as_matrix())


def test_apply_imu_balance_clamps_large_tilt():
    balanced = apply_imu_balance(
        Point3D([0.0, 0.0, 0.4]),
        Point3D([1.0, -1.0, 0.0]),
        gain=1.0,
        max_tilt_rad=0.25,
    )
    balanced_rotation = R.from_rotvec(balanced.numpy())
    expected_rotation = R.from_euler('xyz', [-0.25, 0.25, 0.0], degrees=False) * R.from_rotvec(
        [0.0, 0.0, 0.4]
    )

    assert balanced_rotation.as_matrix() == pytest.approx(expected_rotation.as_matrix())


def test_apply_imu_balance_clamps_applied_correction_after_gain_issue356():
    balanced = apply_imu_balance(
        Point3D([0.0, 0.0, 0.0]),
        Point3D([0.3, -0.3, 0.0]),
        gain=2.0,
        max_tilt_rad=0.25,
    )
    balanced_rotation = R.from_rotvec(balanced.numpy())
    expected_rotation = R.from_euler('xyz', [-0.25, 0.25, 0.0], degrees=False)

    assert balanced_rotation.as_matrix() == pytest.approx(expected_rotation.as_matrix(), abs=1e-7)


def test_apply_imu_balance_holds_captured_target_orientation_issue356():
    balanced = apply_imu_balance(
        Point3D([0.0, 0.0, 0.20]),
        Point3D([0.18, -0.02, 0.0]),
        target_body_tilt=Point3D([0.12, -0.08, 0.0]),
    )
    balanced_rotation = R.from_rotvec(balanced.numpy())
    expected_rotation = R.from_euler('xyz', [-0.06, -0.06, 0.0], degrees=False) * R.from_rotvec(
        [0.0, 0.0, 0.20]
    )

    assert balanced_rotation.as_matrix() == pytest.approx(expected_rotation.as_matrix(), abs=1e-7)


@pytest.mark.parametrize(
    ('roll', 'pitch'),
    [
        (+0.10, 0.0),
        (-0.10, 0.0),
        (0.0, +0.10),
        (0.0, -0.10),
        (+0.06, +0.06),
        (+0.06, -0.06),
        (-0.06, +0.06),
        (-0.06, -0.06),
    ],
)
def test_stationary_correction_covers_axes_diagonals_and_signs(roll, pitch):
    """Own correction symmetry in fast math tests instead of Gazebo cases."""
    measured_tilt = body_tilt_from_imu(
        imu_orientation_for_body(R.from_euler('xyz', [roll, pitch, 0.0]))
    )

    correction = apply_imu_balance(
        Point3D([0.0, 0.0, 0.0]),
        measured_tilt,
        gain=1.0,
        max_tilt_rad=1.0,
    )

    expected = R.from_euler('xyz', [-roll, -pitch, 0.0])
    assert R.from_rotvec(correction.numpy()).as_matrix() == pytest.approx(
        expected.as_matrix(), abs=1e-7
    )


@pytest.mark.parametrize('board', [(0.10, 0.0), (0.0, 0.10), (0.06, 0.06)])
def test_smoothed_correction_settles_with_a_delay(board):
    """Close the loop through a delay of a few ticks, as the servos cause."""
    level = Point3D([0.0, 0.0, 0.0])
    correction = level
    delayed = [level] * 3
    body = Point3D([*board, 0.0])
    history = []
    for _ in range(100):
        body = Point3D([*board, 0.0]) + delayed.pop(0)
        requested = apply_imu_balance(level, body, gain=2.0, max_tilt_rad=0.15)
        correction = smooth_balance_correction(
            correction, requested, dt=0.04, time_constant_sec=0.5
        )
        delayed.append(correction)
        history.append((float(body.x), float(body.y)))

    # A proportional gain of 2 leaves a third of the tilt.
    for roll, pitch in history[-50:]:
        assert roll == pytest.approx(board[0] / 3, abs=0.002)
        assert pitch == pytest.approx(board[1] / 3, abs=0.002)
