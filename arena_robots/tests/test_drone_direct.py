import math

import pytest

from arena_robots.drone_direct import velocity_command


def test_velocity_command_rotates_into_the_base_frame_and_limits_speed():
    command = velocity_command((0.0, 0.0, 1.0, math.pi / 2), (3.0, 4.0, 3.0, math.pi), 1.0, 2.0, 0.5, 0.8)
    assert (command.linear.x, command.linear.y) == pytest.approx((1.6, -1.2))
    assert command.linear.z == pytest.approx(0.5)
    assert command.angular.z == pytest.approx(0.8)


def test_velocity_command_descends_and_wraps_yaw():
    command = velocity_command((0.0, 0.0, 2.0, -3.1), (0.0, 0.0, 0.0, 3.1), 1.0, 2.0, 0.5, 0.8)
    assert (command.linear.x, command.linear.y) == (0.0, 0.0)
    assert command.linear.z == pytest.approx(-0.5)
    assert command.angular.z == pytest.approx(6.2 - math.tau)
