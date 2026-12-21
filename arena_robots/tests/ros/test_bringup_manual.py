"""Tests for arena_robots.bringup.mobile.manual - ManualBringup."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import pytest


@pytest.fixture
def robot(temp_robot_dir: Callable[..., Path]) -> object:
    from arena_robots.Robot import RobotView

    return RobotView(temp_robot_dir(model_params={"base_frame": "base_link"}, mobile_cap={"odom_frame": "odom"}, name="test_robot"))


def test_a_launch_with_a_screen_opens_the_steering_window_on_the_robot_cmd_vel(robot):
    from arena_robots.bringup.mobile.manual import ManualBringup

    (node,) = ManualBringup(robot=robot, namespace="/robot1")._launch_actions(headless=False)
    assert node.node_executable == "rqt_robot_steering"


def test_a_headless_launch_opens_no_steering_window(robot):
    from arena_robots.bringup.mobile.manual import ManualBringup

    assert ManualBringup(robot=robot, namespace="/robot1")._launch_actions(headless=True) == []
