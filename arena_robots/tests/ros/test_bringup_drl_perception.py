"""DrlBringup.perception_action launches the DR-SPAAM detector and the perception node on the robot's lidar."""

from __future__ import annotations

from types import SimpleNamespace
from typing import cast

import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from arena_robots.bringup.mobile.drl import DrlBringup
from arena_robots.Robot import RobotView
from arena_robots.Sensor import SensorSpec

NS = "/arena/env_0/arena_env_node/jackal"


def _bringup() -> DrlBringup:
    return DrlBringup(robot=cast(RobotView, SimpleNamespace(name="jackal")), namespace=NS)


def _dr_spaam_built() -> None:
    try:
        get_package_prefix("arena_detectors_dr_spaam")
    except PackageNotFoundError:
        pytest.skip("arena_detectors_dr_spaam not built")


def test_perception_action_includes_the_perception_launch_with_the_robots_lidar():
    _dr_spaam_built()
    sensors = [
        SensorSpec(name="camera", type="image", topic="${namespace}/camera/image", frame="camera"),
        SensorSpec(name="lidar", type="laserscan", topic="${namespace}/lidar", frame="lidar_link"),
    ]

    action = _bringup().perception_action(use_sim_time=True, sensors=sensors)

    args = dict(action.launch_arguments)
    assert args["namespace"] == NS
    assert args["use_sim_time"] == "true"
    assert args["detector_python"].endswith("arena_detectors_dr_spaam/venv/bin/python")
    assert args["detector_script"].endswith("arena_detectors_dr_spaam/detector_node.py")
    assert args["scan_topic"] == f"{NS}/lidar"


def test_robot_without_a_lidar_is_rejected():
    _dr_spaam_built()
    sensors = [SensorSpec(name="camera", type="image", topic="${namespace}/camera/image", frame="camera")]

    with pytest.raises(ValueError, match="2D lidar"):
        _bringup().perception_action(use_sim_time=True, sensors=sensors)
