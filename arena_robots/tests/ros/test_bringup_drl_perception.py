"""DrlBringup.perception_action launches a detector and the perception node; robot.mobile.detector picks the detector."""

from __future__ import annotations

from types import SimpleNamespace
from typing import cast

import pytest
from arena_robots.bringup.mobile.drl import DrlBringup, detector_sensor, load_detector
from arena_robots.Robot import RobotView
from arena_robots.Sensor import SensorSpec

NS = "/arena/env_0/arena_env_node/jackal"


def _bringup() -> DrlBringup:
    return DrlBringup(robot=cast(RobotView, SimpleNamespace(name="jackal")), namespace=NS)


def _dr_spaam() -> tuple[str, dict]:
    try:
        return load_detector("dr_spaam")
    except RuntimeError:
        pytest.skip("arena_detectors_dr_spaam not built")


def _lidar() -> list[SensorSpec]:
    return [
        SensorSpec(name="camera", type="image", topic="${namespace}/camera/image", frame="camera"),
        SensorSpec(name="lidar", type="laserscan", topic="${namespace}/lidar", frame="lidar_link"),
    ]


def test_unknown_detector_is_rejected():
    with pytest.raises(RuntimeError, match="arena_detectors_oracle"):
        load_detector("oracle")


def test_dr_spaam_manifest_reads_the_laserscan():
    _prefix, manifest = _dr_spaam()

    assert manifest["sensor"] == "laserscan"
    assert manifest["script"] == "detector_node.py"


def test_detector_gets_the_robots_sensor_of_its_type():
    assert detector_sensor(_lidar(), "laserscan", "dr_spaam").name == "lidar"


def test_robot_without_the_detectors_sensor_is_rejected():
    sensors = [SensorSpec(name="camera", type="image", topic="${namespace}/camera/image", frame="camera")]

    with pytest.raises(ValueError, match="laserscan"):
        detector_sensor(sensors, "laserscan", "dr_spaam")


def test_perception_action_includes_the_perception_launch_with_the_detector_and_its_sensor():
    _dr_spaam()

    action = _bringup().perception_action(use_sim_time=True, sensors=_lidar(), detector="dr_spaam")

    args = dict(action.launch_arguments)
    assert args["namespace"] == NS
    assert args["use_sim_time"] == "true"
    assert args["detector"] == "dr_spaam"
    assert args["detector_python"].endswith("arena_detectors_dr_spaam/venv/bin/python")
    assert args["detector_script"].endswith("arena_detectors_dr_spaam/detector_node.py")
    assert args["input_topic"] == f"{NS}/lidar"
