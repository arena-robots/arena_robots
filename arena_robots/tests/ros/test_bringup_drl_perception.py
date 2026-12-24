"""DrlBringup.perception_action launches a detector and the perception node; robot.mobile.detector picks the detector."""

from __future__ import annotations

import json
from types import SimpleNamespace
from typing import cast

import pytest
from arena_robots.bringup.mobile.drl import DrlBringup, detector_inputs, detector_sensor, load_detector, same_sensor_output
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


def _oakd() -> list[SensorSpec]:
    return [
        SensorSpec(name="lidar", type="laserscan", topic="${namespace}/lidar", frame="lidar_link", sensor="lidar"),
        SensorSpec(name="top_image", type="image", topic="${namespace}/top/image", frame="top_rgb_camera_frame", sensor="top"),
        SensorSpec(name="top_points", type="pointcloud", topic="${namespace}/top/points", frame="top_rgb_camera_frame", sensor="top"),
    ]


def test_unknown_detector_is_rejected():
    with pytest.raises(RuntimeError, match="arena_detectors_oracle"):
        load_detector("oracle")


def test_a_detector_without_its_venv_is_rejected(tmp_path, monkeypatch):
    index = tmp_path / "share" / "ament_index" / "resource_index" / "packages"
    index.mkdir(parents=True)
    (index / "arena_detectors_bare").touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))

    with pytest.raises(RuntimeError, match="arena rebuild arena_detectors_bare"):
        load_detector("bare")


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


def test_a_camera_detector_gets_the_point_cloud_of_the_same_camera():
    sensors = _oakd()
    camera = detector_sensor(sensors, "image", "rtdetr")

    assert same_sensor_output(sensors, camera, "pointcloud", "rtdetr").name == "top_points"


def test_a_camera_without_a_point_cloud_is_rejected():
    sensors = [s for s in _oakd() if s.name != "top_points"]
    camera = detector_sensor(sensors, "image", "rtdetr")

    with pytest.raises(ValueError, match="pointcloud"):
        same_sensor_output(sensors, camera, "pointcloud", "rtdetr")


def test_camera_detector_inputs_are_the_image_and_points_of_one_camera():
    manifest = {"sensor": "image", "same_sensor": {"points_topic": "pointcloud"}}

    inputs = detector_inputs(_oakd(), manifest, "rtdetr", NS)

    assert inputs == {"input_topic": f"{NS}/top/image", "points_topic": f"{NS}/top/points"}


def test_perception_action_includes_the_perception_launch_with_the_detector_and_its_sensor():
    _dr_spaam()

    action = _bringup().perception_action(use_sim_time=True, sensors=_lidar(), detector="dr_spaam")

    args = dict(action.launch_arguments)
    assert args["namespace"] == NS
    assert args["use_sim_time"] == "true"
    assert args["detector"] == "dr_spaam"
    assert args["detector_python"].endswith("arena_detectors_dr_spaam/venv/bin/python")
    assert args["detector_script"].endswith("arena_detectors_dr_spaam/detector_node.py")
    assert json.loads(args["detector_inputs_json"]) == {"input_topic": f"{NS}/lidar"}
