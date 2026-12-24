from __future__ import annotations

import json
from pathlib import Path
from typing import ClassVar

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import Action
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.Sensor import SensorSpec, resolve_topic
from arena_robots.task_kinds import TaskKind


def _load_goto_pose_drl() -> type:
    from arena_robots.task_server_handlers.goto_pose._passthrough import GotoPoseHandlerDrl

    return GotoPoseHandlerDrl


def detector_package(name: str) -> str:
    """The ROS package of robot.mobile.detector:=<name>."""
    return f"arena_detectors_{name}"


def detector_python(prefix: str, package: str) -> Path:
    """Python of the detector package's venv."""
    return Path(prefix) / "lib" / package / "venv" / "bin" / "python"


def load_detector(name: str) -> tuple[str, dict]:
    """Install prefix and detector.yaml of robot.mobile.detector:=<name>, refused while it cannot run."""
    import yaml  # noqa: PLC0415

    package = detector_package(name)
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError as exc:
        raise RuntimeError(f"robot.mobile.detector:={name} needs the ROS package {package}: run 'git -C arena_planners submodule update --init detectors/{name}', then 'arena build {package}'") from exc
    if not detector_python(prefix, package).is_file():
        raise RuntimeError(f"robot.mobile.detector:={name} has no python at {detector_python(prefix, package)}: run 'arena rebuild {package}'")
    with open(f"{prefix}/share/{package}/detector.yaml") as fh:
        return prefix, yaml.safe_load(fh)


def detector_sensor(sensors: list[SensorSpec], wanted: str, detector: str) -> SensorSpec:
    """The robot's first sensor of the type the detector reads."""
    for sensor in sensors:
        if str(sensor.type) == wanted:
            return sensor
    raise ValueError(f"robot.mobile.detector:={detector} reads a {wanted!r} sensor, the robot has {sorted(str(s.type) for s in sensors)}")


def same_sensor_output(sensors: list[SensorSpec], sensor: SensorSpec, wanted: str, detector: str) -> SensorSpec:
    """The output of type wanted of the same device as sensor, e.g. the point cloud of a camera."""
    for other in sensors:
        if other.sensor is not None and other.sensor == sensor.sensor and str(other.type) == wanted:
            return other
    raise ValueError(f"robot.mobile.detector:={detector} needs the {wanted!r} output of sensor {sensor.name!r}, which it does not have")


def detector_inputs(sensors: list[SensorSpec], manifest: dict, detector: str, namespace: str) -> dict[str, str]:
    """The detector's input topic parameters: its sensor's topic, plus other outputs of that sensor (detector.yaml same_sensor)."""
    sensor = detector_sensor(sensors, manifest["sensor"], detector)
    inputs = {"input_topic": resolve_topic(sensor, namespace)}
    for param, wanted in manifest.get("same_sensor", {}).items():
        inputs[param] = resolve_topic(same_sensor_output(sensors, sensor, wanted, detector), namespace)
    return inputs


# mobile section sub-block of caps.yaml consumed by this bringup (key: "drl"):
#
#   drl:
#     planner: str            # required, planner name, e.g. drlvo
#     observations: dict      # optional, default {}, free-form obs pipeline overrides
#       aliases: dict[str, str]
#     rate: float             # optional, default 10.0, per-tick obs rate in Hz
#     obs_policy: str         # optional, default "lossless", "lossless" | "latest_only"
#     goal_topic: str         # optional, default ~/goal_pose
#     cmd_vel_topic: str      # optional, default ~/cmd_vel
#     global_planner: str     # optional, default "nav2/navfn", "<family>/<kind>" or "none"
#     namespace: str          # optional, default ""
#     use_sim_time: bool      # optional, default true
#
# The DrlAdapter (arena_runtime env/adapters/mobile/drl.py) owns subprocess lifecycle;
# this bringup spawns an optional global planner stack (nav2 planner_server-only by default).


@BringupMeta.attach(requires={"mobile"}, cap="mobile")
class DrlBringup(Bringup):
    kind = "drl"
    task_handlers: ClassVar[dict] = {TaskKind.GOTO_POSE: _load_goto_pose_drl}

    @property
    def _cfg(self) -> dict:
        return self.caps.mobile.sub("drl")

    @property
    def planner(self) -> str:
        v = self._cfg.get("planner")
        if not v:
            raise ValueError(f"drl bringup for '{self.robot.name}' missing required 'planner': set caps.yaml mobile 'drl.planner' or pass robot.mobile.planner:=<name>")
        return str(v)

    @property
    def observations(self) -> dict:
        v = self._cfg.get("observations", {})
        if not isinstance(v, dict):
            raise ValueError(f"drl bringup for '{self.robot.name}': 'drl.observations' must be a mapping")
        return v

    @property
    def rate(self) -> float:
        return float(self._cfg.get("rate", 10.0))

    @property
    def obs_policy(self) -> str:
        v = str(self._cfg.get("obs_policy", "lossless"))
        if v not in {"lossless", "latest_only"}:
            raise ValueError(f"drl bringup for '{self.robot.name}': 'drl.obs_policy' must be 'lossless' or 'latest_only'; got {v!r}")
        return v

    @property
    def goal_topic(self) -> str:
        v = self._cfg.get("goal_topic")
        return str(v) if v else self.namespace("goal_pose")

    @property
    def cmd_vel_topic(self) -> str:
        v = self._cfg.get("cmd_vel_topic")
        return str(v) if v else self.namespace("cmd_vel")

    def _launch_actions(
        self,
        *,
        use_sim_time: bool = True,
        frame: str = "",
        global_planner: str = "nav2/navfn",
        arena_env_node: str = "",
        **_: object,
    ) -> list[Action]:
        from arena_planners.resolver import (  # noqa: PLC0415
            ResolverError,
            resolve_global_planner,
            split_global_planner,
        )

        try:
            parsed = split_global_planner(global_planner)
        except ValueError as exc:
            raise RuntimeError(f"drl bringup for '{self.robot.name}': invalid mobile.global_planner: {exc}") from exc

        if parsed is None:
            return []

        family, kind = parsed
        try:
            launch_path, _metadata = resolve_global_planner(family)
        except ResolverError as exc:
            raise RuntimeError(f"drl bringup for '{self.robot.name}': {exc}") from exc

        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_path)),
                launch_arguments={
                    "robot": self.robot.name,
                    "namespace": self.namespace,
                    "use_sim_time": str(use_sim_time).lower(),
                    "frame": frame,
                    "base_frame": self.caps.body.base_frame,
                    "kind": kind,
                    "arena_env_node": arena_env_node,
                    **self.planner_launch_arguments(),
                }.items(),
            )
        ]

    def perception_action(self, *, use_sim_time: bool, sensors: list[SensorSpec], detector: str) -> Action:
        """robot.mobile.peds:=perceived: the detector and the perception node of this robot, which together publish <namespace>/perceived_peds."""
        prefix, manifest = load_detector(detector)
        package = detector_package(detector)
        launch_file = PathJoinSubstitution([FindPackageShare("arena_robots"), "launch", "adapters", "mobile", "drl_perception.launch.py"])
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                "namespace": self.namespace,
                "use_sim_time": str(use_sim_time).lower(),
                "detector": detector,
                # The detector runs its package venv's python directly: `ros2 run <pkg>` clears PYTHONPATH, which hides rclpy.
                "detector_python": str(detector_python(prefix, package)),
                "detector_script": f"{prefix}/share/{package}/{manifest['script']}",
                "detector_inputs_json": json.dumps(detector_inputs(sensors, manifest, detector, str(self.namespace))),
            }.items(),
        )
