from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from arena_robots.assembly import AssemblySpec, RequestPart
from arena_robots.catalog import ComponentSpec
from arena_robots.Robot import RobotIdentifier
from arena_robots.sensor_geometry import sensor_geometry
from arena_robots.served_urdf import canonical

PKG = Path(__file__).resolve().parents[2] / "arena_robots"
ROBOTS_DIR = PKG / "robots"
ALL_ROBOTS = sorted(p.name for p in ROBOTS_DIR.iterdir() if (p / "model_params.yaml").is_file())
COMPONENTS = sorted(p.parent.relative_to(PKG / "components").as_posix() for p in (PKG / "components").glob("*/*/component.yaml"))
ASSEMBLIES = {p.parent.name: AssemblySpec.parse(yaml.safe_load(p.read_text()) or {}) for p in sorted(ROBOTS_DIR.glob("*/assembly.yaml"))}
_RANGING = {"laserscan", "pointcloud"}
_CAMERAS = {"camera", "rgbd_camera", "depth_camera"}
_OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)


def _frame_violations(urdf: str) -> list[str]:
    """Sensors whose stamped frame is not where the simulators place them."""
    root = ET.fromstring(urdf)
    links = {link.get("name") for link in root.findall("link")}
    joints = {joint.find("child").get("link"): joint for joint in root.findall("joint")}
    found = []
    for gazebo in root.iter("gazebo"):
        reference = gazebo.get("reference")
        for sensor in gazebo.iter("sensor"):
            name = sensor.get("name")
            if reference not in links:
                found.append(f"{name}: reference {reference} is not a link")
                continue
            pose = [float(v) for v in (sensor.findtext("pose") or "0 0 0 0 0 0").split()]
            if any(abs(v) > 1e-9 for v in pose):
                found.append(f"{name}: posed {pose} off its frame {reference}")
            if sensor.get("type") not in _CAMERAS:
                continue
            optical = f"{reference.removesuffix('_frame')}_optical_frame"
            joint = joints.get(optical)
            if joint is None or joint.find("parent").get("link") != reference:
                found.append(f"{name}: no optical frame {optical} under {reference}")
                continue
            origin = joint.find("origin")
            xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()] if origin is not None else [0.0] * 3
            rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()] if origin is not None else [0.0] * 3
            if any(abs(v) > 1e-9 for v in xyz) or rpy != pytest.approx(_OPTICAL_RPY):
                found.append(f"{name}: optical frame {optical} at xyz {xyz} rpy {rpy}")
    return found


@pytest.mark.parametrize("robot", [robot for robot in ASSEMBLIES if robot != "fr3"])
def test_caps_laser_matches_the_rendered_lidar(robot):
    view = RobotIdentifier(robot).resolve_sync()
    laser = view.mobile.laser
    scan = next(s for s in view.effective_sensors({}) if str(s.type) == "laserscan")
    shape = sensor_geometry(view, {})[scan.sensor]
    fov = laser.angle.max - laser.angle.min
    assert fov == pytest.approx(shape.horizontal_fov, abs=1e-4)
    assert laser.num_beams == shape.samples
    assert laser.range == pytest.approx(shape.max_range)
    assert laser.update_rate == int(shape.update_rate)
    assert abs(laser.angle.increment * (laser.num_beams - 1) - fov) <= laser.angle.increment + 1e-6


@pytest.mark.parametrize("robot", ALL_ROBOTS)
def test_rendered_urdf_geometry_covers_every_ranging_sensor(robot, require_installed):
    pytest.importorskip("xacro")
    require_installed(robot)
    view = RobotIdentifier(robot).resolve_sync()
    shapes = sensor_geometry(view, {})
    backing = {s.sensor for s in view.effective_sensors({}) if str(s.type) in _RANGING}
    assert backing <= set(shapes), sorted(backing - set(shapes))


@pytest.mark.parametrize("robot", ALL_ROBOTS)
def test_rendered_sensors_sit_on_their_stamped_frames(robot, require_installed):
    pytest.importorskip("xacro")
    require_installed(robot)
    assert _frame_violations(canonical(RobotIdentifier(robot).resolve_sync(), {})) == []


@pytest.mark.parametrize("component", [c for c in COMPONENTS if c.startswith("camera/")])
def test_camera_components_sit_on_their_stamped_frames(component, require_installed):
    pytest.importorskip("xacro")
    part, name = component.split("/")
    spec = ComponentSpec.from_yaml(PKG / "components" / component / "component.yaml")
    variant = spec.variants[0] if spec.variants else name
    host = _host(part, variant)
    if host is None:
        pytest.skip(f"no robot mounts {component}")
    robot, mount = host
    require_installed(robot)
    assert _frame_violations(canonical(RobotIdentifier(robot).resolve_sync(), {part: [RequestPart(variant=variant, mount=mount)]})) == []


@pytest.mark.parametrize("robot", ALL_ROBOTS)
def test_pinned_default_request_renders_like_the_defaults(robot, require_installed):
    pytest.importorskip("xacro")
    require_installed(robot)
    view = RobotIdentifier(robot).resolve_sync()
    resolved = view._resolved({})
    if resolved is None:
        pytest.skip(f"{robot} has no assembly.yaml")
    pinned: dict[str, list[RequestPart]] = {}
    for placement in resolved.placements:
        pinned.setdefault(placement.type, []).append(RequestPart(variant=placement.variant, mount=placement.mount.name, overrides=placement.overrides))
    assert sensor_geometry(view, pinned) == sensor_geometry(view, {})


def _dangling_parents(urdf: str) -> list[str]:
    root = ET.fromstring(urdf)
    links = {link.get("name") for link in root.iter("link")}
    return sorted({parent.get("link") for joint in root.iter("joint") for parent in joint.iter("parent")} - links)


def _prefixed_host(part: str, variant: str, robot_local: bool) -> tuple[str, str] | None:
    """A robot with a frame prefix and an unchained mount taking the part, one whose defaults place it for a robot-local include."""
    for name, spec in ASSEMBLIES.items():
        if spec.prefix and (not robot_local or any(default.variant == variant for default in spec.defaults.get(part, []))):
            for mount in spec.mounts.values():
                if part in mount.accepts and mount.chained_parent is None:
                    return name, mount.name
    return None


def _host(part: str, variant: str) -> tuple[str, str] | None:
    """A robot and unchained mount for the part, one whose defaults place the variant first."""
    for name, spec in ASSEMBLIES.items():
        for default in spec.defaults.get(part, []):
            if default.variant == variant and default.mount is not None:
                return name, default.mount
    for name, spec in ASSEMBLIES.items():
        for mount in spec.mounts.values():
            if part in mount.accepts and mount.chained_parent is None:
                return name, mount.name
    return None


@pytest.mark.parametrize("component", COMPONENTS)
def test_component_on_a_prefixed_chassis_hangs_off_its_prefixed_parent(component, require_installed):
    pytest.importorskip("xacro")
    part, name = component.split("/")
    spec = ComponentSpec.from_yaml(PKG / "components" / component / "component.yaml")
    variant = spec.variants[0] if spec.variants else name
    host = _prefixed_host(part, variant, not spec.xacro_include.startswith("$(") and not Path(spec.xacro_include).is_absolute())
    if host is None:
        pytest.skip(f"no robot with a frame prefix mounts {component}")
    robot, mount = host
    require_installed(robot)
    require_installed(component)
    assert _dangling_parents(canonical(RobotIdentifier(robot).resolve_sync(), {part: [RequestPart(variant=variant, mount=mount)]})) == []
