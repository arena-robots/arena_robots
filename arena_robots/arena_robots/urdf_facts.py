"""Facts read from a rendered URDF: joint limits, servo gains, lidar block, mass, drive geometry, wheelbase and the ground outline and height of the base."""

from __future__ import annotations

import functools
import hashlib
import json
import logging
import math
import os
import struct
import tempfile
import typing
import xml.etree.ElementTree as ET
from collections.abc import Callable, Iterator, Mapping, Sequence
from pathlib import Path
from typing import Any

import attrs
import numpy as np
from ament_index_python.packages import PackageNotFoundError, get_package_share_path

if typing.TYPE_CHECKING:
    from arena_robots.Robot import RobotView

_LOGGER = logging.getLogger(__name__)
_LIDAR_TYPES = frozenset({"gpu_lidar", "gpu_ray", "ray", "lidar"})
_FULL_TURN = 2.0 * math.pi
_ARC_SEGMENTS = 16
_OWN_BINS = 1440
_OWN_CHUNK = 256
_VERTICAL = 0.9
_TOLERANCE = 1e-3
_DECIMALS = 6
DIFF_DRIVE = "diff_drive_controller/DiffDriveController"
MECANUM_DRIVE = "mecanum_drive_controller/MecanumDriveController"
SWERVE_DRIVE = "arena_swerve_controller/SwerveController"
OMNI_DRIVE = "arena_omni_drive_controller/OmniDriveController"
ACKERMANN_DRIVE = "ackermann_steering_controller/AckermannSteeringController"
DRIVE_CONTROLLER_TYPES = frozenset({DIFF_DRIVE, MECANUM_DRIVE, SWERVE_DRIVE, OMNI_DRIVE, ACKERMANN_DRIVE})
HOLONOMIC_DRIVES = frozenset({MECANUM_DRIVE, SWERVE_DRIVE, OMNI_DRIVE})
DRIVE_TOPICS = {DIFF_DRIVE: ("cmd_vel", "odom"), MECANUM_DRIVE: ("reference", "odometry"), SWERVE_DRIVE: ("cmd_vel", "odometry"), OMNI_DRIVE: ("cmd_vel", "odometry"), ACKERMANN_DRIVE: ("reference", "odometry")}
DriveGeometry = dict[str, float | list[float]]
_MECANUM_JOINTS = ("front_left_wheel_command_joint_name", "front_right_wheel_command_joint_name", "rear_left_wheel_command_joint_name", "rear_right_wheel_command_joint_name")


@attrs.frozen
class JointLimit:
    lower: float | None
    upper: float | None
    velocity: float | None
    effort: float | None


def source(view: RobotView) -> Path:
    """The robot's own top-level URDF xacro."""
    return view.path / "urdf" / f"{view.name}.urdf.xacro"


def _floats(text: str | None, count: int, default: float = 0.0) -> list[float]:
    if text is None or not text.split():
        return [default] * count
    return [float(token) for token in text.split()]


def _optional_float(element: ET.Element, name: str) -> float | None:
    value = element.get(name)
    return None if value is None else float(value)


def _transform(origin: ET.Element | None) -> np.ndarray:
    matrix = np.eye(4)
    if origin is None:
        return matrix
    x, y, z = _floats(origin.get("xyz"), 3)
    roll, pitch, yaw = _floats(origin.get("rpy"), 3)
    rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]])
    ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    matrix[:3, :3] = rz @ ry @ rx
    matrix[:3, 3] = (x, y, z)
    return matrix


def joint_limits(urdf: str) -> dict[str, JointLimit]:
    """Limits of every joint by name, None for the attributes a joint does not declare."""
    out: dict[str, JointLimit] = {}
    for joint in ET.fromstring(urdf).findall("joint"):
        name = joint.get("name")
        if name is None:
            continue
        limit = joint.find("limit")
        if limit is None:
            out[name] = JointLimit(None, None, None, None)
            continue
        out[name] = JointLimit(_optional_float(limit, "lower"), _optional_float(limit, "upper"), _optional_float(limit, "velocity"), _optional_float(limit, "effort"))
    return out


def chain_joints(urdf: str, base_link: str, tip_link: str) -> list[str]:
    """Names of the non-fixed joints between ``base_link`` and its descendant ``tip_link``, base first."""
    parents = {child.get("link"): (joint, parent.get("link")) for joint in ET.fromstring(urdf).findall("joint") if (child := joint.find("child")) is not None and (parent := joint.find("parent")) is not None}
    out: list[str] = []
    link = tip_link
    while link != base_link:
        if link not in parents:
            raise ValueError(f"link {tip_link!r} is not below {base_link!r}")
        joint, link = parents[link]
        if joint.get("type") != "fixed":
            out.append(str(joint.get("name")))
    return out[::-1]


def sensor_frames(urdf: str) -> dict[str, str]:
    """TF frame of every Gazebo sensor by sensor name, its `gz_frame_id` when set, else its `<gazebo reference>` link."""
    out: dict[str, str] = {}
    for gazebo in ET.fromstring(urdf).iter("gazebo"):
        for sensor in gazebo.findall("sensor"):
            name = sensor.get("name")
            frame = (sensor.findtext("gz_frame_id") or "").strip().lstrip("/") or gazebo.get("reference")
            if name is not None and frame:
                out[name] = frame
    return out


def model_plugins(urdf: str, *filenames: str) -> list[ET.Element]:
    """Plugins of the `<gazebo>` blocks without a reference (the model's own) whose filename is one of `filenames`."""
    return [plugin for gazebo in ET.fromstring(urdf).iter("gazebo") if gazebo.get("reference") is None for plugin in gazebo.findall("plugin") if plugin.get("filename") in filenames]


def _text_float(element: ET.Element, path: str) -> float | None:
    found = element.find(path)
    if found is None or found.text is None or not found.text.strip():
        return None
    return float(found.text)


def _lidars(root: ET.Element, frame: str | None) -> Iterator[tuple[ET.Element, ET.Element]]:
    """Every ray or gpu_lidar sensor (on `frame` when given) with its scan block."""
    for gazebo in root.iter("gazebo"):
        for sensor in gazebo.findall("sensor"):
            if sensor.get("type") not in _LIDAR_TYPES:
                continue
            if frame is not None and gazebo.get("reference") != frame and (sensor.findtext("gz_frame_id") or "").strip().lstrip("/") != frame:
                continue
            block = sensor.find("lidar")
            if block is None:
                block = sensor.find("ray")
            if block is not None:
                yield sensor, block


def laser_block(urdf: str, frame: str | None = None) -> dict[str, object] | None:
    """The first ray or gpu_lidar sensor (on `frame` when given) as a `mobile.laser` mapping."""
    for sensor, block in _lidars(ET.fromstring(urdf), frame):
        low = _text_float(block, "scan/horizontal/min_angle")
        high = _text_float(block, "scan/horizontal/max_angle")
        samples = _text_float(block, "scan/horizontal/samples")
        reach = _text_float(block, "range/max")
        rate = _text_float(sensor, "update_rate")
        if low is None or high is None or samples is None or reach is None or rate is None or samples < 2:
            continue
        count = int(samples)
        span = high - low
        increment = _FULL_TURN / count if abs(span - _FULL_TURN) < 1e-3 else span / (count - 1)
        return {"angle": {"min": low, "max": high, "increment": increment}, "num_beams": count, "range": reach, "update_rate": rate}
    return None


def total_mass(urdf: str) -> float:
    """Sum of the inertial masses of every link."""
    return sum(float(mass.get("value", 0.0)) for link in ET.fromstring(urdf).findall("link") for mass in link.findall("inertial/mass"))


GRAVITY = 9.81
STIFFNESS_PER_EFFORT_REVOLUTE = 100.0
STIFFNESS_PER_EFFORT_PRISMATIC = 8.0
MAX_GRAVITY_SAG = 0.002
STIFFNESS_DAMPING_RATIO = 20.0
EFFORT_FALLBACK = 25.0
DRIVE_COMMANDS = ("position", "effort")
_SERVO_JOINT_TYPES = frozenset({"revolute", "continuous", "prismatic"})


def _carried_mass(root: ET.Element, joint: ET.Element) -> float:
    children = _joint_tree(root)
    masses = {str(link.get("name")): sum(float(mass.get("value", 0.0)) for mass in link.findall("inertial/mass")) for link in root.findall("link")}
    child = joint.find("child")
    stack = [str(child.get("link"))] if child is not None else []
    seen: set[str] = set()
    total = 0.0
    while stack:
        name = stack.pop()
        if name in seen:
            continue
        seen.add(name)
        total += masses.get(name, 0.0)
        stack.extend(link for _, link in children.get(name, []))
    return total


def _servo_gains(root: ET.Element, joint: ET.Element) -> dict[str, object]:
    limit = joint.find("limit")
    effort = _optional_float(limit, "effort") if limit is not None else None
    effort = EFFORT_FALLBACK if effort is None else effort
    if joint.get("type") == "prismatic":
        mass = _carried_mass(root, joint)
        kp = max(STIFFNESS_PER_EFFORT_PRISMATIC * effort, mass * GRAVITY / MAX_GRAVITY_SAG)
        kd = 2.0 * math.sqrt(kp * mass) if mass > 0.0 else kp / STIFFNESS_DAMPING_RATIO
    else:
        kp = STIFFNESS_PER_EFFORT_REVOLUTE * effort
        kd = kp / STIFFNESS_DAMPING_RATIO
    return {"kp": _rounded(kp), "kd": _rounded(kd), "effort": effort, "command": "position"}


def position_drives(urdf: str) -> dict[str, dict[str, object]]:
    """Servo gains, effort limit and command of every joint ros2_control commands by position, in N m/rad or N/m."""
    root = ET.fromstring(urdf)
    joints = {str(joint.get("name")): joint for joint in root.findall("joint")}
    out: dict[str, dict[str, object]] = {}
    for control in root.iter("ros2_control"):
        for entry in control.findall("joint"):
            name = str(entry.get("name"))
            joint = joints.get(name)
            if joint is None or joint.get("type") not in _SERVO_JOINT_TYPES or entry.get("mimic") == "true":
                continue
            if any(command.get("name") == "position" for command in entry.findall("command_interface")):
                out[name] = _servo_gains(root, joint)
    return out


def _joint_tree(root: ET.Element) -> dict[str, list[tuple[ET.Element, str]]]:
    children: dict[str, list[tuple[ET.Element, str]]] = {}
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        children.setdefault(str(parent.get("link")), []).append((joint, str(child.get("link"))))
    return children


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis / np.linalg.norm(axis)
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * cross + (1.0 - math.cos(angle)) * cross @ cross


def _axis(joint: ET.Element) -> np.ndarray:
    element = joint.find("axis")
    axis = np.array(_floats((None if element is None else element.get("xyz")) or "1 0 0", 3))
    return axis / np.linalg.norm(axis)


def _motion(joint: ET.Element, position: float) -> np.ndarray:
    matrix = np.eye(4)
    kind = joint.get("type")
    if kind not in ("revolute", "continuous", "prismatic") or position == 0.0:
        return matrix
    if kind == "prismatic":
        matrix[:3, 3] = _axis(joint) * position
        return matrix
    matrix[:3, :3] = _rotation(_axis(joint), position)
    return matrix


def _link_poses(
    root: ET.Element,
    base_link: str,
    only: Callable[[ET.Element], bool] | None = None,
    positions: Mapping[str, float] | None = None,
) -> dict[str, np.ndarray]:
    children = _joint_tree(root)
    poses = {base_link: np.eye(4)}
    queue = [base_link]
    while queue:
        parent = queue.pop()
        for joint, child in children.get(parent, []):
            if child in poses or (only is not None and not only(joint)):
                continue
            motion = np.eye(4) if positions is None else _motion(joint, positions.get(str(joint.get("name")), 0.0))
            poses[child] = poses[parent] @ _transform(joint.find("origin")) @ motion
            queue.append(child)
    return poses


def planar_mount(urdf: str, base_link: str, link: str) -> tuple[float, bool, float, float] | None:
    """Bearing of `link`'s x axis from that of `base_link`, whether its z axis points down and its x and y in `base_link`, None for a link not below the base."""
    pose = _link_poses(ET.fromstring(urdf), base_link).get(link)
    if pose is None:
        return None
    return _rounded(math.atan2(float(pose[1, 0]), float(pose[0, 0]))), float(pose[2, 2]) < 0.0, _rounded(float(pose[0, 3])), _rounded(float(pose[1, 3]))


def _collision_radius(link: ET.Element) -> float | None:
    for collision in link.findall("collision"):
        for shape in ("cylinder", "sphere"):
            found = collision.find(f"geometry/{shape}")
            if found is not None and found.get("radius") is not None:
                return float(str(found.get("radius")))
    return None


def drive_controller(control: Mapping[str, Any]) -> tuple[str, str, dict[str, Any]] | None:
    """Name, type and ``ros__parameters`` of the first wheel drive controller the ``controller_manager`` section lists, None without one."""
    listed = (control.get("controller_manager") or {}).get("ros__parameters") or {}
    for name, entry in listed.items():
        kind = entry.get("type") if isinstance(entry, Mapping) else None
        if kind in DRIVE_CONTROLLER_TYPES:
            return str(name), str(kind), dict(control[name]["ros__parameters"])
    return None


def controller_names(control: Mapping[str, Any]) -> tuple[str, ...]:
    """Names of the controllers the ``controller_manager`` section lists, in file order."""
    listed = (control.get("controller_manager") or {}).get("ros__parameters") or {}
    return tuple(str(name) for name, entry in listed.items() if isinstance(entry, Mapping) and "type" in entry)


def wheel_joints(controller_type: str, params: Mapping[str, Any]) -> list[str]:
    """The wheel joint names a drive controller commands."""
    if controller_type == DIFF_DRIVE:
        return [str(name) for key in ("left_wheel_names", "right_wheel_names") for name in params[key]]
    if controller_type == MECANUM_DRIVE:
        return [str(params[key]) for key in _MECANUM_JOINTS]
    if controller_type == ACKERMANN_DRIVE:
        return [str(name) for name in params["traction_joints_names"]]
    return [str(name) for name in params["wheel_joint_names"]]


def _joint_frames(root: ET.Element, base_link: str) -> dict[str, np.ndarray]:
    poses = _link_poses(root, base_link)
    return {str(joint.get("name")): poses[str(parent.get("link"))] @ _transform(joint.find("origin")) for joint in root.findall("joint") if (parent := joint.find("parent")) is not None and str(parent.get("link")) in poses}


def _wheel_center(root: ET.Element, name: str) -> np.ndarray:
    """Transform from a wheel joint to the center of its child link's round collision, where the wheel meets the ground."""
    joint = next(j for j in root.findall("joint") if j.get("name") == name)
    child = joint.find("child")
    link = next((link for link in root.findall("link") if child is not None and link.get("name") == child.get("link")), None)
    for collision in link.findall("collision") if link is not None else []:
        if any(collision.find(f"geometry/{shape}") is not None for shape in ("cylinder", "sphere")):
            return _transform(collision.find("origin"))
    return np.eye(4)


def _wheel_radius(root: ET.Element, names: Sequence[str]) -> float:
    links = {str(link.get("name")): link for link in root.findall("link")}
    joints = {str(joint.get("name")): joint for joint in root.findall("joint")}
    radii: list[float] = []
    for name in names:
        child = joints[name].find("child")
        radius = _collision_radius(links[str(child.get("link"))]) if child is not None else None
        if radius is None:
            raise ValueError(f"wheel joint {name} has no round collision on its child link")
        radii.append(radius)
    if max(radii) - min(radii) > _TOLERANCE:
        raise ValueError(f"wheel joints {list(names)} disagree on the wheel radius: {radii}")
    return sum(radii) / len(radii)


def wheelbase(urdf: str, controller_type: str, params: Mapping[str, Any]) -> float | None:
    """Front to rear distance of a drive controller's wheel joints along the base x axis, None when they share one x."""
    root = ET.fromstring(urdf)
    frames = _joint_frames(root, str(params.get("base_frame_id") or _root_link(root)))
    xs = [float(frames[name][0, 3]) for name in wheel_joints(controller_type, params) if name in frames]
    extent = _rounded(max(xs) - min(xs)) if xs else 0.0
    return extent or None


def _rounded(value: float) -> float:
    return round(value, _DECIMALS) + 0.0


def wheel_axles(urdf: str, controller_type: str, params: Mapping[str, Any]) -> list[float]:
    """Sorted base x of every wheel joint of a drive controller, measured in its ``base_frame_id``."""
    root = ET.fromstring(urdf)
    frames = _joint_frames(root, str(params.get("base_frame_id") or _root_link(root)))
    return sorted(_rounded(float(frames[name][0, 3])) for name in wheel_joints(controller_type, params) if name in frames)


def drive_geometry(urdf: str, controller_type: str, params: Mapping[str, Any]) -> DriveGeometry:
    """Geometry parameters of one drive controller measured in its ``base_frame_id`` (the root link when it has none)."""
    root = ET.fromstring(urdf)
    base_link = str(params.get("base_frame_id") or _root_link(root))
    frames = _joint_frames(root, base_link)
    names = wheel_joints(controller_type, params)
    missing = [name for name in names if name not in frames]
    if missing:
        raise ValueError(f"wheel joints {missing} are not below the base frame {base_link}")
    radius = _rounded(_wheel_radius(root, names))
    if controller_type == ACKERMANN_DRIVE:
        steering = _steering_joints(params, frames, base_link)
        return {
            "wheelbase": _rounded(abs(_mean_x(frames, steering) - _mean_x(frames, names))),
            "traction_track_width": _track(frames, names),
            "steering_track_width": _track(frames, steering),
            "traction_wheels_radius": radius,
        }
    if controller_type == DIFF_DRIVE:
        sides = [[float(frames[str(name)][1, 3]) for name in params[key]] for key in ("left_wheel_names", "right_wheel_names")]
        return {"wheel_radius": radius, "wheel_separation": _rounded(abs(sum(sides[0]) / len(sides[0]) - sum(sides[1]) / len(sides[1])))}
    if controller_type == MECANUM_DRIVE:
        sums = [abs(float(frames[name][0, 3])) + abs(float(frames[name][1, 3])) for name in names]
        if max(sums) - min(sums) > _TOLERANCE:
            raise ValueError(f"mecanum wheels disagree on the center projection: {sums}")
        return {"kinematics.wheels_radius": radius, "kinematics.sum_of_robot_center_projection_on_X_Y_axis": _rounded(sum(sums) / len(sums))}
    if controller_type == SWERVE_DRIVE:
        steering = [str(name) for name in params["steering_joint_names"]]
        if len(steering) != len(names) or any(name not in frames for name in steering):
            raise ValueError(f"steering joints {steering} do not match the wheel joints {names} below {base_link}")
        places = [frames[name] for name in steering]
    else:
        places = [frames[name] @ _wheel_center(root, name) for name in names]
    geometry: DriveGeometry = {"wheel_radius": radius, "wheel_positions_x": [_rounded(float(pose[0, 3])) for pose in places], "wheel_positions_y": [_rounded(float(pose[1, 3])) for pose in places]}
    if controller_type == SWERVE_DRIVE:
        contacts = [frames[name] @ _wheel_center(root, name) for name in names]
        trails = [float(contact[0, 3] - pivot[0, 3]) for contact, pivot in zip(contacts, places, strict=True)]
        if any(abs(trail) > _TOLERANCE for trail in trails):
            raise ValueError(f"swerve wheels {names} trail their steering axes by {trails}, which the swerve controller does not model")
        geometry["wheel_offsets"] = [_rounded(float(contact[1, 3] - pivot[1, 3])) for contact, pivot in zip(contacts, places, strict=True)]
    if controller_type == OMNI_DRIVE:
        joints = {str(joint.get("name")): joint for joint in root.findall("joint")}
        angles: list[float] = []
        for name in names:
            element = joints[name].find("axis")
            axis = np.array(_floats(element.get("xyz") if element is not None else "1 0 0", 3))
            along = frames[name][:3, :3] @ axis
            angles.append(_rounded((math.atan2(float(along[1]), float(along[0])) - math.pi / 2) % _FULL_TURN))
        geometry["wheel_angles"] = angles
    return geometry


def _steering_joints(params: Mapping[str, Any], frames: Mapping[str, np.ndarray], base_link: str) -> list[str]:
    steering = [str(name) for name in params["steering_joints_names"]]
    if any(name not in frames for name in steering):
        raise ValueError(f"steering joints {steering} are not below the base frame {base_link}")
    return steering


def _mean_x(frames: Mapping[str, np.ndarray], names: Sequence[str]) -> float:
    return sum(float(frames[name][0, 3]) for name in names) / len(names)


def _track(frames: Mapping[str, np.ndarray], names: Sequence[str]) -> float:
    ys = [float(frames[name][1, 3]) for name in names]
    return _rounded(max(ys) - min(ys))


def min_turning_radius(urdf: str, controller_type: str, params: Mapping[str, Any]) -> float | None:
    """Turning radius of the bicycle model at the traction axle: wheelbase over the tangent of the inner wheel's steering limit, plus half the steering track, None for a drive that turns in place."""
    if controller_type != ACKERMANN_DRIVE:
        return None
    root = ET.fromstring(urdf)
    base_link = str(params.get("base_frame_id") or _root_link(root))
    frames = _joint_frames(root, base_link)
    traction = wheel_joints(controller_type, params)
    if any(name not in frames for name in traction):
        raise ValueError(f"wheel joints {traction} are not below the base frame {base_link}")
    steering = _steering_joints(params, frames, base_link)
    limits = joint_limits(urdf)
    bounds = [max(abs(limit.lower), abs(limit.upper)) for name in steering if (limit := limits.get(name)) is not None and limit.lower is not None and limit.upper is not None]
    if not bounds:
        raise ValueError(f"steering joints {steering} have no position limits")
    inner = max(bounds)
    return _rounded(abs(_mean_x(frames, steering) - _mean_x(frames, traction)) / math.tan(inner) + _track(frames, steering) / 2.0)


def _root_link(root: ET.Element) -> str:
    children = {str(child.get("link")) for joint in root.findall("joint") if (child := joint.find("child")) is not None}
    return next(str(link.get("name")) for link in root.findall("link") if str(link.get("name")) not in children)


def _default_resolver(uri: str) -> Path | None:
    if uri.startswith("package://"):
        package, _, rest = uri[len("package://") :].partition("/")
        try:
            return get_package_share_path(package) / rest
        except PackageNotFoundError:
            return None
    if uri.startswith("file://"):
        return Path(uri[len("file://") :])
    path = Path(uri)
    return path if path.is_absolute() else None


def _stl_vertices(data: bytes) -> np.ndarray | None:
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * count:
            if count == 0:
                return np.zeros((0, 3))
            raw = np.frombuffer(data, dtype=np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attr", "<u2")]), count=count, offset=84)
            return raw["vertices"].reshape(-1, 3).astype(float)
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError:
        return None
    points = [[float(token) for token in line.split()[1:4]] for line in text.splitlines() if line.strip().startswith("vertex")]
    return np.array(points, dtype=float).reshape(-1, 3) if points else None


def _local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _dae_transform(node: ET.Element) -> np.ndarray:
    matrix = np.eye(4)
    for element in node:
        kind = _local_name(element.tag)
        if kind not in ("matrix", "translate", "rotate", "scale"):
            continue
        values = np.array((element.text or "").split(), dtype=float)
        step = np.eye(4)
        if kind == "matrix":
            step = values.reshape(4, 4)
        elif kind == "translate":
            step[:3, 3] = values
        elif kind == "rotate":
            step[:3, :3] = _rotation(values[:3], math.radians(values[3]))
        else:
            step[:3, :3] = np.diag(values)
        matrix = matrix @ step
    return matrix


def _dae_placements(node: ET.Element, pose: np.ndarray, nodes: Mapping[str | None, ET.Element]) -> list[tuple[str, np.ndarray]]:
    """Id and pose of every geometry a COLLADA node and the nodes below it place."""
    placed = pose @ _dae_transform(node)
    out: list[tuple[str, np.ndarray]] = []
    for element in node:
        kind = _local_name(element.tag)
        target = str(element.get("url")).lstrip("#")
        if kind == "node":
            out.extend(_dae_placements(element, placed, nodes))
        elif kind == "instance_node" and target in nodes:
            out.extend(_dae_placements(nodes[target], placed, nodes))
        elif kind == "instance_geometry":
            out.append((target, placed))
    return out


def _dae_geometry(geometry: ET.Element) -> np.ndarray:
    sources = {element.get("id"): element for element in geometry.iter() if _local_name(element.tag) == "source"}
    points: list[np.ndarray] = [np.zeros((0, 3))]
    for vertices in (element for element in geometry.iter() if _local_name(element.tag) == "vertices"):
        for entry in (element for element in vertices if _local_name(element.tag) == "input" and element.get("semantic") == "POSITION"):
            source = sources.get(str(entry.get("source")).lstrip("#"))
            if source is None:
                continue
            for array in (element for element in source if _local_name(element.tag) == "float_array"):
                points.append(np.array((array.text or "").split(), dtype=float).reshape(-1, 3))
    return np.vstack(points)


def _dae_vertices(data: bytes) -> np.ndarray | None:
    """Vertices of a COLLADA file where its scene places them, unplaced ones as stored for a file without a scene."""
    root = ET.fromstring(data)
    geometries = {str(element.get("id")): _dae_geometry(element) for element in root.iter() if _local_name(element.tag) == "geometry"}
    nodes = {element.get("id"): element for element in root.iter() if _local_name(element.tag) == "node"}
    shown = {str(element.get("url")).lstrip("#") for element in root.iter() if _local_name(element.tag) == "instance_visual_scene"}
    scenes = [element for element in root.iter() if _local_name(element.tag) == "visual_scene" and str(element.get("id")) in shown]
    placements = [placement for scene in scenes for placement in _dae_placements(scene, np.eye(4), nodes)] or [(name, np.eye(4)) for name in geometries]
    points = [geometries[name] @ pose[:3, :3].T + pose[:3, 3] for name, pose in placements if name in geometries]
    return np.vstack(points) if any(map(len, points)) else None


def _mesh_vertices(uri: str, resolver: Callable[[str], Path | None]) -> np.ndarray | None:
    path = resolver(uri)
    if path is None or not path.is_file():
        _LOGGER.warning("collision mesh %s not found, skipped", path if path is not None else uri)
        return None
    suffix = path.suffix.lower()
    try:
        if suffix == ".stl":
            vertices = _stl_vertices(path.read_bytes())
        elif suffix == ".dae":
            vertices = _dae_vertices(path.read_bytes())
        else:
            _LOGGER.warning("collision mesh %s has an unsupported format, skipped", path)
            return None
    except (ValueError, ET.ParseError, struct.error):
        vertices = None
    if vertices is None:
        _LOGGER.warning("collision mesh %s could not be read, skipped", path)
    return vertices


def _dae_triangles(path: Path) -> np.ndarray:
    root = ET.parse(path).getroot()
    unit = next((float(e.get("meter", 1.0)) for e in root.iter() if _local_name(e.tag) == "unit"), 1.0)
    geometries = {}
    for geometry in (e for e in root.iter() if _local_name(e.tag) == "geometry"):
        sources = {e.get("id"): np.fromstring(next(a for a in e if _local_name(a.tag) == "float_array").text or "", dtype=float, sep=" ").reshape(-1, 3) for e in geometry.iter() if _local_name(e.tag) == "source" and any(_local_name(a.tag) == "float_array" for a in e)}
        vertices = {e.get("id"): sources[str(next(i for i in e if _local_name(i.tag) == "input" and i.get("semantic") == "POSITION").get("source")).lstrip("#")] for e in geometry.iter() if _local_name(e.tag) == "vertices"}
        tris: list[np.ndarray] = [np.zeros((0, 3, 3))]
        for prim in (e for e in geometry.iter() if _local_name(e.tag) in ("triangles", "polylist")):
            inputs = [i for i in prim if _local_name(i.tag) == "input"]
            stride = max(int(i.get("offset", 0)) for i in inputs) + 1
            vertex = next(i for i in inputs if i.get("semantic") == "VERTEX")
            p = np.fromstring(next(e for e in prim if _local_name(e.tag) == "p").text or "", dtype=int, sep=" ")
            positions = vertices[str(vertex.get("source")).lstrip("#")]
            index = p[int(vertex.get("offset", 0)) :: stride]
            tris.append(positions[index[: len(index) // 3 * 3]].reshape(-1, 3, 3))
        geometries[str(geometry.get("id"))] = np.concatenate(tris)
    nodes = {e.get("id"): e for e in root.iter() if _local_name(e.tag) == "node"}
    shown = {str(e.get("url")).lstrip("#") for e in root.iter() if _local_name(e.tag) == "instance_visual_scene"}
    scenes = [e for e in root.iter() if _local_name(e.tag) == "visual_scene" and str(e.get("id")) in shown]
    placements = [placement for scene in scenes for placement in _dae_placements(scene, np.eye(4), nodes)] or [(name, np.eye(4)) for name in geometries]
    return np.concatenate([np.zeros((0, 3, 3)), *(geometries[name] @ pose[:3, :3].T + pose[:3, 3] for name, pose in placements if name in geometries)]) * unit


def _mesh_triangles(path: Path) -> np.ndarray:
    if path.suffix.lower() == ".dae":
        return _dae_triangles(path)
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little") if len(data) >= 84 else -1
    if len(data) == 84 + 50 * count:
        raw = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=count, offset=84)
        return raw["v"].astype(float)
    points = [[float(t) for t in line.split()[1:4]] for line in data.decode("ascii").splitlines() if line.strip().startswith("vertex")]
    return np.array(points, dtype=float).reshape(-1, 3, 3)


def _box_triangles(size: list[float]) -> np.ndarray:
    x, y, z = (s / 2 for s in size)
    c = np.array([[sx * x, sy * y, sz * z] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(faces)]


def _cylinder_triangles(radius: float, length: float) -> np.ndarray:
    a = np.linspace(0, 2 * math.pi, 49)
    ring = np.stack([np.cos(a) * radius, np.sin(a) * radius, np.zeros_like(a)], axis=1)
    lo, hi = ring - [0, 0, length / 2], ring + [0, 0, length / 2]
    center = np.array([0.0, 0.0, length / 2])
    side = [np.stack([lo[:-1], lo[1:], hi[1:]], 1), np.stack([lo[:-1], hi[1:], hi[:-1]], 1)]
    caps = [np.stack([np.tile(-center, (48, 1)), lo[1:], lo[:-1]], 1), np.stack([np.tile(center, (48, 1)), hi[:-1], hi[1:]], 1)]
    return np.concatenate(side + caps)


def _visual_mesh(mesh: ET.Element, resolver: Callable[[str], Path | None]) -> np.ndarray:
    path = resolver(str(mesh.get("filename")))
    if path is not None and path.is_file() and path.suffix.lower() in (".stl", ".dae"):
        scale = np.array(_floats(mesh.get("scale"), 3, 1.0))
        try:
            return (_mesh_triangles(path) * scale)[:, :: 1 if scale.prod() > 0.0 else -1]
        except (ValueError, KeyError, IndexError, StopIteration, AttributeError, ET.ParseError):
            pass
    _LOGGER.warning("visual mesh %s could not be read, skipped", mesh.get("filename"))
    return np.zeros((0, 3, 3))


def _visual_triangles(visual: ET.Element, resolver: Callable[[str], Path | None]) -> np.ndarray:
    """Triangles of a box, cylinder or mesh visual in its link's frame, none for any other shape or an unreadable mesh."""
    mesh, box, cylinder = (visual.find(f"geometry/{shape}") for shape in ("mesh", "box", "cylinder"))
    if mesh is not None:
        triangles = _visual_mesh(mesh, resolver)
    elif box is not None:
        triangles = _box_triangles(_floats(box.get("size"), 3))
    elif cylinder is not None:
        triangles = _cylinder_triangles(float(cylinder.get("radius", 0.0)), float(cylinder.get("length", 0.0)))
    else:
        return np.zeros((0, 3, 3))
    pose = _transform(visual.find("origin"))
    return triangles @ pose[:3, :3].T + pose[:3, 3]


def _fixed_links(root: ET.Element, link: str) -> set[str]:
    """`link` and every link that cannot move against it."""
    pairs = [(parent, child) for parent, below in _joint_tree(root).items() for joint, child in below if joint.get("type") == "fixed"]
    found, queue = {link}, [link]
    while queue:
        at = queue.pop()
        for one, other in (*pairs, *((child, parent) for parent, child in pairs)):
            if one == at and other not in found:
                found.add(other)
                queue.append(other)
    return found


@functools.lru_cache(maxsize=16)
def own_arcs(urdf: str, link: str, resolver: Callable[[str], Path | None] = _default_resolver) -> tuple[tuple[float, float, float], ...]:
    """Bearings (from, to) and distance of the visuals fixed to a scanner that it sees at its minimum range or beyond, in the frame of its `link`, kept in the temp directory by content of the URDF and its meshes."""
    key = hashlib.sha256(Path(__file__).read_bytes())
    key.update(f"{link}\n{urdf}".encode())
    for uri in sorted({str(mesh.get("filename")) for mesh in ET.fromstring(urdf).findall("link/visual/geometry/mesh")}):
        path = resolver(uri)
        key.update(hashlib.sha256(path.read_bytes() if path is not None and path.is_file() else b"").digest())
    kept = Path(tempfile.gettempdir()) / "arena_robots" / f"arcs_{key.hexdigest()}.json"
    if not kept.is_file():
        kept.parent.mkdir(parents=True, exist_ok=True)
        staging = kept.with_suffix(f".{os.getpid()}.tmp")
        staging.write_text(json.dumps(_own_arcs(urdf, link, resolver)))
        staging.replace(kept)
    return tuple((start, stop, distance) for start, stop, distance in json.loads(kept.read_text()))


def _own_arcs(urdf: str, link: str, resolver: Callable[[str], Path | None]) -> tuple[tuple[float, float, float], ...]:
    root = ET.fromstring(urdf)
    scan = next((block for _, block in _lidars(root, link)), None)
    if scan is None:
        return ()
    low, high = (_text_float(scan, f"scan/horizontal/{key}_angle") for key in ("min", "max"))
    range_min = _text_float(scan, "range/min") or 0.0
    poses = _link_poses(root, _root_link(root))
    fixed = _fixed_links(root, link)
    to_scanner = np.linalg.inv(poses[link])
    bearings = np.arange(-_OWN_BINS // 2, _OWN_BINS // 2) * _FULL_TURN / _OWN_BINS
    dx, dy = np.cos(bearings), np.sin(bearings)
    near = np.full(_OWN_BINS, np.inf)
    for element in root.findall("link"):
        name = str(element.get("name"))
        if name not in fixed:
            continue
        pose = to_scanner @ poses[name]
        for visual in element.findall("visual"):
            corners = _visual_triangles(visual, resolver) @ pose[:3, :3].T + pose[:3, 3]
            below = corners[:, :, 2] < 0.0
            facing = np.einsum("ij,ij->i", np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), corners[:, 0]) < 0.0
            corners = corners[below.any(axis=1) & ~below.all(axis=1) & facing]
            for start in range(0, len(corners), _OWN_CHUNK):
                p = corners[start : start + _OWN_CHUNK]
                q = np.roll(p, -1, axis=1)
                cut = (p[:, :, 2] < 0.0) != (q[:, :, 2] < 0.0)
                ends = (p[cut] + (q[cut] - p[cut]) * (p[cut][:, 2:] / (p[cut][:, 2:] - q[cut][:, 2:]))).reshape(-1, 2, 3)
                px, py = ends[:, 0, 0, None], ends[:, 0, 1, None]
                ex, ey = ends[:, 1, 0, None] - px, ends[:, 1, 1, None] - py
                across = dx * ey - dy * ex
                with np.errstate(divide="ignore", invalid="ignore"):
                    distance, share = (px * ey - py * ex) / across, (px * dy - py * dx) / across
                crossed = (across != 0.0) & (share >= 0.0) & (share <= 1.0) & (distance >= range_min)
                near = np.minimum(near, np.where(crossed, distance, np.inf).min(axis=0))
    if low is not None and high is not None:
        near[(bearings - low) % _FULL_TURN > high - low] = np.inf
    seen = np.isfinite(near)
    starts, stops = np.flatnonzero(seen & ~np.roll(seen, 1)), np.flatnonzero(seen & ~np.roll(seen, -1))
    if seen.all():
        starts, stops = np.array([0]), np.array([_OWN_BINS - 1])
    elif stops.size and stops[0] < starts[0]:
        stops = np.roll(stops, -1)
    arcs = []
    for start, stop in zip(starts, stops, strict=True):
        length = (stop - start) % _OWN_BINS
        reach = near[(start + np.arange(length + 1)) % _OWN_BINS].max()
        arcs.append((_rounded(float(bearings[start])), _rounded(float(bearings[start] + length * _FULL_TURN / _OWN_BINS)), _rounded(float(reach))))
    return tuple(arcs)


def _circle(center: np.ndarray, radius: float) -> np.ndarray:
    angles = np.linspace(0.0, _FULL_TURN, _ARC_SEGMENTS, endpoint=False)
    return np.stack([center[0] + radius * np.cos(angles), center[1] + radius * np.sin(angles), np.full_like(angles, center[2])], axis=1)


def _geometry_points(geometry: ET.Element, pose: np.ndarray, resolver: Callable[[str], Path | None]) -> np.ndarray | None:
    box = geometry.find("box")
    cylinder = geometry.find("cylinder")
    sphere = geometry.find("sphere")
    mesh = geometry.find("mesh")
    local: np.ndarray | None
    if box is not None:
        sx, sy, sz = _floats(box.get("size"), 3)
        local = np.array([[x * sx / 2, y * sy / 2, z * sz / 2] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    elif cylinder is not None:
        radius = float(cylinder.get("radius", 0.0))
        half = float(cylinder.get("length", 0.0)) / 2
        angles = np.linspace(0.0, _FULL_TURN, _ARC_SEGMENTS, endpoint=False)
        ring = np.stack([radius * np.cos(angles), radius * np.sin(angles)], axis=1)
        local = np.vstack([np.hstack([ring, np.full((_ARC_SEGMENTS, 1), -half)]), np.hstack([ring, np.full((_ARC_SEGMENTS, 1), half)])])
    elif sphere is not None:
        center = pose[:3, 3]
        return _circle(center, float(sphere.get("radius", 0.0)))
    elif mesh is not None:
        filename = mesh.get("filename")
        local = _mesh_vertices(filename, resolver) if filename else None
        if local is not None:
            local = local * np.array(_floats(mesh.get("scale"), 3, 1.0))
    else:
        return None
    if local is None or len(local) == 0:
        return None
    return (pose[:3, :3] @ local.T).T + pose[:3, 3]


def _cross(origin: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    return (a[0] - origin[0]) * (b[1] - origin[1]) - (a[1] - origin[1]) * (b[0] - origin[0])


def _convex_hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    unique = sorted(set(points))
    if len(unique) < 3:
        return unique
    lower: list[tuple[float, float]] = []
    for point in unique:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(unique):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def _meet(a: tuple[float, float], b: tuple[float, float], d: tuple[float, float], c: tuple[float, float]) -> tuple[float, float] | None:
    ux, uy = b[0] - a[0], b[1] - a[1]
    vx, vy = c[0] - d[0], c[1] - d[1]
    det = ux * vy - uy * vx
    if abs(det) < 1e-12:
        return None
    t = ((d[0] - a[0]) * vy - (d[1] - a[1]) * vx) / det
    x = (a[0] + t * ux, a[1] + t * uy)
    if (x[0] - b[0]) * ux + (x[1] - b[1]) * uy < 0 or (x[0] - c[0]) * vx + (x[1] - c[1]) * vy < 0:
        return None
    return x


def _reduce(hull: list[tuple[float, float]], max_vertices: int) -> list[tuple[float, float]]:
    """A convex polygon of at most ``max_vertices`` vertices enclosing ``hull``, each step trading one edge for the meeting point of its neighbors at the least added area."""
    polygon = list(hull)
    while len(polygon) > max(max_vertices, 3):
        n = len(polygon)
        best: tuple[float, int, tuple[float, float]] | None = None
        for i in range(n):
            a, b, c, d = polygon[i - 1], polygon[i], polygon[(i + 1) % n], polygon[(i + 2) % n]
            x = _meet(a, b, d, c)
            if x is None:
                continue
            added = abs(_cross(b, x, c)) / 2
            if best is None or added < best[0]:
                best = (added, i, x)
        if best is None:
            break
        _, i, x = best
        polygon[i] = x
        del polygon[(i + 1) % n]
    return polygon


def _steered_wheels(joint: ET.Element, pose: np.ndarray, mounted: list[tuple[ET.Element, str]]) -> dict[str, np.ndarray]:
    """Poses of the wheels `mounted` on the link at `pose` when its `joint` steers them about a vertical axis, empty for any other joint."""
    if joint.get("type") not in ("revolute", "continuous") or abs(float((pose[:3, :3] @ _axis(joint))[2])) < _VERTICAL:
        return {}
    wheels: dict[str, np.ndarray] = {}
    for wheel, link in mounted:
        placed = pose @ _transform(wheel.find("origin"))
        if wheel.get("type") == "continuous" and abs(float((placed[:3, :3] @ _axis(wheel))[2])) < 1.0 - _VERTICAL:
            wheels[link] = placed
    return wheels


def collision_outline(
    urdf: str,
    base_link: str,
    max_vertices: int = 8,
    mesh_resolver: Callable[[str], Path | None] | None = None,
    positions: Mapping[str, float] | None = None,
) -> list[tuple[float, float]] | None:
    """Ground-plane convex hull, counterclockwise and reduced to `max_vertices`, of the base, its fixed-joint links and its wheels, steered ones included, at zero joint position, or of every link at `positions` (zero for the joints it omits) when given."""
    resolver = mesh_resolver if mesh_resolver is not None else _default_resolver
    root = ET.fromstring(urdf)
    links = {str(link.get("name")): link for link in root.findall("link")}
    if base_link not in links:
        return None
    if positions is not None:
        poses = _link_poses(root, base_link, positions=positions)
    else:
        body = _link_poses(root, base_link, only=lambda joint: joint.get("type") == "fixed")
        poses = dict(body)
        children = _joint_tree(root)
        for parent, pose in body.items():
            for joint, child in children.get(parent, []):
                if child in poses:
                    continue
                placed = pose @ _transform(joint.find("origin"))
                wheels = _steered_wheels(joint, placed, children.get(child, []))
                if wheels or joint.get("type") == "continuous":
                    poses[child] = placed
                poses.update(wheels)
    projected: list[tuple[float, float]] = []
    for name, pose in poses.items():
        link = links.get(name)
        if link is None:
            continue
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            points = _geometry_points(geometry, pose @ _transform(collision.find("origin")), resolver)
            if points is not None:
                projected.extend((float(x), float(y)) for x, y, _ in points)
    hull = _convex_hull(projected)
    if len(hull) < 3:
        return None
    return _reduce(hull, max_vertices)


@functools.lru_cache(maxsize=32)
def body_outline(urdf: str, base_link: str, standing: frozenset[tuple[str, float]] | None = None) -> tuple[tuple[float, float], ...] | None:
    """`collision_outline` at the joint positions of `standing`, computed once per process for each rendered URDF."""
    outline = collision_outline(urdf, base_link, positions=None if standing is None else dict(standing))
    return None if outline is None else tuple(outline)


def body_height(
    urdf: str,
    base_link: str,
    mesh_resolver: Callable[[str], Path | None] | None = None,
) -> float | None:
    """Vertical extent of the collision geometry and the sensor frames of every link below `base_link` at zero joint position."""
    extent = _body_z_range(urdf, base_link, mesh_resolver)
    return None if extent is None else _rounded(extent[1] - extent[0])


def body_extent(
    urdf: str,
    base_link: str,
    mesh_resolver: Callable[[str], Path | None] | None = None,
) -> tuple[float, float] | None:
    """Lowest and highest z in the `base_link` frame of the collision geometry and the sensor frames of every link below it at zero joint position."""
    extent = _body_z_range(urdf, base_link, mesh_resolver)
    return None if extent is None else (_rounded(extent[0]), _rounded(extent[1]))


def _body_z_range(
    urdf: str,
    base_link: str,
    mesh_resolver: Callable[[str], Path | None] | None,
) -> tuple[float, float] | None:
    resolver = mesh_resolver if mesh_resolver is not None else _default_resolver
    root = ET.fromstring(urdf)
    links = {str(link.get("name")): link for link in root.findall("link")}
    if base_link not in links:
        return None
    poses = _link_poses(root, base_link)
    heights: list[float] = []
    for name, pose in poses.items():
        link = links.get(name)
        if link is None:
            continue
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            placed = pose @ _transform(collision.find("origin"))
            sphere = geometry.find("sphere")
            if sphere is not None:
                radius = float(sphere.get("radius", 0.0))
                heights.extend((float(placed[2, 3]) - radius, float(placed[2, 3]) + radius))
                continue
            points = _geometry_points(geometry, placed, resolver)
            if points is not None:
                heights.extend(float(z) for z in points[:, 2])
    if not heights:
        return None
    heights.extend(float(poses[frame][2, 3]) for frame in set(sensor_frames(urdf).values()) if frame in poses)
    return min(heights), max(heights)
