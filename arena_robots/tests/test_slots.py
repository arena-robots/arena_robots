"""Slot names in robot requests: places, the slots of a part in its brackets, older names."""

from __future__ import annotations

import pytest
from arena_robots.assembly import AssemblyError, slot_notices
from arena_robots.override_paths import complete, entry_paths
from arena_robots.request import InstanceRequest
from arena_robots.Robot import RobotIdentifier
from arena_robots.SetupFile import Config

_GRIPPER = "gripper/robotiq_2f_85"


def _request(robot: str, **keys: str) -> InstanceRequest:
    config = Config.parse({"robot": robot, **keys})[0]
    return InstanceRequest.of(RobotIdentifier(config.robot).resolve_sync(), config)


def _placed(robot: str, **keys: str) -> dict[str | None, str]:
    return {part.mount: f"{type_}/{part.variant}" for type_, parts in _request(robot, **keys).parts.items() for part in parts}


@pytest.mark.parametrize(
    ("robot", "old", "new"),
    [
        ("jackal", {"top": "arm/ur5e", "top_tool": f"{_GRIPPER}[max_effort=*0.5]"}, {"top": f"arm/ur5e[tool={_GRIPPER}[max_effort=*0.5]]"}),
        ("jackal", {"arm": "ur5e", "gripper": "robotiq_2f_85"}, {"arm": f"ur5e[tool={_GRIPPER}]"}),
        ("rbkairos", {"arm_mount": "arm/ur5e[stall_time=2.0]", "gripper_mount": _GRIPPER, "wrist_cam": "camera/d435_color"}, {"top": f"arm/ur5e[stall_time=2.0,tool={_GRIPPER},wrist=camera/d435_color]"}),
        ("rbvogui_plus", {"arm0": "arm/ur10e"}, {"top": "arm/ur10e"}),
        ("rbrobout", {"lift0": "lift/ewellix_900mm", "arm0": "arm/ur10e"}, {"top": "lift/ewellix_900mm[top=arm/ur10e]"}),
        ("fr3", {"arm_mount": "none", "gripper_mount": "none"}, {"top": "none"}),
        ("fr3", {"frames.arm_mount": "left"}, {"frames.top": "left"}),
        ("go1", {"top": "lidar/arena_default"}, {"front": "lidar/arena_default"}),
        ("go1", {"top": "arena_default"}, {"front": "lidar/arena_default"}),
        ("a1", {"top": "none"}, {"front": "none"}),
        ("go1", {"frames.top": "velodyne"}, {"frames.front": "velodyne"}),
    ],
)
def test_older_and_written_names_give_one_request(robot: str, old: dict[str, str], new: dict[str, str]) -> None:
    assert _request(robot, **old).dumps() == _request(robot, **new).dumps()


def test_a_slot_on_a_part_keeps_the_rest_of_its_brackets() -> None:
    assert _placed("ridgeback", top=f"arm/ur5e[stall_time=2.0,tool={_GRIPPER}]")["top_tool"] == _GRIPPER
    assert _request("ridgeback", top=f"arm/ur5e[stall_time=2.0,tool={_GRIPPER}]").parts["arm"][0].caps == {"stall_time": 2.0}


@pytest.mark.parametrize(
    ("robot", "parts", "message"),
    [
        ("rbkairos", {"top": ["arm/ur5e"], "arm_mount": ["arm/ur3e"]}, "name the same slot 'top'"),
        ("jackal", {"top": [f"arm/ur5e[tool={_GRIPPER}]"], "top_tool": [_GRIPPER]}, r"name the same slot 'top\[tool\]'"),
        ("go1", {"top": ["lidar/arena_default"], "front": ["lidar/arena_default_3d"]}, "name the same slot 'front'"),
        ("go1", {"top": ["arm/wx250s"], "top_tool": ["gripper/wx250s"]}, r"'top_tool' is written top=arm/\.\.\.\[tool=\.\.\.\]"),
    ],
)
def test_one_slot_named_twice_or_unknown_is_an_error(robot: str, parts: dict[str, list[str]], message: str) -> None:
    view = RobotIdentifier(robot).resolve_sync()
    with pytest.raises(AssemblyError, match=message):
        InstanceRequest.of(view, Config(robot=robot, parts=parts))


@pytest.mark.parametrize(
    ("robot", "parts", "notices"),
    [
        ("rbkairos", {"gripper_mount": [_GRIPPER]}, ["gripper_mount= is an older name, write top=arm/...[tool=...]"]),
        ("go1", {"top": ["lidar/arena_default"]}, ["top=lidar/arena_default puts the lidar on 'front', write front=lidar/arena_default"]),
        ("go1", {"top": ["none"]}, ["top=none leaves out the lidar on 'front', write front=none"]),
        ("jackal", {"top": [f"arm/ur5e[tool={_GRIPPER}]"], "front": ["none"]}, []),
    ],
)
def test_older_names_say_what_to_write(robot: str, parts: dict[str, list[str]], notices: list[str]) -> None:
    spec = RobotIdentifier(robot).resolve_sync().assembly
    assert spec is not None
    assert slot_notices(spec, parts) == notices


@pytest.mark.parametrize(
    ("robot", "arm", "gripper"),
    [
        ("go1", "arm/wx250s", "gripper/wx250s"),
        pytest.param("rbkairos", "arm/ur5e", _GRIPPER, marks=pytest.mark.requires_installed("rbkairos", "arm/ur", _GRIPPER)),
    ],
)
def test_listed_paths_and_completion_use_the_written_names(robot: str, arm: str, gripper: str) -> None:
    effort = next(path for path in entry_paths(f"{robot}[top={arm}[tool={gripper}]]") if path.path == "gripper.top.tool.max_effort")
    assert (effort.part, effort.relative) == ("top[tool]", "max_effort")
    assert complete(f"{robot}[top={arm}[too") == [f"{robot}[top={arm}[tool="]
    assert complete(f"{robot}[top={arm}[tool={gripper}[max_e") == [f"{robot}[top={arm}[tool={gripper}[max_effort="]
