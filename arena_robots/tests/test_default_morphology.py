"""Each robot's default assembly: its sensors stay the same when the defaults are pinned, and its URDF is one tree."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.assembly import RequestPart, resolve
from arena_robots.Robot import RobotIdentifier
from arena_robots.served_urdf import canonical

ROBOT_NAMES = sorted(p.parent.name for p in Path(ARENA_ROBOTS_DIR).glob("robots/*/assembly.yaml") if p.parent.name != "fr3")


class TestEffectiveSensorsOfThePinnedDefault:
    """Pinning the default placements in a request leaves the sensors as they are."""

    @pytest.mark.parametrize("robot_name", ROBOT_NAMES)
    def test_default_sensors_have_unique_names_under_the_namespace(self, robot_name: str) -> None:
        view = RobotIdentifier(robot_name).resolve_sync()
        assert view.assembly is not None, f"{robot_name} has no assembly.yaml"
        sensors = view.effective_sensors({})
        assert sensors
        assert len({s.name for s in sensors}) == len(sensors)
        assert all(s.topic.startswith("${namespace}/") for s in sensors)

    @pytest.mark.parametrize("robot_name", ROBOT_NAMES)
    def test_pinned_default_request_keeps_sensor_names_and_topics(self, robot_name: str) -> None:
        view = RobotIdentifier(robot_name).resolve_sync()
        pinned: dict[str, list[RequestPart]] = {}
        for placement in resolve(view.assembly, {}).placements:
            pinned.setdefault(placement.type, []).append(RequestPart(variant=placement.variant, mount=placement.mount.name, overrides=placement.overrides))
        assert [(s.name, s.topic) for s in view.effective_sensors(pinned)] == [(s.name, s.topic) for s in view.effective_sensors({})]

    @pytest.mark.parametrize("robot_name", ROBOT_NAMES)
    def test_default_pinned_by_mount_and_variant_alone_keeps_sensor_names_and_topics(self, robot_name: str) -> None:
        view = RobotIdentifier(robot_name).resolve_sync()
        pinned: dict[str, list[RequestPart]] = {}
        for placement in resolve(view.assembly, {}).placements:
            pinned.setdefault(placement.type, []).append(RequestPart(variant=placement.variant, mount=placement.mount.name))
        assert [(s.name, s.topic) for s in view.effective_sensors(pinned)] == [(s.name, s.topic) for s in view.effective_sensors({})]


@pytest.mark.parametrize("robot_name", ROBOT_NAMES)
def test_default_urdf_is_a_single_rooted_tree(robot_name: str) -> None:
    """robot_state_publisher rejects a description whose links do not form one tree."""
    root = ET.fromstring(canonical(RobotIdentifier(robot_name).resolve_sync(), {}))
    links = {link.get("name") for link in root.findall("link")}
    children = [joint.find("child").get("link") for joint in root.findall("joint")]
    assert len(children) == len(set(children)), f"{robot_name}: a link has two parent joints"
    assert len(links - set(children)) == 1, f"{robot_name}: roots {sorted(links - set(children))}"
