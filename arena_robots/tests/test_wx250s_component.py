"""WidowX 250 S arm and gripper components on go1 and a1: caps, start pose, lidar clearance, rendered URDF."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest
from arena_robots.assembly import build_request, resolve
from arena_robots.caps import RobotCaps
from arena_robots.catalog import Catalog, render_control_joints
from arena_robots.champ import leg_maps
from arena_robots.request import InstanceRequest
from arena_robots.Robot import RobotIdentifier
from arena_robots.SetupFile import Config

_ARM_JOINTS = [f"arm_{joint}" for joint in ("waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate")]
_PARTS = {"top": ["arm/wx250s[tool=gripper/wx250s]"]}


def _caps(robot: str, parts: dict[str, list[str]]) -> RobotCaps:
    view = RobotIdentifier(robot).resolve_sync()
    return InstanceRequest.of(view, Config(robot=robot, parts=parts)).caps_of(view)


def _joint_x(urdf: str, name: str) -> float:
    joint = next(j for j in ET.fromstring(urdf).findall("joint") if j.get("name") == name)
    return float(joint.find("origin").get("xyz").split()[0])


@pytest.mark.parametrize("robot", ["go1", "a1"])
class TestQuadrupedWithWx250s:
    def test_arm_chain_tip_and_poses(self, robot: str) -> None:
        arm = _caps(robot, _PARTS).arm["top"]
        assert (arm.chain, arm.tip_link, arm.base_link, arm.controller) == (_ARM_JOINTS, "arm_tool0", "trunk", "arm_controller")
        assert set(arm.named_poses) == {"stow", "ready", "wave_up", "wave_l", "wave_r"}

    def test_gripper_joint_and_positions(self, robot: str) -> None:
        gripper = _caps(robot, _PARTS).gripper["top_tool"]
        assert (gripper.joint, gripper.positions, gripper.max_effort) == ("gripper_left_finger", {"open": 0.037, "close": 0.015}, 5.0)

    def test_arm_joints_start_stowed(self, robot: str) -> None:
        view = RobotIdentifier(robot).resolve_sync()
        request, cleared_sockets, cleared_types = build_request(view.assembly, _PARTS)
        resolved = resolve(view.assembly, request, cleared_sockets=cleared_sockets, cleared_types=cleared_types)
        initial = {str(j["name"]): j.get("initial_value") for j in render_control_joints(resolved, Catalog(), prefix="")}
        assert {name: initial[name] for name in _ARM_JOINTS} == _caps(robot, _PARTS).arm["top"].named_poses["stow"]

    def test_lidar_moves_only_for_the_arm(self, robot: str) -> None:
        front = RobotIdentifier(robot).resolve_sync().assembly.mounts["front"]
        assert _joint_x(_caps(robot, {}).rendered_urdf(), "lidar_base_joint") == front.xyz[0]
        assert _joint_x(_caps(robot, _PARTS).rendered_urdf(), "lidar_base_joint") == front.yields_to["top"][0]

    def test_arm_and_gripper_weigh_what_the_datasheet_gives(self, robot: str) -> None:
        assert _caps(robot, _PARTS).mass_split()["components"] == pytest.approx(2.35, abs=1e-3)

    def test_material_names_are_unique(self, robot: str) -> None:
        names = [m.get("name") for m in ET.fromstring(_caps(robot, _PARTS).rendered_urdf()).findall("material")]
        assert len(names) == len(set(names))

    def test_a_base_as_wide_as_the_back_gets_no_plate(self, robot: str) -> None:
        assert "arm_plate" not in _caps(robot, _PARTS).rendered_urdf()

    @pytest.mark.requires_installed("arm/ur")
    def test_a_base_wider_than_the_back_gets_a_plate(self, robot: str) -> None:
        assert _joint_x(_caps(robot, {"top": ["arm/ur5e"]}).rendered_urdf(), "arm_plate_joint") == pytest.approx(-0.0355)

    @pytest.mark.parametrize(
        "arm",
        [
            "wx250s",
            pytest.param("ur5e", marks=pytest.mark.requires_installed("arm/ur")),
            pytest.param("fr3", marks=pytest.mark.requires_installed("arm/fr3")),
        ],
    )
    def test_no_arm_counts_as_a_leg(self, robot: str, arm: str) -> None:
        bare = leg_maps(_caps(robot, {}).rendered_urdf(), "base")
        assert leg_maps(_caps(robot, {"top": [f"arm/{arm}"]}).rendered_urdf(), "base") == bare
