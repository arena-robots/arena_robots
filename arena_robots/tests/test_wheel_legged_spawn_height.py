from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from arena_robots import ARENA_ROBOTS_DIR, urdf_facts

ROBOTS_DIR = Path(ARENA_ROBOTS_DIR) / "robots"
GOLDEN_DIR = Path(__file__).parent / "golden"


@pytest.mark.parametrize("model", ["WLP311D", "WLP311E"])
def test_a_wheel_legged_robot_spawns_with_its_wheels_on_the_ground(model: str) -> None:
    root = ET.fromstring((GOLDEN_DIR / f"{model}_default.urdf").read_text())
    params = yaml.safe_load((ROBOTS_DIR / model / "model_params.yaml").read_text())
    poses = urdf_facts._link_poses(root, params["base_frame"])
    radii = {str(link.get("name")): urdf_facts._collision_radius(link) for link in root.findall("link") if str(link.get("name")).endswith("_wheel")}
    lowest = min(float(poses[name][2, 3]) - radius for name, radius in radii.items() if radius is not None)
    assert params["z_offset"] == pytest.approx(-lowest, abs=0.002)
