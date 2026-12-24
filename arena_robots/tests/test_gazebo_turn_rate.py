from __future__ import annotations

from pathlib import Path

import pytest
import yaml
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.Robot import RobotView

ROBOTS_DIR = Path(ARENA_ROBOTS_DIR) / "robots"
MEASURED = {"jackal": 1.106, "WLP311D": 1.036, "WLP311E": 1.038, "rbsummit": 1.289, "husky": 1.2, "p3at": 1.188, "ridgeback": 1.143}


@pytest.mark.parametrize(("model", "multiplier"), sorted(MEASURED.items()))
def test_a_skid_steer_base_turns_at_the_commanded_rate_in_gazebo(model: str, multiplier: float) -> None:
    control = RobotView(ROBOTS_DIR / model).control_config("gazebo")
    drive = next(section["ros__parameters"] for name, section in control.items() if name.endswith("_velocity_controller"))
    assert drive["wheel_separation_multiplier"] == multiplier
    planar = yaml.safe_load((ROBOTS_DIR / model / "caps.yaml").read_text())["mobile"]["planar"]
    assert planar["gain"]["angular"] == 1.0
