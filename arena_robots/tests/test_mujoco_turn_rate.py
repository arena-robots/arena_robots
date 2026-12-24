from __future__ import annotations

from pathlib import Path

import pytest
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.Robot import RobotView

ROBOTS_DIR = Path(ARENA_ROBOTS_DIR) / "robots"
MEASURED = {"husky": 1.08, "ridgeback": 1.03, "rbsummit": 1.08, "p3at": 1.01, "WLP311D": 1.1, "WLP311E": 1.1, "jackal": 1.43}


@pytest.mark.parametrize(("model", "multiplier"), sorted(MEASURED.items()))
def test_a_skid_steer_base_turns_at_the_commanded_rate_in_mujoco(model: str, multiplier: float) -> None:
    control = RobotView(ROBOTS_DIR / model).control_config("mujoco")
    drive = next(section["ros__parameters"] for name, section in control.items() if name.endswith("_velocity_controller"))
    assert drive["wheel_separation_multiplier"] == multiplier
