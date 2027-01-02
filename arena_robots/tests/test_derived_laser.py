from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import pytest
import yaml
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.Robot import RobotIdentifier

ROBOTS_DIR = Path(ARENA_ROBOTS_DIR) / "robots"


def test_no_mobile_cap_file_authors_a_laser_block():
    for path in sorted(ROBOTS_DIR.glob("*/caps.yaml")):
        assert "laser" not in yaml.safe_load(path.read_text())["mobile"], path


class TestRenderedCaps:
    @pytest.fixture(autouse=True)
    def _rendering(self) -> None:
        pytest.importorskip("xacro", reason="xacro is not importable, run under the Arena container")

    def test_effective_and_snapshot_include_the_derived_laser(self, require_installed: Callable[[str], None]):
        require_installed("jackal")
        caps = RobotIdentifier("jackal").resolve_sync().effective_caps({})
        assert caps.snapshot()["effective"]["mobile"]["laser"] == caps.effective()["mobile"]["laser"]
        assert caps.snapshot()["provenance"]["mobile.laser.range"] == "urdf"
