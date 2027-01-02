"""Every mesh a robot renders exists."""

from __future__ import annotations

import configparser
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.Robot import RobotIdentifier

REPO = Path(__file__).resolve().parents[2]
ROBOTS_DIR = Path(ARENA_ROBOTS_DIR) / "robots"
MODELS = sorted(p.parent.name for p in ROBOTS_DIR.glob("*/caps.yaml"))


def _require_parts(model: str, require_installed) -> None:
    """Skips unless the robot's submodules and those of every part its default assembly places are checked out."""
    require_installed(model)
    assembly = RobotIdentifier(model).resolve_sync().assembly
    for kind, parts in (assembly.defaults if assembly is not None else {}).items():
        for part in parts:
            require_installed(f"{kind}/{part.variant}")


def _mesh_path(filename: str) -> Path | None:
    if filename.startswith("file://"):
        return Path(filename.removeprefix("file://"))
    if filename.startswith("package://"):
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

        package, _, rest = filename.removeprefix("package://").partition("/")
        try:
            return Path(get_package_share_directory(package)) / rest
        except PackageNotFoundError:
            return None
    return Path(filename) if filename.startswith("/") else None


def _absent_submodules() -> list[str]:
    """Package-relative paths of the submodules that are not checked out."""
    cfg = configparser.ConfigParser()
    cfg.read(REPO / ".gitmodules")
    absent = []
    for section in cfg.sections():
        path = REPO / cfg[section]["path"]
        if not path.is_dir() or not any(path.iterdir()):
            absent.append(cfg[section]["path"].removeprefix("arena_robots/").rstrip("/") + "/")
    return absent


@pytest.mark.parametrize("model", MODELS)
def test_every_mesh_the_robot_renders_exists(model: str, require_installed):
    pytest.importorskip("xacro")
    _require_parts(model, require_installed)
    root = ET.fromstring(RobotIdentifier(model).resolve_sync().effective_caps({}).rendered_urdf())
    missing = sorted({str(mesh.get("filename")) for mesh in root.iter("mesh") if (path := _mesh_path(str(mesh.get("filename")))) is None or not path.is_file()})
    absent = _absent_submodules()
    unfetched = [name for name in missing if any(f"/{sub}" in name for sub in absent)]
    broken = [name for name in missing if name not in unfetched]
    assert not broken, "\n".join(broken)
    if unfetched:
        pytest.skip(f"{model} names meshes of submodules that are not checked out: {', '.join(unfetched)}")
