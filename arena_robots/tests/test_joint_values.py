"""Guards each robot's joint values and ranges, link inertials, collision shapes and joint placements, its joints on the armature floor and its rendered meshes, run as a script to rewrite golden/joint_values.yaml."""

from __future__ import annotations

import configparser
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.Robot import RobotIdentifier

GOLDEN = Path(__file__).parent / "golden" / "joint_values.yaml"
REPO = Path(__file__).resolve().parents[2]
ROBOTS_DIR = Path(ARENA_ROBOTS_DIR) / "robots"
MODELS = sorted(p.parent.name for p in ROBOTS_DIR.glob("*/caps.yaml"))
MOVING = ("revolute", "continuous", "prismatic")
SHAPES = {"box": ("size",), "cylinder": ("radius", "length"), "sphere": ("radius",), "mesh": ("filename", "scale")}


def _number(value: str | None) -> float:
    return round(float(value or 0.0), 6)


def _collision(collision: ET.Element) -> str:
    geometry = collision.find("geometry")
    shape = next(iter(geometry), None) if geometry is not None else None
    if shape is None:
        return "none"
    return " ".join([shape.tag, *(str(shape.get(key)).rsplit("/", 1)[-1] for key in SHAPES.get(shape.tag, ()) if shape.get(key) is not None)])


def _origin(origin: ET.Element | None) -> list[float]:
    if origin is None:
        return [0.0] * 6
    return [_number(v) for key in ("xyz", "rpy") for v in (origin.get(key) or "0 0 0").split()]


def joint_values(model: str) -> dict:
    """Effective values of every moving joint, every link and every joint placement of the robot's default instance, its total mass and the driven joints with no authored armature."""
    caps = RobotIdentifier(model).resolve_sync().effective_caps({})
    root = ET.fromstring(caps.rendered_urdf())
    drives = caps.drives.all() if caps.drives is not None else {}
    joints: dict[str, dict] = {}
    for joint in root.iter("joint"):
        if joint.get("type") not in MOVING:
            continue
        name = str(joint.get("name"))
        limit, dynamics = joint.find("limit"), joint.find("dynamics")
        row = {
            "damping": _number(dynamics.get("damping") if dynamics is not None else None),
            "friction": _number(dynamics.get("friction") if dynamics is not None else None),
            "effort": _number(limit.get("effort") if limit is not None else None),
            "velocity": _number(limit.get("velocity") if limit is not None else None),
            "lower": _number(limit.get("lower") if limit is not None else None),
            "upper": _number(limit.get("upper") if limit is not None else None),
        }
        if (drive := drives.get(name)) is not None:
            row |= {"kp": round(drive.kp, 6), "kd": round(drive.kd, 6), "command": drive.command, "armature": drive.armature, "frictionloss": drive.frictionloss}
        joints[name] = row
    links: dict[str, dict] = {}
    for link in root.iter("link"):
        mass, inertia, origin = link.find("inertial/mass"), link.find("inertial/inertia"), link.find("inertial/origin")
        row = {"mass": _number(mass.get("value") if mass is not None else None)}
        if inertia is not None:
            row["inertia"] = [_number(inertia.get(key)) for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        if origin is not None:
            row["com"] = _origin(origin)
        if collisions := sorted(_collision(c) for c in link.findall("collision")):
            row["collision"] = collisions
        links[str(link.get("name"))] = row
    placements = {str(joint.get("name")): _origin(joint.find("origin")) for joint in root.iter("joint")}
    mass = round(sum(float(m.get("value") or 0.0) for m in root.iter("mass")), 4)
    floor = sorted(name for name, drive in drives.items() if drive.armature is None)
    return {"mass": mass, "armature_floor": floor, "joints": joints, "links": links, "placements": placements}


def _golden() -> dict:
    return yaml.safe_load(GOLDEN.read_text()) if GOLDEN.is_file() else {}


def _require_parts(model: str, require_installed) -> None:
    """Skips unless the robot's submodules and those of every part its default assembly places are checked out."""
    require_installed(model)
    assembly = RobotIdentifier(model).resolve_sync().assembly
    for kind, parts in (assembly.defaults if assembly is not None else {}).items():
        for part in parts:
            require_installed(f"{kind}/{part.variant}")


def _values(model: str, require_installed) -> tuple[dict, dict]:
    pytest.importorskip("xacro")
    if model not in (golden := _golden()):
        pytest.fail(f"{model} has no entry in {GOLDEN.name}, run this test file as a script to add it")
    try:
        return joint_values(model), golden[model]
    except Exception:
        _require_parts(model, require_installed)
        raise


@pytest.mark.parametrize("model", MODELS)
def test_joint_values_match_the_golden(model: str, require_installed):
    values, golden = _values(model, require_installed)
    assert values["mass"] == pytest.approx(golden["mass"], abs=1e-3)
    assert values["joints"] == golden["joints"]


@pytest.mark.parametrize("model", MODELS)
def test_link_inertials_collision_shapes_and_placements_match_the_golden(model: str, require_installed):
    values, golden = _values(model, require_installed)
    assert values["links"] == golden["links"]
    assert values["placements"] == golden["placements"]


@pytest.mark.parametrize("model", MODELS)
def test_driven_joints_on_the_armature_floor_are_the_known_ones(model: str, require_installed):
    values, golden = _values(model, require_installed)
    assert values["armature_floor"] == golden["armature_floor"]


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


if __name__ == "__main__":
    out = _golden()
    for model in sys.argv[1:] or MODELS:
        try:
            out[model] = joint_values(model)
        except Exception as exc:
            print(f"{model}: {type(exc).__name__}: {exc}", file=sys.stderr)
    GOLDEN.write_text(yaml.safe_dump(out, sort_keys=True))
