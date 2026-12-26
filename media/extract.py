"""Reads every robot definition and the task kinds of arena_robots for flow.py"""

import ast
import re
from pathlib import Path
from typing import Any, TypedDict

import yaml

ROOT = Path(__file__).resolve().parents[1] / "arena_robots"
DRIVES = {
    "diff_drive_controller": "diff",
    "mecanum_drive_controller": "mecanum",
    "swerve": "swerve",
    "omni": "omni",
    "ackermann": "ackermann",
}

type Yaml = dict[str, Yaml] | list[Yaml] | str | float | bool | None


class Robot(TypedDict):
    base: str
    parts: dict[str, list[str]]
    has: list[str]


class Action(TypedDict):
    cap: str
    served: bool


def load(path: Path) -> dict[str, Any]:
    return (yaml.safe_load(path.read_text()) or {}) if path.exists() else {}


def component(kind: str, variant: str) -> Path:
    """Folder of a component, a family such as arm/ur holds its variants in one file."""
    name = variant.split("[")[0]
    folder = ROOT / "components" / kind / name
    if folder.exists():
        return folder
    return next(f.parent for f in folder.parent.glob("*/component.yaml") if name in (load(f).get("variants") or []))


def kinds(node: Yaml) -> set[str]:
    """Every `type` value below a node."""
    if isinstance(node, dict):
        kind = node.get("type")
        return ({kind} if isinstance(kind, str) else set()).union(*map(kinds, node.values()))
    return set().union(*map(kinds, node)) if isinstance(node, list) else set()


def rings(xml: str) -> int:
    return max(
        (int(n) for n in re.findall(r"<vertical>.*?<samples>(\d+)</samples>", xml, re.DOTALL)),
        default=1,
    )


def sensors(kind: str, variant: str) -> set[str]:
    types = kinds(load(component(kind, variant) / "component.yaml").get("sensor"))
    out = {name for name, source in (("rgb", "image"), ("imu", "imu"), ("contact", "contact")) if source in types}
    if kind == "lidar":
        out.add("scan")
    if kind == "camera" and types & {"depth", "pointcloud"}:
        out.add("depth")
    return out


def robot(folder: Path) -> Robot:
    """Base, parts and capabilities of a robot folder, a preset resolved to its base."""
    preset = load(folder / "preset.yaml")
    base = folder.parent / preset["robot"] if preset else folder
    caps, assembly, control = (load(base / f"{name}.yaml") for name in ("caps", "assembly", "control"))
    parts = {kind: [p["variant"] for p in group] for kind, group in (assembly.get("defaults") or {}).items()}
    for kind, group in (preset.get("parts") or {}).items():
        parts.setdefault(kind, []).extend(group if isinstance(group, list) else [group])
    manager = control.get("controller_manager", {}).get("ros__parameters", {})
    types = [c["type"].lower() for c in manager.values() if isinstance(c, dict) and "type" in c]
    mobile = caps.get("mobile") or {}
    has = {name for key, name in DRIVES.items() if any(key in t for t in types)}
    for name, present in (
        ("gait", (base / "champ").exists()),
        ("policy", (base / "config/policies").exists()),
        ("ackermann", mobile.get("min_turning_radius")),
    ):
        if present:
            has = (has - {"diff"}) | {name}
    if mobile.get("climbs"):
        has.add("stairs")
    has |= {cap for cap in ("arm", "gripper", "lift") if cap in caps or cap in parts}
    has |= {cap for cap in ("power", "acoustics") if cap in caps}
    has = has.union(*(sensors(kind, v) for kind, group in parts.items() for v in group))
    urdf = ROOT / f"tests/golden/{base.name}_default.urdf"
    lidars = re.findall(r'<sensor [^>]*type="gpu_lidar">.*?</sensor>', urdf.read_text(), re.DOTALL) if urdf.exists() else []
    if any(rings(lidar) > 1 for lidar in lidars):
        has.add("cloud")
    return {"base": base.name, "parts": parts, "has": sorted(has)}


def actions() -> dict[str, Action]:
    """Capability of every TaskKind and whether the task server has an endpoint for it, from the source text."""
    tree = ast.parse((ROOT / "arena_robots/task_kinds.py").read_text())
    kinds: dict[str, str] = {}
    tables: dict[str, dict[str, str]] = {}
    for node in tree.body:
        match node:
            case ast.ClassDef(name="TaskKind", body=body):
                for entry in body:
                    match entry:
                        case ast.Assign(targets=[ast.Name(id=name)], value=value):
                            kinds[name] = ast.literal_eval(value)
            case ast.AnnAssign(target=ast.Name(id=table), value=ast.Dict(keys=keys, values=values)):
                tables[table] = {k.attr: ast.literal_eval(v) for k, v in zip(keys, values, strict=True) if isinstance(k, ast.Attribute)}
    return {
        value: {
            "cap": tables["TASK_KIND_CAP"][name],
            "served": name in tables["PUBLIC_SUFFIX"],
        }
        for name, value in kinds.items()
    }


def robots() -> dict[str, Robot]:
    """Every robot with a definition, by folder name."""
    return {d.name: robot(d) for d in sorted((ROOT / "robots").iterdir()) if (d / "caps.yaml").exists() or (d / "preset.yaml").exists()}
