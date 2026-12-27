"""Every default lidar stands on its robot: the gap between the part's foot and the robot's visual surface under it, from the served URDF's meshes."""

import math
import xml.etree.ElementTree as ET
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from arena_robots.assembly import resolve
from arena_robots.request import InstanceRequest
from arena_robots.Robot import RobotIdentifier
from arena_robots.SetupFile import Config
from arena_robots.urdf_facts import _dae_placements, _local_name

GOLDEN_DIR = Path(__file__).parent / "golden"
ROBOT_NAMES = sorted(p.name.removesuffix("_default.urdf") for p in GOLDEN_DIR.glob("*_default.urdf"))
MAX_GAP = 0.002
FOOT_AREA = 2e-4
ON_LEGS = {"rplidar"}
MAKER_PLACED = {
    "rbtheron": "Robotnik's rbtheron.urdf.xacro hangs the hokuyo in the corner pocket on a bracket the meshes do not model",
    "rbrobout": "Robotnik's rbrobout.urdf.xacro places the microScan3 on the corner step, whose top is open in the mesh",
    "mpo700": "Neobotix's mpo_700.urdf.xacro hangs the S300 beside the wheel on a corner bracket the meshes do not model",
}


def _rpy(values: str | None) -> np.ndarray:
    r, p, y = (float(v) for v in (values or "0 0 0").split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def _pose(origin: ET.Element | None) -> np.ndarray:
    pose = np.eye(4)
    if origin is not None:
        pose[:3, :3] = _rpy(origin.get("rpy"))
        pose[:3, 3] = [float(v) for v in (origin.get("xyz") or "0 0 0").split()]
    return pose


def _dae_triangles(path: Path) -> np.ndarray:
    root = ET.parse(path).getroot()
    unit = next((float(e.get("meter", 1.0)) for e in root.iter() if _local_name(e.tag) == "unit"), 1.0)
    geometries = {}
    for geometry in (e for e in root.iter() if _local_name(e.tag) == "geometry"):
        sources = {e.get("id"): np.array((next(a for a in e if _local_name(a.tag) == "float_array").text or "").split(), dtype=float).reshape(-1, 3) for e in geometry.iter() if _local_name(e.tag) == "source" and any(_local_name(a.tag) == "float_array" for a in e)}
        vertices = {e.get("id"): sources[next(i for i in e if _local_name(i.tag) == "input" and i.get("semantic") == "POSITION").get("source").lstrip("#")] for e in geometry.iter() if _local_name(e.tag) == "vertices"}
        tris = [np.zeros((0, 3, 3))]
        for prim in (e for e in geometry.iter() if _local_name(e.tag) in ("triangles", "polylist")):
            inputs = [i for i in prim if _local_name(i.tag) == "input"]
            stride = max(int(i.get("offset", 0)) for i in inputs) + 1
            vertex = next(i for i in inputs if i.get("semantic") == "VERTEX")
            p = np.array((next(e for e in prim if _local_name(e.tag) == "p").text or "").split(), dtype=int)
            positions = vertices[vertex.get("source").lstrip("#")]
            index = p[int(vertex.get("offset", 0)) :: stride]
            tris.append(positions[index[: len(index) // 3 * 3]].reshape(-1, 3, 3))
        geometries[str(geometry.get("id"))] = np.concatenate(tris)
    nodes = {e.get("id"): e for e in root.iter() if _local_name(e.tag) == "node"}
    shown = {str(e.get("url")).lstrip("#") for e in root.iter() if _local_name(e.tag) == "instance_visual_scene"}
    scenes = [e for e in root.iter() if _local_name(e.tag) == "visual_scene" and str(e.get("id")) in shown]
    placements = [placement for scene in scenes for placement in _dae_placements(scene, np.eye(4), nodes)] or [(name, np.eye(4)) for name in geometries]
    return np.concatenate([np.zeros((0, 3, 3)), *(geometries[name] @ pose[:3, :3].T + pose[:3, 3] for name, pose in placements if name in geometries)]) * unit


def _mesh_triangles(path: Path) -> np.ndarray:
    if path.suffix.lower() == ".dae":
        return _dae_triangles(path)
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little") if len(data) >= 84 else -1
    if len(data) == 84 + 50 * count:
        raw = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=count, offset=84)
        return raw["v"].astype(float)
    points = [[float(t) for t in line.split()[1:4]] for line in data.decode("ascii").splitlines() if line.strip().startswith("vertex")]
    return np.array(points, dtype=float).reshape(-1, 3, 3)


def _box(size: list[float]) -> np.ndarray:
    x, y, z = (s / 2 for s in size)
    c = np.array([[sx * x, sy * y, sz * z] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(faces)]


def _cylinder(radius: float, length: float) -> np.ndarray:
    a = np.linspace(0, 2 * math.pi, 49)
    ring = np.stack([np.cos(a) * radius, np.sin(a) * radius, np.zeros_like(a)], axis=1)
    lo, hi = ring - [0, 0, length / 2], ring + [0, 0, length / 2]
    center = np.array([0.0, 0.0, length / 2])
    side = [np.stack([lo[:-1], lo[1:], hi[1:]], 1), np.stack([lo[:-1], hi[1:], hi[:-1]], 1)]
    caps = [np.stack([np.tile(-center, (48, 1)), lo[1:], lo[:-1]], 1), np.stack([np.tile(center, (48, 1)), hi[:-1], hi[1:]], 1)]
    return np.concatenate(side + caps)


def _link_triangles(path: str) -> dict[str, np.ndarray]:
    root = ET.parse(path).getroot()
    joints = {j.find("child").get("link"): (j.find("parent").get("link"), _pose(j.find("origin"))) for j in root.findall("joint")}
    world: dict[str, np.ndarray] = {}

    def pose(link: str) -> np.ndarray:
        if link not in world:
            world[link] = pose(joints[link][0]) @ joints[link][1] if link in joints else np.eye(4)
        return world[link]

    out = {}
    for link in root.findall("link"):
        name, tris = str(link.get("name")), []
        for visual in link.findall("visual"):
            geometry = visual.find("geometry")
            mesh, box, cylinder = geometry.find("mesh"), geometry.find("box"), geometry.find("cylinder")
            if mesh is not None:
                t = _mesh_triangles(Path(mesh.get("filename").removeprefix("file://"))) * np.array([float(v) for v in (mesh.get("scale") or "1 1 1").split()])
            elif box is not None:
                t = _box([float(v) for v in box.get("size").split()])
            elif cylinder is not None:
                t = _cylinder(float(cylinder.get("radius")), float(cylinder.get("length")))
            else:
                continue
            placed = pose(name) @ _pose(visual.find("origin"))
            tris.append(t @ placed[:3, :3].T + placed[:3, 3])
        out[name] = np.concatenate(tris) if tris else np.zeros((0, 3, 3))
    return out


def _part_links(path: str, parent: str, xyz: tuple[float, ...]) -> set[str]:
    """Links of the part attached at ``xyz`` on ``parent``: the subtree under that joint."""
    root = ET.parse(path).getroot()
    joints = [(j.find("parent").get("link"), j.find("child").get("link"), _pose(j.find("origin"))[:3, 3]) for j in root.findall("joint")]
    tops = [child for par, child, at in joints if par == parent and np.allclose(at, xyz, atol=1e-6)]
    assert tops, f"no joint at {xyz} on {parent} in {path}"
    out, todo = set(), list(tops)
    while todo:
        link = todo.pop()
        out.add(link)
        todo += [child for par, child, _ in joints if par == link]
    return out


def _heights(tri: np.ndarray, x: float, y: float) -> np.ndarray:
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v0, v1, v2 = b[:, :2] - a[:, :2], c[:, :2] - a[:, :2], np.array([x, y]) - a[:, :2]
    den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
    ok = np.abs(den) > 1e-15
    safe = np.where(ok, den, 1.0)
    u = np.where(ok, (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / safe, -1.0)
    v = np.where(ok, (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / safe, -1.0)
    z = a[:, 2] + u * (b[:, 2] - a[:, 2]) + v * (c[:, 2] - a[:, 2])
    return z[ok & (u >= 0) & (v >= 0) & (u + v <= 1)]


def _inside(q: tuple[float, float], t: np.ndarray) -> bool:
    a, b, c = t[:, :2]
    d = [(p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1]) for p1, p2, p3 in ((q, a, b), (q, b, c), (q, c, a))]
    return not (min(d) < 0 < max(d))


def _gap(robot: str, mount: str) -> float | None:
    """The part's foot minus the highest robot surface under it, mirrored for a part hung upside down; None without geometry or support."""
    view = RobotIdentifier(robot).resolve_sync()
    path = str(InstanceRequest.of(view, Config(robot=robot, parts={})).caps_of(view).served_urdf().path)
    with_part = _link_triangles(path)
    placement = next(p for p in resolve(view.assembly, {}).placements if p.mount.name == mount)
    mine = _part_links(path, f"{view.assembly.prefix}{placement.mount.parent}", placement.mount.xyz)
    parts = [with_part[n] for n in mine if len(with_part[n])]
    if not parts:
        return None
    sign = -1.0 if _rpy(" ".join(str(v) for v in view.assembly.mounts[mount].rpy))[2, 2] < 0 else 1.0
    flip = np.array([1.0, 1.0, sign])
    tri = np.concatenate(parts) * flip
    rest = np.concatenate([t for n, t in with_part.items() if n not in mine and len(t)]) * flip
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    down = sign * n[:, 2] / np.maximum(np.linalg.norm(n, axis=1), 1e-12) < -0.9
    zc = tri[:, :, 2].mean(1)
    levels: dict[float, float] = {}
    for z, a in zip(np.round(zc[down], 3), area[down], strict=True):
        levels[float(z)] = levels.get(float(z), 0.0) + float(a)
    variant = next(d.variant for d in view.assembly.defaults["lidar"] if d.mount == mount)
    foot = float(tri[:, :, 2].min()) if variant in ON_LEGS else next(z for z in sorted(levels) if levels[z] >= FOOT_AREA)
    under = tri[(tri[:, :, 2].min(1) < foot + 0.0015) if variant in ON_LEGS else down & (np.abs(zc - foot) < 0.0015)]
    lo, hi = under.reshape(-1, 3)[:, :2].min(0), under.reshape(-1, 3)[:, :2].max(0)
    grid = [(x, y) for x in np.linspace(lo[0], hi[0], 7) for y in np.linspace(lo[1], hi[1], 7) if any(_inside((x, y), t) for t in under)]
    support = [z[z <= foot + 0.0005].max() for z in (_heights(rest, x, y) for x, y in grid) if (z <= foot + 0.0005).any()]
    return float(foot - max(support)) if support else None


def _default_lidars(robot: str) -> list[str]:
    view = RobotIdentifier(robot).resolve_sync()
    return [d.mount for d in view.assembly.defaults.get("lidar", [])] if view.assembly is not None else []


def _default_parts(robot: str) -> list[str]:
    view = RobotIdentifier(robot).resolve_sync()
    return [f"{kind}/{part.variant}" for kind, parts in view.assembly.defaults.items() for part in parts] if view.assembly is not None else []


@pytest.mark.parametrize("robot_name", [r for r in ROBOT_NAMES if r not in MAKER_PLACED])
def test_default_lidar_stands_on_its_robot(robot_name: str, require_installed: Callable[[str], None]) -> None:
    for name in (robot_name, *_default_parts(robot_name)):
        require_installed(name)
    for mount in _default_lidars(robot_name):
        gap = _gap(robot_name, mount)
        if gap is not None:
            assert abs(gap) <= MAX_GAP, f"{robot_name} {mount}: the lidar's foot is {gap * 1000:+.1f} mm from the surface under it"


@pytest.mark.parametrize("robot_name", sorted(MAKER_PLACED))
def test_maker_placed_lidars_keep_their_named_exception(robot_name: str, require_installed: Callable[[str], None]) -> None:
    require_installed(robot_name)
    assert _default_lidars(robot_name), f"{robot_name}: {MAKER_PLACED[robot_name]}, but it has no default lidar any more"
