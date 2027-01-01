"""Every picture a mesh shows lies beside it, RViz ends on one it cannot open."""

import re
from pathlib import Path
from urllib.parse import unquote

import pytest

_ROOT = Path(__file__).resolve().parents[1]
_IMAGE = re.compile(rb'<image\b[^>]*\bid="([^"]+)"[^>]*>.*?<init_from>([^<]+)</init_from>', re.DOTALL)
_SURFACE = re.compile(rb"<surface\b.*?<init_from>([^<]+)</init_from>", re.DOTALL)


def _missing_pictures(mesh: Path) -> list[str]:
    """The pictures the materials of a COLLADA mesh show that are not where it names them."""
    data = mesh.read_bytes()
    shown = {image.strip() for image in _SURFACE.findall(data)}
    names = [unquote(name.strip().decode()).removeprefix("file://") for image, name in _IMAGE.findall(data) if image in shown]
    return [name for name in names if not (mesh.parent / name).is_file()]


def _mesh(tmp_path: Path, shown: str) -> Path:
    mesh = tmp_path / "box.dae"
    mesh.write_text(f'<COLLADA><image id="skin" name="skin">\n<init_from>my%20skin.png</init_from></image><newparam><surface type="2D"><init_from>{shown}</init_from></surface></newparam></COLLADA>')
    return mesh


def test_a_shown_picture_has_to_be_there(tmp_path: Path) -> None:
    mesh = _mesh(tmp_path, "skin")
    assert _missing_pictures(mesh) == ["my skin.png"]
    (tmp_path / "my skin.png").touch()
    assert _missing_pictures(mesh) == []


def test_a_picture_no_material_shows_may_be_missing(tmp_path: Path) -> None:
    assert _missing_pictures(_mesh(tmp_path, "other")) == []


@pytest.mark.parametrize("folder", ["components", "robots"])
def test_the_pictures_of_all_checked_out_meshes_are_there(folder: str) -> None:
    meshes = [path for path in (_ROOT / folder).rglob("*") if path.suffix.lower() == ".dae"]
    missing = {path.relative_to(_ROOT).as_posix(): names for path in meshes if (names := _missing_pictures(path))}
    assert missing == {}
