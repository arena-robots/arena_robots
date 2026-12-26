"""The rewritten nav2 parameter file keeps a long source list whole through launch's substitution pass."""

from pathlib import Path

import launch
import yaml
from launch_ros.descriptions import ParameterFile

from arena_robots.nav2 import UnfoldedRewrittenYaml

SOURCES = "camera_face_points camera_face_points_clearing lidar_points lidar_points_clearing"


def _rewritten(tmp_path: Path, context: launch.LaunchContext) -> Path:
    source = tmp_path / "nav2.yaml"
    source.write_text(yaml.dump({"local_costmap": {"local_costmap": {"ros__parameters": {"voxel_layer": {"observation_sources": SOURCES}}}}}, width=10**6))
    return Path(UnfoldedRewrittenYaml(source_file=str(source), root_key="/arena/env_0/arena_env_node/go1", param_rewrites={}, convert_types=True).perform(context))


def _sources(path: Path) -> str:
    return yaml.safe_load(path.read_text())["/arena/env_0/arena_env_node/go1"]["local_costmap"]["local_costmap"]["ros__parameters"]["voxel_layer"]["observation_sources"]


def test_a_source_list_longer_than_a_line_stays_on_one_line(tmp_path: Path):
    path = _rewritten(tmp_path, launch.LaunchContext())
    assert len(SOURCES) > 80
    assert any(SOURCES in line for line in path.read_text().splitlines())
    assert _sources(path) == SOURCES


def test_the_source_list_survives_the_substitution_pass(tmp_path: Path):
    context = launch.LaunchContext()
    parameters = ParameterFile(str(_rewritten(tmp_path, context)), allow_substs=True)
    assert _sources(Path(parameters.evaluate(context))) == SOURCES
