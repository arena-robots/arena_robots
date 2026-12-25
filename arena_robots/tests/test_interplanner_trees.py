from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

TREES = sorted((Path(__file__).resolve().parents[2] / "arena_robots" / "config" / "nav2" / "interplanners").glob("*/interplanner_behavior.xml"))
BUILTIN = {"AlwaysSuccess", "Fallback", "ForceSuccess", "Inverter", "KeepRunningUntilFailure", "ReactiveFallback", "ReactiveSequence", "Repeat", "RetryUntilSuccessful", "Sequence", "SequenceWithMemory"}


def _nav2_nodes() -> dict[str, set[str]]:
    model = ET.parse(Path(get_package_share_directory("nav2_behavior_tree")) / "nav2_tree_nodes.xml").getroot()
    return {node.attrib["ID"]: {port.attrib["name"] for port in node if port.tag.endswith("_port")} for node in model.iter() if "ID" in node.attrib}


def test_there_are_trees_to_check() -> None:
    assert len(TREES) >= 15


@pytest.mark.parametrize("tree", TREES, ids=lambda path: path.parent.name)
def test_a_tree_uses_only_nodes_and_ports_of_the_installed_nav2(tree: Path) -> None:
    nodes = _nav2_nodes()
    unknown = []
    for behavior in ET.parse(tree).getroot().iter("BehaviorTree"):
        for element in behavior.iter():
            if element is behavior or element.tag in BUILTIN:
                continue
            if element.tag not in nodes:
                unknown.append(f"<{element.tag}>")
                continue
            unknown += [f"<{element.tag} {port}>" for port in element.attrib if port != "name" and port not in nodes[element.tag]]
    assert unknown == []
