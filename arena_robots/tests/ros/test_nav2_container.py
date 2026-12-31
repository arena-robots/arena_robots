from __future__ import annotations

import signal
import subprocess
from typing import Any

import pytest


def _call(node: Any, srv_type: type, name: str, request: Any, timeout: float, tries: int = 1) -> Any:
    import rclpy

    client = node.create_client(srv_type, name)
    assert client.wait_for_service(timeout_sec=timeout), f"{name} never came up"
    for _ in range(tries):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout / tries)
        if future.done():
            break
    assert future.done(), f"{name} did not answer within {timeout} s"
    node.destroy_client(client)
    return future.result()


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize("loaded", [False, True])
def test_the_container_ends_cleanly_on_a_signal(sig: signal.Signals, loaded: bool) -> None:
    packages = pytest.importorskip("ament_index_python.packages")
    try:
        executable = f"{packages.get_package_prefix('arena_robots')}/lib/arena_robots/nav2_container"
    except packages.PackageNotFoundError:
        pytest.skip("arena_robots is not installed")
    import rclpy
    from composition_interfaces.srv import ListNodes, LoadNode

    name = f"stopping_container_{int(sig)}_{int(loaded)}"
    node = rclpy.create_node(f"{name}_client")
    container = subprocess.Popen([executable, "--ros-args", "-r", f"__node:={name}"], stderr=subprocess.PIPE, text=True)
    try:
        _call(node, ListNodes, f"/{name}/_container/list_nodes", ListNodes.Request(), 30.0, tries=6)
        if loaded:
            load = LoadNode.Request(package_name="nav2_collision_monitor", plugin_name="nav2_collision_monitor::CollisionDetector")
            response = _call(node, LoadNode, f"/{name}/_container/load_node", load, 60.0)
            assert response.success, response.error_message
        container.send_signal(sig)
        _, stderr = container.communicate(timeout=20)
    finally:
        container.kill()
        node.destroy_node()
    assert container.returncode == 0, stderr
