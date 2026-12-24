from __future__ import annotations

import signal
import subprocess
import time

import pytest


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize("loaded", [False, True])
def test_the_container_ends_cleanly_on_a_signal(sig: signal.Signals, loaded: bool) -> None:
    packages = pytest.importorskip("ament_index_python.packages")
    try:
        executable = f"{packages.get_package_prefix('arena_robots')}/lib/arena_robots/nav2_container"
    except packages.PackageNotFoundError:
        pytest.skip("arena_robots is not installed")
    container = subprocess.Popen([executable, "--ros-args", "-r", "__node:=stopping_container"], stderr=subprocess.PIPE, text=True)
    try:
        listed = ["ros2", "component", "list", "/stopping_container"]
        deadline = time.monotonic() + 30.0
        while subprocess.run(listed, stdout=subprocess.DEVNULL, timeout=30, check=False).returncode:
            assert time.monotonic() < deadline, "the container never came up"
        if loaded:
            load = ["ros2", "component", "load", "/stopping_container", "nav2_collision_monitor", "nav2_collision_monitor::CollisionDetector"]
            subprocess.run(load, timeout=60, check=True)
        container.send_signal(sig)
        _, stderr = container.communicate(timeout=20)
    finally:
        container.kill()
    assert container.returncode == 0, stderr
