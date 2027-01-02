import pytest

from arena_robots import Sensor
from arena_robots.Robot import RobotIdentifier
from arena_robots.caps import Range, RobotCaps


def test_drone_section(tmp_path):
    (tmp_path / "caps.yaml").write_text("""
drone:
  altitude: [0.5, 2.5]
  vertical: {velocity: [-1.0, 1.0], acceleration: 2.0}
""")
    drone = RobotCaps(robot_dir=tmp_path).drone
    assert drone.altitude == Range(0.5, 2.5)
    assert drone.vertical_velocity == Range(-1.0, 1.0)
    assert drone.vertical_acceleration == 2.0


def test_point_drone_body_and_command_bridge(require_installed):
    require_installed("point_drone")
    caps = RobotIdentifier("point_drone").resolve_sync().effective_caps({})
    assert {"mobile", "drone"} <= caps.available
    assert caps.effective()["body"]["height"] == pytest.approx(0.3)
    assert Sensor.plugin_command_rows(caps.rendered_urdf(), "/model/drone") == [
        ("/model/drone/cmd_vel", "cmd_vel", "geometry_msgs/msg/Twist", "gz.msgs.Twist"),
    ]
