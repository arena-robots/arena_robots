"""Straight-line velocity control for the direct_flight mobile adapter."""

from __future__ import annotations

import math

import rclpy
from arena_rclpy_mixins.params import Param, Range, declare
from arena_rclpy_mixins.spin import spin_node
from arena_rclpy_mixins.Time import TimeNode
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

FlightPose = tuple[float, float, float, float]


def velocity_command(
    pose: FlightPose,
    goal: FlightPose,
    gain: float,
    max_speed: float,
    max_climb: float,
    max_yaw_rate: float,
) -> Twist:
    """Turn a map-frame pose error into a bounded base-yaw-frame command."""
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    distance = math.hypot(dx, dy)
    speed = min(gain, max_speed / distance) if distance else 0.0
    c, s = math.cos(pose[3]), math.sin(pose[3])
    vz = gain * (goal[2] - pose[2])
    wz = gain * math.remainder(goal[3] - pose[3], math.tau)

    command = Twist()
    command.linear.x = speed * (c * dx + s * dy)
    command.linear.y = speed * (-s * dx + c * dy)
    command.linear.z = max(-max_climb, min(max_climb, vz))
    command.angular.z = max(-max_yaw_rate, min(max_yaw_rate, wz))
    return command


def _yaw(q: Quaternion) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DroneDirect(TimeNode):
    def __init__(self) -> None:
        super().__init__("drone_direct")
        goal_topic = declare(self, Param[str]("goal_topic", "goal_pose", "Map-frame flight goal topic.")).value
        cmd_vel_topic = declare(self, Param[str]("cmd_vel_topic", "cmd_vel", "Body-frame velocity command topic.")).value
        self._base_frame = declare(self, Param[str]("base_frame", "base_link", "Drone base link TF frame.")).value
        self._gain = declare(self, Param[float]("gain", 1.0, "Proportional flight controller gain.", constraint=Range(lo=0.0, lo_open=True))).value
        self._max_speed = declare(self, Param[float]("max_speed", 1.0, "Maximum planar speed in m/s.", constraint=Range(lo=0.0))).value
        self._max_climb = declare(self, Param[float]("max_climb", 1.0, "Maximum vertical speed magnitude in m/s.", constraint=Range(lo=0.0))).value
        self._max_yaw_rate = declare(self, Param[float]("max_yaw_rate", 1.0, "Maximum yaw rate magnitude in rad/s.", constraint=Range(lo=0.0))).value
        rate = declare(self, Param[float]("rate", 20.0, "Velocity command rate in Hz.", constraint=Range(lo=0.0, lo_open=True))).value

        self._goal: FlightPose | None = None
        self._tf = Buffer(node=self)
        self._listener = TransformListener(self._tf, self)
        self._command_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.create_subscription(PoseStamped, goal_topic, self._set_goal, 1)
        self.create_timer(1.0 / rate, self._tick)

    def _set_goal(self, msg: PoseStamped) -> None:
        if msg.header.frame_id != "map":
            self._goal = None
            self.get_logger().warning(f"Expected a flight goal in 'map', got {msg.header.frame_id!r}")
            return
        pos = msg.pose.position
        self._goal = (pos.x, pos.y, pos.z, _yaw(msg.pose.orientation))

    def _tick(self) -> None:
        goal = self._goal
        if goal is None:
            self._command_pub.publish(Twist())
            return
        try:
            transform = self._tf.lookup_transform("map", self._base_frame, Time()).transform
        except TransformException:
            self._command_pub.publish(Twist())
            return
        pos = transform.translation
        pose = (pos.x, pos.y, pos.z, _yaw(transform.rotation))
        self._command_pub.publish(velocity_command(pose, goal, self._gain, self._max_speed, self._max_climb, self._max_yaw_rate))


def main() -> None:
    rclpy.init()
    node = DroneDirect()
    try:
        spin_node(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
