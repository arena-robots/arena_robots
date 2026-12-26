from __future__ import annotations

from typing import ClassVar

from launch import Action
from launch_ros.actions import Node

from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.caps import Range
from arena_robots.task_kinds import TaskKind


def _load_goto_pose_external() -> type:
    from arena_robots.task_server_handlers.goto_pose._passthrough import GotoPoseHandlerExternal

    return GotoPoseHandlerExternal


def _symmetric_limit(limits: Range) -> float:
    return max(0.0, min(-limits.min, limits.max))


@BringupMeta.attach(requires={"mobile", "drone"}, cap="mobile")
class DirectFlightBringup(Bringup):
    kind = "direct_flight"
    task_handlers: ClassVar[dict] = {TaskKind.GOTO_POSE: _load_goto_pose_external}

    @property
    def goal_topic(self) -> str:
        return self.namespace("goal_pose")

    def _launch_actions(self, *, use_sim_time: bool = True, frame: str = "", **_: object) -> list[Action]:
        caps = self.caps
        limits = caps.mobile.velocity_limits
        if limits is None or limits.lateral is None:
            raise ValueError(f"{self.robot.name}: direct_flight requires longitudinal and lateral velocity limits")
        drone = caps.drone
        return [
            Node(
                package="arena_robots",
                executable="drone_direct",
                namespace=str(self.namespace),
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "goal_topic": self.goal_topic,
                        "cmd_vel_topic": str(self.namespace("cmd_vel")),
                        "base_frame": (frame or self.frame) + caps.body.base_frame,
                        "gain": float(drone.sub("direct_flight").get("gain", 1.0)),
                        "max_speed": min(_symmetric_limit(limits.linear), _symmetric_limit(limits.lateral)),
                        "max_climb": _symmetric_limit(drone.vertical_velocity),
                        "max_yaw_rate": _symmetric_limit(limits.angular),
                    }
                ],
            ),
        ]
