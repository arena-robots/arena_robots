"""What the plan bridge says about a request that brings no plan."""

import time

import pytest

pytest.importorskip("nav2_msgs")

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from arena_robots.goal_to_plan_bridge import PLAN_REFUSED_TOPIC, GoalToPlanBridge

Result = ComputePathToPose.Result


class _Planner(Node):
    """A planner_server that aborts every request with one error code."""

    def __init__(self, code: int) -> None:
        super().__init__("planner_server")
        self._code = code
        self.requests = 0
        self.refusals: list[TimeMsg] = []
        self.goals = self.create_publisher(PoseStamped, "goal_pose", 1)
        self.create_subscription(TimeMsg, PLAN_REFUSED_TOPIC, self.refusals.append, 10)
        self._server = ActionServer(self, ComputePathToPose, "compute_path_to_pose", self._refuse)

    def _refuse(self, handle: object) -> Result:
        self.requests += 1
        handle.abort()
        return Result(error_code=self._code)


@pytest.mark.parametrize(
    ("code", "refused"),
    [(Result.NO_VALID_PATH, True), (Result.START_OCCUPIED, True), (Result.GOAL_OCCUPIED, True), (Result.UNKNOWN, False), (Result.START_OUTSIDE_MAP, False)],
)
def test_only_a_request_without_a_path_is_refused(code: int, refused: bool) -> None:
    executor = SingleThreadedExecutor()
    bridge, planner = GoalToPlanBridge(), _Planner(code)
    try:
        executor.add_node(bridge)
        executor.add_node(planner)
        goal = PoseStamped()
        goal.header.stamp.sec = 7
        deadline = time.monotonic() + 20.0
        while not planner.requests and time.monotonic() < deadline:
            planner.goals.publish(goal)
            executor.spin_once(timeout_sec=0.1)
        assert planner.requests
        settled = time.monotonic() + 1.0
        while time.monotonic() < settled:
            executor.spin_once(timeout_sec=0.1)
        assert [stamp.sec for stamp in planner.refusals[:1]] == ([7] if refused else [])
    finally:
        executor.shutdown()
        planner.destroy_node()
        bridge.destroy_node()
