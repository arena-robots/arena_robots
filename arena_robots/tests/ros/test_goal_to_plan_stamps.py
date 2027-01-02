"""The stamps of a plan request and of the plan it brings."""

import threading
import time

import pytest

pytest.importorskip("nav2_msgs")

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from arena_robots.goal_to_plan_bridge import GoalToPlanBridge

AT_S = 7


class _Planner(Node):
    """A planner_server that stamps its path one second before the request."""

    def __init__(self) -> None:
        super().__init__("planner_server")
        self.requests: list[ComputePathToPose.Goal] = []
        self.plans: list[Path] = []
        self.goals = self.create_publisher(PoseStamped, "goal_pose", 1)
        self.odometry = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self.create_subscription(Path, "plan", self.plans.append, 10)
        self._server = ActionServer(self, ComputePathToPose, "compute_path_to_pose", self._plan)

    def _plan(self, handle: object) -> ComputePathToPose.Result:
        self.requests.append(handle.request)
        handle.succeed()
        result = ComputePathToPose.Result()
        result.path.header.stamp.sec = AT_S - 1
        result.path.poses = [PoseStamped()]
        return result


def test_a_plan_carries_the_time_of_its_request_and_the_start_no_stamp() -> None:
    executor = SingleThreadedExecutor()
    bridge, planner = GoalToPlanBridge(), _Planner()
    executor.add_node(bridge)
    executor.add_node(planner)
    spinning = threading.Thread(target=executor.spin, daemon=True)
    spinning.start()
    try:
        goal = PoseStamped()
        goal.header.stamp.sec = AT_S
        odometry = Odometry()
        odometry.header.frame_id = "jackal/odom"
        odometry.pose.pose.position.x = 3.0
        deadline = time.monotonic() + 30.0
        while not planner.plans or not any(request.use_start for request in planner.requests):
            assert time.monotonic() < deadline
            for second in (AT_S - 1, AT_S):
                odometry.header.stamp.sec = second
                planner.odometry.publish(odometry)
            planner.goals.publish(goal)
            time.sleep(0.3)
        assert {plan.header.stamp.sec for plan in planner.plans} == {AT_S}
        start = next(request.start for request in planner.requests if request.use_start)
        assert (start.header.stamp.sec, start.header.stamp.nanosec) == (0, 0)
        assert (start.header.frame_id, start.pose.position.x) == ("jackal/odom", 3.0)
    finally:
        executor.shutdown()
        spinning.join()
        planner.destroy_node()
        bridge.destroy_node()
