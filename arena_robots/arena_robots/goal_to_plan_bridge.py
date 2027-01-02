"""Drive `planner_server` from `<ns>/goal_pose`.

When we run nav2 in `planner_only` mode there is no `bt_navigator` calling the
`compute_path_to_pose` action, so this node bridges PoseStamped goals to the
action and re-issues them every `replan_period` of sim time, so `<ns>/plan`
tracks the robot as it moves. The sim holds at each request until its answer.
Each plan goes out on `<ns>/plan`, stamped with the sim time of its request.
A request waits for the odometry and the costmap update due by its sim time and
starts from that odometry, or where planner_server sees the robot when it is
missing. The start goes out unstamped, since `planner_server` would wait for the
transform of a stamp on the held sim clock. The costmap a plan was made on goes
out on `<ns>/plan_costmap` with the plan's stamp. A request that finds no path
sends its sim time on `<ns>/plan_refused`.
"""

from __future__ import annotations

import array
import functools
import itertools
import math
import statistics
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from arena_rclpy_mixins.params import Param, Range, declare
from arena_rclpy_mixins.spin import spin_node
from arena_rclpy_mixins.Time import Time, TimeNode
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PolygonStamped, PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.timer import Timer

from arena_robots.lockstep_beat import LockstepBeat

REPLAN_PERIOD_S = 1.0
PLAN_REFUSED_TOPIC = "plan_refused"
_WATCH_PERIOD_S = 0.5
_INPUT_TIMEOUT_S = 1.0
_INPUT_GRACE_S = 0.1
_UPDATE_LATE = 1.25
_RHYTHM_EPS = 0.01
_HISTORY = 64
_RESTART_S = 1.0
_PERIOD_EPS_S = 1e-6
_TF_RETRIES = 5
_TF_RETRY_S = 0.1
_NO_PATH = frozenset({ComputePathToPose.Result.NO_VALID_PATH, ComputePathToPose.Result.START_OCCUPIED, ComputePathToPose.Result.GOAL_OCCUPIED})


def occupancy_of_cost() -> np.ndarray:
    """Occupancy value of each costmap cost, as nav2 publishes it: 0 free, 1-98 inflated, 99 inscribed, 100 lethal, -1 unknown."""
    table = np.empty(256, dtype=np.int8)
    table[0] = 0
    table[1:253] = [1 + (97 * (cost - 1)) // 251 for cost in range(1, 253)]
    table[253:] = (99, 100, -1)
    return table


_OCCUPANCY = occupancy_of_cost()


class _Samples[T]:
    """Stamped samples of one topic and the rhythm they come in, a sample more than `late` periods off is surely under way."""

    def __init__(self, late: float = math.inf) -> None:
        self._late = late
        self._samples: deque[tuple[Time, T]] = deque(maxlen=_HISTORY)

    def add(self, stamp: Time, sample: T) -> None:
        if self._samples and (self._samples[-1][0] - stamp).to_seconds() > _RESTART_S:
            self._samples.clear()
        self._samples.append((stamp, sample))

    def due(self, at: Time) -> T | None:
        """The newest sample stamped up to `at`, None while the one due by then is missing."""
        past = [entry for entry in self._samples if entry[0] <= at]
        return max(past, key=lambda entry: entry[0])[1] if past and not self.wait_s(at) else None

    def wait_s(self, at: Time) -> float:
        """Wall seconds to wait for the sample due by `at`, 0 when it is in."""
        stamps = sorted(stamp for stamp, _ in self._samples)
        gaps = [gap for a, b in itertools.pairwise(stamps) if (gap := (b - a).to_seconds()) > 0.0]
        if not gaps:
            return _INPUT_GRACE_S
        age = (at - stamps[-1]).to_seconds() / statistics.median(gaps) + _RHYTHM_EPS
        if age < 1.0:
            return 0.0
        return _INPUT_TIMEOUT_S if age >= self._late else _INPUT_GRACE_S


class GoalToPlanBridge(TimeNode):
    def __init__(self) -> None:
        super().__init__("goal_to_plan_bridge")

        goal_topic = declare(self, Param[str]("goal_topic", "goal_pose", "Topic of the PoseStamped goals to plan to.")).value
        action_name = declare(self, Param[str]("action_name", "compute_path_to_pose", "Name of the ComputePathToPose action served by planner_server.")).value
        self._period = declare(self, Param[float]("replan_period", REPLAN_PERIOD_S, "Period in sim seconds between plan requests for the current goal.", constraint=Range(lo=0.0, lo_open=True))).value
        self._inflight_timeout = declare(self, Param[float]("inflight_timeout", 5.0, "Wall seconds without an answer after which a plan request is re-issued and the sim goes on.", constraint=Range(lo=0.0, lo_open=True))).value
        self._planner_id = declare(self, Param[str]("planner_id", "", "Planner plugin id used for the requests (empty = planner_server default).")).value

        self._goal: PoseStamped | None = None
        self._goal_seq: int = 0
        self._sent_seq: int = -1
        self._request: int = 0
        self._requested_at = Time()
        self._inputs_at = Time()
        self._in_flight_since: float | None = None
        self._plans: int = 0
        self._updates = _Samples[None](late=_UPDATE_LATE)
        self._odometry = _Samples[Odometry]()
        self._patience: Timer | None = None
        self._tries: int = 0
        self._retry: Timer | None = None
        self._waits_for_input = False
        self._wall = Clock(clock_type=ClockType.STEADY_TIME)
        self._client: ActionClient = ActionClient(self, ComputePathToPose, action_name)
        self._beat = LockstepBeat(self, "plan", grace_s=None)
        self._gating = False

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, goal_topic, self._on_goal, qos)
        self.create_subscription(PolygonStamped, "global_costmap/published_footprint", self._on_update, qos)
        self.create_subscription(Odometry, "odom", self._on_odometry, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._costmap_client = self.create_client(GetCostmap, "global_costmap/get_costmap")
        self._costmap_pub = self.create_publisher(OccupancyGrid, "plan_costmap", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._plan_pub = self.create_publisher(Path, "plan", 10)
        self._refused_pub = self.create_publisher(TimeMsg, PLAN_REFUSED_TOPIC, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.on_clock(self._on_clock)
        self.create_timer(_WATCH_PERIOD_S, self._watch, clock=self._wall)

    def _now(self) -> float:
        return self._wall.now().nanoseconds * 1e-9

    def _on_goal(self, msg: PoseStamped) -> None:
        self._goal = msg
        self._goal_seq += 1
        self._replan()

    def _on_clock(self, now: Time) -> None:
        elapsed = (now - self._requested_at).to_seconds()
        if elapsed >= self._period - _PERIOD_EPS_S or elapsed < 0.0:
            self._replan(now)

    def _on_update(self, msg: PolygonStamped) -> None:
        """A costmap update has gone in, stamped with the robot pose it was made at."""
        self._updates.add(Time.from_msg(msg.header.stamp), None)
        self._on_input()

    def _on_odometry(self, msg: Odometry) -> None:
        self._odometry.add(Time.from_msg(msg.header.stamp), msg)
        self._on_input()

    def _on_input(self) -> None:
        if self._waits_for_input and not self._input_wait_s():
            self._send()

    def _input_wait_s(self) -> float:
        return max(self._updates.wait_s(self._inputs_at), self._odometry.wait_s(self._inputs_at))

    def _without_input(self, request: int, certain: bool) -> None:
        """Plan on the costmap and pose as they are."""
        if request != self._request or not self._waits_for_input:
            return
        if certain:
            self.get_logger().warning("planning without the costmap update due by now", throttle_duration_sec=10.0)
        self._send()

    def _watch(self) -> None:
        """Give up on a plan request without an answer, and retry a goal no request was sent for."""
        if self._in_flight_since is not None:
            if self._now() - self._in_flight_since < self._inflight_timeout:
                return
            self.get_logger().warning(f"compute_path_to_pose silent for {self._inflight_timeout:.0f}s, re-issuing")
            self._answered()
        if self._sent_seq != self._goal_seq:
            self._replan()

    def _replan(self, now: Time | None = None) -> None:
        """Request a plan as of `now`, by default the stamp of a new goal."""
        if self._goal is None or self._in_flight_since is not None:
            return
        if not self._client.wait_for_server(timeout_sec=0.0):
            if self._sent_seq < 0:
                self.get_logger().info("waiting for compute_path_to_pose", throttle_duration_sec=10.0)
            return
        self._in_flight_since = self._now()
        self._requested_at = self._due(now)
        self._inputs_at = max(self._requested_at, self.sim_time)
        self._sent_seq = self._goal_seq
        self._request += 1
        self._tries = 0
        if wait_s := self._input_wait_s():
            self._waits_for_input = True
            self._patience = self.create_timer(wait_s, functools.partial(self._without_input, self._request, wait_s > _INPUT_GRACE_S), clock=self._wall)
            return
        self._send()

    def _send(self) -> None:
        self._stop_waiting()
        assert self._goal is not None
        goal = ComputePathToPose.Goal()
        goal.goal = self._goal
        odometry = self._odometry.due(self._inputs_at)
        goal.use_start = odometry is not None
        if odometry is not None:
            goal.start.header.frame_id = odometry.header.frame_id
            goal.start.pose = odometry.pose.pose
        if self._planner_id:
            goal.planner_id = self._planner_id
        self._in_flight_since = self._now()
        self._client.send_goal_async(goal).add_done_callback(functools.partial(self._on_sent, self._request))

    def _stop_waiting(self) -> None:
        self._waits_for_input = False
        if self._patience is not None:
            self.destroy_timer(self._patience)
            self._patience = None

    def _due(self, now: Time | None) -> Time:
        if now is not None:
            return now
        assert self._goal is not None
        stamp = Time.from_msg(self._goal.header.stamp)
        return stamp if self._sent_seq != self._goal_seq and stamp.to_nanoseconds() else self.sim_time

    def _answered(self) -> None:
        """Let the sim run to the next plan request."""
        self._in_flight_since = None
        self._stop_waiting()
        self._beat.pulse(self._requested_at.to_msg())

    def _on_sent(self, request: int, future: Future) -> None:
        if request != self._request or self._in_flight_since is None:
            return
        handle = future.result()
        if handle is None or not handle.accepted:
            self._answered()
            self.get_logger().warning("compute_path_to_pose rejected the goal", throttle_duration_sec=5.0)
            return
        handle.get_result_async().add_done_callback(functools.partial(self._on_result, request))

    def _on_result(self, request: int, future: Future) -> None:
        if request != self._request or self._in_flight_since is None:
            return
        wrapped = future.result()
        if wrapped is None:
            self._answered()
            return
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED and wrapped.result.error_code == ComputePathToPose.Result.TF_ERROR and self._tries < _TF_RETRIES:
            self._tries += 1
            self._retry = self.create_timer(_TF_RETRY_S, functools.partial(self._send_again, request), clock=self._wall)
            return
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            if wrapped.result.error_code in _NO_PATH:
                self._refused_pub.publish(self._requested_at.to_msg())
            self._answered()
            self.get_logger().warning(f"compute_path_to_pose failed (status {wrapped.status}, error {wrapped.result.error_code} {wrapped.result.error_msg!r})", throttle_duration_sec=5.0)
            return
        self._plans += 1
        if self._plans == 1:
            self.get_logger().info(f"first plan: {len(wrapped.result.path.poses)} poses")
        if not self._gating and self.executor is not None:
            self._gating = True
            self.executor.create_task(self._beat.acquire, self._period, exact=True)
        stamp = self._inputs_at.to_msg()
        path = wrapped.result.path
        path.header.stamp = stamp
        self._plan_pub.publish(path)
        if not self._costmap_client.service_is_ready():
            self._finish()
            return
        self._costmap_client.call_async(GetCostmap.Request()).add_done_callback(functools.partial(self._on_costmap, request, stamp))

    def _send_again(self, request: int) -> None:
        if self._retry is not None:
            self.destroy_timer(self._retry)
            self._retry = None
        if request == self._request and self._in_flight_since is not None:
            self._send()

    def _on_costmap(self, request: int, stamp: TimeMsg, future: Future) -> None:
        if request != self._request or self._in_flight_since is None:
            return
        response = future.result()
        if response is not None:
            costmap = response.map
            msg = OccupancyGrid()
            msg.header.frame_id = costmap.header.frame_id
            msg.header.stamp = stamp
            msg.info.map_load_time = stamp
            msg.info.resolution = costmap.metadata.resolution
            msg.info.width = costmap.metadata.size_x
            msg.info.height = costmap.metadata.size_y
            msg.info.origin = costmap.metadata.origin
            msg.data = array.array("b", _OCCUPANCY[np.asarray(costmap.data, dtype=np.uint8)].tobytes())
            self._costmap_pub.publish(msg)
        self._finish()

    def _finish(self) -> None:
        self._answered()
        if self._sent_seq != self._goal_seq:
            self._replan()


def main() -> None:
    rclpy.init()
    node = GoalToPlanBridge()
    try:
        spin_node(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
