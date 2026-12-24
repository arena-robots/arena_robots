"""What a plan request waits for and starts from."""

import math

import pytest

pytest.importorskip("nav2_msgs")

from arena_rclpy_mixins.Time import Time

from arena_robots.goal_to_plan_bridge import _INPUT_GRACE_S, _INPUT_TIMEOUT_S, _UPDATE_LATE, _Samples

STEP_S = 0.0333


def _at(steps: int) -> Time:
    return Time.from_nanoseconds(round(steps * STEP_S * 1e9))


def _samples(*steps: int, late: float = math.inf) -> _Samples[int]:
    samples = _Samples[int](late=late)
    for step in steps:
        samples.add(_at(step), step)
    return samples


def test_a_request_waits_only_once_the_next_costmap_update_is_due() -> None:
    updates = _samples(0, 6, 12, 18, late=_UPDATE_LATE)
    assert updates.wait_s(_at(23)) == 0.0
    assert updates.wait_s(_at(24)) == _INPUT_GRACE_S
    assert updates.wait_s(_at(26)) == _INPUT_TIMEOUT_S


def test_one_early_update_does_not_make_every_later_one_overdue() -> None:
    assert _samples(0, 6, 8, 14, 20, 26).wait_s(_at(31)) == 0.0


def test_a_plan_starts_from_the_odometry_of_the_request_and_waits_briefly_for_it() -> None:
    odometry = _samples(1, 2, 3, 4)
    assert (odometry.due(_at(3)), odometry.wait_s(_at(3))) == (3, 0.0)
    assert (odometry.due(_at(4)), odometry.wait_s(_at(4))) == (4, 0.0)
    assert (odometry.due(_at(5)), odometry.wait_s(_at(5))) == (None, _INPUT_GRACE_S)


def test_a_topic_without_samples_costs_only_the_grace() -> None:
    assert _samples().wait_s(_at(5)) == _INPUT_GRACE_S
    assert _samples().due(_at(5)) is None


def test_samples_from_before_a_clock_restart_are_dropped() -> None:
    odometry = _samples(100, 101, 1, 2)
    assert odometry.due(_at(2)) == 2
    assert odometry.wait_s(_at(2)) == 0.0
