"""Gravity-aligned scan projection and missing-IMU drop."""

from __future__ import annotations

import math
import struct

import numpy as np
import pytest
from arena_legged.scan_projector import ProjectorConfig, ScanProjectorBuffer, extract_xyz, inside_polygon
from sensor_msgs.msg import Imu, PointCloud2, PointField


def _make_cloud(pts: list[tuple[float, float, float]], sec: int, nanosec: int) -> PointCloud2:
    msg = PointCloud2()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    msg.header.frame_id = "pelvis"
    msg.height = 1
    msg.width = len(pts)
    msg.point_step = 12
    msg.row_step = 12 * len(pts)
    msg.is_dense = True
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.data = b"".join(struct.pack("<fff", x, y, z) for x, y, z in pts)
    return msg


def _make_imu(roll: float, pitch: float, sec: int, nanosec: int) -> Imu:
    imu = Imu()
    imu.header.stamp.sec = sec
    imu.header.stamp.nanosec = nanosec
    imu.header.frame_id = "imu_sensor_link"
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    imu.orientation.w = cr * cp
    imu.orientation.x = sr * cp
    imu.orientation.y = cr * sp
    imu.orientation.z = -sr * sp
    return imu


def test_empty_floor_and_wall_with_10_deg_tilt() -> None:
    cfg = ProjectorConfig()
    buf = ScanProjectorBuffer(cfg)
    base_h = 0.784

    floor_cloud = _make_cloud([(3.0, 0.0, -base_h)], 1, 0)
    assert buf.project(floor_cloud, base_h) is None
    assert buf.dropped_no_imu == 1

    pitch = math.radians(10.0)
    buf.push_imu(_make_imu(0.0, pitch, 1, 100_000_000))
    cp, sp = math.cos(pitch), math.sin(pitch)
    xf = 3.0 * cp - (-base_h) * sp
    zf = 3.0 * sp + (-base_h) * cp
    xw = 5.0 * cp - (0.5 - base_h) * sp
    zw = 5.0 * sp + (0.5 - base_h) * cp

    only_floor = _make_cloud([(xf, 0.0, zf)], 1, 100_000_000)
    projected = buf.project(only_floor, base_h)
    assert projected is not None
    scan_floor = projected[0]
    assert len(scan_floor.ranges) == 1080
    assert all(r == pytest.approx(cfg.range_max) for r in scan_floor.ranges)

    wall_cloud = _make_cloud([(xf, 0.0, zf), (xw, 0.0, zw)], 1, 100_000_000)
    projected = buf.project(wall_cloud, base_h)
    assert projected is not None
    assert projected[0].ranges[0] == pytest.approx(5.0, abs=0.05)


def test_points_are_read_at_their_field_offsets_and_non_finite_ones_dropped() -> None:
    pts = [(1.0, -2.0, 0.5), (math.nan, 0.0, 0.0), (3.25, 4.5, -1.0)]
    msg = PointCloud2()
    msg.height = 1
    msg.width = len(pts)
    msg.point_step = 20
    msg.row_step = 20 * len(pts)
    msg.fields = [
        PointField(name="intensity", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="x", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.data = b"".join(struct.pack("<ffffI", 7.0, x, y, z, 0xFFFFFFFF) for x, y, z in pts)
    assert extract_xyz(msg).tolist() == [[1.0, -2.0, 0.5], [3.25, 4.5, -1.0]]


SQUARE = (0.3, 0.3, -0.3, 0.3, -0.3, -0.3, 0.3, -0.3)


def test_points_inside_the_polygon_are_found_by_the_even_odd_rule() -> None:
    xy = np.array([[0.0, 0.0], [0.29, -0.29], [0.31, 0.0], [0.0, -0.5], [2.0, 2.0]])
    assert inside_polygon(xy, SQUARE).tolist() == [True, True, False, False, False]
    assert not inside_polygon(xy, SQUARE[:4]).any()


def test_the_body_over_the_self_footprint_leaves_the_scan_and_the_filtered_cloud() -> None:
    cfg = ProjectorConfig(self_footprint=SQUARE, self_extent=(-0.78, 0.5))
    buf = ScanProjectorBuffer(cfg)
    base_h = 0.784
    buf.push_imu(_make_imu(0.0, 0.0, 2, 0))
    own_shoulder, own_head, overhead, wall = (0.15, 0.1, 0.0), (0.0, 0.05, 0.4), (0.15, 0.0, 0.6), (2.0, 0.0, 0.0)
    projected = buf.project(_make_cloud([own_shoulder, (math.nan, 0.0, 0.0), own_head, overhead, wall], 2, 0), base_h)
    assert projected is not None
    scan, cloud = projected
    assert min(scan.ranges) == pytest.approx(0.15, abs=0.01)
    assert extract_xyz(cloud).ravel().tolist() == pytest.approx([*overhead, *wall])
    assert (cloud.header.frame_id, cloud.point_step, cloud.fields) == ("pelvis", 12, _make_cloud([], 0, 0).fields)


def test_a_footprint_without_the_body_extent_drops_nothing() -> None:
    buf = ScanProjectorBuffer(ProjectorConfig(self_footprint=SQUARE))
    buf.push_imu(_make_imu(0.0, 0.0, 3, 0))
    projected = buf.project(_make_cloud([(0.15, 0.1, 0.0)], 3, 0), 0.784)
    assert projected is not None
    assert projected[1].width == 1


def test_the_unfiltered_projector_keeps_every_return() -> None:
    buf = ScanProjectorBuffer(ProjectorConfig())
    buf.push_imu(_make_imu(0.0, 0.0, 3, 0))
    pts = [(0.15, 0.1, 0.0), (2.0, 0.0, 0.0)]
    projected = buf.project(_make_cloud(pts, 3, 0), 0.784)
    assert projected is not None
    assert extract_xyz(projected[1]).ravel().tolist() == pytest.approx([c for p in pts for c in p])
    assert min(projected[0].ranges) == pytest.approx(math.hypot(0.15, 0.1), abs=0.01)
