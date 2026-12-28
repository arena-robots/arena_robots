"""Gravity-aligned 3D PointCloud2 -> 2D LaserScan projector for legged robots."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from sensor_msgs.msg import Imu, LaserScan, PointCloud2


@dataclass(frozen=True, slots=True)
class ProjectorConfig:
    """Configuration for 3D point cloud to planar LaserScan projection."""

    num_beams: int = 1080
    range_min: float = 0.1
    range_max: float = 40.0
    z_min: float = 0.10
    z_max: float = 1.40
    imu_max_age_s: float = 0.10
    frame_id: str = "pelvis"
    self_footprint: tuple[float, ...] = ()
    self_extent: tuple[float, ...] = ()


_DEFAULT_CONFIG = ProjectorConfig()


def _quat_to_roll_pitch(w: float, x: float, y: float, z: float) -> tuple[float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    return roll, pitch


def _roll_pitch_matrix(roll: float, pitch: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    return np.array(
        [
            [cp, sp * sr, sp * cr],
            [0.0, cr, -sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def cloud_records(cloud: PointCloud2) -> tuple[np.ndarray, np.ndarray]:
    """The raw point records of a PointCloud2 message and their (N, 3) float64 XYZ."""
    data = bytes(cloud.data)
    count = cloud.width * cloud.height
    offsets = {f.name: f.offset for f in cloud.fields}
    layout = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3, "offsets": [offsets["x"], offsets["y"], offsets["z"]], "itemsize": cloud.point_step})
    raw = np.frombuffer(data, dtype=layout, count=count)
    records = np.frombuffer(data, dtype=np.dtype((np.void, cloud.point_step)), count=count)
    return records, np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(np.float64)


def extract_xyz(cloud: PointCloud2) -> np.ndarray:
    """Extract (N, 3) float64 XYZ points from a PointCloud2 message."""
    pts = cloud_records(cloud)[1]
    return pts[np.all(np.isfinite(pts), axis=1)]


def inside_polygon(xy: np.ndarray, polygon: tuple[float, ...]) -> np.ndarray:
    """Whether each (x, y) row lies inside the polygon given as x0, y0, x1, y1, ..., by the even-odd rule, all False for fewer than three vertices."""
    inside = np.zeros(len(xy), dtype=bool)
    vertices = np.asarray(polygon, dtype=np.float64).reshape(-1, 2)
    if len(vertices) < 3:
        return inside
    x, y = xy[:, 0], xy[:, 1]
    for (x1, y1), (x2, y2) in zip(vertices, np.roll(vertices, -1, axis=0), strict=True):
        if y1 == y2:
            continue
        crosses = (y1 > y) != (y2 > y)
        inside ^= crosses & (x < x1 + (y - y1) * (x2 - x1) / (y2 - y1))
    return inside


def self_hits(points: np.ndarray, footprint: tuple[float, ...], extent: tuple[float, ...]) -> np.ndarray:
    """Whether each base-frame point lies over the footprint polygon between the lowest and highest z of `extent`, all False without both."""
    if len(extent) != 2:
        return np.zeros(len(points), dtype=bool)
    within = (points[:, 2] >= extent[0]) & (points[:, 2] <= extent[1])
    return within & inside_polygon(points[:, :2], footprint)


def filtered_cloud(cloud: PointCloud2, records: np.ndarray, keep: np.ndarray) -> PointCloud2:
    """`cloud` reduced to the records where `keep` holds, as one unorganized row."""
    kept = records[keep]
    out = PointCloud2()
    out.header = cloud.header
    out.height = 1
    out.width = len(kept)
    out.fields = cloud.fields
    out.is_bigendian = cloud.is_bigendian
    out.point_step = cloud.point_step
    out.row_step = cloud.point_step * len(kept)
    out.is_dense = True
    out.data = kept.tobytes()
    return out


def project_points(
    points_xyz: np.ndarray,
    imu_quat_wxyz: tuple[float, float, float, float],
    base_height: float,
    cfg: ProjectorConfig = _DEFAULT_CONFIG,
    sensor_to_base_rot: np.ndarray | None = None,
    sensor_to_base_trans: np.ndarray | None = None,
) -> np.ndarray:
    """Level 3D points with IMU roll/pitch, keep z in [z_min, z_max], and bin into 1080 beams."""
    pts = np.asarray(points_xyz, dtype=np.float64)
    if pts.size == 0:
        return np.full(cfg.num_beams, cfg.range_max, dtype=np.float32)

    if sensor_to_base_rot is not None:
        pts = pts @ sensor_to_base_rot.T
    if sensor_to_base_trans is not None:
        pts = pts + sensor_to_base_trans

    roll, pitch = _quat_to_roll_pitch(*imu_quat_wxyz)
    rot_rp = _roll_pitch_matrix(roll, pitch)
    level = pts @ rot_rp.T

    z_above_floor = level[:, 2] + base_height
    keep = (z_above_floor >= cfg.z_min) & (z_above_floor <= cfg.z_max)
    level = level[keep]

    ranges = np.full(cfg.num_beams, cfg.range_max, dtype=np.float32)
    if level.shape[0] == 0:
        return ranges

    dist = np.hypot(level[:, 0], level[:, 1])
    valid = (dist >= cfg.range_min) & (dist <= cfg.range_max)
    if not np.any(valid):
        return ranges

    level = level[valid]
    dist = dist[valid].astype(np.float32)
    angles = np.arctan2(level[:, 1], level[:, 0]) % (2.0 * math.pi)
    inc = (2.0 * math.pi) / cfg.num_beams
    idx = np.floor(angles / inc).astype(np.int64) % cfg.num_beams
    np.minimum.at(ranges, idx, dist)
    return ranges


class ScanProjectorBuffer:
    """IMU-paired PointCloud2 -> LaserScan converter that drops clouds without a timely IMU."""

    def __init__(self, cfg: ProjectorConfig = _DEFAULT_CONFIG) -> None:
        self.cfg = cfg
        self._imus: deque[tuple[float, tuple[float, float, float, float]]] = deque(maxlen=256)
        self.dropped_no_imu: int = 0

    def push_imu(self, msg: Imu) -> None:
        """Buffer a timestamped IMU orientation sample."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        quat = (msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)
        self._imus.append((t, quat))

    def project(
        self,
        cloud: PointCloud2,
        base_height: float,
        sensor_to_base_rot: np.ndarray | None = None,
        sensor_to_base_trans: np.ndarray | None = None,
    ) -> tuple[LaserScan, PointCloud2] | None:
        """The LaserScan of the cloud leveled with the closest IMU orientation within imu_max_age_s and the cloud without its returns above the self footprint, both from the cloud without those returns."""
        t_cloud = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
        best_quat: tuple[float, float, float, float] | None = None
        best_dt = float("inf")
        for t_imu, quat in self._imus:
            dt = abs(t_cloud - t_imu)
            if dt < best_dt:
                best_dt = dt
                best_quat = quat

        if best_quat is None or best_dt > self.cfg.imu_max_age_s:
            self.dropped_no_imu += 1
            return None

        records, pts = cloud_records(cloud)
        keep = np.all(np.isfinite(pts), axis=1)
        pts = pts[keep]
        if sensor_to_base_rot is not None:
            pts = pts @ sensor_to_base_rot.T
        if sensor_to_base_trans is not None:
            pts = pts + sensor_to_base_trans
        own = self_hits(pts, self.cfg.self_footprint, self.cfg.self_extent)
        keep[keep] = ~own
        ranges = project_points(pts[~own], best_quat, base_height, self.cfg)
        scan = LaserScan()
        scan.header.stamp = cloud.header.stamp
        scan.header.frame_id = self.cfg.frame_id
        inc = (2.0 * math.pi) / self.cfg.num_beams
        scan.angle_min = 0.0
        scan.angle_max = 2.0 * math.pi - inc
        scan.angle_increment = inc
        scan.range_min = self.cfg.range_min
        scan.range_max = self.cfg.range_max
        scan.ranges = ranges.tolist()
        return scan, filtered_cloud(cloud, records, keep)


def _quat_to_mat(w: float, x: float, y: float, z: float) -> np.ndarray:
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def main(args: list[str] | None = None) -> None:
    """Run the ROS 2 scan_projector node."""
    import rclpy
    import tf2_ros
    from arena_rclpy_mixins.params import declare
    from arena_rclpy_mixins.spin import spin_context
    from rclpy.node import Node
    from rclpy.time import Time

    from arena_legged.params import ScanProjectorParams

    rclpy.init(args=args)
    node = Node("scan_projector")
    base_frame = declare(node, ScanProjectorParams.BASE_FRAME).value
    odom_frame = declare(node, ScanProjectorParams.ODOM_FRAME).value
    default_height = declare(node, ScanProjectorParams.DEFAULT_BASE_HEIGHT).value
    imu_topic = declare(node, ScanProjectorParams.IMU_TOPIC).value
    cloud_topic = declare(node, ScanProjectorParams.CLOUD_TOPIC).value
    scan_topic = declare(node, ScanProjectorParams.SCAN_TOPIC).value
    filtered_cloud_topic = declare(node, ScanProjectorParams.FILTERED_CLOUD_TOPIC).value
    self_footprint = tuple(declare(node, ScanProjectorParams.SELF_FOOTPRINT).value)
    self_extent = tuple(declare(node, ScanProjectorParams.SELF_EXTENT).value)

    buf = ScanProjectorBuffer(ProjectorConfig(frame_id=base_frame, self_footprint=self_footprint, self_extent=self_extent))
    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer, node)
    pub_scan = node.create_publisher(LaserScan, scan_topic, 10)
    pub_cloud = node.create_publisher(PointCloud2, filtered_cloud_topic, 10)

    def _on_cloud(msg: PointCloud2) -> None:
        base_height = default_height
        try:
            tf_odom = tf_buffer.lookup_transform(odom_frame, base_frame, Time())
            base_height = float(tf_odom.transform.translation.z)
        except tf2_ros.TransformException:
            pass
        rot = None
        trans = None
        src_frame = msg.header.frame_id
        if src_frame and src_frame != base_frame:
            try:
                tf_sb = tf_buffer.lookup_transform(base_frame, src_frame, Time())
                q = tf_sb.transform.rotation
                t = tf_sb.transform.translation
                rot = _quat_to_mat(q.w, q.x, q.y, q.z)
                trans = np.array([t.x, t.y, t.z], dtype=np.float64)
            except tf2_ros.TransformException as exc:
                node.get_logger().warning(f"no {base_frame} <- {src_frame} transform, cloud dropped: {exc}", throttle_duration_sec=10.0)
                return
        projected = buf.project(msg, base_height, sensor_to_base_rot=rot, sensor_to_base_trans=trans)
        if projected is not None:
            scan, cloud = projected
            pub_scan.publish(scan)
            pub_cloud.publish(cloud)

    node.create_subscription(Imu, imu_topic, buf.push_imu, 50)
    node.create_subscription(PointCloud2, cloud_topic, _on_cloud, 10)
    with spin_context():
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
