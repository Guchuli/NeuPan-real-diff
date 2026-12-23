#!/usr/bin/env python3

"""Fuse a planar laser scan and an Aurora depth cloud into one scan."""

import math
import threading
import time
from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


def _rotation_matrix(rotation) -> np.ndarray:
    """Return a 3D rotation matrix for a ROS quaternion."""
    x = rotation.x
    y = rotation.y
    z = rotation.z
    w = rotation.w
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)],
    ])


def transform_points(points: np.ndarray, transform) -> np.ndarray:
    """Transform rows of XYZ points using a TransformStamped."""
    translation = transform.transform.translation
    rotation = _rotation_matrix(transform.transform.rotation)
    return points @ rotation.T + np.array(
        [translation.x, translation.y, translation.z]
    )


def filter_points_by_height(
    points: np.ndarray, height_min: float, height_max: float
) -> np.ndarray:
    """Keep finite points whose height is inside the configured band."""
    valid = (
        np.isfinite(points).all(axis=1)
        & (points[:, 2] >= height_min)
        & (points[:, 2] <= height_max)
    )
    return points[valid]


def filter_robot_body(
    points: np.ndarray, body_radius: float, margin: float = 0.0
) -> np.ndarray:
    """Drop points inside the robot footprint in the target frame."""
    if points.size == 0 or body_radius <= 0.0:
        return points
    limit = body_radius + max(0.0, margin)
    xy_distance = np.hypot(points[:, 0], points[:, 1])
    return points[xy_distance > limit]


def project_points_to_scan(
    points: np.ndarray,
    angle_min: float,
    angle_max: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
) -> np.ndarray:
    """Project filtered XYZ points to bins, keeping the nearest return."""
    count = int(math.floor((angle_max - angle_min) / angle_increment)) + 1
    ranges = np.full(count, np.inf, dtype=np.float32)
    if points.size == 0:
        return ranges

    distances = np.hypot(points[:, 0], points[:, 1])
    angles = np.arctan2(points[:, 1], points[:, 0])
    valid = (
        np.isfinite(points).all(axis=1)
        & (distances >= range_min)
        & (distances <= range_max)
        & (angles >= angle_min)
        & (angles <= angle_max)
    )
    if not np.any(valid):
        return ranges

    bins = np.floor(
        (angles[valid] - angle_min) / angle_increment
    ).astype(np.intp)
    bins = np.minimum(bins, count - 1)
    np.minimum.at(ranges, bins, distances[valid])
    return ranges


class ObstacleScanFusion(Node):
    """Fuse the robot laser and Aurora depth cloud into a virtual scan."""

    def __init__(self) -> None:
        super().__init__("obstacle_scan_fusion")

        self.declare_parameter("laser_topic", "/scan")
        self.declare_parameter("pointcloud_topic", "/aurora_3/points2")
        self.declare_parameter("output_topic", "/scan_fused")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("angle_min", -math.pi)
        self.declare_parameter("angle_max", math.pi)
        self.declare_parameter("angle_increment", math.pi / 360.0)
        self.declare_parameter("range_min", 0.10)
        self.declare_parameter("range_max", 5.0)
        self.declare_parameter("min_height", 0.10)
        self.declare_parameter("max_height", 1.50)
        self.declare_parameter("pointcloud_stride", 2)
        self.declare_parameter("sync_slop", 0.15)
        self.declare_parameter("sensor_timeout", 0.30)
        self.declare_parameter("tf_timeout", 0.05)
        self.declare_parameter("fusion_rate", 20.0)
        self.declare_parameter("enable_robot_body_filter", True)
        self.declare_parameter("robot_body_radius", 0.225)
        self.declare_parameter("robot_body_margin", 0.02)

        self.laser_topic = str(self.get_parameter("laser_topic").value)
        self.pointcloud_topic = str(
            self.get_parameter("pointcloud_topic").value
        )
        self.output_topic = str(self.get_parameter("output_topic").value)
        self.target_frame = str(self.get_parameter("target_frame").value)
        self.angle_min = float(self.get_parameter("angle_min").value)
        self.angle_max = float(self.get_parameter("angle_max").value)
        self.angle_increment = float(
            self.get_parameter("angle_increment").value
        )
        self.range_min = float(self.get_parameter("range_min").value)
        self.range_max = float(self.get_parameter("range_max").value)
        self.min_height = float(self.get_parameter("min_height").value)
        self.max_height = float(self.get_parameter("max_height").value)
        self.pointcloud_stride = int(
            self.get_parameter("pointcloud_stride").value
        )
        self.sync_slop = float(self.get_parameter("sync_slop").value)
        self.sensor_timeout = float(
            self.get_parameter("sensor_timeout").value
        )
        self.tf_timeout = float(self.get_parameter("tf_timeout").value)
        self.fusion_rate = float(self.get_parameter("fusion_rate").value)
        self.enable_robot_body_filter = bool(
            self.get_parameter("enable_robot_body_filter").value
        )
        self.robot_body_radius = float(
            self.get_parameter("robot_body_radius").value
        )
        self.robot_body_margin = float(
            self.get_parameter("robot_body_margin").value
        )

        if self.angle_increment <= 0.0:
            raise ValueError("angle_increment must be greater than zero")
        if self.angle_max <= self.angle_min:
            raise ValueError("angle_max must be greater than angle_min")
        if self.range_min < 0.0 or self.range_max <= self.range_min:
            raise ValueError("range limits are invalid")
        if self.max_height <= self.min_height:
            raise ValueError("height limits are invalid")
        if self.pointcloud_stride < 1:
            raise ValueError("pointcloud_stride must be at least one")
        if self.sync_slop <= 0.0 or self.sensor_timeout <= 0.0:
            raise ValueError("sync_slop and sensor_timeout must be positive")
        if self.fusion_rate <= 0.0:
            raise ValueError("fusion_rate must be greater than zero")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._laser: Optional[LaserScan] = None
        self._cloud: Optional[PointCloud2] = None
        self._laser_received_at: Optional[float] = None
        self._cloud_received_at: Optional[float] = None
        self._last_pair: Optional[Tuple[int, int]] = None
        self._last_warning_at = 0.0
        self._data_lock = threading.Lock()
        self._sensor_callback_group = MutuallyExclusiveCallbackGroup()
        self._fusion_callback_group = MutuallyExclusiveCallbackGroup()
        self._scan_count = int(
            math.floor(
                (self.angle_max - self.angle_min) / self.angle_increment
            )
        ) + 1

        self._laser_sub = self.create_subscription(
            LaserScan,
            self.laser_topic,
            self._on_laser,
            qos_profile_sensor_data,
            callback_group=self._sensor_callback_group,
        )
        self._cloud_sub = self.create_subscription(
            PointCloud2,
            self.pointcloud_topic,
            self._on_cloud,
            qos_profile_sensor_data,
            callback_group=self._sensor_callback_group,
        )
        self._scan_pub = self.create_publisher(
            LaserScan, self.output_topic, qos_profile_sensor_data
        )
        self._fusion_timer = self.create_timer(
            1.0 / self.fusion_rate,
            self._try_publish,
            callback_group=self._fusion_callback_group,
        )

        self.get_logger().info(
            f"Fusing {self.laser_topic} and {self.pointcloud_topic} "
            f"into {self.output_topic} in frame {self.target_frame}; "
            f"height=[{self.min_height:.2f}, {self.max_height:.2f}]m, "
            f"range=[{self.range_min:.2f}, {self.range_max:.2f}]m"
        )

    @staticmethod
    def _stamp_ns(stamp) -> int:
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def _on_laser(self, message: LaserScan) -> None:
        with self._data_lock:
            self._laser = message
            self._laser_received_at = time.monotonic()

    def _on_cloud(self, message: PointCloud2) -> None:
        with self._data_lock:
            self._cloud = message
            self._cloud_received_at = time.monotonic()

    def _lookup_points_transform(self, source_frame: str):
        return self.tf_buffer.lookup_transform(
            self.target_frame,
            source_frame,
            Time(),
            timeout=Duration(seconds=self.tf_timeout),
        )

    def _laser_points(self, message: LaserScan) -> np.ndarray:
        ranges = np.asarray(message.ranges, dtype=np.float32)
        angles = (
            message.angle_min
            + np.arange(ranges.size, dtype=np.float32)
            * message.angle_increment
        )
        valid = (
            np.isfinite(ranges)
            & (ranges >= max(message.range_min, self.range_min))
            & (ranges <= min(message.range_max, self.range_max))
        )
        if not np.any(valid):
            return np.empty((0, 3), dtype=np.float64)

        valid_ranges = ranges[valid]
        valid_angles = angles[valid]
        points = np.column_stack((
            valid_ranges * np.cos(valid_angles),
            valid_ranges * np.sin(valid_angles),
            np.zeros(valid_ranges.size),
        ))
        transform = self._lookup_points_transform(message.header.frame_id)
        points_base = transform_points(points, transform)
        if self.enable_robot_body_filter:
            points_base = filter_robot_body(
                points_base,
                self.robot_body_radius,
                self.robot_body_margin,
            )
        return points_base

    def _cloud_points(self, message: PointCloud2) -> np.ndarray:
        structured = point_cloud2.read_points(
            message,
            field_names=["x", "y", "z"],
            skip_nans=True,
        )
        if structured.size == 0:
            return np.empty((0, 3), dtype=np.float64)

        points = np.column_stack((
            structured["x"],
            structured["y"],
            structured["z"],
        ))
        points = points[np.isfinite(points).all(axis=1)]
        if self.pointcloud_stride > 1:
            points = points[::self.pointcloud_stride]
        if points.size == 0:
            return np.empty((0, 3), dtype=np.float64)

        transform = self._lookup_points_transform(message.header.frame_id)
        points_base = transform_points(points, transform)
        if self.enable_robot_body_filter:
            points_base = filter_robot_body(
                points_base,
                self.robot_body_radius,
                self.robot_body_margin,
            )
        return filter_points_by_height(
            points_base,
            self.min_height,
            self.max_height,
        )

    def _try_publish(self) -> None:
        with self._data_lock:
            laser = self._laser
            cloud = self._cloud
            laser_received_at = self._laser_received_at
            cloud_received_at = self._cloud_received_at

        if (
            laser is None
            or cloud is None
            or laser_received_at is None
            or cloud_received_at is None
        ):
            return

        now = time.monotonic()
        laser_age = now - laser_received_at
        cloud_age = now - cloud_received_at
        if (
            laser_age > self.sensor_timeout
            or cloud_age > self.sensor_timeout
        ):
            self._warn_throttled(
                f"Sensor stale: laser_age={laser_age:.3f}s, "
                f"cloud_age={cloud_age:.3f}s"
            )
            return

        laser_stamp_ns = self._stamp_ns(laser.header.stamp)
        cloud_stamp_ns = self._stamp_ns(cloud.header.stamp)
        stamp_delta_ns = abs(laser_stamp_ns - cloud_stamp_ns)
        if stamp_delta_ns > self.sync_slop * 1e9:
            self._warn_throttled(
                f"Sensor timestamps exceed sync_slop: "
                f"delta={stamp_delta_ns / 1e9:.3f}s, "
                f"laser_age={laser_age:.3f}s, cloud_age={cloud_age:.3f}s"
            )
            return

        pair = (laser_stamp_ns, cloud_stamp_ns)
        if pair == self._last_pair:
            return
        self._reference_stamp = (
            laser.header.stamp
            if laser_stamp_ns >= cloud_stamp_ns
            else cloud.header.stamp
        )

        try:
            laser_points = self._laser_points(laser)
            cloud_points = self._cloud_points(cloud)
        except TransformException as exc:
            self._warn_throttled(f"Waiting for sensor TF: {exc}")
            return
        except (AssertionError, KeyError, ValueError) as exc:
            self._warn_throttled(f"Unable to read camera point cloud: {exc}")
            return

        points = np.vstack((laser_points, cloud_points))
        ranges = project_points_to_scan(
            points,
            self.angle_min,
            self.angle_max,
            self.angle_increment,
            self.range_min,
            self.range_max,
        )

        message = LaserScan()
        message.header.stamp = self._reference_stamp
        message.header.frame_id = self.target_frame
        message.angle_min = self.angle_min
        message.angle_max = (
            self.angle_min + (self._scan_count - 1) * self.angle_increment
        )
        message.angle_increment = self.angle_increment
        message.time_increment = 0.0
        message.scan_time = 0.0
        message.range_min = self.range_min
        message.range_max = self.range_max
        message.ranges = ranges.tolist()
        self._scan_pub.publish(message)
        with self._data_lock:
            self._last_pair = pair

    def _warn_throttled(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_warning_at >= 2.0:
            self.get_logger().warning(message)
            self._last_warning_at = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleScanFusion()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
