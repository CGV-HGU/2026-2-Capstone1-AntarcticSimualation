#!/usr/bin/env python3
"""Adapt Warthog RGB-D topics to the ESCAPE-Nav scratch sensor contract."""

from __future__ import annotations

import struct
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class EscapeNavSensorAdapter(Node):
    def __init__(self) -> None:
        super().__init__("warthog_escape_nav_sensor_adapter")
        self._camera_info: CameraInfo | None = None
        self._last_cloud_s = 0.0
        self._image_count = 0
        self._cloud_count = 0
        self._image_publisher = self.create_publisher(
            Image, "/camera/front/image_raw", qos_profile_sensor_data
        )
        self._cloud_publisher = self.create_publisher(
            PointCloud2, "/livo/cloud", qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/camera/color/image_raw", self._on_rgb, qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo,
            "/camera/depth/camera_info",
            self._on_camera_info,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            "/camera/depth/image_raw",
            self._on_depth,
            qos_profile_sensor_data,
        )

    def _on_rgb(self, message: Image) -> None:
        output = Image()
        output.header = message.header
        output.header.frame_id = "camera_front"
        output.height = message.height
        output.width = message.width
        output.encoding = message.encoding
        output.is_bigendian = message.is_bigendian
        output.step = message.step
        output.data = message.data
        self._image_publisher.publish(output)
        self._image_count += 1
        if self._image_count % 30 == 0:
            print(f"ESCAPE-Nav RGB relayed: {self._image_count} frames", flush=True)

    def _on_camera_info(self, message: CameraInfo) -> None:
        self._camera_info = message

    def _on_depth(self, message: Image) -> None:
        now = time.monotonic()
        if self._camera_info is None or now - self._last_cloud_s < 0.2:
            return
        if message.encoding not in ("32FC1", "32FC"):
            self.get_logger().warning(
                f"Unsupported depth encoding for ESCAPE-Nav: {message.encoding}",
                throttle_duration_sec=5.0,
            )
            return
        depth = np.frombuffer(message.data, dtype=np.float32).reshape(
            message.height, message.width
        )
        stride = 8
        rows = np.arange(0, message.height, stride)
        cols = np.arange(0, message.width, stride)
        uu, vv = np.meshgrid(cols, rows)
        zz = depth[::stride, ::stride]
        valid = np.isfinite(zz) & (zz > 0.05) & (zz < 20.0)
        if not np.any(valid):
            return
        fx = float(self._camera_info.k[0])
        fy = float(self._camera_info.k[4])
        cx = float(self._camera_info.k[2])
        cy = float(self._camera_info.k[5])
        optical_x = (uu[valid] - cx) * zz[valid] / fx
        optical_y = (vv[valid] - cy) * zz[valid] / fy
        optical_z = zz[valid]
        # Optical (right, down, forward) -> base_link (forward, left, up).
        points = np.column_stack(
            (optical_z, -optical_x, 0.62 - optical_y)
        ).astype(np.float32, copy=False)
        cloud = PointCloud2()
        cloud.header = message.header
        cloud.header.frame_id = "base_link"
        cloud.height = 1
        cloud.width = int(points.shape[0])
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = points.tobytes()
        self._cloud_publisher.publish(cloud)
        self._cloud_count += 1
        if self._cloud_count % 10 == 0:
            print(
                f"ESCAPE-Nav point cloud published: {self._cloud_count} frames, "
                f"{cloud.width} points/frame",
                flush=True,
            )
        self._last_cloud_s = now


def main() -> int:
    rclpy.init()
    node = EscapeNavSensorAdapter()
    try:
        rclpy.spin(node)
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
