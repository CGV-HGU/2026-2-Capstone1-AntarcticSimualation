#!/usr/bin/env python3
"""Publish Crevasse danger status and RViz markers from robot TF."""

from __future__ import annotations

import json
import os
from pathlib import Path

from crevasse_geometry import in_buffered_crevasse, sample_boundary

import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rviz_2d_overlay_msgs.msg import OverlayText
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ZONE_PATH = Path(os.environ.get("CREVASSE_ZONE_PATH", PROJECT_ROOT / "assets/ROS_terrain/crevasse_danger_zone.json"))


def _point(x: float, y: float, z: float) -> Point:
    point = Point()
    point.x, point.y, point.z = x, y, z
    return point


class CrevasseDetector(Node):
    def __init__(self, zone_path: Path) -> None:
        super().__init__("crevasse_detector")
        zone = json.loads(zone_path.read_text())
        self.frame_id = zone["frame_id"]
        self.radius = float(zone["buffer_radius_m"])
        self.loops = [
            [(float(x), float(y)) for x, y in loop]
            for loop in zone["boundary_loops_xy"]
        ]
        self.loop_heights = [
            float(height)
            for height in zone.get("boundary_heights_z", [0.25] * len(self.loops))
        ]
        self.robot_frame = self.declare_parameter("robot_frame", "base_link").value
        self.detected_publisher = self.create_publisher(Bool, "/crevasse/detected", 10)
        # Keep the static terrain markers available for RViz clients that start
        # after Isaac Sim.  This is independent of the removed occupancy map.
        marker_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_publisher = self.create_publisher(
            MarkerArray, "/crevasse/markers", marker_qos
        )
        self.overlay_publisher = self.create_publisher(
            OverlayText, "/crevasse/detection_overlay", 1
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._published_markers = False
        self._last_detected: bool | None = None
        self.create_timer(0.1, self._update)
        self.get_logger().info(
            f"Loaded {len(self.loops)} Crevasse boundaries; buffer={self.radius:.1f} m"
        )

    def _marker_header(self, marker: Marker) -> None:
        marker.header.frame_id = self.frame_id

    def _publish_static_markers(self) -> None:
        markers = MarkerArray()
        boundary = Marker()
        self._marker_header(boundary)
        boundary.ns, boundary.id, boundary.type, boundary.action = (
            "crevasse_boundary",
            0,
            Marker.LINE_LIST,
            Marker.ADD,
        )
        boundary.scale.x = 0.25
        boundary.color.r, boundary.color.g, boundary.color.b, boundary.color.a = (
            1.0,
            0.45,
            0.0,
            1.0,
        )
        for loop, height in zip(self.loops, self.loop_heights):
            for index, start in enumerate(loop):
                end = loop[(index + 1) % len(loop)]
                boundary.points.extend([_point(*start, height), _point(*end, height)])
        markers.markers.append(boundary)

        buffer = Marker()
        self._marker_header(buffer)
        buffer.ns, buffer.id, buffer.type, buffer.action = (
            "crevasse_buffer",
            1,
            Marker.SPHERE_LIST,
            Marker.ADD,
        )
        buffer.scale.x = buffer.scale.y = self.radius * 2.0
        buffer.scale.z = 0.05
        buffer.color.r, buffer.color.g, buffer.color.b, buffer.color.a = (
            1.0,
            0.0,
            0.0,
            0.16,
        )
        for loop, height in zip(self.loops, self.loop_heights):
            buffer.points.extend(
                _point(x, y, height) for x, y in sample_boundary(loop, 0.75)
            )
        markers.markers.append(buffer)
        self.marker_publisher.publish(markers)
        self._published_markers = True

    def _publish_overlay(self, detected: bool) -> None:
        overlay = OverlayText()
        overlay.action = OverlayText.ADD
        overlay.width, overlay.height = 500, 75
        overlay.horizontal_distance, overlay.vertical_distance = 15, 180
        overlay.horizontal_alignment = OverlayText.LEFT
        overlay.vertical_alignment = OverlayText.TOP
        overlay.line_width, overlay.text_size = 2, 22.0
        overlay.font = "DejaVu Sans Mono"
        overlay.bg_color.r = overlay.bg_color.g = overlay.bg_color.b = 0.05
        overlay.bg_color.a = 0.82
        overlay.fg_color.a = 1.0
        if detected:
            overlay.text = f"CREVASSE DETECTED\nwithin {self.radius:.1f} m danger zone"
            overlay.fg_color.r, overlay.fg_color.g, overlay.fg_color.b = 1.0, 0.1, 0.1
        else:
            overlay.text = f"CREVASSE MONITORING\noutside {self.radius:.1f} m danger zone"
            overlay.fg_color.r, overlay.fg_color.g, overlay.fg_color.b = 0.3, 1.0, 0.3
        self.overlay_publisher.publish(overlay)

    def _update(self) -> None:
        if not self._published_markers:
            self._publish_static_markers()
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame_id,
                self.robot_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as error:
            if self._last_detected is None:
                self.get_logger().info(
                    f"Waiting for TF {self.frame_id} -> {self.robot_frame}: {error}"
                )
            return
        translation = transform.transform.translation
        detected = in_buffered_crevasse(
            (translation.x, translation.y), self.loops, self.radius
        )
        self.detected_publisher.publish(Bool(data=detected))
        if detected != self._last_detected:
            self.get_logger().warn("CREVASSE DETECTED") if detected else self.get_logger().info(
                "Crevasse danger zone cleared"
            )
            self._last_detected = detected
        self._publish_overlay(detected)


def main() -> None:
    rclpy.init()
    node = CrevasseDetector(DEFAULT_ZONE_PATH)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
