#!/usr/bin/env python3
"""Isolated Warthog runtime for the ESCAPE-Nav scratch integration test."""

from dataclasses import replace
import math
import os
import time

import warthog_config


WARTHOG_ESCAPE_NAV_CONFIG = replace(
    warthog_config.DEFAULT_CONFIG,
    terrain_relative_path="assets/escape_nav/warthog_escape_nav_test.usda",
    headless=os.environ.get("ESCAPE_NAV_HEADLESS", "0") == "1",
)
warthog_config.DEFAULT_CONFIG = WARTHOG_ESCAPE_NAV_CONFIG

import warthog_rgb_depth_ros2 as runtime  # noqa: E402


_ACTIVE_WARTHOG = None
_LOCALIZATION_PUBLISHER = None
_LOCALIZATION_INITIAL_POSE = None
_LAST_LOCALIZATION_PUBLISH_S = 0.0
_ORIGINAL_ARTICULATION = runtime.SingleArticulation
_ORIGINAL_APPLY_DRIVE_COMMAND = runtime._apply_drive_command


class _EscapeNavArticulation(_ORIGINAL_ARTICULATION):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        global _ACTIVE_WARTHOG
        _ACTIVE_WARTHOG = self


class _GroundTruthLocalizationPublisher:
    """Publish start-relative ground truth only inside this isolated test."""

    def __init__(self) -> None:
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.context import Context
        from rclpy.node import Node

        self._message_type = PoseWithCovarianceStamped
        self._context = Context()
        self._context.init(args=[])
        self._node = Node("warthog_escape_nav_localization", context=self._context)
        self._publisher = self._node.create_publisher(
            PoseWithCovarianceStamped, "/localization_pose", 10
        )

    def publish(self, x: float, y: float, z: float, yaw: float) -> None:
        message = self._message_type()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.position.z = z
        message.pose.pose.orientation.z = math.sin(yaw * 0.5)
        message.pose.pose.orientation.w = math.cos(yaw * 0.5)
        # The scratch navigator accepts covariance <= 0.08 as localized.
        message.pose.covariance[0] = 0.001
        message.pose.covariance[7] = 0.001
        message.pose.covariance[35] = 0.001
        self._publisher.publish(message)

    def close(self) -> None:
        self._node.destroy_node()
        self._context.shutdown()


def _yaw_from_wxyz(orientation) -> float:
    w, x, y, z = (float(value) for value in orientation)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _publish_localization() -> None:
    global _LOCALIZATION_INITIAL_POSE, _LAST_LOCALIZATION_PUBLISH_S
    global _LOCALIZATION_PUBLISHER
    if _ACTIVE_WARTHOG is None:
        return
    if _LOCALIZATION_PUBLISHER is None:
        # ROS message packages become importable after runtime.main() enables
        # Isaac's Jazzy bridge, so construct this publisher on the first frame.
        _LOCALIZATION_PUBLISHER = _GroundTruthLocalizationPublisher()
        print(
            "ESCAPE-Nav test localization: /localization_pose "
            "(start-relative ground truth)",
            flush=True,
        )
    now = time.monotonic()
    if now - _LAST_LOCALIZATION_PUBLISH_S < 0.05:
        return
    position, orientation = _ACTIVE_WARTHOG.get_world_pose()
    yaw = _yaw_from_wxyz(orientation)
    if _LOCALIZATION_INITIAL_POSE is None:
        _LOCALIZATION_INITIAL_POSE = (
            float(position[0]), float(position[1]), float(position[2]), yaw
        )
    origin_x, origin_y, origin_z, origin_yaw = _LOCALIZATION_INITIAL_POSE
    dx = float(position[0]) - origin_x
    dy = float(position[1]) - origin_y
    cos_yaw = math.cos(origin_yaw)
    sin_yaw = math.sin(origin_yaw)
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    local_yaw = (yaw - origin_yaw + math.pi) % (2.0 * math.pi) - math.pi
    _LOCALIZATION_PUBLISHER.publish(
        local_x, local_y, float(position[2]) - origin_z, local_yaw
    )
    _LAST_LOCALIZATION_PUBLISH_S = now


def _apply_escape_nav_drive(warthog, wheel_indices, pressed_keys) -> None:
    _publish_localization()
    _ORIGINAL_APPLY_DRIVE_COMMAND(warthog, wheel_indices, pressed_keys)


def main() -> int:
    global _LOCALIZATION_PUBLISHER
    runtime.SingleArticulation = _EscapeNavArticulation
    runtime._apply_drive_command = _apply_escape_nav_drive
    if WARTHOG_ESCAPE_NAV_CONFIG.headless:
        runtime._subscribe_keyboard = lambda _pressed_keys: (None, None, None, None)
    try:
        return runtime.main()
    finally:
        if _LOCALIZATION_PUBLISHER is not None:
            _LOCALIZATION_PUBLISHER.close()
            _LOCALIZATION_PUBLISHER = None


if __name__ == "__main__":
    raise SystemExit(main())
