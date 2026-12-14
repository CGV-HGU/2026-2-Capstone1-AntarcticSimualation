#!/usr/bin/env python3
"""ESCAPE-Nav copy of the production tile-stream Warthog runtime.

The established tile streamer is imported unchanged. This entry point adds
only start-relative localization and keeps its floating-origin coordinates
continuous across long-distance runs.
"""

from dataclasses import replace
import math
import os
import time

import warthog_config


warthog_config.DEFAULT_CONFIG = replace(
    warthog_config.DEFAULT_CONFIG,
    headless=os.environ.get("ESCAPE_NAV_HEADLESS", "0") == "1",
)

import tile_stream_warthog_ros2 as tile_runtime  # noqa: E402


runtime = tile_runtime.runtime
_ACTIVE_WARTHOG = None
_LOCALIZATION_PUBLISHER = None
_INITIAL_GLOBAL_POSE = None
_LAST_PUBLISH_S = 0.0
_ORIGINAL_ARTICULATION = runtime.SingleArticulation
_TILE_STREAM_DRIVE = runtime._apply_drive_command


class _EscapeNavArticulation(_ORIGINAL_ARTICULATION):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        global _ACTIVE_WARTHOG
        _ACTIVE_WARTHOG = self


class _LocalizationPublisher:
    def __init__(self) -> None:
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.context import Context
        from rclpy.node import Node

        self._message_type = PoseWithCovarianceStamped
        self._context = Context()
        self._context.init(args=[])
        self._node = Node("tile_stream_escape_nav_localization", context=self._context)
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
    global _INITIAL_GLOBAL_POSE, _LAST_PUBLISH_S, _LOCALIZATION_PUBLISHER
    if _ACTIVE_WARTHOG is None or tile_runtime._GLOBAL_LOCAL_FRAME is None:
        return
    if _LOCALIZATION_PUBLISHER is None:
        _LOCALIZATION_PUBLISHER = _LocalizationPublisher()
        print(
            "ESCAPE-Nav localization: /localization_pose "
            "(start-relative, floating-origin safe)",
            flush=True,
        )
    now = time.monotonic()
    if now - _LAST_PUBLISH_S < 0.05:
        return
    position, orientation = _ACTIVE_WARTHOG.get_world_pose()
    global_x, global_y = tile_runtime._global_xy(
        float(position[0]), float(position[1])
    )
    yaw = _yaw_from_wxyz(orientation)
    if _INITIAL_GLOBAL_POSE is None:
        _INITIAL_GLOBAL_POSE = (global_x, global_y, float(position[2]), yaw)
    origin_x, origin_y, origin_z, origin_yaw = _INITIAL_GLOBAL_POSE
    dx = global_x - origin_x
    dy = global_y - origin_y
    cos_yaw = math.cos(origin_yaw)
    sin_yaw = math.sin(origin_yaw)
    relative_x = cos_yaw * dx + sin_yaw * dy
    relative_y = -sin_yaw * dx + cos_yaw * dy
    relative_yaw = (yaw - origin_yaw + math.pi) % (2.0 * math.pi) - math.pi
    _LOCALIZATION_PUBLISHER.publish(
        relative_x, relative_y, float(position[2]) - origin_z, relative_yaw
    )
    _LAST_PUBLISH_S = now


def _apply_escape_nav_drive(warthog, wheel_indices, pressed_keys) -> None:
    _publish_localization()
    _TILE_STREAM_DRIVE(warthog, wheel_indices, pressed_keys)


def main() -> int:
    global _LOCALIZATION_PUBLISHER
    runtime.SingleArticulation = _EscapeNavArticulation
    runtime._apply_drive_command = _apply_escape_nav_drive
    if runtime.DEFAULT_CONFIG.headless:
        runtime._subscribe_keyboard = lambda _pressed_keys: (None, None, None, None)
    try:
        return tile_runtime.main()
    finally:
        if _LOCALIZATION_PUBLISHER is not None:
            _LOCALIZATION_PUBLISHER.close()
            _LOCALIZATION_PUBLISHER = None


if __name__ == "__main__":
    raise SystemExit(main())
