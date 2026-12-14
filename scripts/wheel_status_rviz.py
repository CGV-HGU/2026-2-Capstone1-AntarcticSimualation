#!/usr/bin/env python3
"""Turn Warthog joint states into a live RViz text overlay marker."""

from math import degrees

from warthog_config import DEFAULT_CONFIG
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rviz_2d_overlay_msgs.msg import OverlayText


WHEEL_NAMES = (
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)


class WheelStatusPublisher(Node):
    def __init__(self) -> None:
        super().__init__(f"{DEFAULT_CONFIG.robot_name.lower()}_wheel_status_rviz")
        self.publisher = self.create_publisher(
            OverlayText, "/warthog/wheel_status_overlay", 10
        )
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)

    def _on_joint_state(self, message: JointState) -> None:
        states = {
            name: (
                message.position[index] if index < len(message.position) else 0.0,
                message.velocity[index] if index < len(message.velocity) else 0.0,
            )
            for index, name in enumerate(message.name)
            if name in WHEEL_NAMES
        }
        lines = [f"{DEFAULT_CONFIG.robot_name.upper()} WHEEL STATUS"]
        for name in WHEEL_NAMES:
            position, velocity = states.get(name, (0.0, 0.0))
            lines.append(
                f"{name}: {velocity:+.2f} rad/s  "
                f"({degrees(position):+.1f} deg)"
            )
        overlay = OverlayText()
        overlay.action = OverlayText.ADD
        overlay.width = 570
        overlay.height = 155
        overlay.horizontal_distance = 15
        overlay.vertical_distance = 15
        overlay.horizontal_alignment = OverlayText.LEFT
        overlay.vertical_alignment = OverlayText.TOP
        overlay.bg_color.r = 0.05
        overlay.bg_color.g = 0.05
        overlay.bg_color.b = 0.05
        overlay.bg_color.a = 0.75
        overlay.line_width = 2
        overlay.text_size = 15.0
        overlay.font = "DejaVu Sans Mono"
        overlay.fg_color.r = 0.9
        overlay.fg_color.g = 1.0
        overlay.fg_color.b = 0.9
        overlay.fg_color.a = 1.0
        overlay.text = "\n".join(lines)
        self.publisher.publish(overlay)


def main() -> None:
    rclpy.init()
    node = WheelStatusPublisher()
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
