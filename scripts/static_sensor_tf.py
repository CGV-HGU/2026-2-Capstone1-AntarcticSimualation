#!/usr/bin/env python3
"""Publish fixed sensor and wheel transforms for the selected robot."""

from __future__ import annotations

import math

from camera_mount import euler_xyz_quaternion
from warthog_config import DEFAULT_CONFIG

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster


# Physical wheel centers in the base_link coordinate system. Their rotations
# are updated from /joint_states.
WHEEL_FRAMES = {
    joint_name: (frame_name, x, y, z)
    for joint_name, frame_name, x, y, z in DEFAULT_CONFIG.wheel_frames
}


def _sensor_transform(
    child_frame: str,
    translation: tuple[float, float, float],
    orientation_xyz: tuple[float, float, float],
) -> TransformStamped:
    """Return the fixed base_link -> camera transform used by Isaac Sim."""
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = child_frame
    transform.transform.translation.x = translation[0]
    transform.transform.translation.y = translation[1]
    transform.transform.translation.z = translation[2]
    qw, qx, qy, qz = euler_xyz_quaternion(*orientation_xyz)
    transform.transform.rotation.x = qx
    transform.transform.rotation.y = qy
    transform.transform.rotation.z = qz
    transform.transform.rotation.w = qw
    return transform


def _imu_transform() -> TransformStamped:
    """The IMU sensor is at the base_link origin with no local rotation."""
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = DEFAULT_CONFIG.imu_frame_id
    transform.transform.rotation.w = 1.0
    return transform


def _wheel_transform(
    child_frame: str, x: float, y: float, z: float, wheel_angle: float
) -> TransformStamped:
    """Return base_link -> wheel TF, rotating about the wheel's local Y axis."""
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = child_frame
    transform.transform.translation.x = x
    transform.transform.translation.y = y
    transform.transform.translation.z = z
    transform.transform.rotation.y = math.sin(wheel_angle / 2.0)
    transform.transform.rotation.w = math.cos(wheel_angle / 2.0)
    return transform


def main() -> None:
    rclpy.init()
    node = Node(f"{DEFAULT_CONFIG.robot_name.lower()}_static_sensor_tf")
    static_broadcaster = StaticTransformBroadcaster(node)
    static_broadcaster.sendTransform(
        [
            _sensor_transform(
                DEFAULT_CONFIG.frame_id,
                DEFAULT_CONFIG.camera_translation,
                DEFAULT_CONFIG.camera_orientation_xyz,
            ),
            _sensor_transform(
                DEFAULT_CONFIG.depth_frame_id,
                DEFAULT_CONFIG.depth_camera_translation,
                DEFAULT_CONFIG.depth_camera_orientation_xyz,
            ),
            _imu_transform(),
        ]
    )
    node.get_logger().info(
        "Publishing TF: base_link -> cameras, IMU, and four wheels"
    )
    wheel_angles = {joint_name: 0.0 for joint_name in WHEEL_FRAMES}
    dynamic_broadcaster = TransformBroadcaster(node)

    def on_joint_state(message: JointState) -> None:
        for joint_name, position in zip(message.name, message.position):
            if joint_name in wheel_angles:
                wheel_angles[joint_name] = position

    node.create_subscription(JointState, DEFAULT_CONFIG.joint_state_topic, on_joint_state, 10)

    def publish_wheel_tf() -> None:
        transforms = []
        for joint_name, (frame_name, x, y, z) in WHEEL_FRAMES.items():
            transform = _wheel_transform(
                frame_name, x, y, z, wheel_angles[joint_name]
            )
            transform.header.stamp = node.get_clock().now().to_msg()
            transforms.append(transform)
        dynamic_broadcaster.sendTransform(transforms)

    node.create_timer(1.0 / DEFAULT_CONFIG.publish_hz, publish_wheel_tf)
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
