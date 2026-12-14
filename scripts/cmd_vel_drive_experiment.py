#!/usr/bin/env python3
"""ROS 2 middleware smoke experiment for exclusive Warthog drive control."""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from differential_drive import ExclusiveDriveArbiter


def main() -> int:
    rclpy.init(args=[])
    publisher_node = Node("cmd_vel_experiment_publisher")
    subscriber_node = Node("cmd_vel_experiment_subscriber")
    executor = SingleThreadedExecutor()
    executor.add_node(publisher_node)
    executor.add_node(subscriber_node)
    arbiter = ExclusiveDriveArbiter(cmd_vel_timeout=0.2)

    def receive(message: Twist) -> None:
        arbiter.receive_cmd_vel(
            float(message.linear.x), float(message.angular.z), time.monotonic()
        )

    subscriber_node.create_subscription(Twist, "/cmd_vel_experiment", receive, 10)
    publisher = publisher_node.create_publisher(Twist, "/cmd_vel_experiment", 10)

    try:
        # Allow DDS discovery, then send a real geometry_msgs/Twist.
        deadline = time.monotonic() + 2.0
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        if publisher.get_subscription_count() == 0:
            raise RuntimeError("ROS 2 discovery did not connect the experiment nodes")

        message = Twist()
        message.linear.x = 1.25
        message.angular.z = -0.2
        publisher.publish(message)
        deadline = time.monotonic() + 1.0
        selected = None
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            selected = arbiter.select(
                pressed=frozenset(),
                now=time.monotonic(),
                manual_linear_speed=4.0,
                manual_angular_speed=math.radians(34.0),
            )
            if selected.source == "cmd_vel":
                break
        if selected is None or selected.source != "cmd_vel":
            raise RuntimeError("published cmd_vel was not selected")
        if not math.isclose(selected.linear, 1.25) or not math.isclose(
            selected.angular, -0.2
        ):
            raise RuntimeError(f"cmd_vel payload changed: {selected}")

        manual = arbiter.select(
            pressed=frozenset({"W", "A"}),
            now=time.monotonic(),
            manual_linear_speed=4.0,
            manual_angular_speed=math.radians(34.0),
        )
        if manual.source != "manual":
            raise RuntimeError("manual input did not exclusively override cmd_vel")

        time.sleep(0.21)
        stopped = arbiter.select(
            pressed=frozenset(),
            now=time.monotonic(),
            manual_linear_speed=4.0,
            manual_angular_speed=math.radians(34.0),
        )
        if stopped.source != "stopped":
            raise RuntimeError("stale cmd_vel did not fail safe to stopped")

        print("PASS: ROS cmd_vel -> manual override -> timeout stop", flush=True)
        return 0
    finally:
        executor.remove_node(publisher_node)
        executor.remove_node(subscriber_node)
        publisher_node.destroy_node()
        subscriber_node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
