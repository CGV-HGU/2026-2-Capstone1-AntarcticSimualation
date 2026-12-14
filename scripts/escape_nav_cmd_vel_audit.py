#!/usr/bin/env python3
"""Record ESCAPE-Nav command reception without becoming a command authority."""

from __future__ import annotations

import csv
from datetime import datetime
import os
from pathlib import Path
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException


class CommandAudit(Node):
    def __init__(self) -> None:
        super().__init__("warthog_escape_nav_cmd_vel_audit")
        root = Path(__file__).resolve().parents[1]
        experiment_root = Path(
            os.environ.get(
                "ESCAPE_NAV_EXP_ROOT",
                str(root / "outputs" / "escape_nav_warthog"),
            )
        )
        run_dir = (
            experiment_root
            / datetime.now().strftime("%Y%m%d_%H%M%S_cmd_vel")
        )
        run_dir.mkdir(parents=True, exist_ok=True)
        self.output_path = run_dir / "cmd_vel.csv"
        self._stream = self.output_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._stream)
        self._writer.writerow(["monotonic_s", "linear_x_mps", "angular_z_rps"])
        self._count = 0
        self._first_command_s: float | None = None
        self.create_subscription(Twist, "/cmd_vel", self._on_command, 10)
        print(f"cmd_vel audit: {self.output_path}", flush=True)

    def _on_command(self, message: Twist) -> None:
        now = time.monotonic()
        if self._first_command_s is None:
            self._first_command_s = now
        self._count += 1
        self._writer.writerow(
            [f"{now:.9f}", f"{message.linear.x:.6f}", f"{message.angular.z:.6f}"]
        )
        self._stream.flush()
        if self._count == 1:
            print("cmd_vel recording started", flush=True)
        elif self._count % 10 == 0:
            elapsed = max(now - self._first_command_s, 1e-9)
            print(
                f"cmd_vel received: count={self._count}, rate={self._count / elapsed:.1f} Hz, "
                f"linear.x={message.linear.x:.3f}, angular.z={message.angular.z:.3f}",
                flush=True,
            )

    def close(self) -> None:
        self._stream.close()


def main() -> int:
    rclpy.init()
    node = CommandAudit()
    try:
        rclpy.spin(node)
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
