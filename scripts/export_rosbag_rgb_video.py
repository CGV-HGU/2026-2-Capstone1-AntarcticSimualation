#!/usr/bin/env python3
"""Encode an MP4 directly from RGB images stored in a ROS2 MCAP bag.

This does not access Isaac Sim, a viewport, or a camera API.  Its only input
is the recorded ``sensor_msgs/Image`` stream, so the resulting video is an
exact visualisation of the synthetic RGB data delivered to ROS consumers.
"""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("--topic", default="/camera/color/image_raw")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    bag = args.bag.resolve()
    output = (args.output or bag.parent / "rgb_from_actual_rosbag.mp4").resolve()

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="mcap"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    if args.topic not in types:
        raise RuntimeError(f"Topic is absent from bag: {args.topic}")
    message_class = get_message(types[args.topic])

    encoder = None
    count = 0
    try:
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic != args.topic:
                continue
            image = deserialize_message(data, message_class)
            if image.encoding != "rgb8":
                raise RuntimeError(f"Expected rgb8 Image, got {image.encoding}")
            if image.step != image.width * 3:
                raise RuntimeError("RGB Image includes row padding; exporter needs adaptation")
            if encoder is None:
                command = [
                    "ffmpeg", "-y", "-loglevel", "error",
                    "-f", "rawvideo", "-pixel_format", "rgb24",
                    "-video_size", f"{image.width}x{image.height}",
                    "-framerate", str(args.fps), "-i", "-",
                    "-an", "-c:v", "libx264", "-preset", "medium",
                    "-crf", "18", "-pix_fmt", "yuv420p", str(output),
                ]
                encoder = subprocess.Popen(command, stdin=subprocess.PIPE)
            assert encoder.stdin is not None
            encoder.stdin.write(bytes(image.data))
            count += 1
    finally:
        if encoder is not None:
            assert encoder.stdin is not None
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError("ffmpeg failed while encoding ROS bag images")
    if count == 0:
        raise RuntimeError(f"No messages found on {args.topic}")
    print(f"Encoded {count} ROS Image messages: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
