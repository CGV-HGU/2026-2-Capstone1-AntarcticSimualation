#!/usr/bin/env python3
"""Summarize continuity of the *actual* ROS2 sensor messages in an MCAP bag."""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


def stamp_ns(message) -> int | None:
    """Return a message header timestamp if that message type has one."""
    header = getattr(message, "header", None)
    if header is None:
        return None
    stamp = header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stats(samples: list[int]) -> dict[str, object]:
    if not samples:
        return {"count": 0}
    intervals = [later - earlier for earlier, later in zip(samples, samples[1:])]
    return {
        "count": len(samples),
        "first_s": samples[0] / 1e9,
        "last_s": samples[-1] / 1e9,
        "non_monotonic_count": sum(delta < 0 for delta in intervals),
        "duplicate_stamp_count": sum(delta == 0 for delta in intervals),
        "interval_min_s": min(intervals) / 1e9 if intervals else None,
        "interval_max_s": max(intervals) / 1e9 if intervals else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    bag = args.bag.resolve()

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="mcap"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    message_classes = {name: get_message(type_name) for name, type_name in types.items()}
    bag_times: dict[str, list[int]] = defaultdict(list)
    header_times: dict[str, list[int]] = defaultdict(list)

    while reader.has_next():
        topic, data, bag_time_ns = reader.read_next()
        bag_times[topic].append(int(bag_time_ns))
        message = deserialize_message(data, message_classes[topic])
        header_time = stamp_ns(message)
        if header_time is not None:
            header_times[topic].append(header_time)

    report = {
        "bag": str(bag),
        "topics": {
            name: {
                "type": types[name],
                "bag_time": stats(bag_times[name]),
                "header_time": stats(header_times[name]),
            }
            for name in sorted(types)
        },
    }
    target = bag.parent / "continuity_report.json"
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Continuity report: {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
