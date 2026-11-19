#!/usr/bin/env python3
"""Record MID-70 and MCU IMU data for offline replay.

The default topic set contains both the normalized input contract and the raw
upstream topics:

  normalized: /input/lidar, /input/imu
  raw:        /sensors/raw/lidar, /robot/imu

The recorder does not start hardware, LIO, navigation, or chassis control. It
only starts ``ros2 bag record`` and stops it cleanly after the requested time.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


NORMALIZED_TOPICS = ("/input/lidar", "/input/imu")
RAW_TOPICS = ("/sensors/raw/lidar", "/robot/imu")
STATUS_TOPIC = "/input/status"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record MID-70 lidar and MCU IMU data for offline replay."
    )
    parser.add_argument(
        "--output",
        "-o",
        type=Path,
        help=(
            "Bag directory to create. Defaults to "
            "~/mid70_bags/mid70_imu_<timestamp>."
        ),
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=600.0,
        help="Recording duration in seconds (default: 600).",
    )
    parser.add_argument(
        "--topic-set",
        choices=("both", "normalized", "raw"),
        default="both",
        help=(
            "Topics to record: both normalized and raw (default), only "
            "normalized, or only raw."
        ),
    )
    parser.add_argument(
        "--no-status",
        action="store_true",
        help="Do not record /input/status.",
    )
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=20.0,
        help="Seconds to wait for required topics before aborting (default: 20).",
    )
    return parser.parse_args()


def selected_topics(topic_set: str, include_status: bool) -> tuple[str, ...]:
    if topic_set == "normalized":
        topics = list(NORMALIZED_TOPICS)
    elif topic_set == "raw":
        topics = list(RAW_TOPICS)
    else:
        topics = list(NORMALIZED_TOPICS + RAW_TOPICS)
    if include_status:
        topics.append(STATUS_TOPIC)
    return tuple(topics)


def required_topics(topic_set: str) -> tuple[str, ...]:
    if topic_set == "normalized":
        return NORMALIZED_TOPICS
    if topic_set == "raw":
        return RAW_TOPICS
    return NORMALIZED_TOPICS + RAW_TOPICS


def topic_list() -> set[str]:
    try:
        result = subprocess.run(
            ["ros2", "topic", "list"],
            check=False,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
    except (OSError, subprocess.TimeoutExpired):
        return set()
    if result.returncode != 0:
        return set()
    return {line.strip() for line in result.stdout.splitlines() if line.strip()}


def wait_for_topics(required: tuple[str, ...], timeout: float) -> tuple[str, ...]:
    deadline = time.monotonic() + timeout
    missing = required
    while missing and time.monotonic() < deadline:
        available = topic_list()
        missing = tuple(topic for topic in required if topic not in available)
        if missing:
            time.sleep(1.0)
    return missing


def stop_recorder(process: subprocess.Popen[bytes] | None) -> int:
    if process is None or process.poll() is not None:
        return 0 if process is None else process.returncode

    print("Stopping rosbag recorder and finalizing metadata...", flush=True)
    os.killpg(process.pid, signal.SIGINT)
    try:
        return process.wait(timeout=20.0)
    except subprocess.TimeoutExpired:
        print("Recorder did not stop after 20 seconds; terminating it.", file=sys.stderr)
        os.killpg(process.pid, signal.SIGTERM)
        try:
            return process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            return process.wait()


def main() -> int:
    args = parse_args()
    if args.duration <= 0:
        print("--duration must be greater than zero.", file=sys.stderr)
        return 2
    if args.wait_timeout < 0:
        print("--wait-timeout must not be negative.", file=sys.stderr)
        return 2

    output = args.output
    if output is None:
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        output = Path.home() / "mid70_bags" / f"mid70_imu_{timestamp}"
    output = output.expanduser().resolve()
    if output.exists():
        print(f"Output already exists, refusing to overwrite: {output}", file=sys.stderr)
        return 2
    output.parent.mkdir(parents=True, exist_ok=True)

    topics = selected_topics(args.topic_set, not args.no_status)
    required = required_topics(args.topic_set)
    command = ["ros2", "bag", "record", "--storage", "sqlite3", "-o", str(output)]
    command.extend(topics)

    print(f"Output: {output}")
    print(f"Duration: {args.duration:.1f} seconds")
    print("Topics:")
    for topic in topics:
        marker = "required" if topic in required else "optional"
        print(f"  {topic} ({marker})")
    print("This recorder only records topics; the optional record.sh wrapper starts the input chain.")

    try:
        recorder = subprocess.Popen(command, start_new_session=True)
    except OSError as error:
        print(f"Failed to start ros2 bag record: {error}", file=sys.stderr)
        return 1

    try:
        time.sleep(1.0)
        if recorder.poll() is not None:
            return recorder.returncode or 1

        missing = wait_for_topics(required, args.wait_timeout)
        if missing:
            print(
                "Required topics were not discovered before the timeout: "
                + ", ".join(missing),
                file=sys.stderr,
            )
            stop_recorder(recorder)
            return 3

        optional = tuple(topic for topic in topics if topic not in required)
        missing_optional = tuple(topic for topic in optional if topic not in topic_list())
        if missing_optional:
            print(
                "Warning: optional topics are not currently available: "
                + ", ".join(missing_optional),
                file=sys.stderr,
            )

        print("Recording started. Press Ctrl-C to stop early.", flush=True)
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            if recorder.poll() is not None:
                print("rosbag recorder exited before the requested duration.", file=sys.stderr)
                return recorder.returncode or 1
            time.sleep(min(1.0, deadline - time.monotonic()))
    except KeyboardInterrupt:
        print("Interrupted by user.", flush=True)
    finally:
        return_code = stop_recorder(recorder)

    if return_code != 0:
        print(f"rosbag recorder exited with code {return_code}.", file=sys.stderr)
        return return_code
    print(f"Finished recording: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
