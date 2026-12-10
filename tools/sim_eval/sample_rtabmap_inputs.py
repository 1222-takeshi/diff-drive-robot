"""Sample RTAB-Map inputs concurrently after a startup-gate failure.

Issue #338: headers echoed one at a time cannot compare the inputs
over the same period.  This subscribes to the three sync inputs and
/clock in one bounded window and prints, per topic, the message
count, header stamps (distinct, backward steps, first/last), frame
ids and receipt times.  It changes no verdict.

The numbers describe what this separate subscription received; they
prove neither what was published nor what reached RTAB-Map.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.sample_rtabmap_inputs [seconds]
"""

from __future__ import annotations

import json
import sys

TOPICS = ("/camera/image_raw", "/camera/camera_info", "/odom", "/clock")


def summarize(samples):
    """Summarize (receipt_offset_sec, stamp_ns, frame_id) samples."""
    if not samples:
        return {"count": 0}
    stamps = [stamp for _, stamp, _ in samples]
    return {
        "count": len(samples),
        "distinct_stamps": len(set(stamps)),
        "non_monotonic_stamps": sum(
            later < earlier for earlier, later in zip(stamps, stamps[1:])),
        "first_stamp_sec": stamps[0] / 1e9,
        "last_stamp_sec": stamps[-1] / 1e9,
        "stamp_span_sec": (stamps[-1] - stamps[0]) / 1e9,
        "frame_ids": sorted({frame for _, _, frame in samples if frame}),
        "first_receipt_offset_sec": samples[0][0],
        "last_receipt_offset_sec": samples[-1][0],
    }


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        seconds = float(argv[0]) if argv else 8.0
    except ValueError:
        seconds = 0.0
    if len(argv) > 1 or not 0 < seconds <= 60:
        print("usage: sample_rtabmap_inputs.py [seconds, 0 < s <= 60]",
              file=sys.stderr)
        return 2
    try:
        import time

        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image
    except ImportError as exc:
        print(f"error: needs a ROS 2 environment: {exc}", file=sys.stderr)
        return 2

    samples = {topic: [] for topic in TOPICS}
    started = 0.0

    def record(topic, stamp, frame_id=""):
        samples[topic].append((time.monotonic() - started,
                               stamp.sec * 10**9 + stamp.nanosec, frame_id))

    rclpy.init()
    node = None
    try:
        node = Node("sample_rtabmap_inputs")
        # An integer QoS means reliable/volatile, like RTAB-Map's sim
        # inputs; a best-effort publisher would not match (count 0).
        # Depth 100 (10 s of 10 Hz camera) is meant to limit drops in
        # this observer, not to mimic RTAB-Map's queues.
        for topic, msg_type in (("/camera/image_raw", Image),
                                ("/camera/camera_info", CameraInfo),
                                ("/odom", Odometry)):
            node.create_subscription(
                msg_type, topic,
                lambda msg, t=topic: record(t, msg.header.stamp,
                                            msg.header.frame_id), 100)
        node.create_subscription(Clock, "/clock",
                                 lambda msg: record("/clock", msg.clock), 100)
        # Receipt offsets count from here; they include DDS discovery.
        started = time.monotonic()
        while time.monotonic() - started < seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
        print(json.dumps({"window_sec": seconds,
                          "topics": {t: summarize(s)
                                     for t, s in samples.items()}}, indent=2))
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
