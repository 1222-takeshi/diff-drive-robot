"""Record /rtabmap/info updates from a live ROS graph.

eval_mapping judges loop closures and processing time; this tool is
the recording half. It subscribes to /rtabmap/info
(rtabmap_msgs/Info), keeps every update in receipt order, and on
shutdown (Ctrl-C) writes two files:

- `<output>.csv`: sec,nanosec,ref_id,loop_closure_id per update;
- `<output>_stats.json`: the full statistics map of every update,
  keyed by the same receipt order, so the processing time (whose
  statistics key is an RTAB-Map implementation detail) can be
  extracted at analysis time without re-running.

The conversion core does not depend on ROS, so it can be unit-tested
anywhere. Only main() imports rclpy and the message packages.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.record_rtabmap_info info

Stop with Ctrl-C; the files are written on shutdown.
"""

from __future__ import annotations

import csv
import json
import sys


def info_row(sample):
    """Convert (sec, nanosec, ref_id, loop_closure_id) into one CSV row."""
    sec, nanosec, ref_id, loop_closure_id = sample
    return [int(sec), int(nanosec), int(ref_id), int(loop_closure_id)]


def extract_processing_time(stats):
    """Processing time [s] from an Info statistics map, or None.

    RTAB-Map reports per-update statistics as a string->float map;
    the processing time entry is the one whose key mentions both
    "processing" and "time" (case-insensitive). Anything else would
    be a guess, so absence is reported as None.
    """
    for key, value in stats.items():
        lowered = key.lower()
        if "processing" in lowered and "time" in lowered:
            return float(value)
    return None


class InfoRecorder:
    """Accumulate every received /rtabmap/info update in receipt order."""

    def __init__(self):
        self.samples = []
        self.stats = []

    def record_info(self, sample, stats):
        self.samples.append(sample)
        self.stats.append(dict(stats))

    def save(self, base_path):
        csv_path = base_path + ".csv"
        with open(csv_path, "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["sec", "nanosec", "ref_id", "loop_closure_id"])
            writer.writerows(info_row(sample) for sample in self.samples)
        stats_path = base_path + "_stats.json"
        with open(stats_path, "w", encoding="utf-8") as f:
            json.dump(self.stats, f)
        return len(self.samples)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: record_rtabmap_info.py <output-base>", file=sys.stderr)
        return 2
    output_base = argv[0]

    try:
        import rclpy
        from rtabmap_msgs.msg import Info
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
    except ImportError as exc:
        print(f"error: record_rtabmap_info needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    recorder = InfoRecorder()

    class RecordInfo(Node):
        def __init__(self):
            super().__init__("record_rtabmap_info")
            self.create_subscription(Info, "/rtabmap/info", self._on_info, 100)

        def _on_info(self, msg):
            stamp = msg.header.stamp
            stats = {}
            for key, value in zip(msg.stats_keys, msg.stats_values):
                stats[str(key)] = float(value)
            recorder.record_info(
                (stamp.sec, stamp.nanosec, msg.ref_id, msg.loop_closure_id),
                stats)

    rclpy.init()
    node = RecordInfo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        count = recorder.save(output_base)
        print(f"wrote {output_base}.csv (+ _stats.json): {count} info updates")
    return 0


if __name__ == "__main__":
    sys.exit(main())
