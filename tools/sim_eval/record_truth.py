"""Record /sim/truth ground-truth poses from a live ROS graph.

The simulator publishes the vehicle's actual pose on /sim/truth
(geometry_msgs/PoseStamped, frame `map`) for evaluation only. This
tool is the recording half for eval_mapping: it subscribes to
/sim/truth, keeps every sample in receipt order, and on shutdown
(Ctrl-C) writes the CSV file that eval_mapping reads.

The CSV format matches record_odom.py (`sec,nanosec,x,y,yaw`) so the
two series can be aligned stamp by stamp: both stamps come from the
same physics clock (Time.fixedTimeAsDouble on the simulator side).

The conversion core (message-shaped tuples -> CSV rows) does not
depend on ROS, so it can be unit-tested anywhere. Only main() imports
rclpy and the message packages, and only when the tool is run.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.record_truth truth.csv

Stop with Ctrl-C; the samples are written on shutdown.
"""

from __future__ import annotations

import csv
import math
import sys


def yaw_from_quaternion(qx, qy, qz, qw):
    """Planar yaw in (-pi, pi] from a quaternion."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    # atan2 returns -pi for a negative-zero sine; keep yaw in (-pi, pi].
    return math.pi if yaw == -math.pi else yaw


def truth_row(sample):
    """Convert (sec, nanosec, x, y, qx, qy, qz, qw) into one CSV row."""
    sec, nanosec, x, y, qx, qy, qz, qw = sample
    return [int(sec), int(nanosec), float(x), float(y),
            yaw_from_quaternion(qx, qy, qz, qw)]


class SampleRecorder:
    """Accumulate every received /sim/truth pose in receipt order."""

    def __init__(self):
        self.samples = []

    def record_truth(self, sample):
        self.samples.append(sample)

    def save(self, path):
        with open(path, "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["sec", "nanosec", "x", "y", "yaw"])
            writer.writerows(truth_row(sample) for sample in self.samples)
        return len(self.samples)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: record_truth.py <output.csv>", file=sys.stderr)
        return 2
    output_path = argv[0]

    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
    except ImportError as exc:
        print(f"error: record_truth needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    recorder = SampleRecorder()

    class RecordTruth(Node):
        def __init__(self):
            super().__init__("record_truth")
            self.create_subscription(
                PoseStamped, "/sim/truth", self._on_truth, 100)

        def _on_truth(self, msg):
            stamp = msg.header.stamp
            position = msg.pose.position
            orientation = msg.pose.orientation
            recorder.record_truth((
                stamp.sec, stamp.nanosec, position.x, position.y,
                orientation.x, orientation.y, orientation.z, orientation.w,
            ))

    rclpy.init()
    node = RecordTruth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        count = recorder.save(output_path)
        print(f"wrote {output_path}: {count} /sim/truth poses")
    return 0


if __name__ == "__main__":
    sys.exit(main())
