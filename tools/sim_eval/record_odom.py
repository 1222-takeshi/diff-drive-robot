"""Record /odom poses in receipt order and write a CSV on Ctrl-C.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.record_odom odom.csv
"""

from __future__ import annotations

import csv
import math
import sys


def yaw_from_quaternion(qx, qy, qz, qw):
    """Return the planar heading of a unit quaternion in (-pi, pi]."""
    yaw = math.atan2(2 * (qw * qz + qx * qy),
                     1 - 2 * (qy * qy + qz * qz))
    return math.pi if yaw == -math.pi else yaw


def odom_row(sample):
    """Convert (sec, nanosec, x, y, qx, qy, qz, qw) into one CSV row."""
    sec, nanosec, x, y, qx, qy, qz, qw = sample
    return [int(sec), int(nanosec), float(x), float(y),
            yaw_from_quaternion(qx, qy, qz, qw)]


class SampleRecorder:
    """Accumulate every received /odom pose in receipt order."""

    def __init__(self):
        self.samples = []

    def record_odom(self, sample):
        self.samples.append(sample)

    def save(self, path):
        with open(path, "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["sec", "nanosec", "x", "y", "yaw"])
            writer.writerows(odom_row(sample) for sample in self.samples)
        return len(self.samples)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: record_odom.py <output.csv>", file=sys.stderr)
        return 2
    output_path = argv[0]

    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
    except ImportError as exc:
        print(f"error: record_odom needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    recorder = SampleRecorder()

    class RecordOdom(Node):
        def __init__(self):
            super().__init__("record_odom")
            self.create_subscription(Odometry, "/odom", self._on_odom, 100)

        def _on_odom(self, msg):
            stamp = msg.header.stamp
            position = msg.pose.pose.position
            orientation = msg.pose.pose.orientation
            recorder.record_odom((
                stamp.sec, stamp.nanosec, position.x, position.y,
                orientation.x, orientation.y, orientation.z, orientation.w,
            ))

    rclpy.init()
    node = RecordOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        count = recorder.save(output_path)
        print(f"wrote {output_path}: {count} /odom poses")
    return 0


if __name__ == "__main__":
    sys.exit(main())
