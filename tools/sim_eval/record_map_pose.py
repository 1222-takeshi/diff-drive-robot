"""Record the corrected (map-frame) pose from TF on a live ROS graph.

eval_mapping compares RTAB-Map's graph-optimized pose against the
ground truth. The optimized pose is the map -> base_link transform;
the map -> odom transform is the correction RTAB-Map applies on top
of the raw odometry. This tool samples both from TF at a fixed rate
and on shutdown (Ctrl-C) writes one CSV:

    sec,nanosec,opt_x,opt_y,opt_yaw,corr_x,corr_y,corr_yaw

- `opt_*`: map -> base_link (the graph-optimized pose);
- `corr_*`: map -> odom (the correction alone; empty fields when no
  correction transform was available at that sample).

Rows are stamped with the node's own clock (simulation time when the
stack runs with use_sim_time), not with the transforms' stamps, so
the series lines up with the other recorders' receipt-time axis at
the sampling period's resolution (0.1 s by default).

The conversion core does not depend on ROS, so it can be unit-tested
anywhere. Only main() imports rclpy and tf2_ros.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.record_map_pose map_pose.csv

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


def map_pose_row(sample):
    """Convert one sample into one CSV row.

    `sample` is (sec, nanosec, opt, corr) where `opt` and `corr` are
    (x, y, qx, qy, qz, qw) tuples or None when unavailable.
    """
    sec, nanosec, opt, corr = sample
    row = [int(sec), int(nanosec)]
    for pose in (opt, corr):
        if pose is None:
            row.extend(["", "", ""])
        else:
            x, y, qx, qy, qz, qw = pose
            row.extend([float(x), float(y), yaw_from_quaternion(qx, qy, qz, qw)])
    return row


class MapPoseRecorder:
    """Accumulate every sampled map-frame pose in receipt order."""

    def __init__(self):
        self.samples = []

    def record(self, sample):
        self.samples.append(sample)

    def save(self, path):
        with open(path, "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["sec", "nanosec", "opt_x", "opt_y", "opt_yaw",
                             "corr_x", "corr_y", "corr_yaw"])
            writer.writerows(map_pose_row(sample) for sample in self.samples)
        return len(self.samples)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: record_map_pose.py <output.csv>", file=sys.stderr)
        return 2
    output_path = argv[0]

    try:
        import rclpy
        from rclpy.duration import Duration
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from tf2_ros import Buffer, TransformException, TransformListener
    except ImportError as exc:
        print(f"error: record_map_pose needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    recorder = MapPoseRecorder()

    class RecordMapPose(Node):
        def __init__(self):
            # Row stamps are the node's clock; the sim stack runs on
            # simulation time, so follow it.
            super().__init__("record_map_pose", parameter_overrides=[
                Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.create_timer(0.1, self._sample)

        def _lookup(self, parent, child):
            try:
                transform = self.buffer.lookup_transform(
                    parent, child, rclpy.time.Time(),
                    timeout=Duration(seconds=0.05))
            except TransformException:
                return None
            t = transform.transform.translation
            r = transform.transform.rotation
            return (t.x, t.y, r.x, r.y, r.z, r.w)

        def _sample(self):
            opt = self._lookup("map", "base_link")
            if opt is None:
                return
            corr = self._lookup("map", "odom")
            stamp = self.get_clock().now().to_msg()
            recorder.record((stamp.sec, stamp.nanosec, opt, corr))

    rclpy.init()
    node = RecordMapPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        count = recorder.save(output_path)
        print(f"wrote {output_path}: {count} map-frame poses")
    return 0


if __name__ == "__main__":
    sys.exit(main())
