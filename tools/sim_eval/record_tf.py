"""Record /tf and /odom samples from a live ROS graph for check_tf.

check_tf judges recorded samples but does not obtain them; this tool is
the recording half. It subscribes to /tf and /odom, keeps every sample
in receipt order, and on shutdown (Ctrl-C) writes the JSON file that
check_tf reads:

    {"tf": [[frame_id, child_frame_id, sec, nanosec], ...],
     "odom": [[sec, nanosec], ...]}

All transforms are recorded, not only odom -> base_link; picking the
relevant frame pair out of the recording is check_tf's job.

The conversion core (message-shaped tuples -> JSON payload) does not
depend on ROS, so it can be unit-tested anywhere. Only main() imports
rclpy and the message packages, and only when the tool is run.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.record_tf samples.json

Stop with Ctrl-C; the samples are written on shutdown. Then judge them:

    python3 -m tools.sim_eval.check_tf samples.json
"""

from __future__ import annotations

import json
import sys


def tf_row(transform):
    """One transform tuple -> one JSON row for the "tf" list.

    `transform` is a (frame_id, child_frame_id, sec, nanosec) tuple,
    mirroring what the ROS callback extracts from a TransformStamped.
    """
    frame_id, child_frame_id, sec, nanosec = transform
    return [str(frame_id), str(child_frame_id), int(sec), int(nanosec)]


def odom_row(stamp):
    """One (sec, nanosec) stamp tuple -> one JSON row for "odom"."""
    sec, nanosec = stamp
    return [int(sec), int(nanosec)]


def build_payload(tf_transforms, odom_stamps):
    """Assemble the JSON payload check_tf reads, keeping receipt order."""
    return {
        "tf": [tf_row(t) for t in tf_transforms],
        "odom": [odom_row(s) for s in odom_stamps],
    }


def dump_samples(path, tf_transforms, odom_stamps):
    """Write the samples to `path` as JSON; returns the payload."""
    payload = build_payload(tf_transforms, odom_stamps)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
        f.write("\n")
    return payload


class SampleRecorder:
    """Accumulates /tf transforms and /odom stamps in receipt order."""

    def __init__(self):
        self.tf_transforms = []
        self.odom_stamps = []

    def record_tf(self, transforms):
        """Append every transform of one /tf message, in message order."""
        self.tf_transforms.extend(transforms)

    def record_odom(self, stamp):
        """Append the (sec, nanosec) stamp of one /odom message."""
        self.odom_stamps.append(stamp)

    def payload(self):
        return build_payload(self.tf_transforms, self.odom_stamps)

    def save(self, path):
        return dump_samples(path, self.tf_transforms, self.odom_stamps)


def _transform_tuple(transform):
    stamp = transform.header.stamp
    return (transform.header.frame_id, transform.child_frame_id,
            stamp.sec, stamp.nanosec)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: record_tf.py <samples.json>", file=sys.stderr)
        return 2
    output_path = argv[0]

    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from tf2_msgs.msg import TFMessage
    except ImportError as exc:
        print(f"error: record_tf needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    recorder = SampleRecorder()

    class RecordTf(Node):
        def __init__(self):
            super().__init__("record_tf")
            self.create_subscription(TFMessage, "/tf", self._on_tf, 100)
            self.create_subscription(
                Odometry, "/odom", self._on_odom, 100)

        def _on_tf(self, msg):
            recorder.record_tf(
                _transform_tuple(t) for t in msg.transforms)

        def _on_odom(self, msg):
            stamp = msg.header.stamp
            recorder.record_odom((stamp.sec, stamp.nanosec))

    rclpy.init()
    node = RecordTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        payload = recorder.save(output_path)
        print(f"wrote {output_path}: {len(payload['tf'])} TF samples, "
              f"{len(payload['odom'])} /odom stamps")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
