"""Convert a recorded rosbag2 (MCAP) bag back into evaluation inputs.

Issue #296 (stage-3 design 6): the bridge the S0 decision asked
for -- a run recorded as a bag feeds the same evaluation flow as
the live CSV recording. The converter reads the bag that
record_bag.py wrote and regenerates the recording files the
evaluation tools read, in the same formats, by feeding the bag's
messages through the very recorder classes that produce them
live:

    /odom          -> odom.csv                    (record_odom)
    /sim/truth     -> truth.csv                   (record_truth)
    /rtabmap/info  -> info.csv + info_stats.json  (record_rtabmap_info)
    /tf, /odom     -> tf_samples.json             (record_tf)
    /tf (+ /clock) -> map_pose.csv                (record_map_pose)

eval_mapping and eval_odom then run on the regenerated files
unchanged, and the run's result falls into the result summary
format version 1 through convert_result_summary.py as usual.
Files that are not recordings (phases.json, the synthetic grid
snapshot) stay the run's own; only the recorder outputs are
regenerated.

map_pose.csv is the one file that is not a plain transcription:
live, record_map_pose.py samples the TF buffer at 10 Hz on the
node's (simulation) clock. The converter reproduces that
sampling from the bag: it tracks the latest /tf and /tf_static
transforms and, driven by the recorded /clock, samples the
map-frame poses at the same 0.1 s interval, composing
map -> base_link through map -> odom and odom -> base_link when
no direct transform is published. The result is the bag's view
of the same series, not a bit-for-bit copy of a live recording.

The conversion core (message-shaped objects -> recorder samples)
does not depend on ROS or on rosbag2, so it can be unit-tested
anywhere with duck-typed messages. Only the bag reader uses
rosbag2_py and rclpy.serialization, and only when the tool runs
in the ROS 2 container.

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.bag_to_eval_input <bag-dir> <out-dir>
"""

from __future__ import annotations

import sys
from pathlib import Path

from tools.sim_eval import (record_map_pose, record_odom,
                            record_rtabmap_info, record_tf,
                            record_truth)


# --- Message -> recorder sample extraction ---------------------------
#
# Each function takes a duck-typed message (the ROS message in the
# container, a stand-in with the same attributes in tests) and
# returns exactly the sample tuple the corresponding live recorder
# builds in its subscription callback.


def odom_sample(msg):
    """nav_msgs/Odometry-shaped message -> record_odom sample."""
    stamp = msg.header.stamp
    pose = msg.pose.pose
    return (stamp.sec, stamp.nanosec,
            pose.position.x, pose.position.y,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w)


def truth_sample(msg):
    """geometry_msgs/PoseStamped-shaped message -> record_truth sample."""
    stamp = msg.header.stamp
    pose = msg.pose
    return (stamp.sec, stamp.nanosec,
            pose.position.x, pose.position.y,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w)


def info_sample(msg):
    """rtabmap_msgs/Info-shaped message -> record_rtabmap_info sample."""
    stamp = msg.header.stamp
    return (stamp.sec, stamp.nanosec, msg.ref_id, msg.loop_closure_id)


def info_stats(msg):
    """The statistics map of an Info message, as the live recorder keeps it."""
    return {str(key): float(value)
            for key, value in zip(msg.stats_keys, msg.stats_values)}


def transform_tuple(transform):
    """TransformStamped-shaped value -> record_tf transform tuple."""
    stamp = transform.header.stamp
    return (transform.header.frame_id, transform.child_frame_id,
            stamp.sec, stamp.nanosec)


def transform_pose(transform):
    """TransformStamped-shaped value -> (x, y, z, qx, qy, qz, qw)."""
    t = transform.transform.translation
    r = transform.transform.rotation
    return (t.x, t.y, t.z, r.x, r.y, r.z, r.w)


# --- Transform composition (for the map-pose sampling) ---------------


def _quat_multiply(a, b):
    """Hamilton product a * b of (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _rotate_vector(quat, vec):
    """Rotate (x, y, z) by a unit (x, y, z, w) quaternion."""
    qx, qy, qz, qw = quat
    vx, vy, vz = vec
    # v' = v + 2 * q_vec x (q_vec x v + w * v)
    cx = qy * vz - qz * vy + qw * vx
    cy = qz * vx - qx * vz + qw * vy
    cz = qx * vy - qy * vx + qw * vz
    return (vx + 2.0 * (qy * cz - qz * cy),
            vy + 2.0 * (qz * cx - qx * cz),
            vz + 2.0 * (qx * cy - qy * cx))


def compose_transforms(outer, inner):
    """parent->mid composed with mid->child gives parent->child.

    Both arguments and the result are (x, y, z, qx, qy, qz, qw).
    """
    ox, oy, oz, oqx, oqy, oqz, oqw = outer
    ix, iy, iz, iqx, iqy, iqz, iqw = inner
    rx, ry, rz = _rotate_vector((oqx, oqy, oqz, oqw), (ix, iy, iz))
    qx, qy, qz, qw = _quat_multiply((oqx, oqy, oqz, oqw),
                                    (iqx, iqy, iqz, iqw))
    return (ox + rx, oy + ry, oz + rz, qx, qy, qz, qw)


class LatestTransforms:
    """The latest transform per (parent, child) frame pair.

    Stands in for the TF buffer the live map-pose recorder samples:
    lookups return the newest transform recorded so far, composing
    through one intermediate frame when no direct transform was
    published (map -> odom -> base_link is the sim stack's shape).
    """

    def __init__(self):
        self._latest = {}

    def record(self, transform):
        key = (transform.header.frame_id, transform.child_frame_id)
        self._latest[key] = transform_pose(transform)

    def lookup(self, parent, child):
        """(x, y, z, qx, qy, qz, qw) for parent->child, or None."""
        direct = self._latest.get((parent, child))
        if direct is not None:
            return direct
        for (frame_id, mid), outer in list(self._latest.items()):
            if frame_id != parent:
                continue
            inner = self._latest.get((mid, child))
            if inner is not None:
                return compose_transforms(outer, inner)
        return None


def _pose6(transform):
    """(x, y, z, qx, qy, qz, qw) -> record_map_pose's (x, y, quat)."""
    if transform is None:
        return None
    x, y, _z, qx, qy, qz, qw = transform
    return (x, y, qx, qy, qz, qw)


class MapPoseSampler:
    """record_map_pose's 10 Hz sampling, reproduced from a bag.

    The live node samples on its simulation clock; here the
    recorded /clock drives the same ticks. A tick records a sample
    only when map -> base_link is available, exactly like the live
    node's early return.
    """

    INTERVAL_SEC = 0.1

    def __init__(self, recorder, transforms):
        self.recorder = recorder
        self.transforms = transforms
        self._last_sec = None

    def on_clock(self, sec, nanosec):
        now = sec + nanosec / 1e9
        if self._last_sec is not None \
                and now - self._last_sec < self.INTERVAL_SEC - 1e-9:
            return
        self._last_sec = now
        opt = self.transforms.lookup("map", "base_link")
        if opt is None:
            return
        corr = self.transforms.lookup("map", "odom")
        self.recorder.record((sec, nanosec, _pose6(opt), _pose6(corr)))


# --- The converter ----------------------------------------------------


class BagConverter:
    """Accumulates a bag's messages into the live recorders' state."""

    def __init__(self):
        self.odom = record_odom.SampleRecorder()
        self.truth = record_truth.SampleRecorder()
        self.info = record_rtabmap_info.InfoRecorder()
        self.tf = record_tf.SampleRecorder()
        self.map_pose = record_map_pose.MapPoseRecorder()
        self.transforms = LatestTransforms()
        self.map_sampler = MapPoseSampler(self.map_pose, self.transforms)
        self.topic_counts = {}

    def feed(self, topic, msg):
        """Route one bag message, in record order."""
        self.topic_counts[topic] = self.topic_counts.get(topic, 0) + 1
        if topic == "/odom":
            sample = odom_sample(msg)
            self.odom.record_odom(sample)
            self.tf.record_odom((sample[0], sample[1]))
        elif topic == "/sim/truth":
            self.truth.record_truth(truth_sample(msg))
        elif topic == "/rtabmap/info":
            self.info.record_info(info_sample(msg), info_stats(msg))
        elif topic == "/tf":
            for transform in msg.transforms:
                self.transforms.record(transform)
                self.tf.record_tf([transform_tuple(transform)])
        elif topic == "/tf_static":
            for transform in msg.transforms:
                self.transforms.record(transform)
        elif topic == "/clock":
            self.map_sampler.on_clock(msg.clock.sec, msg.clock.nanosec)

    def save_all(self, out_dir):
        """Write the five evaluation-input files; returns their counts."""
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        written = {}
        written["odom.csv"] = self.odom.save(out / "odom.csv")
        written["truth.csv"] = self.truth.save(out / "truth.csv")
        written["info.csv"] = self.info.save(str(out / "info"))
        self.tf.save(out / "tf_samples.json")
        written["tf_samples.json"] = len(self.tf.tf_transforms)
        written["map_pose.csv"] = self.map_pose.save(out / "map_pose.csv")
        return written


# --- The bag reader (ROS 2 container only) ----------------------------


def iter_bag_messages(bag_dir):
    """Yield (topic, message) from an MCAP bag, in record order."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""))
    types = {topic.name: topic.type
             for topic in reader.get_all_topics_and_types()}
    classes = {}
    while reader.has_next():
        topic, data, _stamp_ns = reader.read_next()
        type_name = types.get(topic)
        if type_name is None:
            continue
        cls = classes.get(type_name)
        if cls is None:
            cls = get_message(type_name)
            classes[type_name] = cls
        yield topic, deserialize_message(data, cls)


def convert_bag(bag_dir, out_dir):
    """Convert one bag directory into evaluation inputs in out_dir."""
    converter = BagConverter()
    for topic, msg in iter_bag_messages(bag_dir):
        converter.feed(topic, msg)
    return converter.save_all(out_dir), converter.topic_counts


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 2:
        print("usage: bag_to_eval_input.py <bag-dir> <out-dir>",
              file=sys.stderr)
        return 2
    bag_dir, out_dir = argv
    if not Path(bag_dir).is_dir():
        print(f"error: bag directory not found: {bag_dir}",
              file=sys.stderr)
        return 2
    try:
        written, topic_counts = convert_bag(bag_dir, out_dir)
    except ImportError as exc:
        print(f"error: bag_to_eval_input needs a ROS 2 environment: "
              f"{exc}", file=sys.stderr)
        return 2
    for topic in sorted(topic_counts):
        print(f"  {topic}: {topic_counts[topic]} messages")
    for name in sorted(written):
        print(f"wrote {name}: {written[name]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
