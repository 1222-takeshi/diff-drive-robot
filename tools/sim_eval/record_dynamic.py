"""Record actor truth and fired events for dynamic scenarios (Issue #295).

CLI: python3 -m tools.sim_eval.record_dynamic <scenario.yaml> <out_dir>
Stop with Ctrl-C to write one truth CSV per actor and events.jsonl.
"""

import sys
from pathlib import Path

from tools.sim_eval import scenario_def
from tools.sim_eval.record_truth import SampleRecorder


class DynamicRecorder:
    """Collect actor pose samples and event strings in receipt order."""

    def __init__(self, actor_names):
        self.actors = {name: SampleRecorder() for name in actor_names}
        self.events = []

    def record_actor(self, name, sample):
        self.actors[name].record_truth(sample)

    def record_event(self, event):
        self.events.append(event)

    def save(self, out_dir):
        """Write the recording and return (actor sample counts, event count)."""
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        counts = {name: recorder.save(out_dir / f"actor_{name}.csv")
                  for name, recorder in self.actors.items()}
        with (out_dir / "events.jsonl").open("w", encoding="utf-8") as output:
            for event in self.events:
                output.write(event + "\n")
        return counts, len(self.events)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 2:
        print("usage: record_dynamic.py <scenario.yaml> <out_dir>", file=sys.stderr)
        return 2
    path, out_dir = argv
    try:
        doc = scenario_def.load(path)
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    errors = scenario_def.validate(doc)
    if errors:
        print(f"error: {path}: " + "; ".join(errors), file=sys.stderr)
        return 2
    actor_names = [actor["name"] for actor in doc.get("actors") or []]

    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
        from std_msgs.msg import String
    except ImportError as exc:
        print(f"error: record_dynamic needs a ROS 2 environment: {exc}", file=sys.stderr)
        return 2

    recorder = DynamicRecorder(actor_names)

    def actor_callback(name):
        def on_actor(msg):
            stamp = msg.header.stamp
            position = msg.pose.position
            orientation = msg.pose.orientation
            recorder.record_actor(name, (
                stamp.sec, stamp.nanosec, position.x, position.y,
                orientation.x, orientation.y, orientation.z, orientation.w,
            ))
        return on_actor

    rclpy.init()
    node = Node("record_dynamic")
    try:
        for name in actor_names:
            node.create_subscription(PoseStamped, f"/sim/truth/actor/{name}",
                                     actor_callback(name), 100)
        node.create_subscription(String, "/sim/events",
                                 lambda msg: recorder.record_event(msg.data), 100)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        counts, events = recorder.save(out_dir)
        print(f"wrote {out_dir}: actor pose counts {counts}, {events} events")
    return 0


if __name__ == "__main__":
    sys.exit(main())
