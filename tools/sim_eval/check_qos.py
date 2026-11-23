"""Check the published QoS of the simulation topics against the contract.

AC-Q-1 is judged here on the QoS the publishers of the simulation
topics actually offer (the effective QoS), collected either from a
recorded snapshot or live from the ROS graph. The contract is:

- /scan:  RELIABLE / VOLATILE -- published by the Unity simulator
  through the ROS-TCP-Endpoint; confirmed against the live stack in
  the M2 integration run (2026-11-18).
- /clock: RELIABLE / VOLATILE -- same source and confirmation.
- /odom:  RELIABLE / VOLATILE -- base_driver publishes with
  QoSProfile(depth=10), whose defaults are reliable / volatile /
  keep_last.

Only reliability and durability are judged. History and depth are
recorded but not judged: graph queries do not report them reliably
in this setup. The M2 integration run already saw the depth of the
Endpoint publishers as UNKNOWN, and a live run of this tool
(2026-11-23) reported history UNKNOWN and depth 0 even for the
native /odom publisher, whose code sets depth 10 -- so a history or
depth requirement cannot be confirmed mechanically from the graph.
Subscriptions are not judged either; the contract covers
publication.

The judgement core does not depend on ROS, so it can be unit-tested
anywhere. Only the --live collection in main() imports rclpy.

CLI:
    python3 -m tools.sim_eval.check_qos endpoints.json
    python3 -m tools.sim_eval.check_qos --live [snapshot.json]

The JSON file holds {"endpoints": [{"topic": ..., "node": ...,
"reliability": ..., "durability": ..., "history": ..., "depth": ...},
...]} with one row per publisher. With --live, the publishers of the
contract topics are queried from the running graph instead, judged
the same way, and optionally written to the snapshot path. PASS/FAIL
lines are printed and the exit code is 0 on PASS, 1 on FAIL, 2 on a
usage or input error.
"""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field

# topic -> (reliability, durability) every publisher of the topic
# must offer. See the module docstring for the source of each row.
CONTRACT = {
    "/scan": ("RELIABLE", "VOLATILE"),
    "/clock": ("RELIABLE", "VOLATILE"),
    "/odom": ("RELIABLE", "VOLATILE"),
}


@dataclass(frozen=True)
class Endpoint:
    """One publisher endpoint, with QoS values as reported names."""

    topic: str
    node: str
    reliability: str
    durability: str
    history: str
    depth: int | None

    @classmethod
    def from_row(cls, row):
        depth = row.get("depth")
        return cls(str(row["topic"]), str(row.get("node", "")),
                   str(row["reliability"]), str(row["durability"]),
                   str(row.get("history", "UNKNOWN")),
                   None if depth is None else int(depth))


@dataclass
class CheckResult:
    ok: bool
    reasons: list = field(default_factory=list)


def endpoint_row(topic, node, reliability, durability, history, depth):
    """Assemble one JSON row for an "endpoints" list."""
    return {"topic": str(topic), "node": str(node),
            "reliability": str(reliability),
            "durability": str(durability), "history": str(history),
            "depth": None if depth is None else int(depth)}


def check_qos(endpoints, contract=CONTRACT):
    """Judge AC-Q-1: every publisher of a contract topic matches it.

    For each topic in `contract` there must be at least one publisher,
    and every publisher of the topic must offer the contracted
    reliability and durability. Topics outside the contract are
    ignored.
    """
    reasons = []
    for topic, (reliability, durability) in contract.items():
        publishers = [e for e in endpoints if e.topic == topic]
        if not publishers:
            reasons.append(f"{topic}: no publisher found")
            continue
        for pub in publishers:
            if pub.reliability != reliability:
                reasons.append(
                    f"{topic}: publisher {pub.node} reliability "
                    f"{pub.reliability} != contract {reliability}")
            if pub.durability != durability:
                reasons.append(
                    f"{topic}: publisher {pub.node} durability "
                    f"{pub.durability} != contract {durability}")
    return CheckResult(ok=not reasons, reasons=reasons)


def load_endpoints(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    return [Endpoint.from_row(row) for row in data.get("endpoints", [])]


def dump_endpoints(path, endpoints):
    payload = {"endpoints": [
        endpoint_row(e.topic, e.node, e.reliability, e.durability,
                     e.history, e.depth) for e in endpoints]}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
        f.write("\n")
    return payload


def _report(result, endpoints):
    if result.ok:
        print(f"PASS: published QoS matches the contract "
              f"({len(endpoints)} publishers checked)")
        return 0
    for reason in result.reasons:
        print(f"FAIL: {reason}")
    return 1


def _qos_name(value, enum_type):
    """Name of an rclpy QoS enum value ("RELIABLE", ...), else UNKNOWN."""
    try:
        return enum_type(value).name
    except (ValueError, TypeError):
        return "UNKNOWN"


def collect_live(contract=CONTRACT, timeout_sec=10.0):
    """Query the running graph for the publishers of the contract topics.

    Waits up to `timeout_sec` for every contract topic to report at
    least one publisher (graph discovery is asynchronous), then
    returns whatever was found as a list of Endpoint. Needs ROS 2;
    only called from main().
    """
    import time

    import rclpy
    from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                           QoSReliabilityPolicy)

    rclpy.init()
    node = rclpy.create_node("check_qos")
    try:
        deadline = time.monotonic() + timeout_sec
        while True:
            infos = {topic: node.get_publishers_info_by_topic(topic)
                     for topic in contract}
            if all(infos.values()) or time.monotonic() >= deadline:
                break
            time.sleep(0.2)
        endpoints = []
        for topic, topic_infos in infos.items():
            for info in topic_infos:
                qos = info.qos_profile
                node_name = info.node_namespace.rstrip("/") + "/" \
                    + info.node_name
                endpoints.append(Endpoint(
                    topic, node_name,
                    _qos_name(qos.reliability, QoSReliabilityPolicy),
                    _qos_name(qos.durability, QoSDurabilityPolicy),
                    _qos_name(qos.history, QoSHistoryPolicy),
                    qos.depth))
        return endpoints
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "--live":
        if len(argv) > 2:
            print("usage: check_qos.py --live [snapshot.json]",
                  file=sys.stderr)
            return 2
        try:
            endpoints = collect_live()
        except ImportError as exc:
            print(f"error: --live needs a ROS 2 environment: {exc}",
                  file=sys.stderr)
            return 2
        if len(argv) == 2:
            dump_endpoints(argv[1], endpoints)
            print(f"wrote {argv[1]}: {len(endpoints)} publishers")
        return _report(check_qos(endpoints), endpoints)
    if len(argv) != 1:
        print("usage: check_qos.py <endpoints.json> | --live "
              "[snapshot.json]", file=sys.stderr)
        return 2
    try:
        endpoints = load_endpoints(argv[0])
    except (OSError, ValueError, TypeError, KeyError) as exc:
        print(f"error: cannot read endpoints: {exc}", file=sys.stderr)
        return 2
    return _report(check_qos(endpoints), endpoints)


if __name__ == "__main__":
    sys.exit(main())
