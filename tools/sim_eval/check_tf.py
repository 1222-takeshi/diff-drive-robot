"""Check the odom -> base_link TF stream against the /odom stamps (AC-B-5).

AC-B-5 requires the TF from the `odom` frame to the `base_link` frame to
carry the same stamp as the corresponding /odom message, exactly once per
distinct stamp. When the node clock goes backwards, /odom keeps being
published with the last stamp while the TF is not re-sent for a stamp it
already carried, so the recorded /odom stamps may repeat a stamp that has
no second TF counterpart. This module judges that on recorded samples and
does not depend on ROS, so the logic can be unit-tested anywhere:

- a TF sample is a (frame_id, child_frame_id, stamp) triple, where a stamp
  is a (sec, nanosec) pair as in builtin_interfaces/Time;
- the /odom input is the sequence of stamps of the received /odom messages.

Subscribing to a live ROS graph (tf2) or reading a bag to obtain the
samples is out of scope for this tool; feed recorded samples through the
CLI instead.

CLI:
    python3 -m tools.sim_eval.check_tf samples.json

The JSON file holds {"tf": [[frame_id, child_frame_id, sec, nanosec], ...],
"odom": [[sec, nanosec], ...]}. PASS/FAIL lines are printed and the exit
code is 0 on PASS, 1 on FAIL, 2 on a usage or input error.
"""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field

PARENT_FRAME = "odom"
CHILD_FRAME = "base_link"


@dataclass(frozen=True)
class Stamp:
    sec: int
    nanosec: int

    @classmethod
    def from_pair(cls, pair):
        sec, nanosec = pair
        return cls(int(sec), int(nanosec))


@dataclass(frozen=True)
class TfSample:
    frame_id: str
    child_frame_id: str
    stamp: Stamp

    @classmethod
    def from_row(cls, row):
        frame_id, child_frame_id, sec, nanosec = row
        return cls(str(frame_id), str(child_frame_id),
                   Stamp(int(sec), int(nanosec)))


@dataclass
class CheckResult:
    ok: bool
    reasons: list = field(default_factory=list)


def check_tf(tf_samples, odom_stamps,
             parent_frame=PARENT_FRAME, child_frame=CHILD_FRAME):
    """Judge AC-B-5 for `parent_frame -> child_frame` against /odom stamps.

    Checks:
    1. at least one TF sample for the frame pair exists;
    2. no stamp is published twice for the frame pair;
    3. the TF stamps are exactly the distinct /odom stamps (same values,
       same order, with repeats in the /odom sequence removed: /odom may
       repeat a held stamp while the TF is sent only once per stamp).
    """
    reasons = []
    relevant = [s for s in tf_samples
                if s.frame_id == parent_frame
                and s.child_frame_id == child_frame]
    if not relevant:
        reasons.append(
            f"no TF samples for {parent_frame} -> {child_frame}")
        return CheckResult(ok=False, reasons=reasons)

    tf_stamps = [s.stamp for s in relevant]
    seen = set()
    duplicates = []
    for stamp in tf_stamps:
        if stamp in seen and stamp not in duplicates:
            duplicates.append(stamp)
        seen.add(stamp)
    if duplicates:
        reasons.append(
            "duplicate TF stamps: "
            + ", ".join(_format_stamp(s) for s in duplicates))

    odom_list = _distinct_stamps(odom_stamps)
    if tf_stamps != odom_list:
        reasons.append(_stamp_mismatch(tf_stamps, odom_list))
    return CheckResult(ok=not reasons, reasons=reasons)


def _distinct_stamps(stamps):
    """The stamp sequence with repeats removed, keeping the first order."""
    seen = set()
    distinct = []
    for stamp in stamps:
        if stamp not in seen:
            seen.add(stamp)
            distinct.append(stamp)
    return distinct


def _format_stamp(stamp):
    return f"{stamp.sec}.{stamp.nanosec:09d}"


def _stamp_mismatch(tf_stamps, odom_stamps):
    if len(tf_stamps) != len(odom_stamps):
        return (f"TF stamp count {len(tf_stamps)} != "
                f"distinct /odom stamp count {len(odom_stamps)}")
    for index, (tf_stamp, odom_stamp) in enumerate(
            zip(tf_stamps, odom_stamps)):
        if tf_stamp != odom_stamp:
            return (f"stamp mismatch at index {index}: TF "
                    f"{_format_stamp(tf_stamp)} != /odom "
                    f"{_format_stamp(odom_stamp)}")
    return "stamp mismatch"  # pragma: no cover - unreachable


def load_samples(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    tf_samples = [TfSample.from_row(row) for row in data.get("tf", [])]
    odom_stamps = [Stamp.from_pair(pair) for pair in data.get("odom", [])]
    return tf_samples, odom_stamps


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: check_tf.py <samples.json>", file=sys.stderr)
        return 2
    try:
        tf_samples, odom_stamps = load_samples(argv[0])
    except (OSError, ValueError, TypeError, KeyError) as exc:
        print(f"error: cannot read samples: {exc}", file=sys.stderr)
        return 2
    result = check_tf(tf_samples, odom_stamps)
    if result.ok:
        print(f"PASS: {PARENT_FRAME} -> {CHILD_FRAME} TF matches /odom "
              f"stamps ({len(odom_stamps)} samples)")
        return 0
    for reason in result.reasons:
        print(f"FAIL: {reason}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
