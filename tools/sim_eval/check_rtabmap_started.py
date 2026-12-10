"""Check that RTAB-Map processed at least one synchronized input.

The mapping script already waits through its fixed startup sleeps
before driving.  In Issue #337 r2, RTAB-Map received no synchronized
odom/camera input during that whole window (and for the rest of the
mapping phase), so it never published map -> odom; driving anyway
only produced an unusable mapping record and a late arrival-phase
TF failure.  This tool reads the node's own launch log: a
``rtabmap (<n>): Rate=`` line is emitted only after a synchronized
input has been processed.  It does not extend any wait and does not
judge mapping quality.

CLI:
    python3 -m tools.sim_eval.check_rtabmap_started <rtabmap_launch.log>

Exit code 0 when a processed-input line is present, 1 when it is
absent, and 2 when the log cannot be read.
"""

from __future__ import annotations

import re
import sys

PROCESSED_RE = re.compile(r"rtabmap \(\d+\): Rate=")


def rtabmap_started(log_text):
    """True when the log shows at least one processed input."""
    return PROCESSED_RE.search(log_text) is not None


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: check_rtabmap_started.py <rtabmap_launch.log>",
              file=sys.stderr)
        return 2
    try:
        with open(argv[0], encoding="utf-8", errors="ignore") as f:
            log_text = f.read()
    except OSError as exc:
        print(f"error: cannot read {argv[0]}: {exc}", file=sys.stderr)
        return 2
    if rtabmap_started(log_text):
        print("rtabmap has processed synchronized input")
        return 0
    print("rtabmap has processed no synchronized input", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
