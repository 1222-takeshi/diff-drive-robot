"""Record a sim run into a rosbag2 (MCAP) bag, alongside the CSVs.

Issue #296 (stage-3 design 6, the LSim sim-side advance): the
run's records stay CSV-first -- the files the record_* tools
write live are the evaluation inputs of record -- and this tool
adds the rosbag2 recording the recording spec (robots-unity-sim
docs/sim2real/recording_spec.md) assumes, so a recorded run can
later be converted back into evaluation inputs (see
bag_to_eval_input.py) or replayed.

The recorded topics are the spec's section 4.1 common topics and
section 4.3 two-wheel topics, plus two run-specific additions:

- /sim/truth: the ground truth of record for sim runs (design
  6); the spec carries it as an optional topic of section 4.3.
- /rtabmap/info: the mapping evaluation's RTAB-Map input,
  recorded live by record_rtabmap_info.py today; the bag carries
  it so the conversion can regenerate the same evaluation
  inputs.

The recording side keeps the spec v1 agreement: /clock is
recorded like everything else; only the replay side treats the
recorded /clock specially (it is not republished there).

This tool is a thin wrapper around `ros2 bag record`: it builds
the command (a pure function, unit-tested anywhere) and forwards
the stop signal, because run_mapping.sh stops the recorders with
SIGINT and the bag must be finalized, not truncated. Only main()
needs a ROS 2 environment (the `ros2` CLI).

CLI (in a ROS 2 environment):
    python3 -m tools.sim_eval.record_bag <output-dir>

Stop with Ctrl-C (SIGINT); the bag is finalized on shutdown.
"""

from __future__ import annotations

import signal
import subprocess
import sys

# Recording spec section 4.1 (common) and section 4.3 (the
# two-wheel vehicle), plus /sim/truth and /rtabmap/info as
# described in the module docstring.
RECORD_TOPICS = (
    "/tf",
    "/tf_static",
    "/eval/event",
    "/clock",
    "/cmd_vel",
    "/odom",
    "/imu",
    "/scan",
    "/joint_states",
    "/sim/truth",
    "/rtabmap/info",
)

STORAGE_ID = "mcap"


def build_record_command(output_dir, topics=RECORD_TOPICS):
    """The `ros2 bag record` command line for one run's bag."""
    return ["ros2", "bag", "record",
            "--storage", STORAGE_ID,
            "--output", str(output_dir),
            *topics]


def run_recorder(command, popen=subprocess.Popen):
    """Run the recorder process; finalize the bag on SIGINT.

    Returns the recorder's exit code, or 0 when it was stopped by
    SIGINT (Ctrl-C, or the run scripts' kill -INT): that is the
    normal stop path. The signal is forwarded to the recorder so
    it closes the MCAP file cleanly instead of being cut off.
    """
    proc = popen(command)
    try:
        return proc.wait()
    except KeyboardInterrupt:
        proc.send_signal(signal.SIGINT)
        proc.wait()
        return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("usage: record_bag.py <output-dir>", file=sys.stderr)
        return 2
    command = build_record_command(argv[0])
    print("recording bag:", " ".join(command), flush=True)
    try:
        return run_recorder(command)
    except OSError as exc:
        print(f"error: cannot start ros2 bag record: {exc}",
              file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
