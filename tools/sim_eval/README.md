# sim_eval

Tools that judge simulation runs against the acceptance criteria. The
judgement logic is pure Python (stdlib only, no ROS), so it can be
unit-tested anywhere; tools take recorded samples as input.

## check_tf.py — AC-B-5

Checks that the `odom` -> `base_link` TF is published with the same stamp
as the corresponding `/odom` message, exactly once per distinct stamp:

1. at least one TF sample for `odom` -> `base_link` exists;
2. no stamp is published twice;
3. the TF stamps are exactly the distinct `/odom` stamps (same values,
   same order, with repeats in the `/odom` sequence removed).

For check 3, repeats in the `/odom` sequence are expected while the node
clock goes backwards: `/odom` keeps being published with the held stamp,
but the TF is sent only once per stamp, so a repeated `/odom` stamp has
no second TF counterpart.

### Run

```
python3 -m tools.sim_eval.check_tf samples.json
```

The input JSON holds the recorded samples:

```json
{
  "tf":   [["odom", "base_link", 1700000000, 120000000],
           ["odom", "base_link", 1700000000, 220000000]],
  "odom": [[1700000000, 120000000],
           [1700000000, 220000000]]
}
```

Each `tf` row is `[frame_id, child_frame_id, sec, nanosec]` and each
`odom` row is the `[sec, nanosec]` stamp of one `/odom` message. The tool
prints PASS/FAIL lines with the reason and exits 0 (PASS), 1 (FAIL), or
2 (usage or input error).

### Test

```
python3 -m unittest discover -s tools/sim_eval -t . -v
```

## record_tf.py — recording the samples for check_tf

`check_tf` judges recorded samples; `record_tf.py` records them. It
subscribes to `/tf` and `/odom` on a live ROS graph, keeps every sample
in receipt order (all transforms, not only `odom` -> `base_link`), and
writes the JSON file `check_tf` reads when it is stopped with Ctrl-C.

### Run

In a ROS 2 environment, with the robot (or the simulation) running:

```
python3 -m tools.sim_eval.record_tf samples.json
# drive the robot, then stop with Ctrl-C
python3 -m tools.sim_eval.check_tf samples.json
```

`record_tf.py` needs ROS 2 (rclpy and the message packages) for its
subscribing node. The JSON conversion is ROS-free and unit-tested.

### Startup order: record first, then start the driver

Start `record_tf.py` **before** the node under test (for example
`base_driver` via `sim.launch.py`) starts publishing. Check 3 requires
the recorded TF stamps to be exactly the distinct `/odom` stamps. If
recording starts after the driver is already running, the driver can
publish a TF before the recorder's `/tf` subscription is matched, so
that stamp is missing from the TF recording while its `/odom` message
is recorded -- `check_tf` then reports a stamp-count mismatch even
though the driver behaved correctly. This boundary race showed up in
an integration run as a failure by exactly one stamp at the very
start of the recording; starting the recorder first made the same run
pass in full.

## record_odom.py — recording poses for eval_odom (Issue #133)

Records `/odom` poses for the future `eval_odom` tool (Issue #68),
which will compare them against the ground truth in `truth.csv`.
Run in a ROS 2 environment with the simulation using `use_sim_time`:

```
python3 -m tools.sim_eval.record_odom odom.csv
# drive the robot, then stop with Ctrl-C to write the CSV
```

The CSV has a `sec,nanosec,x,y,yaw` header and one row per received
message in receipt order:

- `sec` and `nanosec` are the two integer fields of the message header
  stamp. They preserve the exact time for alignment with `truth.csv`'s
  `t_virt`.
- `x` and `y` are the odometry position in metres.
- `yaw` is the quaternion-derived heading in radians in `(-pi, pi]`.
  Any unwrapping belongs to `eval_odom`.

`/sim/reset` leaves `/clock` stamps advancing on the same timeline.
The CSV reflects the `/odom` pose reset from Issue #120, so a recording
spanning a reset retains both the time reference and the pose change.

## verify_nav2.py — Nav2 autonomous driving (Issue #115)

Drives the Unity simulator through a sequence of `NavigateToPose`
goals and judges every trial against the verification criteria fixed
for Sim Nav2 MN3 before any run was made:

- goals G1 (1.2, 1.2, yaw 0), G2 (-1.2, 1.0, yaw pi/2) and
  G3 (-1.0, -1.2, yaw pi) in map coordinates (room centre origin),
  sent in order, 3 rounds (9 trials) by default;
- one trial succeeds when the Nav2 result is SUCCEEDED within 120 s
  and the final pose is within 0.15 m and 0.20 rad of the goal;
- the run passes with at least 8 successes and no wall contact in
  any trial; a contact is a `/scan` minimum below 0.05 m during the
  trial.

Per trial the tool records the action result, duration, path length,
final pose error, `/scan` minimum and TF lookup failures, and writes
a results JSON plus a plain-text summary (also printed). Like
`record_tf.py`, only `main()` needs ROS 2; the judgement core is
ROS-free and unit-tested.

### Run

In the ROS 2 container, with DDPlayer, `ddr_bringup sim.launch.py`
and `ddr_navigation nav2_sim.launch.py` running:

```
python3 -m tools.sim_eval.verify_nav2 nav2_result.json
```

The tool first waits for the Nav2 lifecycle nodes to be active and
for AMCL to settle, then sends the goals in order. Useful options:

- `--goals G1 --repeats 1 --min-successes 1`: a single-goal smoke
  run (not the formal verification);
- `--reset`: reset the simulator before every trial through the
  common `/sim/reset` procedure and re-anchor AMCL with an
  `/initialpose` at the origin. This needs a DDPlayer build whose
  DiffDrive scene includes the reset target (robots-unity-sim
  Issue #88); the 2026-11-18 build does not have it.

Exit code is 0 on overall PASS, 1 on overall FAIL, 2 on a usage or
environment error.

## check_qos.py — AC-Q-1

Checks that the publishers of the simulation topics actually offer
the QoS the publication contract requires: `/scan`, `/clock` and
`/odom` must all be RELIABLE / VOLATILE (`/scan` and `/clock` were
confirmed against the live stack in the M2 integration run; `/odom`
follows from base_driver's `QoSProfile(depth=10)`). Every publisher
of a contracted topic is judged; topics outside the contract are
ignored. History and depth are recorded but not judged: graph
queries do not report them reliably in this setup (history UNKNOWN
and depth 0 even for the native `/odom` publisher, whose code sets
depth 10), so they cannot be confirmed mechanically.

### Run

Judge a recorded snapshot:

```
python3 -m tools.sim_eval.check_qos endpoints.json
```

The input JSON holds one row per publisher:

```json
{"endpoints": [{"topic": "/scan", "node": "/endpoint",
                "reliability": "RELIABLE", "durability": "VOLATILE",
                "history": "UNKNOWN", "depth": null}]}
```

Or query the running graph directly (needs ROS 2), optionally
saving the snapshot for the record:

```
python3 -m tools.sim_eval.check_qos --live endpoints.json
```

The tool prints PASS/FAIL lines with the reason and exits 0 (PASS),
1 (FAIL), or 2 (usage or input error). Like the other tools, the
judgement itself is ROS-free; only the `--live` collection imports
rclpy.

## Scope

On the judgement side, `check_tf` (AC-B-5), `verify_nav2`
(Issue #115) and `check_qos` (AC-Q-1) are implemented. `eval_odom`
from #68 is not part of this tool set yet. Reading a bag is also out
of scope: record the samples with `record_tf.py` first, then judge
them here.
