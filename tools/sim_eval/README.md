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

`record_tf.py` is the only tool here that needs ROS 2 (rclpy and the
message packages), and only for its subscribing node: the conversion
from messages to the JSON payload is ROS-free and unit-tested like the
rest.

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

## Scope

Only `check_tf` (AC-B-5) is implemented on the judgement side.
`eval_odom` and the QoS check from #68 are not part of this tool set
yet. Reading a bag is also out of scope: record the samples with
`record_tf.py` first, then judge them here.
