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

## Scope

Only `check_tf` (AC-B-5) is implemented. `eval_odom` and the QoS check
from #68 are not part of this tool set yet. Subscribing to a live ROS
graph (tf2) or reading a bag to obtain the samples is also out of scope:
record the samples first, then judge them here.
