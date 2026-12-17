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

## eval_odom.py — odometry vs ground truth (Issue #68)

Aggregates the error of a recorded `/odom` series against ground
truth on the same virtual timeline:

```
python3 -m tools.sim_eval.eval_odom --odom odom.csv --truth truth.csv [--out result.json]
```

- `--truth` accepts a `record_truth.py` CSV or a mock_pico run log
  `truth.csv` (the Issue #56 format; the time base is `t_virt`).
  Every `/odom` sample is paired with the nearest truth sample
  within `--match-tolerance` seconds (default 0.05). The wrapped
  yaw from `record_odom.py` is unwrapped here.
- The comparison is relative: the mean odom-minus-truth offset over
  the stationary anchor window after a reset (the first matched
  sample plus `--anchor-duration` seconds by default; move it with
  `--anchor-start`) is removed before the errors are computed.
- Intervals where the real-time factor deviates can be invalidated
  with `--exclude START:END` (repeatable), or derived from a
  mock_pico `truth.csv` with `--rtf-tolerance` (per-1 s-bucket RTF
  from `t_mono`/`t_virt`). The `record_truth.py` format has no
  wall-clock column, so `--rtf-tolerance` with it is an error.
- The report gives the sample counts and the position / yaw error
  max, RMS, mean and final values. Thresholds are CLI parameters
  with no defaults (`--max-pos-error`, `--rms-pos-error`,
  `--final-pos-error`, and the yaw counterparts); a check line is
  printed only for the thresholds given, and with none the tool
  reports `OVERALL: NOT JUDGED`. Exit code is 0 (all given checks
  passed, or aggregation only), 1 (a given check failed), or 2
  (usage or input error).
- The mock odometry criteria AC-B-2..4 are not judged with these
  thresholds. Use `eval_mock_odom.py` below.

## eval_mock_odom.py — mock odometry AC-B-2..4 (Issue #358)

**Mock-only calculation check. Not to be reused for Unity S01-S04,
mapping/arrival, or real-robot criteria.**

Judges mock_pico runs against requirements v1.3.24 §1 and §3.6 (outside
this repository).

```sh
python3 -m tools.sim_eval.eval_mock_odom --condition ac-b-2-quantize-off \
  --driver-params driver_effective.yaml \
  --mock-params mock_effective.yaml \
  run1 run2 run3 --out result.json
```

Each run directory holds `odom.csv` (`record_odom.py`) plus the
mock_pico `--log-dir` files `truth.csv`, `proto.csv` and `events.csv`.
Record **at least 1 s at rest at both ends**: start both recordings,
wait 1 s or more, drive, stop, and wait 1 s or more after the robot has
stopped before ending them. Keep the driver connected until they end (a
watchdog event, even while idle, invalidates the trial). `--out` must not
be one of the input files.

Pass the **effective** parameters of the runs: if a CLI option or launch
argument overrode a value, pass a file that contains the overridden
value. These files are the only record of the parameters used. Only
`key: value` lines are parsed.

- The driver file must contain `odom_source: encoder`; the node default
  is `command`, so a missing key is an input error too.
- The driver file must contain the condition's `yaw_source`: `encoder`
  for AC-B-2, AC-B-4 and `ac-b-3-encoder-*`, `imu` for `ac-b-3-imu`,
  `gyro` for `ac-b-3-gyro`. `params_sim.yaml` has `yaw_source: imu`, so
  for the encoder conditions run the driver with a copy that says
  `encoder`, and pass that copy.
- The mock file must contain `quantize`. It must agree with a
  `-quantize-on` / `-quantize-off` condition; for imu/gyro either value
  is accepted and recorded.
- Firmware-derived constants (requirements §1) are fixed:
  `firmware_encoder_slits` 24, `target_rpm_max_fw` 50,
  `ramp_rpm_per_step` 5, `ctrl_period` 0.1.

| `--condition` | VEL | Passes when (per valid trial) |
|---|---|---|
| `ac-b-2-quantize-off` | L = R | \|d_odom − (d_true − δ_tail)\| ≤ 0.2% d_true |
| `ac-b-2-quantize-on` | L = R | same, ≤ 2πr/P + 0.2% d_true |
| `ac-b-3-encoder-quantize-off` | L = −R | \|Δ_odom − Δ_exp\| ≤ 0.2% \|Δ_true\| |
| `ac-b-3-encoder-quantize-on` | L = −R | same, ≤ 2·2πr/(P·b) + 0.2% \|Δ_true\| |
| `ac-b-3-imu` | L = −R | \|Δ_odom − Δ_true\| ≤ 1° |
| `ac-b-3-gyro` | L = −R | \|Δ_odom − Δ_true\| ≤ 2° |
| `ac-b-4-quantize-off` | L = R | d_odom/d_true within ±0.2% of 24/20·(1 − δ_tail/d_true) |

- d is the distance between the start and end positions, Δ the change of
  the unwrapped yaw (truth `yaw_unwrapped` is used as recorded). Δ_exp = Δ_true − sign(Δ_true)·δθ_tail. r, P, b are
  driver parameters. Lateral deviation is not judged.
- Endpoints are the first and last samples, without time matching. Both
  ends need at least 2 identical poses spanning at least 0.5 s (odom
  stamps, truth `t_virt`), and the truth ramps must be 0 at both ends.
  Driver stamps keep advancing at rest (FR-B-12), so a recording with
  1 s of rest passes; a republished pose between `ENC` updates or a
  cropped recording does not.
- The truth must move. An odometry that stays constant over the whole
  recording (0.5 s or more) is a **valid** trial and fails on its
  measured value.
- Tail, from the last non-zero VEL: R_ss = |VEL|·target_rpm_max_fw/255,
  R_last = R_ss − step·(⌈R_ss/step⌉ − 1), δ_tail =
  2π·r_true/60·R_last·F/P_true·ctrl_period,
  δθ_tail = (δ_tail,L + δ_tail,R)/b_true.
- The received `VEL` lines must form one constant motion segment: zeros,
  then one repeated identical non-zero `VEL`, then zeros. The tail and
  ENC count formulas assume that single command.
- The stop is the first received `VEL 0 0` after the last non-zero VEL.
  `ENC` lines after it in `proto.csv` **file order** count as after-stop
  (timestamps are not compared): the mock logs a command when it applies
  it, so an ENC from a cycle that reflected the stop is logged later.
  This matches requirements v1.3.23, where ENC in the same step as the
  stop counts as after-stop.
- An `ENC` row is logged once the line is sent. If a blocked TCP send
  ever moves an `ENC` row across the stop row, the count no longer
  matches, the trial is INVALID and it is rerun (conservative, by
  design).
- A trial is INVALID, and stays in the report with its reasons, on: a
  watchdog event; different non-zero `VEL` values; a non-zero `VEL` after
  the stop; an after-stop ENC count other than ⌈R_ss/step⌉ − 1;
  truth `rampL`/`rampR` last non-zero value differing from R_last by more
  than 0.01 rpm; missing stationary endpoints; no stop command; the wrong
  VEL shape; or zero true motion.
- Verdict: `FAIL` if any valid trial is out of limits; otherwise `PASS`
  with at least 3 valid trials, else `INCOMPLETE`. Exit code is 0 (PASS),
  1 (FAIL or INCOMPLETE) or 2 (usage or input error).
- Input errors: driver `odom_source` is not `encoder` or is missing;
  `yaw_source` is missing or does not match the condition; a firmware
  constant has another value; F or the control period differs between
  driver and mock; radius or separation differs; P ≠ P_true (AC-B-4 instead needs
  P_true = 24 and P = 20); mock `quantize` is missing or contradicts the
  condition; `--out` is an input file;
  `truth.csv` is not the mock format or `t_virt` goes backwards; the
  same run directory is given twice.
- **Not checkable from the logs**, confirm separately: that the driver
  build integrates with a fixed dt (FR-B-4).

Test: `python3 -m unittest tools.sim_eval.test_eval_mock_odom -v`

## drive_scenario.py — S01–S04 odometry trials (Issue #298)

Drives one straight, forward/reverse, turn-return, or forward/turn
scenario using `/odom` feedback and `/cmd_vel`. A drive segment
measures signed displacement projected onto its starting heading and
corrects yaw toward that heading. A turn segment rotates in place and
measures signed rotation using unwrapped yaw.

```
python3 -m tools.sim_eval.drive_scenario [--scenario S01] [--direction ccw] \
    [--turn-mode return] [--speed 0.15] scenario_record.json
```

Run in a ROS 2 environment with the sim stack running. The defaults are
shown above. Direction is `ccw` or `cw`. Use `--turn-mode return` or
`--turn-mode same` for S03 only. The linear speed setting must be
greater than 0 and at most 0.20 m/s. The controller uses a minimum
magnitude of 0.03 m/s until a drive segment reaches its target.

The JSON records `scenario`, `direction`, `speed`, and, for S03,
`turn_mode`. The `run_start` and `run_end` fields are in simulation
seconds. Each completed entry in `segments` has a zero-based `index`,
a `segment` such as `["drive", 1.0]`, and an `end` in simulation
seconds. A timeout or interruption after the run starts preserves
the completed entries. Exit codes are 0 for completion, 1 for a
startup or segment timeout or interruption, and 2 for invalid CLI
arguments or missing ROS dependencies.

See [Real scenario correspondence](../../docs/real-scenario-correspondence.md)
for the per-trial recording and odometry aggregation procedure.

## run_odom_batch.py — S01–S04 batch and aggregation (Issue #298)

Runs the manual steps above (`record_odom`, `record_truth`,
`drive_scenario`, `eval_odom`) for every scenario × trial, one
directory per trial (`s01-t01`, ...), and passes the evaluated trial
directories to `aggregate_suite` so one command ends in the
aggregation table (`<out-root>/batch_tables.json` and Markdown on
stdout). No threshold is given to `eval_odom`: every trial stays
`unjudged`. The scenario ID is written to `scenario.txt`, which the
result summary converter reads as the scenario name; a manual trial
directory without `scenario.txt` is named by the `scenario` field of its
`scenario_record.json` (a manifest, result file or `scenario.txt` wins).
A trial whose drive did not complete is listed in the output, not
aggregated. `<out-root>/batch_results.json` lists every planned trial
with its status (`not_run` for trials never started), so the planned
count survives next to the aggregated one. A trial that raises (for
example a recorder that does not stop within 30 s) is `aborted` with the
error and stops the batch; trials evaluated before it are still
aggregated. An out-root that already holds `batch_results.json` or
`batch_tables.json` is refused.
The `/sim/reset` procedure is not wrapped: pass it as `--reset-cmd`.
`--rest-sec` is wall-clock seconds, waited before and after the drive;
the procedure asks for at least 1 s of simulation time at rest.
Exit codes: 0 every trial evaluated, 1 a trial did not complete,
2 invalid arguments, an existing trial directory or batch output.

```
python3 -m tools.sim_eval.run_odom_batch --out-root RUNS \
    [--scenarios S01 S02 S03 S04] [--trials 10] [--direction ccw] \
    [--turn-mode return] [--speed 0.15] [--rest-sec 2] \
    [--reset-cmd "<reset procedure>"] [--dry-run]
```

Test: `python3 -m unittest tools.sim_eval.test_run_odom_batch -v`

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

## Mapping verification set — Sim Cam mapping (Issue #145)

Five tools run the pre-registered mapping verification
(`docs/roadmap.md`, results in `docs/sim-cam-mapping-verification.md`):
drive the registered route, record everything, and judge offline.

- `drive_mapping.py <phases.json>` — drives the mapping route
  (360° spin, two laps of the ±1.2 m square with a spin between them,
  return to origin and align to yaw 0) from `/odom` feedback and
  writes the phase boundaries (run/lap starts, segment ends) as JSON.
- `record_truth.py <output.csv>` — records the simulator ground truth
  `/sim/truth` (robots-unity-sim truth publisher) in the
  `record_odom.py` CSV shape.
- `record_map_pose.py <output.csv>` — samples the TF poses
  `map -> base_link` (graph-optimized pose) and `map -> odom`
  (correction) at 10 Hz.
- `record_rtabmap_info.py <output-base>` — records `/rtabmap/info`
  (node ids, loop closure ids) to `<output-base>.csv` and the
  per-update statistics maps to `<output-base>_stats.json`.
- `eval_mapping.py --truth T --odom O --map-pose M --info I --grid G
  --phases P [--out result.json]` — the ROS-free judgement: loop
  closures in lap 2, misclosures (an accepted pair whose two
  nodes' ground-truth poses differ by more than 0.5 m or 0.6 rad,
  the truth-comparison definition fixed in
  docs/sim-cam-loop-verification.md), final pose error, wall
  reproduction per wall from the saved synthetic grid, and the
  RTAB-Map processing-time summary. Exits 0 (PASS), 1 (FAIL) or 2
  (input error), like the other tools.

`run_mapping.sh` ties one full run together inside the sim container
(launches, recorders, drive, cleanup); the DDPlayer must already be
running. It refuses to start if sim processes from an earlier run are
still alive, because a second `base_driver` would fight the first
over the virtual Pico connection. With `KEEP_STACK=1` the final
cleanup is skipped and the stack stays running, so the arrival phase
below can continue in the same session.

Both run scripts record each foreground phase's exit code in
`phase_results.json` in the run directory, via
`record_phase_result.py` (one record per phase: phase, tool, command
line, exit code, result file). The exit code is auxiliary
information for the result summary format (the 1-P1a alignment,
Issue #249); the authoritative state of a phase stays its result
JSON, and recording never changes a script's own exit behaviour.
Runs from before this record existed simply have no
`phase_results.json`.

Both run scripts also (re)write `run_manifest.json` in the run
directory, via `write_run_manifest.py` (Issue #250): the run's
identity metadata in one file -- run id (the run directory name),
scenario, the phases in order, the diff-drive-robot commit under
test, the player's build conditions, the execution environment,
wall-clock start/finish, and the `phase_results` records embedded
verbatim as the index of phase outputs. `scenario.txt` stays
written alongside during the migration period, and `phases.json`
is not replaced (the drive phase's entry references it as
`detail_file`; it holds simulation-time segment marks, a different
kind of information). Fields the container the scripts run in
cannot see stay null rather than guessed: the player's commit,
Unity version and build time, and the execution host's name. The
operator can supply them when starting a run (`PLAYER_COMMIT`,
`PLAYER_UNITY_VERSION`, `PLAYER_BUILT_AT`, `DDR_RUN_HOST`, or the
matching `--player-*` / `--host` options); the player's scenario
defaults to the run's scenario, which the registered flow requires
to match. Manifest writing is best effort and never changes a
script's exit behaviour. Runs from before this manifest existed
simply have no `run_manifest.json`.

A run that is a retry of an earlier run (Issue #266) carries one
more manifest item, `retry` (`of_run_id`, `root_run_id`,
`reason`, `attempt`): the lineage of the retry chain. It is
supplied by the runner through the environment (`DDR_RETRY_*`)
from the retry directive, or with the `--retry-*` options, and
a manifest refresh preserves it. Original runs have no `retry`
key.

## Arrival verification — Sim Cam arrival (Issue #146)

`verify_arrival.py` runs the pre-registered arrival trials
(`docs/roadmap.md` item 3, procedure in
`docs/sim-cam-arrival-verification.md`) against the lightweight
go-to-goal controller, in the same session as the mapping phase
above (the synthetic grid node cannot reload a saved grid, so the
stack must still be running):

- goals G1 (1.2, 1.2, yaw 0), G2 (-1.2, 1.0, yaw pi/2) and
  G3 (-1.0, -1.2, yaw pi) are sent in order to `/go_to_goal/goal`,
  3 rounds (9 trials) by default;
- one trial succeeds when the controller reports `done` within
  120 s and the final pose, judged against the ground truth
  `/sim/truth`, is within 0.15 m and 0.20 rad of the goal;
- the run passes with at least 8 successes and no wall contact in
  any trial; a contact is an ultrasonic minimum (the three
  `/sonar/*` Range topics) below 0.05 m during the trial — the
  contact input swapped from the `/scan` minimum `verify_nav2.py`
  used, at the same registered 0.05 m threshold.

Per trial the tool records the controller status, duration, path
length along the ground truth, final pose error, ultrasonic
minimum and contact events, and writes a results JSON plus a
plain-text summary; the full truth series of every trial goes to a
CSV sidecar (`<output>_truth.csv`, `record_truth.py` columns with
a leading trial index). The name-only `status_history` is kept,
and `status_transitions` adds each transition's sim time. Because
`/go_to_goal/status` is unstamped, that time is the latest
`/sim/truth` header stamp received before the status callback
(`null` when none had been received), not the controller's exact
internal transition time and never a wall-clock substitute. The
record does not enter the judgement. The judgement core is
ROS-free and unit-tested, like the other tools.

`run_arrival.sh` runs this phase inside the sim container: it
checks the mapping stack is alive exactly once each, starts
`go_to_goal_sim.launch.py`, runs the trials into the mapping run
directory (`RUN_DIR`, default `/tmp/i145-run`), and cleans up only
the go-to-goal node it started.

### Run

In the ROS 2 container, after the mapping phase
(`KEEP_STACK=1 bash tools/sim_eval/run_mapping.sh`):

```
bash tools/sim_eval/run_arrival.sh
```

Or, with the stack and `go_to_goal_sim.launch.py` already running:

```
python3 -m tools.sim_eval.verify_arrival arrival_result.json
```

Useful options: `--goals G1 --repeats 1 --min-successes 1` for a
single-goal smoke run (not the formal verification). Exit code is
0 on overall PASS, 1 on overall FAIL, 2 on a usage or environment
error.

### Test

```
python3 -m unittest discover -s tools/sim_eval -t . -v
```

## replay_odom_yaw.py — odometry yaw lag, offline A/B

Replays a recorded `truth.csv` through `EncoderOdometry`
(`yaw_source='imu'`) without ROS: the firmware line stream is
synthesized per control cycle (ENC = period-average rpm, IMU = yaw and
gz at the cycle end) and fed ENC first, the order the Pico and the
virtual Pico send the lines. It compares the raw IMU sample
(`extrapolate_sec=0`, the pairing before `ImuState.yaw_at`: each cycle
is paired with the previous cycle's yaw, so theta lags by
omega * period while turning) against the sample advanced by gz over
its age, and reports the turning yaw RMS / mean error, the implied
lag, and the position RMS for both.

```
python3 -m tools.sim_eval.replay_odom_yaw <run_dir>
```

## convert_result_summary.py — run results to the summary format (Issue #251)

Converts the result files a run directory already holds
(`arrival_result.json`, the eval_mapping `--out` file such as
`eval_result.json` / `mapping_result.json`, the eval_odom `--out`
file such as `odom_result.json`) into the common result summary
format version 1 (`format: result-summary`; the format's master
document is robots-unity-sim `docs/sim2real/result_summary_format.md`,
confirmed 2026-12-06). The judgement tools are not changed: the
converter is the read side that maps each result onto the common
status vocabulary (`pass` / `fail` / `invalid` / `unjudged` /
`error`, with verify_arrival's invalid taking precedence — case A)
and marks which same-kind file is canonical for cross-run
aggregation (manifest `phase_results`, then the fixed name, then
the name established by past runs). A phase with no result file
produces no entry. The design and the decisions behind the mapping
are in `docs/psim-lsim-1p1a-design.md`.

```
python3 -m tools.sim_eval.convert_result_summary <run_dir> [--out result_summary.json] [--stdout]
```

With a single run directory and no `--out`, the summary is written
to `<run_dir>/result_summary.json`. Several run directories can be
combined into one summary with `--out` or `--stdout`.

## snapshot_grid.py — the saved grid into the run directory (Issue #258)

`run_mapping.sh` calls this module after the drive phase to copy
the synthetic grid node's saved map files (`synthetic_grid.pgm`
and `synthetic_grid.yaml`) from the node's output directory
(default `/tmp/synthetic_grid`) into the run directory, next to the
sonar placement snapshot. eval_mapping judges a run against the
saved PGM; with the copy in place, the evaluation's inputs are
complete inside the run directory instead of depending on the
output directory, which the next run overwrites. Only files that
exist are copied, and the snapshot is best effort like the other
run-record processing: a missing file is not an error, and a copy
failure is reported with exit code 2 so the run script can warn
without failing the run. Passing the copied PGM to eval_mapping's
`--grid` works exactly as passing the original.

```
python3 -m tools.sim_eval.snapshot_grid <run_dir> [--grid-dir /tmp/synthetic_grid] [--map-name synthetic_grid]
```

## deploy_target.py — the target revision into the container (Issue #262)

Stage-2 process (b) (docs/psim-lsim-stage2-design.md): deploys the
revision named by the execution directive's `target.commit` into
the shared container rus-ros-jazzy, as one sequence the stage-2
runner (Issue #264) can call. It resolves the commit in the host
checkout (a commit that does not exist fails before the container is
touched), confirms the container is running (it is never created,
started, restarted or stopped), exports the commit's tree and swaps
it in as the container-side repository copy /tmp/i145, replaces
/ddr_ws/src with the deployed ros2_ws/src, and builds /ddr_ws with
colcon. When the workspace is missing (the container was recreated),
it prepares it again first: /ddr_ws is created and the missing ROS
packages are reinstalled with apt (ros-jazzy-navigation2,
ros-jazzy-nav2-bringup, ros-jazzy-rtabmap-slam,
ros-jazzy-slam-toolbox); if they are still missing afterwards, the
deploy stops there. Only /tmp/i145 and /ddr_ws are touched.

The deployment is recorded as JSON on stdout, optionally in a
--record file, and in the container at /tmp/deploy_record.json
(requested and resolved commit, container, time, per-step outcome),
so the deployed revision can be checked against the run manifest's
`target.commit`. Every failure is an infrastructure-side failure
(design 6): no session is started, and the tool exits 2 with a
record whose `failure_class` is "infrastructure". `--dry-run`
resolves the commit and prints the plan without touching the
container. Exercising the deploy against the real container is left
to the next measured run; the unit tests cover the command sequence
and the failure branches with a fake runner.

```
python3 -m tools.sim_eval.deploy_target <commit> [--container rus-ros-jazzy] [--repo <checkout>] [--record deploy.json] [--dry-run]

## player_control.py — DDPlayer build and launch (Issue #261)

The component the stage-2 session runner uses for the player phase
(docs/psim-lsim-stage2-design.md, design 4). The player's scenario
is fixed at build time by `DD_SCENARIO`, so plain / obstacles /
house / dynamic / dynamic_probe / dynamic_crossing_probe are
separate builds, and the build always runs the scene generation (`DiffDriveProjectSetup.BuildScene`) before the player
build (`BuildMacPlayer`), which does not regenerate an existing
scene. A build is skipped when the previous build record shows the
same robots-unity-sim commit and scenario and the app still exists;
`--force` overrides. Each build writes its conditions (commit,
scenario, Unity version, built_at) to `unity/Builds/
ddplayer-build.json` in the robots-unity-sim clone (the Builds
directory is git-ignored there); the `info` subcommand prints them
in the shape `write_run_manifest.py` takes for the manifest's
`player.*` fields. `launch` builds if needed, (re)launches the
player, and waits for the connection to settle: a fixed wait
(default 20 s) during which the player process must stay alive,
checked once a second. `stop` terminates the launched player (pid
file next to the build record).

Successful build records also include overall `timing` and ordered
`steps` for `BuildScene` and `BuildMacPlayer`. Each step records
`name`, `status`, `exit_code`, and `timing`. The timing object
contains `clock: "wall"`, timezone-aware ISO 8601 `started_at` and
`finished_at` timestamps, and monotonic elapsed `duration_sec`.
Build timestamps remain UTC, as `built_at` was before. Older build
records remain valid.

```
python3 -m tools.sim_eval.player_control [--repo ~/workspace/robots-unity-sim] build --scenario plain [--force]
python3 -m tools.sim_eval.player_control [--repo ~/workspace/robots-unity-sim] launch --scenario plain [--settle-sec 20]
python3 -m tools.sim_eval.player_control stop
python3 -m tools.sim_eval.player_control info
```

## sim_occupancy.py — the container occupancy record (Issue #263)

The shared container `rus-ros-jazzy` runs only one sim session at a
time, across tracks. Exclusion starts with a light "declare and
check" mechanism (stage-2 design 5 in
`docs/psim-lsim-stage2-design.md`): whoever starts a session -- the
batch runner (Issue #264), or an operator about to run the run
scripts by hand -- declares the occupancy first and releases it
after cleanup and archiving. The record is a single file on the Mac
host:

```
~/workspace/ddr-wt/sim-occupancy.json
```

The host is where the runner and the player run and where the
container's Docker runs, so both tracks check the same file as a
Mac-side step. Container-side scripts never read it; the runner
checks occupancy before starting anything inside the container, and
manual runs check it before starting, as an operating rule.

### The format (version 1)

This section and design 5 are the canonical description of the
format. The file is one JSON object:

```json
{
  "format_version": 1,
  "holder": "diff-drive-robot runner",
  "scenario": "plain",
  "run_id": "i145-run-20261206",
  "started_at": "2026-12-06T13:00:00+09:00",
  "expected_end_at": "2026-12-06T13:40:00+09:00",
  "state": "occupied",
  "released_at": null,
  "note": null,
  "history": []
}
```

| Field | Meaning |
|---|---|
| `format_version` | Format version (integer). This document fixes 1 |
| `holder` | Who occupies (track and executing body, e.g. `diff-drive-robot runner`) |
| `scenario` | The scenario the session runs |
| `run_id` | The run being executed (null before it is known) |
| `started_at` | Occupancy start, ISO 8601 with timezone |
| `expected_end_at` | Expected end, same form |
| `state` | `occupied` / `released` |
| `released_at` | Release time (null while occupied) |
| `note` | Operator remark recorded with a release (null normally) |
| `history` | Past records, oldest first (see below) |

`holder` through `state` are the skeleton agreed with the sim-base
side (their F-1) and are the common part of the format;
`released_at`, `note` and `history` are additions on this side.
Changes to the format follow the same change-notification operation
as the execution instruction format (design, undecided item (i)):
the change is made in the design/format documents first, then the
other side is notified so its F-1 record can follow. A file whose
`format_version` is unknown, or that does not parse, is an error --
never read as "free".

Released records are kept, not deleted: `release` flips `state` to
`released` and stamps `released_at`, and the next `acquire` moves
that released record into `history` before writing its own, so the
file doubles as the recent occupancy log.

### Operations

```
python3 -m tools.sim_eval.sim_occupancy [--file PATH] acquire \
    --holder "diff-drive-robot runner" --scenario plain \
    [--run-id <run_id>] (--expected-end <ISO 8601> | --expected-minutes <n>)
python3 -m tools.sim_eval.sim_occupancy [--file PATH] status
python3 -m tools.sim_eval.sim_occupancy [--file PATH] update \
    (--expected-end <ISO 8601> | --expected-minutes <n>)
python3 -m tools.sim_eval.sim_occupancy [--file PATH] release \
    [--run-id <run_id>] [--note <remark>]
```

- `acquire` fails (exit 1, current record printed) while an
  occupancy is in force, so a new session never starts over an
  existing one.
- `status` prints the record plus the derived `occupied` and
  `stale` flags as JSON.
- `update` moves `expected_end_at`; the holder is expected to run
  it as soon as an overrun is foreseen.
- `release` with `--run-id` refuses to release another run's
  occupancy. `--note` records why a release outside the normal flow
  was made.

An occupancy past its `expected_end_at` is a stale candidate, not a
free slot: `status` reports `stale: true`, but `acquire` still
refuses -- the session may still be running, so nothing takes over
automatically. A new session starts over a stale occupancy only
after checking with the holder; the release that follows the check
records the confirmation in `note`. How long an occupancy may last
is a measurement criterion, not a constant of this tool: no limit
value lives here (fixed by pre-registration before use, with the
sim-base side's F-4).

Exit codes: 0 on success, 1 when the current occupancy state
refuses the operation, 2 on usage or file errors.

### preflight_check.py — read-only check before a real run

```
python3 -m tools.sim_eval.preflight_check --planned-minutes N \
    --registered-minutes N [--file PATH] [--container NAME] [--json]
python3 -m tools.sim_eval.preflight_check --run-id RUN_ID   # during a run
```

Reports seven conditions one by one (occupancy free, no Unity /
DDPlayer / Runner.Worker on the host, no `CHECK_PATTERN` process in
the container, other track informed, default occupancy file and
matching minutes, own run_id still holding, manual batch acquired /
released). It only reads; it takes, releases and updates no
occupancy and kills nothing. Conditions 4 and 7 are manual, so the
exit code is never 0: 1 failed, 2 usage, 3 a check could not run
(an unreadable or absent record, `ps` or docker failing, is never
read as free), 4 machine checks passed, manual ones open. Process
matching is by substring and deliberately broad: read the listed
lines.

## Dynamic scenario verification (Issues #295, #329, #331, #333, #361)

- `scenarios/dynamic.yaml` defines the verification scenario for dynamic
  actors and events, and `scenarios/dynamic_probe.yaml` the probe for
  the features no run has exercised yet (a triggered once actor, a
  hidden loop actor, a door panel, a repeating time event;
  `docs/psim-lsim-dynamic-scenarios-plan.md` section 2), and
  `scenarios/dynamic_crossing_probe.yaml` the probe for an actor
  crossing the arrival path (Issue #333, the unscored preliminary
  observation for the plan's candidate B): the actor starts
  hidden, an `ego_within` event on the arrival diagonal shows
  it, and its declared segment crosses that diagonal. The
  trigger circle meets no declared mapping segment. None
  of them has registered evaluation criteria. Keep the room and
  the dynamic definitions in sync with `DiffDriveScenario.cs` in
  robots-unity-sim; the mapping routes and the arrival probe are
  driven from this side only. `dynamic` declares no arrival, so
  its directive selects
  `phases: [player, deploy, mapping, cleanup, archive]`;
  `dynamic_probe` declares unscored `arrival_probe` goals on the
  mapping square and `dynamic_crossing_probe` one diagonal goal,
  so `arrival` can be added before `cleanup` for either (without
  `mapping_eval`, which has no criteria to gate on).
- `scenario_def.py` validates scenario YAML and detects dynamic features.
  `run_session.py` uses it to refuse invalid declarations and features
  the player does not support. Its `--is-dynamic` CLI exits 0 when a
  scenario declares dynamic features and 1 when it declares none,
  and `--arrival-mode` prints `scored` for a registered `arrival`
  block, `probe` for an unscored `arrival_probe` block and `none`
  for neither (declaring both is a validation error).
- `record_dynamic.py <scenario.yaml> <out_dir>` records actor truth to
  `actor_<name>.csv` and fired events to `events.jsonl` on shutdown.
  `run_mapping.sh` starts this recorder when the scenario YAML declares
  dynamic features, not by scenario name; obstacles and house
  declare none and plain has no YAML, so no dynamic recording
  is started for them, while dynamic_clear's actor is recorded.
  `run_arrival.sh` reads the same declaration (Issue #331): when it
  has dynamic features the recorder also runs for the arrival
  phase, into `$RUN/arrival_dynamic/` with its own copy of
  `scenario.yaml` and log, so the mapping recording is not
  overwritten. A registered `arrival` still runs
  `verify_arrival.py`, an `arrival_probe` runs the observation
  driver below, and a declaration with neither is refused with
  exit code 2.
- `drive_arrival_probe.py <scenario.yaml> <output.json>` sends the
  declared `arrival_probe.goals` in order to `/go_to_goal/goal`
  and records the controller states, the sim times and the
  `/sim/truth` poses (`arrival_probe_result.json` plus
  `arrival_probe_truth.csv`). Observation only: no contact check,
  pose tolerance or success line, the controller's own `timeout`
  stays a recorded state, `controller_status_transitions` carries
  the same transition sim times and source as `verify_arrival.py`,
  and the JSON carries no verdict shape,
  so the result summary converter does not pick it up. An
  environment that is not ready, a goal that is never accepted or
  a missing terminal state is recorded and exits 2.
- `summarize_dynamic.py <run_dir>` writes `dynamic_result.json` from a
  run's recordings: event firing times, per-actor samples, ranges,
  intervals and waypoint approaches, the smallest truth
  centre-to-centre distance between the ego and each actor (the
  ego position linearly interpolated to each actor sample time
  inside the ego truth's range; recorded centres only, with no
  contact, footprint or threshold reading), and the saved grid's
  occupied cells near each actor's recorded path, in each
  doorway rect and in each object's footprint. Observation only -- no verdict, and a
  missing optional recording is named in `missing_files`, so an
  `arrival_dynamic/` directory can be summarized on its own (the
  grid and sonar records stay in the run directory and are named
  as missing there). `--ego-truth <path>` names the ego recording
  explicitly instead of `<run_dir>/truth.csv` and also reads the
  arrival drivers' `trial,sec,nanosec,x,y,yaw` shape, so an
  arrival recording is summarized with
  `summarize_dynamic.py <run>/arrival_dynamic --ego-truth
  <run>/arrival_probe_truth.csv`; a named file that is not there
  is an input error, not a missing optional recording.

- `scenarios/dynamic_clear.yaml` is the registered dynamic
  scenario (Issue #361, candidate A of the plan; the Unity mirror
  is robots-unity-sim Issue #732): the plain room, no objects,
  doorways or events, and one 0.20 x 0.20 m actor A1 pingponging
  at 0.15 m/s between (-0.50, 1.75) and (0.50, 1.75) from the
  start, with the plain / dynamic mapping square (2 laps) and the
  registered G1/G2/G3 arrival goals three times, no constraint
  goal. Its swept rectangle x [-0.60, 0.60], y [1.65, 1.85]
  clears the mapping square's north edge by 0.45 m and the
  closest declared arrival segment, G1 -> G2, by 0.498 m; that is
  declared geometry only, not a guarantee about a driven
  trajectory or placement error. The criteria are the existing
  ones, unchanged: `eval_mapping.py --scenario dynamic_clear`
  judges the four outer walls (the only targets, as there are no
  objects) at 80% each, and `verify_arrival.py` judges 8 of 9
  trials within 120 s, 0.15 m / 0.20 rad and no contact.
  `eval_dynamic_clear.py <run_dir>` adds only the dynamic validity
  conditions and writes the run record to
  `<run_dir>/dynamic_clear_result.json`: in each phase's own
  window (mapping `phases.json` run_start to run_end; arrival the
  earliest trial timing start to the latest end, a trial without
  a usable timing being invalid) the actor recording must have
  samples at most 0.5 s from both window edges, no sample interval
  over 0.5 s, every sample within 0.02 m of the declared segment,
  both waypoints approached within 0.05 m, and a path length of
  0.8 to 1.2 times speed * (last - first); the actor's name,
  segment and speed are read from the run's `scenario.yaml`.
  Samples outside a window count for nothing. A missing required
  file, a failed condition or an arrival `overall.invalid` of 1
  or more is `invalid` (exit 2, no pass/fail counted); a valid run
  is `pass` (0) only when both existing judgements pass, else
  `fail` (1). The record nests the mapping and arrival summaries
  and carries no top-level `overall_pass`, `targets` or
  `wall_reproduction`. This run stays outside result_summary and
  the suite aggregation, whose format, converter and aggregation
  are unchanged, so its directive selects
  `phases: [player, deploy, mapping, arrival, cleanup]` --
  without `mapping_eval`, whose gate would skip the arrival phase
  on a mapping fail and leave the run without the arrival half of
  its record, and without `archive`, which would generate a
  `result_summary.json`. Afterwards `eval_mapping.py` is run on
  the run's own records with `--scenario dynamic_clear --out
  <run>/mapping_result.json` (the same offline judgement the
  phase would have run), and then `eval_dynamic_clear.py`.

- `footprint_observation.py <run_dir> --vehicle-geometry
  sim-default` writes the separate `footprint_observation.json`:
  at each actor truth sample, the declared actor box is compared
  in the map plane with the default simulator colliders (chassis
  box plus wheel and caster spheres), with ego x/y linearly and
  yaw shortest-arc interpolated. The chassis and caster are
  provisional for the real robot, wheel diameter/separation are
  measured defaults, and wheel spheres are simulator modelling.
  The observer refuses a supplied `params/profile.yaml` or a manifest
  sweep value that differs from either wheel geometry default. It checks
  the run directory and its immediate parent, which covers
  `<run>/arrival_dynamic`. Truth samples and actor sizes must be finite.
  Overlap, touching and gaps up to 1e-12 m report zero separation.
  Observations are sampled and planar and provide no continuous check,
  physical-contact claim, criterion or verdict. Use `--out` for a separate
  output path. The observer rejects `dynamic_result.json`,
  `result_summary.json`, their aliases and multiply hard-linked targets.

- `encounter_observation.py <run_dir>` writes the separate
  `encounter_observation.json` for candidate B preparation. It
  keeps declared anchors (actors, event triggers and actions,
  arrival-probe goals) apart from observations (event firings,
  actor truth motion, sampled centre distances, trials and
  controller state history, transition observed times when
  recorded, and the footprint observation), and adds offsets
  from each event firing to those recorded times. It has no
  proximity threshold, encounter boolean, validity, denominator
  or verdict: those definitions, the session count and the
  treatment of footprint separation remain undecided. Transition
  times are not exact internal times or a stop cause, and the
  footprint section is not continuous checking or physical
  contact. Missing files, empty trials and old records without
  transition times stay distinct. Protected result names are
  refused as outputs.

## run_session.py — the batch session runner (Issue #264)

The stage-2 session runner (designs 2, 3 and 6 in
`docs/psim-lsim-stage2-design.md`): it takes one execution
directive (one YAML file per session, `format_version` 1 or 2)
and runs the registered flow from outside the run scripts, whose
internals it does not change:

```
validate → acquire occupancy → player → deploy → mapping
→ mapping_eval → arrival → cleanup → archive → release
```

The steps are the stage-2 components: `player_control.py` builds
and launches the player, `deploy_target.py` deploys the
directive's `target.commit` into the container, the run scripts
execute inside the container over docker exec with `RUN_DIR`,
`SCENARIO` and `KEEP_STACK=1`, and `sim_occupancy.py` holds the
exclusion. The directive's `player.*` / `target.commit` values are
passed to the run scripts through the environment, so the
`run_manifest.json` the scripts write carries the directive's
values. The directive's `player.commit` must resolve to the player
repo's current HEAD (the player is built from the checkout; the
runner does not move it). A directive without `run_id` gets one by
the existing naming practice (`i<issue>-run-<YYYYMMDD>` when the
memo names an issue, else `<scenario>-run-<YYYYMMDD>`, with a
numeric suffix on collision with the archive root).

The `mapping_eval` phase is connected (Issue #265): the CLI
passes a hook that runs `eval_mapping.py` inside the container
on the run's own records (the synthetic grid PGM included,
snapshotted into the run directory by `run_mapping.sh`), with
`--out` at the fixed name `mapping_result.json`. The gate reads
the verdict from that result JSON (`overall_pass` is
authoritative, not the exit code); a fail — or a judgement that
cannot be established — closes the gate and arrival is skipped.
The phase exit code is recorded in `phase_results.json` and the
manifest refreshed, mirroring the run scripts. The judgement
stays an offline one: re-running `eval_mapping.py` against the
same records afterwards gives the same verdict.
The `archive` phase is connected: the command-line runner
archives through `archive_run.py` (next section), and the
archive record (the destination and the summary's entry count)
is carried as the phase's detail in the session report.

Failures follow design 6: a player or deploy failure is an
infrastructure-side failure (the session is not started, nothing
is recorded as a run, the report carries
`failure_class: "infrastructure"`); the mapping / arrival exit
codes are recorded in the report but never reinterpreted — the
result JSONs stay authoritative. Cleanup (the run scripts' own
kill patterns plus a preflight-style check, stopping a player this
runner launched, releasing the occupancy) always runs once the
occupancy is acquired, and a cleanup failure is reported
separately from the run's outcome. The session report is printed
as JSON (and optionally written with `--report`).

Each phase entry uses the same wall-clock `timing` object, including
failed phases. Skipped and unconnected phases have null timestamps and
duration. `cleanup.timing` covers container cleanup and player stop
and ends before archive and occupancy release. The player phase's
`build` contains the current build's `timing` and attempted
`steps`, including any failed step. It retains build timings if launch
or settle fails. A skipped build has null timing values and an empty
step list. These fields are additive to the session report and leave
the version 1 result summary contract intact. Session phase and
cleanup timestamps use the host local timezone and whole-second
precision, matching the report-level timestamps; `duration_sec`
keeps the monotonic elapsed value.

This recording is available for future runs. No new full-suite
measurement was taken, so the historical estimates remain near the
lower end of the expected range until more runs are recorded.

Exit codes: 0 the selected phases completed; 1 refused (the
container is occupied); 2 the directive is invalid; 3
infrastructure failure (player / deploy, or cleanup); 4 aborted
(a run phase returned non-zero and the sequence stopped).
Exercising the runner against the real player and container is
Issue #268; the unit tests cover the sequencing, validation and
failure branches with fake components.

```
python3 -m tools.sim_eval.run_session <directive.yaml> \
    [--container rus-ros-jazzy] [--target-repo <checkout>] \
    [--player-repo ~/workspace/robots-unity-sim] \
    [--occupancy-file ~/workspace/ddr-wt/sim-occupancy.json] \
    [--expected-minutes 60] [--report session-report.json]
```

An example directive (format_version 1):

```yaml
format_version: 1
run_id: i145-run-20261206
scenario: plain
target:
  commit: main
player:
  commit: main
  scenario: plain
memo: "mapping #145 and arrival #146"
```

`format_version` 2 adds one optional item, `retry` (the lineage
of a retry session, Issue #266): `of_run_id`, `root_run_id`,
`reason` (`error` or `invalid`) and `attempt`. The runner
records the block in its report and passes it to the run
scripts' manifest writing through the environment
(`DDR_RETRY_*`), so the new run's `run_manifest.json` carries
the lineage. A `retry` block in a format_version 1 directive is
refused rather than silently dropped.

`format_version` 2 also adds the supply fields (Issue #293):
`player.profile` (a host path to an individual profile YAML,
handed to the player as its `-profile` argument) and `params`
(a mapping of parameter-file kind — `base_driver`, `rtabmap`,
`synthetic_grid`, `go_to_goal` — to a host path). Before the
mapping phase the runner copies the supplied files into the
container's run directory (`/tmp/<run_id>/params/`, archived
with the run's records) and passes their container paths to
the run scripts through the environment (`DDR_PARAMS_*`); the
scripts forward them to the launches' `params_file` arguments,
and `sim.launch.py` takes its `params_file` default from
`DDR_PARAMS_BASE_DRIVER`. The deployed target tree is never
rewritten, unsupplied kinds keep the registered defaults, and
a supply failure is an infrastructure failure rather than a
silent run on the defaults. Like `retry`, the fields in a
format_version 1 directive are refused rather than dropped.
When the suite runner runs the session as one grid point of a
sweep, it also passes a `sweep` argument (`{id, point,
parameters}`), recorded in the report and supplied to the
manifest writing through the environment (`DDR_SWEEP_*`), so
the run's `run_manifest.json` carries a `sweep` block with the
point's parameter values.

## run_suite.py — the suite runner (Issue #290)

The stage-3 suite runner (design 1 in
`docs/psim-lsim-stage3-design.md`): it takes one suite directive
(a YAML file, `format_version` 1) declaring a list of sessions
and runs them in order through `run_session.py`, staying outside
the sessions. Each element is a session directive assembled by
merging, in increasing precedence, the suite's `defaults`, the
element's referenced `directive` file (read relative to the
suite file), and the element's own keys; `target` and `player`
merge key by key, every other key is replaced as a whole. An
element that does not state a `format_version` is read as
format_version 1. All
elements are validated with the session runner's own validation
before anything runs, and two elements resolving to the same
`run_id` are refused. Occupancy stays per session — the suite
never holds the container across elements.

Each run's `run_manifest.json` carries the suite membership as a
`suite` block (`{id, index}`, index zero-based), supplied through
the session runner's environment (`DDR_SUITE_*`); the result
summary format is unchanged. A failed element does not stop the
suite, except under the abort conditions fixed in the design:
an element refused because the container is occupied, or two
consecutive elements ending in an infrastructure failure. Unrun
elements are recorded as `not_run` in the suite report (printed
as JSON, optionally written with `--report`). With
`--max-retries <the F-4 registered limit>`, each element's
finished run is classified by `retry_policy.py` and re-run while
the decision allows, keeping the same suite membership; without
it, no element is retried (the runner holds no limit of its
own). The suite aggregation table is
aggregate_suite.py (Issue #291, next section).

A suite directive may carry a `sweep` block (stage-3 design 2,
Issue #293): the suite then runs a parameter sweep. The block's
`parameters` maps sweep parameter names to their value lists
(the grid is the Cartesian product, in declaration order) and
its `combinations` lists explicit assignments appended after
the product points; `id` defaults to the suite id. Every
element is run once per grid point: the runner derives variant
files from the base files at the element's own commits (never
rewriting the target's contents), writes them under
`<archive-root>/<suite_id>-supply/`, and hands them to the
session through the supply fields (so the concrete elements
are format_version 2 and their `run_id` gains the point's
identifier — `g1`, `g2`, ... — as a suffix). A sweep element
must state its `run_id` explicitly, and a retry element cannot
be swept. Each point's `run_manifest.json` carries the `sweep`
block; the grid's values are yardsticks fixed per execution by
a pre-registration, and the runner holds no values of its own.

```yaml
format_version: 1
suite_id: i293-suite-20261210
memo: "wheel diameter sweep, #293"
sweep:
  id: i293-sweep-20261210
  parameters:
    profile.vehicle.wheel_diameter_m: [0.067183, 0.063824]
sessions:
  - scenario: plain
    run_id: i293-sweep-20261210
    target: {commit: main}
    player: {commit: main, scenario: plain}
```

Exit codes: 0 every element's final session completed with exit
code 0; 1 aborted (an element was refused); 2 the suite
directive is invalid; 3 aborted (two consecutive infrastructure
failures); 4 the suite ran its course but at least one element's
final session returned non-zero; 5 (only with `--aggregate`)
the suite exited 0 but the aggregation failed.

```
python3 -m tools.sim_eval.run_suite <suite.yaml> \
    [--max-retries <registered limit>] \
    [--container rus-ros-jazzy] [--target-repo <checkout>] \
    [--player-repo ~/workspace/robots-unity-sim] \
    [--expected-minutes 60] [--report suite-report.json]
```

`--aggregate` (opt-in, needs `--report`) runs `aggregate_suite` on
the written report in the same command: the tables JSON goes next
to the report (`<report stem>-tables.json`) and the Markdown
tables are printed. The suite's exit code is kept; if the
aggregation fails (for example a final run is not under the
archive root) the error goes to stderr and the exit code is 5
only when the suite itself exited 0. An invalid suite is not
aggregated.

An example suite directive:

```yaml
format_version: 1
suite_id: i290-suite-20261210
memo: "all registered scenarios, #290"
defaults:
  target: {commit: main}
  player: {commit: main}
sessions:
  - scenario: plain
    player: {scenario: plain}
    run_id: i290-suite-20261210-p1
  - directive: directives/house.yaml
    target: {commit: <another commit>}
```

## aggregate_suite.py — the suite aggregation and comparison tables (Issue #291)

The aggregation layer of stage-3 design 1: it gathers the
`result_summary.json` files (result summary format version 1)
of a suite's runs into two tables owned by the 2-wheel side.
The aggregation table is a run × evaluation-kind matrix of
statuses plus the counts (runs counted, passes, ...) taken
over the canonical entries only, following the canonical-file
rules of the format's section 7: non-canonical entries stay
visible but are never counted, and a run/kind whose canonical
file cannot be determined is counted nowhere. The
version-comparison table groups the counted entries of one
scenario and kind by the subject version (`subject.git_sha`,
the session's target.commit) and puts the status and the main
metrics side by side. Neither table judges anything: statuses
and metrics are copies of the tools' recorded results, and
the comparison never says which version is better. Cross-track
aggregation stays with the base side (S0 agreement).

Inputs mix run directories (a directory without
`result_summary.json` is converted in memory with
`convert_result_summary.py`, writing nothing), summary files,
and suite reports (`run_suite.py --report`): a suite report
contributes each element's final run from the archive root.
The canonical flag is the converter's; an older summary entry
without the flag has its canonical file re-derived from the
run's manifest and the group's source files with the same
rules. The tables are printed as JSON (or written with
`--out`), and `--markdown` renders them as Markdown tables.

```
python3 -m tools.sim_eval.aggregate_suite \
    [<run_dir or result_summary.json> ...] \
    [--suite-report <suite-report.json>] \
    [--archive-root ~/workspace/ddr-wt] \
    [--out tables.json] [--markdown]
```

## sweep_params.py — sweep parameter names and variants (Issue #293)

The parameter layer of the sweep (stage-3 design 2): it parses
sweep parameter names (`<kind>.<key>` — `profile.<dotted path>`
for the individual profile's values under the `/**` node's
`ros__parameters`, and `base_driver` / `rtabmap` /
`synthetic_grid` / `go_to_goal` for the flat `ros__parameters`
keys of the sim parameter files), expands a suite directive's
`sweep` block into grid points (the Cartesian product of the
`parameters` lists, then the explicit `combinations`), and
derives variant files: a full copy of a base file with a point's
values applied. The base files are read at the session's own
commits with `git show` (the profile from the player repo, the
parameter files from the target repo), and a name whose key
does not exist in the base is refused, so a typo cannot
silently sweep nothing. The inventory of what can be swept is
`docs/psim-lsim-sweep-parameter-inventory.md` (Issue #292);
this module holds no parameter values of its own.

## retry_policy.py — retries of error and invalid runs (Issue #266)

Design 6's retry policy: a run whose outcome is an environment
error (`error`) or an invalid measurement (`invalid`) may be
executed again, up to a limit; a `fail` is never retried.
`classify_run` derives the run's state from its records only --
the per-evaluation states come from the result JSONs through
the converter's mapping (never from exit codes), and a
judgement phase whose recorded result file is missing makes
the run an `error`. The scenario-A constraint check C1 is
distinguished from a normal timeout: C1's blocked-until-timeout
outcome is its expected result (a `constraint` trial with
`constraint_established`), unscored and never an error signal;
a scored trial's timeout is part of a `fail`.

A retry is a new session under a new RUN_DIR
(`<root run_id>-retry<attempt>`); the original records are
never overwritten, and the lineage lands in the new run's
manifest `retry` block via the version 2 directive
`retry_policy.py` builds from the original directive. For a
registered verification, the registered document's handling
takes precedence; the tool runs only on an operator's explicit
invocation.

The retry limit is a yardstick fixed by the base side's F-4
pre-registration, and the tool holds no number of its own: as
of this implementation the F-4 registration document does not
exist yet, so `--max-retries` is a required parameter to be
given the registered value once the registration is in place.
Exit codes: 0 allowed (and, for a real run, the retry session
completed); 1 not retried (not eligible, limit reached, or the
new run_id is taken); 2 input errors; a failed retry session
propagates the runner's exit code.

```
python3 -m tools.sim_eval.retry_policy <run_dir> --max-retries <registered limit> \
    [--directive <original directive.yaml>] [--dry-run] [runner options]
```

Without `--directive`, only the decision is reported.

## archive_run.py — archiving a run and its summary (Issue #267)

Split item I of the stage-2 design (design 1, step (f)): after a
session, the run's records are copied from the container's
`/tmp/<run_id>` to the archive on the Mac host
(`~/workspace/ddr-wt/<run_id>`) and `convert_result_summary.py`
is run over the archived copy, so the archive holds the records
and their `result_summary.json` side by side. Recording the run
in an Issue and writing the result document stay manual — they
are the steps where a person reads and judges.

The archive is all-or-nothing and never overwrites: when the
destination already exists the run counts as already archived
and the call fails without touching anything; the copy and the
summary generation happen in a staging directory
(`.<run_id>.archive-partial`) next to the destination, which is
renamed into place only when both have succeeded, and a failure
removes the staging directory so the archive can simply be
retried. The summary is generated on the staging copy, but its
entries' `run.path` records the final destination, not the
staging path that the rename removes. An archive failure is not a run failure: the runner
records it as the archive phase's own outcome, separate from the
session's verdict. The container is only read (docker cp out of
it); nothing in it is modified. The tool is also usable on its
own, to archive a run the runner did not produce (e.g. a manual
run) the same way. Exit codes: 0 archived; 2 on an archive
failure.
The archive validates `run_id` using the same identifier rules
as session directives before building any path or removing
staging, and treats an invalid ID as an archive failure (exit 2).

```
python3 -m tools.sim_eval.archive_run <run_id> \
    [--container rus-ros-jazzy] \
    [--archive-root ~/workspace/ddr-wt] [--docker-bin docker] \
    [--container-run-dir /tmp/<run_id>]
```

## record_bag.py — rosbag2 (MCAP) recording of a sim run (Issue #296)

Stage-3 design 6 (the LSim sim-side advance): alongside the CSV
recording, a sim run can be recorded into a rosbag2 bag. The
recording follows the recording spec (robots-unity-sim
`docs/sim2real/recording_spec.md`): the section 4.1 common topics
and the section 4.3 two-wheel topics, stored as MCAP, plus
`/sim/truth` (the sim ground truth of record) and `/rtabmap/info`
(the mapping evaluation's input, so the bag can regenerate the
evaluation inputs). The recording side keeps the spec v1
agreement — `/clock` is recorded; only the replay side does not
republish it. The CSV files stay the evaluation inputs of record;
the bag is the same run in the form the spec assumes, for
conversion (below) and for future stack re-runs.

The recording is opt-in and covers the mapping phase (the CSV
recorders' span). For a runner session, set `DDR_RECORD_BAG=1`
in the runner's environment — `run_session.py` passes it through
to `run_mapping.sh` as `RECORD_BAG=1`, and the directive format
is unchanged:

```
DDR_RECORD_BAG=1 python3 -m tools.sim_eval.run_session <directive.yaml>
```

For a manual `run_mapping.sh` run, set `RECORD_BAG=1` in the
container instead. Either way the bag lands in `$RUN/bag`
(the MCAP file plus `metadata.yaml`), is archived with the rest
of the run's records, and the run's flow — recording, judgement,
summary — is exactly the CSV one. On its own, in a ROS 2
environment:

```
python3 -m tools.sim_eval.record_bag <output-dir>
# stop with Ctrl-C; the bag is finalized on shutdown
```

`record_bag.py` is a thin wrapper around `ros2 bag record`: the
command construction is ROS-free and unit-tested; only running
it needs the `ros2` CLI.

## bag_to_eval_input.py — a recorded bag back into evaluation inputs (Issue #296)

The other half of #296: the conversion that lets a bag-recorded
run enter the same evaluation flow as a live-recorded one. It
reads the MCAP bag and regenerates the recorder outputs —
`odom.csv`, `truth.csv`, `info.csv` + `info_stats.json`,
`tf_samples.json`, `map_pose.csv` — by feeding the bag's
messages through the same recorder classes that produce them
live, so the formats are identical by construction. Files that
are not recordings (`phases.json`, the synthetic grid snapshot)
stay the run's own.

```
# in the ROS 2 container, against a copy of the run's records
python3 -m tools.sim_eval.bag_to_eval_input <run-dir>/bag <derived-dir>
# then judge the derived inputs exactly like a live recording
python3 -m tools.sim_eval.eval_mapping \
    --truth <derived-dir>/truth.csv --odom <derived-dir>/odom.csv \
    --map-pose <derived-dir>/map_pose.csv --info <derived-dir>/info \
    --grid <run-dir>/synthetic_grid.pgm --phases <run-dir>/phases.json \
    --out <derived-dir>/mapping_result.json
```

`map_pose.csv` is the one regenerated file that is not a plain
transcription: live, `record_map_pose.py` samples the TF buffer
at 10 Hz on the simulation clock, so the converter tracks the
latest `/tf` and `/tf_static` transforms and samples on the
recorded `/clock` at the same interval, composing
`map -> base_link` through `map -> odom` and `odom -> base_link`
when no direct transform is published. The conversion core is
ROS-free and unit-tested; only the bag reader needs rosbag2_py
(the ROS 2 container).
## reconstruct_grid.py — the synthetic grid, rebuilt offline (Issue #297)

Rebuilds a run's synthetic grid offline from the run's own records
— the offline counterpart of `synthetic_grid_node`, tooling the
one-off reconstruction of the Issue #198 diagnosis. The composition
is not reimplemented: the tool reuses `grid_core.SyntheticGrid` and
the node's placement functions (`sensor_pose`,
`project_sonar_range`) from `ros2_ws/src/ddr_navigation`, so the
offline grid is built by the same code as the live one. The inputs
are the sonar placement record (`sonar_stamps.csv`) and one pose
series per `--pose-source`: `odom` (odometry composed with the
recorded map -> odom correction — the live-equivalent source,
because the node placed readings with the online TF, which is that
composition; the default), `map` (the graph-optimized pose series
of `map_pose.csv`, a post-hoc series the live composition did not
use) and `truth` (`truth.csv`). `--until STAMP` restricts the
rebuild to the readings up to a stamp (the mapping phase's
`run_end`, for a like-for-like rebuild: the sonar record continues
into the arrival phase while the saved grid is the mapping-end
snapshot). The cloud layer of the live grid cannot be rebuilt from
the log unit (its points are not recorded); `--cloud-points` feeds
a points CSV (`x,y,z` header) when one is available. Outputs are
`synthetic_grid.pgm` / `.yaml` in the eval_mapping grid format and
`reconstruction.json` with the run's inputs and counts, including
the agreement and occupied-cell IoU against the run's saved grid
when one is present.

### Run

```
python3 -m tools.sim_eval.reconstruct_grid <run_dir> --out-dir <dir> \
    [--pose-source odom|map|truth] [--params <params.yaml>] \
    [--hit-weight W] [--boundary-tolerance M] [--until SECONDS] \
    [--cloud-points <points.csv>] [--live-grid <grid.pgm>]
```

### Test

```
python3 -m unittest tools.sim_eval.test_reconstruct_grid -v
```

## reevaluate_run.py — the standard mapping re-evaluation (Issue #297)

The standard re-evaluation driver for a recorded run: it rebuilds
the run's synthetic grid with `reconstruct_grid.py` (restricted to
the mapping phase's `run_end`), re-judges the rebuilt grid with
`eval_mapping.py` under the run's registered criteria, and records
the outcome as a new run record in the output directory — a
`run_manifest.json` with a `reevaluation` provenance block (source
run, tool, placement pose source, parameter overrides) and a
result summary in the common format version 1 — plus a
`reeval_result.json` with the step exit codes and the overall
verdict. The source run directory is never modified and its
recorded verdict is not rewritten: a re-evaluation is a new record
of its own. This is the mapping member of the standard
re-evaluation set (the odometry member is `replay_odom_yaw.py`,
the database member is the `rtabmap-reprocess` flow); the log-unit
definition and the full procedure are in
`docs/sim-eval-reevaluation.md`.

### Run

```
python3 -m tools.sim_eval.reevaluate_run <run_dir> --out-dir <dir> \
    [--pose-source odom|map|truth] [--params <params.yaml>] \
    [--hit-weight W] [--boundary-tolerance M] [--max-range M] \
    [--cloud-points <points.csv>] [--scenario NAME]
```

### Test

```
python3 -m unittest tools.sim_eval.test_reevaluate_run -v
```

## record_inventory.py — observation-only record inventory (Issue #352)

Builds a factual JSON inventory of existing simulator and ROS record directories
without judging them: file and directory presence, `actor_*.csv` and
`arrival_dynamic/` listings, `run_manifest.json` identity fields,
`phase_results.json` entries (with basename presence checks),
`result_summary.json` structural metadata (`version`, `status`, entry
count, sorted `evaluation.kind` list, and `criterion_ref.document`
list), and separately supplied `--reference RUN_ID=URL` links matched
against `manifest.run_id` or directory basename. Observation only —
no verdict, quality judgement, or criteria are produced, verdict
statuses/metrics/embedded criterion values are never copied.

The first matching signature determines `record_type`: `reeval_result.json`
for `reevaluation`, `loop-report.json` for `loop_report`, `deploy_record.json`
with a `run/` directory for `ros_scenario_collection`, and
`scenario_record.json` for `ros_scenario_trial`. A remaining record with
`run_manifest.json` or `phase_results.json` is a `sim_run`. Other records are
`unknown`. Each record lists its present `signature_files`, and
`counts.by_record_type` tallies the types found. `inventory_scope` is
`sim_run` when `missing_files` lists factual absences and `not_applicable`
when `missing_files` is null.

`--out` is required and writing inside any inventoried directory is refused so records stay
untouched. Exit code is 0 on success, 2 on usage or input errors.

### Run

```
python3 -m tools.sim_eval.record_inventory RUN_DIR [RUN_DIR ...] \
    --out PATH [--reference RUN_ID=URL ...]
```

### Test

```
python3 -m unittest tools.sim_eval.test_record_inventory -v
```

## record_fingerprint.py — record fingerprints (Issue #356)

```sh
python3 -m tools.sim_eval.record_fingerprint create RECORD_DIR --out PATH
python3 -m tools.sim_eval.record_fingerprint compare RECORD_DIR PATH
```

Create writes deterministic JSON with entries sorted by relative POSIX path.
Regular files are hashed with SHA-256 in 1 MiB chunks without a size limit.
A file that changes during hashing causes an error. Symlinks are recorded
with their literal target strings and are never followed during the scan.
Symlinked record roots and special files are rejected. Directories have no
entries, so empty directories are undetected.

The output must be outside the record after resolving the output parent.
Create opens the output exclusively and leaves any existing path intact.
Compare prints JSON with added and removed paths and previous and current
entries for changed paths. Create exits 0 on success. Compare exits 0 for
identical entries and 1 for differences. Both exit 2 on input, validation,
or I/O errors. Fingerprints report observed differences and cannot determine
record correctness or explain why something changed.

## arrival_odom_coverage.py — arrival odom coverage (Issue #370)

Observation-only JSON on stdout for a run's `arrival_odom.csv`: presence,
rows, stamp range and monotonicity, distinct-stamp gaps at least the
0.300 s encoder timeout default (sustained timer-rate follow-up is a
`silent_candidate`, anything shorter or irregular is `indeterminate`),
and odom coverage of the truth range and each trial interval from
`arrival_result.json` timing (or per-trial truth ranges). Missing or
empty odom leaves each interval's terminal coverage indeterminate.
Result content that cannot be used as a trial interval is listed with a
reason in `result_trial_diagnostics`; truth ranges are used only when no
result interval is usable. A candidate
can also be recording loss, a reset or stamp clamping; this is never a
verdict or an eligibility condition, and the tool itself writes
nothing. Probe files are selected with `--truth` and `--result`;
`--odom odom.csv` checks a mapping recording the same way.

Since Issue #376, `run_arrival.sh` runs it once after its cleanup —
scored and probe names alike, a non-zero driver included — and saves
the JSON to `arrival_odom_coverage.json` in the run directory, with
stderr in `arrival_odom_coverage.log`. Warning only: a failure leaves
no stale coverage JSON and never changes the script's exit code, and
the file is not phase-recorded and stays out of `phase_results.json`
and the manifest, so the result converter never takes it as the
arrival record. There is no timeout; the inputs are small local
files. Live coverage is still unconfirmed: it is checked from the
next separately-purposed run, not by a run made for this.

```
python3 -m tools.sim_eval.arrival_odom_coverage RUN_DIR
python3 -m unittest tools.sim_eval.test_arrival_odom_coverage -v
```

## Scope

On the judgement side, `check_tf` (AC-B-5), `verify_nav2`
(Issue #115) and `check_qos` (AC-Q-1) are implemented. `eval_odom`
from #68 is implemented as aggregation plus parameterised
judgement, with no verdict unless thresholds are given. The mock
odometry criteria AC-B-2..4 have a dedicated judge, `eval_mock_odom`
(Issue #358), which covers the mock only. The judges read the
recording files, not bags: record the samples with
`record_tf.py` first — or convert a recorded bag with
`bag_to_eval_input.py` (Issue #296) — then judge them here. The mapping verification set above (Issue #145) and its
arrival counterpart (Issue #146) are implemented.
