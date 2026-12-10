#!/bin/bash
# Sim Cam arrival verification run (Issue #146), executed inside
# the rus-ros-jazzy container. Attaches to the sim stack left
# running by run_mapping.sh with KEEP_STACK=1: the arrival trials
# continue in the same session as the mapping phase, because the
# synthetic grid node cannot reload a saved grid (see
# docs/sim-cam-arrival-verification.md). DDPlayer must already be
# running.
#
# SCENARIO must match the mapping phase's: plain (default) runs
# the registered G1/G2/G3 verification. A non-plain scenario is
# read from its declaration, the $RUN/scenario.yaml the mapping
# phase copied (copied from the scenario definition here when it
# is missing): a registered arrival block runs verify_arrival.py
# (obstacles and house, docs/sim-cam-extra-scenarios.md, Issue
# #182), an arrival_probe block runs the unscored observation
# driver drive_arrival_probe.py, and a declaration with neither
# is refused (Issue #331). When the declaration has dynamic
# features, record_dynamic also runs for the arrival phase, into
# $RUN/arrival_dynamic/ so the mapping phase's recording in $RUN
# is not overwritten; obstacles and house declare none and plain
# has no YAML, so no dynamic recording is started for them, while
# dynamic_clear's actor is recorded like the probes'.
#
# The /odom stream is also recorded for the whole phase, into
# $RUN/arrival_odom.csv in the mapping phase's odom.csv shape
# (Issue #368): the mapping recorders stop with that phase, so
# until now no arrival record could show whether the driver
# ever ticked with ENC silent (Issue #366). Observation only:
# after the cleanup below, its coverage of the truth range and
# the trial intervals is saved to $RUN/arrival_odom_coverage.json
# (Issue #376), and a recording or coverage failure is a
# warning that never changes the driver's result or this
# script's exit code. The coverage file is not phase-recorded
# and stays out of the manifest.
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source /ddr_ws/install/setup.bash
RUN=${RUN_DIR:-/tmp/i145-run}
export PYTHONUNBUFFERED=1
mkdir -p $RUN
cd /tmp/i145

SCENARIO=${SCENARIO:-plain}
case "$SCENARIO" in
  plain|obstacles|house|dynamic|dynamic_probe|dynamic_crossing_probe|dynamic_clear) ;;
  *) echo "unknown SCENARIO: $SCENARIO (expected plain, obstacles, house, dynamic, dynamic_probe, dynamic_crossing_probe or dynamic_clear)"; exit 2 ;;
esac
echo "scenario: $SCENARIO"
ARRIVAL_MODE="scored"
DYNAMIC_RECORDING=0
SCENARIO_ARG=""
if [ "$SCENARIO" != "plain" ]; then
  if [ ! -f $RUN/scenario.yaml ]; then
    cp tools/sim_eval/scenarios/$SCENARIO.yaml $RUN/scenario.yaml
  fi
  if ! ARRIVAL_MODE=$(python3 -m tools.sim_eval.scenario_def --arrival-mode $RUN/scenario.yaml); then
    echo "cannot read the scenario YAML: $RUN/scenario.yaml"
    exit 2
  fi
  if [ "$ARRIVAL_MODE" = "none" ]; then
    echo "scenario $SCENARIO declares neither arrival nor arrival_probe: refusing the arrival phase"
    exit 2
  fi
  python3 -m tools.sim_eval.scenario_def --is-dynamic $RUN/scenario.yaml
  case $? in
    0) DYNAMIC_RECORDING=1 ;;
    1) ;;
    *) echo "cannot read the scenario YAML: $RUN/scenario.yaml"; exit 2 ;;
  esac
  SCENARIO_ARG="--scenario $SCENARIO"
fi
echo "arrival mode: $ARRIVAL_MODE"

# Supplied parameter file (Issue #293): the session runner copies
# a run's replacement go_to_goal parameters into $RUN/params/ and
# names the copy through DDR_PARAMS_GO_TO_GOAL; when it is unset,
# the launch uses its registered default, exactly as before.
# GTG_PARAMS_ARG is intentionally unquoted at the use site: it is
# empty or one params_file:=... argument.
GTG_PARAMS_ARG=""
if [ -n "${DDR_PARAMS_GO_TO_GOAL:-}" ]; then
  GTG_PARAMS_ARG="params_file:=$DDR_PARAMS_GO_TO_GOAL"
fi

# Pre-flight: the mapping-phase stack must be alive, exactly once
# each; a missing or duplicated process means the session is not
# the one the mapping phase left behind.
for proc in "lib/ddr_base_driver/base_driver_node" \
            "lib/rtabmap_slam/rtabmap" \
            "lib/ddr_navigation/synthetic_grid_node"; do
  N=$(pgrep -fc "$proc" || true)
  if [ "$N" != "1" ]; then
    echo "PREFLIGHT FAIL: expected exactly one $proc (found $N)"
    echo "run the mapping phase first with KEEP_STACK=1 (run_mapping.sh)"
    exit 1
  fi
done
# Refuse to start if the arrival phase is already running.
if pgrep -f "lib/ddr_navigation/go_to_goal_node|tools.sim_eval.verify_arrival|tools.sim_eval.drive_arrival_probe|tools.sim_eval.record_dynamic|tools.sim_eval.record_odom" > /dev/null; then
  echo "PREFLIGHT FAIL: go_to_goal / arrival driver / record_dynamic / record_odom already running"
  pgrep -af "lib/ddr_navigation/go_to_goal_node|tools.sim_eval.verify_arrival|tools.sim_eval.drive_arrival_probe|tools.sim_eval.record_dynamic|tools.sim_eval.record_odom"
  exit 1
fi
echo "preflight clean"

# Stop the arrival phase's dynamic recorder, if one was started:
# INT makes it write its recording, the wait is bounded, and the
# recorder's own exit code is returned.
PID_DYNAMIC=""
stop_dynamic_recording() {
  if [ -z "$PID_DYNAMIC" ]; then
    return 0
  fi
  kill -INT $PID_DYNAMIC 2>/dev/null
  for _ in $(seq 1 15); do
    kill -0 $PID_DYNAMIC 2>/dev/null || break
    sleep 1
  done
  if kill -0 $PID_DYNAMIC 2>/dev/null; then
    echo "record_dynamic did not stop within 15 s of INT"
    kill -9 $PID_DYNAMIC 2>/dev/null
    PID_DYNAMIC=""
    return 1
  fi
  wait $PID_DYNAMIC
  RECORDING_EXIT=$?
  PID_DYNAMIC=""
  return $RECORDING_EXIT
}

# Stop the arrival phase's odom recorder: INT makes it write
# its CSV, the wait is bounded, and a recorder that outlives it
# is killed by PID so none is left behind (its CSV is then
# missing, which later reading must treat as no record, never
# as a clean one). Observation only (Issue #368): every failure
# is a warning and the function always returns 0.
PID_ODOM=""
stop_odom_recording() {
  if [ -z "$PID_ODOM" ]; then
    return 0
  fi
  kill -INT $PID_ODOM 2>/dev/null
  for _ in $(seq 1 15); do
    kill -0 $PID_ODOM 2>/dev/null || break
    sleep 1
  done
  if kill -0 $PID_ODOM 2>/dev/null; then
    echo "warning: record_odom did not stop within 15 s of INT; killing it (arrival_odom.csv may be missing)"
    kill -9 $PID_ODOM 2>/dev/null
  fi
  wait $PID_ODOM
  ODOM_RECORDING_EXIT=$?
  PID_ODOM=""
  if [ "$ODOM_RECORDING_EXIT" != "0" ]; then
    echo "warning: odom recording exited $ODOM_RECORDING_EXIT (see $RUN/record_odom_arrival.log)"
  fi
  return 0
}

# Save the odom coverage observation (Issue #376) for the run:
# arrival_odom_coverage reads the finished arrival_odom.csv,
# the driver's truth CSV and result JSON (the probe names in
# probe mode) and prints JSON; missing inputs are reported as
# absent, not an error. Observation only, with no timeout --
# the inputs are small local files. The JSON lands through a
# temporary file; any failure removes it and any stale coverage
# JSON and leaves only a warning and the log, and the function
# always returns 0. It is never phase-recorded: the result
# converter takes a phase's recorded file as canonical, so
# coverage must not become the arrival record.
write_odom_coverage() {
  COVERAGE_TMP="$RUN/.arrival_odom_coverage.json.tmp"
  if python3 -m tools.sim_eval.arrival_odom_coverage "$RUN" \
       --truth "$DRIVER_TRUTH_FILE" --result "$DRIVER_RESULT_FILE" \
       > "$COVERAGE_TMP" 2> "$RUN/arrival_odom_coverage.log" \
     && mv "$COVERAGE_TMP" "$RUN/arrival_odom_coverage.json" \
          2>> "$RUN/arrival_odom_coverage.log"; then
    echo "odom coverage: $RUN/arrival_odom_coverage.json"
  else
    rm -f "$COVERAGE_TMP" "$RUN/arrival_odom_coverage.json"
    echo "warning: odom coverage failed (see $RUN/arrival_odom_coverage.log)"
  fi
  return 0
}

# The odom recording starts before go_to_goal, whose startup
# sleep gives discovery its time before any trial. The
# mapping phase's odom.csv is a different file and stays as it
# was.
python3 -m tools.sim_eval.record_odom $RUN/arrival_odom.csv > $RUN/record_odom_arrival.log 2>&1 &
PID_ODOM=$!
echo "odom recording to $RUN/arrival_odom.csv (pid $PID_ODOM)"

# The dynamic recording starts before the arrival driver, so the
# whole phase is covered. scenario.yaml goes into the recording
# directory too, which is what summarize_dynamic.py reads first.
if [ "$DYNAMIC_RECORDING" = "1" ]; then
  mkdir -p $RUN/arrival_dynamic
  cp $RUN/scenario.yaml $RUN/arrival_dynamic/scenario.yaml
  python3 -m tools.sim_eval.record_dynamic $RUN/arrival_dynamic/scenario.yaml $RUN/arrival_dynamic > $RUN/record_dynamic_arrival.log 2>&1 &
  PID_DYNAMIC=$!
  sleep 3
  if ! kill -0 $PID_DYNAMIC 2>/dev/null; then
    echo "PREFLIGHT FAIL: record_dynamic exited at startup (see $RUN/record_dynamic_arrival.log)"
    cat $RUN/record_dynamic_arrival.log
    stop_odom_recording
    exit 1
  fi
  echo "dynamic recording to $RUN/arrival_dynamic (pid $PID_DYNAMIC)"
fi

ros2 launch ddr_navigation go_to_goal_sim.launch.py $GTG_PARAMS_ARG > $RUN/go_to_goal_launch.log 2>&1 &
PID_GTG=$!
sleep 8
NGTG=$(pgrep -fc "lib/ddr_navigation/go_to_goal_node" || true)
echo "go_to_goal processes: $NGTG"
if [ "$NGTG" != "1" ]; then
  echo "PREFLIGHT FAIL: expected exactly one go_to_goal_node"
  kill $PID_GTG 2>/dev/null
  stop_dynamic_recording
  stop_odom_recording
  exit 1
fi

if [ "$ARRIVAL_MODE" = "probe" ]; then
  DRIVER_TOOL=tools.sim_eval.drive_arrival_probe
  DRIVER_RESULT_FILE=arrival_probe_result.json
  DRIVER_TRUTH_FILE=arrival_probe_truth.csv
  DRIVER_COMMAND="python3 -m $DRIVER_TOOL $RUN/scenario.yaml $RUN/arrival_probe_result.json --truth-csv $RUN/arrival_probe_truth.csv"
  python3 -m tools.sim_eval.drive_arrival_probe $RUN/scenario.yaml \
    $RUN/arrival_probe_result.json \
    --truth-csv $RUN/arrival_probe_truth.csv
else
  DRIVER_TOOL=tools.sim_eval.verify_arrival
  DRIVER_RESULT_FILE=arrival_result.json
  DRIVER_TRUTH_FILE=arrival_truth.csv
  DRIVER_COMMAND="python3 -m $DRIVER_TOOL $RUN/arrival_result.json --summary $RUN/arrival_result.txt --truth-csv $RUN/arrival_truth.csv $SCENARIO_ARG"
  # $SCENARIO_ARG is intentionally unquoted: it is empty or
  # "--scenario <name>".
  python3 -m tools.sim_eval.verify_arrival $RUN/arrival_result.json \
    --summary $RUN/arrival_result.txt \
    --truth-csv $RUN/arrival_truth.csv $SCENARIO_ARG
fi
RESULT=$?
echo "$DRIVER_TOOL exit: $RESULT"
if ! stop_dynamic_recording; then
  echo "dynamic recording failed (see $RUN/record_dynamic_arrival.log)"
  if [ "$RESULT" = "0" ]; then
    RESULT=1
  fi
fi
# After the dynamic recording, so the odom record also covers
# whatever the driver left behind it. Warning only: $RESULT
# above is the driver's, unchanged.
stop_odom_recording
# Record the phase exit code in $RUN/phase_results.json, next to the
# mapping phase's record (Issue #249). The exit code is auxiliary
# only -- the driver's result JSON stays authoritative -- and
# recording must never change this script's exit code.
python3 -m tools.sim_eval.record_phase_result $RUN/phase_results.json \
  --phase arrival --tool $DRIVER_TOOL \
  --command "$DRIVER_COMMAND" \
  --exit-code $RESULT --result-file $DRIVER_RESULT_FILE \
  || echo "warning: phase result recording failed"

# Refresh the run manifest (Issue #250) with the arrival phase
# and the final phase_results index. Best effort -- it must
# never change this script's exit code ($RESULT is captured).
python3 -m tools.sim_eval.write_run_manifest $RUN \
  --scenario $SCENARIO --phase arrival \
  || echo "warning: run manifest writing failed"

# Clean up only what this phase started. The mapping stack stays
# running for inspection; tear the session down explicitly
# afterwards (see docs/sim-cam-arrival-verification.md).
pkill -9 -f "lib/ddr_navigation/go_to_goal_node" 2>/dev/null
pkill -9 -f "ros2 launch ddr_navigation go_to_goal_sim.launch.py" 2>/dev/null
sleep 2
# Every input is final and the phase record and manifest are
# already written, so the observation cannot feed back into
# either. A non-zero driver still reaches here.
write_odom_coverage
ls -la $RUN
echo RUN-DONE
exit $RESULT
