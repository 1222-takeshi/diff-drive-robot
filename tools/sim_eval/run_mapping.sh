#!/bin/bash
# Sim Cam mapping verification run (Issue #145), executed inside
# the rus-ros-jazzy container. DDPlayer must already be running.
#
# With KEEP_STACK=1 the final cleanup is skipped and the sim stack
# (base_driver, RTAB-Map, synthetic grid) stays running, so the
# arrival phase (Issue #146, run_arrival.sh) can continue in the
# same session; the synthetic grid cannot be reloaded from its
# saved files, so the two phases must share one stack lifetime
# (see docs/sim-cam-arrival-verification.md).
#
# SCENARIO selects the environment the (separately built) player
# shows: plain (default), obstacles, house, dynamic,
# dynamic_probe, dynamic_crossing_probe or dynamic_clear. The
# registered scenarios are in docs/sim-cam-extra-scenarios.md
# (Issue #182) and, for dynamic_clear -- a moving actor that does
# not block the declared paths, judged with the existing mapping
# and arrival criteria plus eval_dynamic_clear.py's validity
# conditions -- Issue #361. Dynamic verifies actor and event
# recording (Issue #295), dynamic_probe probes the dynamic
# features no run has exercised yet (Issue #329) and
# dynamic_crossing_probe starts its actor hidden for the arrival
# phase (Issue #333); none of those three has registered
# criteria. The dynamic recording starts when the scenario YAML
# declares dynamic features (scenario_def.py dynamic_features),
# not by scenario name: obstacles and house declare none and
# plain has no YAML, so no dynamic recording is started for them,
# while dynamic_clear's actor is recorded like the probes'.
# SCENARIO also picks the drive_mapping route (house drives its registered
# 14-point lap; obstacles drives its registered route -- the
# square circuit plus a reverse lap, as amended on 2026-11-29)
# and is recorded in the run directory for the evaluation.
#
# With RECORD_BAG=1 the mapping phase is additionally recorded
# into a rosbag2 (MCAP) bag at $RUN/bag (Issue #296), alongside
# the CSV recording; the CSV flow and the judgement are unchanged
# either way. run_session.py passes RECORD_BAG through when the
# operator sets DDR_RECORD_BAG=1 on the host.
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source /ddr_ws/install/setup.bash
RUN=${RUN_DIR:-/tmp/i145-run}
# Wall-clock start of the run, for the run manifest (Issue #250).
RUN_STARTED_AT=$(date -Iseconds 2>/dev/null || true)
export PYTHONUNBUFFERED=1
mkdir -p $RUN
cd /tmp/i145

SCENARIO=${SCENARIO:-plain}
case "$SCENARIO" in
  plain) ROUTE_ARG="" ;;
  obstacles) ROUTE_ARG="--route obstacles" ;;
  house) ROUTE_ARG="--route house" ;;
  dynamic) ROUTE_ARG="--route dynamic" ;;
  dynamic_probe) ROUTE_ARG="--route dynamic_probe" ;;
  dynamic_crossing_probe) ROUTE_ARG="--route dynamic_crossing_probe" ;;
  dynamic_clear) ROUTE_ARG="--route dynamic_clear" ;;
  *) echo "unknown SCENARIO: $SCENARIO (expected plain, obstacles, house, dynamic, dynamic_probe, dynamic_crossing_probe or dynamic_clear)"; exit 2 ;;
esac
echo "scenario: $SCENARIO"
echo "$SCENARIO" > $RUN/scenario.txt
DYNAMIC_RECORDING=0
if [ "$SCENARIO" != "plain" ]; then
  cp tools/sim_eval/scenarios/$SCENARIO.yaml $RUN/scenario.yaml
  python3 -m tools.sim_eval.scenario_def --is-dynamic $RUN/scenario.yaml
  case $? in
    0) DYNAMIC_RECORDING=1 ;;
    1) ;;
    *) echo "cannot read the scenario YAML: $RUN/scenario.yaml"; exit 2 ;;
  esac
fi

# Supplied parameter files (Issue #293): the session runner copies
# a run's replacement parameter files into $RUN/params/ and names
# them through DDR_PARAMS_*; when a variable is unset, the
# launches use their registered defaults, exactly as before. The
# base_driver file is read by sim.launch.py itself from
# DDR_PARAMS_BASE_DRIVER. The *_PARAMS_ARG variables are
# intentionally unquoted at the use sites: each is empty or one
# params_file:=... argument.
RTABMAP_PARAMS_ARG=""
if [ -n "${DDR_PARAMS_RTABMAP:-}" ]; then
  RTABMAP_PARAMS_ARG="params_file:=$DDR_PARAMS_RTABMAP"
fi
GRID_PARAMS_ARG=""
if [ -n "${DDR_PARAMS_SYNTHETIC_GRID:-}" ]; then
  GRID_PARAMS_ARG="params_file:=$DDR_PARAMS_SYNTHETIC_GRID"
fi

cleanup_nodes() {
  pkill -9 -f "lib/ddr_base_driver/base_driver_node" 2>/dev/null
  pkill -9 -f "lib/rtabmap_slam/rtabmap" 2>/dev/null
  pkill -9 -f "lib/ddr_navigation/synthetic_grid_node" 2>/dev/null
  pkill -9 -f "tools.sim_eval.record" 2>/dev/null
  pkill -9 -f "ros2 bag record" 2>/dev/null
  pkill -9 -f "tools.sim_eval.drive_mapping" 2>/dev/null
  pkill -9 -f "ros2 launch ddr_bringup sim.launch.py" 2>/dev/null
  pkill -9 -f "ros2 launch ddr_navigation" 2>/dev/null
}

# Pre-flight: refuse to start on a polluted process table.
if pgrep -f "base_driver_node|rtabmap_slam/rtabmap|synthetic_grid_node" > /dev/null; then
  echo "PREFLIGHT FAIL: leftover sim processes present"
  pgrep -af "base_driver_node|rtabmap_slam/rtabmap|synthetic_grid_node"
  exit 1
fi
echo "preflight clean"

ros2 launch ddr_bringup sim.launch.py > $RUN/sim_launch.log 2>&1 &
PID_SIM=$!
sleep 15
NBD=$(pgrep -fc "lib/ddr_base_driver/base_driver_node" || true)
FLAP=$(grep -c "TCP recv failed" $RUN/sim_launch.log || true)
echo "base_driver processes: $NBD, tcp recv failures so far: $FLAP"
if [ "$NBD" != "1" ]; then
  echo "PREFLIGHT FAIL: expected exactly one base_driver"
  cleanup_nodes
  exit 1
fi

python3 -m tools.sim_eval.record_odom $RUN/odom.csv > $RUN/record_odom.log 2>&1 &
PID_R1=$!
python3 -m tools.sim_eval.record_tf $RUN/tf_samples.json > $RUN/record_tf.log 2>&1 &
PID_R2=$!
python3 -m tools.sim_eval.record_truth $RUN/truth.csv > $RUN/record_truth.log 2>&1 &
PID_R3=$!
python3 -m tools.sim_eval.record_rtabmap_info $RUN/info > $RUN/record_info.log 2>&1 &
PID_R4=$!
python3 -m tools.sim_eval.record_map_pose $RUN/map_pose.csv > $RUN/record_map_pose.log 2>&1 &
PID_R5=$!
PID_R6=""
if [ "$DYNAMIC_RECORDING" = "1" ]; then
  python3 -m tools.sim_eval.record_dynamic $RUN/scenario.yaml $RUN > $RUN/record_dynamic.log 2>&1 &
  PID_R6=$!
fi
PID_BAG=""
if [ "${RECORD_BAG:-0}" = "1" ]; then
  python3 -m tools.sim_eval.record_bag $RUN/bag > $RUN/record_bag.log 2>&1 &
  PID_BAG=$!
  echo "rosbag2 (MCAP) recording to $RUN/bag (pid $PID_BAG)"
fi
sleep 3
ros2 launch ddr_navigation rtabmap_sim.launch.py database_path:=$RUN/rtabmap.db $RTABMAP_PARAMS_ARG > $RUN/rtabmap_launch.log 2>&1 &
PID_RTAB=$!
sleep 10
ros2 launch ddr_navigation synthetic_grid_sim.launch.py $GRID_PARAMS_ARG > $RUN/grid_launch.log 2>&1 &
PID_GRID=$!
sleep 10
ros2 topic list > $RUN/topics.txt 2>&1
ros2 topic hz /sim/truth --window 50 > $RUN/truth_hz.txt 2>&1 &
PID_HZ=$!
sleep 8
kill $PID_HZ 2>/dev/null
# The fixed startup sleeps above are the whole wait: by here a
# healthy stack has long processed synchronized odom/camera input
# (0.8-16.1 s after RTAB-Map set up its callbacks in the 61 normal
# run records checked for Issue #338, against at least 28 s of
# sleeps here).  In Issue #337 r2 it never did during mapping, so
# no map -> odom TF existed and driving only produced an unusable
# record plus a late arrival-phase TF failure.  Stop before the
# drive instead, keeping the input endpoints as diagnostics; this
# neither extends the wait nor retries the run.
python3 -m tools.sim_eval.check_rtabmap_started $RUN/rtabmap_launch.log
GATE_EXIT=$?
if [ $GATE_EXIT -ne 0 ]; then
  echo "PREFLIGHT FAIL: RTAB-Map processed no synchronized input during startup (see $RUN/rtabmap_launch.log)"
  for topic in /camera/image_raw /camera/camera_info /odom /rtabmap/info /tf; do
    echo "=== $topic"
    ros2 topic info -v $topic
    # One header per RTAB-Map input, when one arrives within the
    # timeout: endpoints alone cannot tell "not published" from
    # "published with stamps the approximate sync never matches".
    case $topic in
      /camera/image_raw|/camera/camera_info|/odom)
        echo "--- one header (8 s timeout)"
        timeout 8 ros2 topic echo --once --field header $topic || echo "(none received)"
        ;;
    esac
  done > $RUN/rtabmap_startup_diagnostics.txt 2>&1 || true
  # Then sample all inputs and /clock together: an 8 s diagnostic
  # window after the verdict (killed if stuck), not a startup wait.
  { echo "=== concurrent input sample (8 s window)"
    timeout -k 5 20 python3 -m tools.sim_eval.sample_rtabmap_inputs 8 \
      || echo "(input sampling failed: exit $?)"
  } >> $RUN/rtabmap_startup_diagnostics.txt 2>&1 || true
  kill -INT $PID_R1 $PID_R2 $PID_R3 $PID_R4 $PID_R5 $PID_R6 2>/dev/null
  sleep 3
  cleanup_nodes
  sleep 2
  # Keep a run record of the stop (Issue #349). The phase name is
  # deliberately not a judgement phase, so no verdict is derived from
  # it. Recorded after cleanup_nodes, whose "tools.sim_eval.record"
  # pattern also matches record_phase_result. Best effort.
  python3 -m tools.sim_eval.record_phase_result $RUN/phase_results.json \
    --phase rtabmap_startup_gate --tool tools.sim_eval.check_rtabmap_started \
    --command "python3 -m tools.sim_eval.check_rtabmap_started $RUN/rtabmap_launch.log" \
    --exit-code $GATE_EXIT --result-file rtabmap_startup_diagnostics.txt \
    || echo "warning: phase result recording failed"
  python3 -m tools.sim_eval.write_run_manifest $RUN \
    --scenario $SCENARIO --phase rtabmap_startup_gate \
    --started-at "$RUN_STARTED_AT" \
    || echo "warning: run manifest writing failed"
  exit 1
fi
echo "=== starting drive"
# $ROUTE_ARG is intentionally unquoted: it is empty or a --route option.
python3 -m tools.sim_eval.drive_mapping $RUN/phases.json $ROUTE_ARG > $RUN/drive.log 2>&1
DRIVE_EXIT=$?
echo "drive exit: $DRIVE_EXIT"
# Record the phase exit code in $RUN/phase_results.json (Issue #249).
# The exit code is auxiliary only -- the phase's result JSON stays
# authoritative -- and recording must never fail the run.
python3 -m tools.sim_eval.record_phase_result $RUN/phase_results.json \
  --phase drive --tool tools.sim_eval.drive_mapping \
  --command "python3 -m tools.sim_eval.drive_mapping $RUN/phases.json $ROUTE_ARG" \
  --exit-code $DRIVE_EXIT --result-file phases.json \
  || echo "warning: phase result recording failed"
sleep 8
kill -INT $PID_R1 $PID_R2 $PID_R3 $PID_R4 $PID_R5 $PID_R6 2>/dev/null
if [ -n "$PID_BAG" ]; then
  kill -INT $PID_BAG 2>/dev/null
  # Give the bag recorder a bounded window to finalize the MCAP;
  # a slow finalize must never fail the run.
  for _ in $(seq 1 15); do
    kill -0 $PID_BAG 2>/dev/null || break
    sleep 1
  done
fi
sleep 3
# Snapshot the flushed sonar placement record for this run.
GRID_OUT=/tmp/synthetic_grid
if [ -f "$GRID_OUT/synthetic_grid_sonar.csv" ]; then
  cp "$GRID_OUT/synthetic_grid_sonar.csv" "$RUN/sonar_stamps.csv"
fi
# Snapshot the saved synthetic grid (PGM + YAML) into the run
# directory, so eval_mapping's inputs are complete inside $RUN
# instead of only in the grid node's output directory, which the
# next run overwrites (Issue #258). Best effort -- a snapshot
# failure must never fail the run.
python3 -m tools.sim_eval.snapshot_grid $RUN --grid-dir "$GRID_OUT" \
  || echo "warning: synthetic grid snapshot failed"
if [ "${KEEP_STACK:-0}" = "1" ]; then
  echo "KEEP_STACK=1: leaving the sim stack running for the arrival phase (run_arrival.sh)"
else
  cleanup_nodes
  sleep 2
fi
# Write the run manifest (Issue #250): the run identity metadata
# and the phase_results index in one file, next to scenario.txt
# (kept during the migration period). Best effort -- a manifest
# failure must never fail the run.
python3 -m tools.sim_eval.write_run_manifest $RUN \
  --scenario $SCENARIO --phase drive \
  --started-at "$RUN_STARTED_AT" \
  || echo "warning: run manifest writing failed"
ls -la $RUN
echo RUN-DONE
