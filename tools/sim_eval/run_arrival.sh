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
# the registered G1/G2/G3 verification; obstacles and house run
# the additional scenarios of docs/sim-cam-extra-scenarios.md
# (Issue #182) with their goal sequences from the scenario
# definitions.
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source /ddr_ws/install/setup.bash
RUN=${RUN_DIR:-/tmp/i145-run}
export PYTHONUNBUFFERED=1
mkdir -p $RUN
cd /tmp/i145

SCENARIO=${SCENARIO:-plain}
case "$SCENARIO" in
  plain) SCENARIO_ARG="" ;;
  obstacles|house) SCENARIO_ARG="--scenario $SCENARIO" ;;
  *) echo "unknown SCENARIO: $SCENARIO (expected plain, obstacles or house)"; exit 2 ;;
esac
echo "scenario: $SCENARIO"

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
if pgrep -f "lib/ddr_navigation/go_to_goal_node|tools.sim_eval.verify_arrival" > /dev/null; then
  echo "PREFLIGHT FAIL: go_to_goal / verify_arrival already running"
  pgrep -af "lib/ddr_navigation/go_to_goal_node|tools.sim_eval.verify_arrival"
  exit 1
fi
echo "preflight clean"

ros2 launch ddr_navigation go_to_goal_sim.launch.py $GTG_PARAMS_ARG > $RUN/go_to_goal_launch.log 2>&1 &
PID_GTG=$!
sleep 8
NGTG=$(pgrep -fc "lib/ddr_navigation/go_to_goal_node" || true)
echo "go_to_goal processes: $NGTG"
if [ "$NGTG" != "1" ]; then
  echo "PREFLIGHT FAIL: expected exactly one go_to_goal_node"
  kill $PID_GTG 2>/dev/null
  exit 1
fi

# $SCENARIO_ARG is intentionally unquoted: it is empty or
# "--scenario <name>".
python3 -m tools.sim_eval.verify_arrival $RUN/arrival_result.json \
  --summary $RUN/arrival_result.txt \
  --truth-csv $RUN/arrival_truth.csv $SCENARIO_ARG
RESULT=$?
echo "verify_arrival exit: $RESULT"
# Record the phase exit code in $RUN/phase_results.json, next to the
# mapping phase's record (Issue #249). The exit code is auxiliary
# only -- arrival_result.json stays authoritative -- and recording
# must never change this script's exit code.
python3 -m tools.sim_eval.record_phase_result $RUN/phase_results.json \
  --phase arrival --tool tools.sim_eval.verify_arrival \
  --command "python3 -m tools.sim_eval.verify_arrival $RUN/arrival_result.json --summary $RUN/arrival_result.txt --truth-csv $RUN/arrival_truth.csv $SCENARIO_ARG" \
  --exit-code $RESULT --result-file arrival_result.json \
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
ls -la $RUN
echo RUN-DONE
exit $RESULT
