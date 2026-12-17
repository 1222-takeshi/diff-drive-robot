"""Run S01-S04 odometry trials in a batch, then aggregate them (Issue #298).

docs/real-scenario-correspondence.md describes one trial as manual steps:
record_odom + record_truth, drive_scenario, eval_odom, then a trial run
directory. This tool runs those same existing commands for every
scenario x trial and hands the trial directories to aggregate_suite, so
one command ends in the aggregation table. No threshold is passed to
eval_odom: every trial stays NOT JUDGED ("unjudged" in the table).

Each trial directory holds odom.csv, truth.csv, scenario_record.json,
odom_result.json and scenario.txt (the scenario ID, which the result
summary converter reads as the run's scenario name). A trial whose
drive did not complete is not evaluated and not aggregated; it is
listed in the batch output instead. Every planned trial and its status
is also written to <out-root>/batch_results.json, so the number planned
and the number that ran can be told apart later. A trial that raises
(e.g. a recorder that does not stop) is recorded as "aborted" with the
error, the remaining trials stay "not_run", and the trials evaluated so
far are still aggregated.

Run in the ROS 2 environment with the sim stack running (plain player):

    python3 -m tools.sim_eval.run_odom_batch --out-root RUNS \
        [--scenarios S01 S02 S03 S04] [--trials 10] [--direction ccw] \
        [--turn-mode return] [--speed 0.15] [--rest-sec 2] \
        [--reset-cmd "<the existing /sim/reset procedure>"] [--dry-run]

Exit codes: 0 every trial evaluated, 1 some trial did not complete,
2 invalid arguments, an existing trial directory or batch output file.
"""

import argparse
import json
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

from tools.sim_eval import aggregate_suite
from tools.sim_eval.drive_scenario import DIRECTIONS, SCENARIOS, TURN_MODES

TABLES_NAME = "batch_tables.json"
RESULTS_NAME = "batch_results.json"


class SubprocessRunner:
    """The real connection point; tests substitute their own."""

    def start(self, argv):
        return subprocess.Popen(argv)

    def stop(self, proc):
        proc.send_signal(signal.SIGINT)  # the recorders save on Ctrl-C
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise

    def run(self, argv):
        return subprocess.run(argv).returncode

    def sleep(self, seconds):
        time.sleep(seconds)


def _module(name, *args):
    return [sys.executable, "-m", f"tools.sim_eval.{name}", *map(str, args)]


def run_trial(runner, trial_dir, scenario, direction, turn_mode, speed,
              rest_sec, reset_cmd=None):
    """Run one trial into trial_dir; returns its status string."""
    d = Path(trial_dir)
    if reset_cmd and runner.run(shlex.split(reset_cmd)) != 0:
        return "reset_failed"
    odom = runner.start(_module("record_odom", d / "odom.csv"))
    truth = runner.start(_module("record_truth", d / "truth.csv"))
    try:
        runner.sleep(rest_sec)  # still anchor before the drive
        drive = ["--scenario", scenario, "--direction", direction,
                 "--speed", speed]
        if scenario == "S03":
            drive += ["--turn-mode", turn_mode]
        rc = runner.run(_module("drive_scenario", *drive,
                                d / "scenario_record.json"))
        runner.sleep(rest_sec)  # samples after stopping
    finally:
        try:
            runner.stop(odom)
        finally:
            runner.stop(truth)
    if rc != 0:
        return "drive_failed"
    (d / "scenario.txt").write_text(scenario + "\n", encoding="utf-8")
    rc = runner.run(_module("eval_odom", "--odom", d / "odom.csv",
                            "--truth", d / "truth.csv",
                            "--out", d / "odom_result.json"))
    return "evaluated" if rc == 0 else "eval_failed"


def run_batch(out_root, scenarios, trials, runner, direction="ccw",
              turn_mode="return", speed=0.15, rest_sec=2.0,
              reset_cmd=None):
    """Run all trials; returns one {"trial_dir", "scenario", "status"}
    per planned trial. A trial that raises is "aborted" (with "error")
    and stops the batch; the rest are "not_run"."""
    plan = [(s, n, Path(out_root) / f"{s.lower()}-t{n:02d}")
            for s in scenarios for n in range(1, trials + 1)]
    taken = [str(p) for _s, _n, p in plan if p.exists()]
    taken += [str(Path(out_root) / n) for n in (TABLES_NAME, RESULTS_NAME)
              if (Path(out_root) / n).exists()]
    if taken:
        raise FileExistsError(f"batch outputs already exist: {taken}")
    results = [{"trial_dir": str(d), "scenario": s, "status": "not_run"}
               for s, _n, d in plan]
    for (scenario, _n, trial_dir), entry in zip(plan, results):
        trial_dir.mkdir(parents=True)
        try:
            entry["status"] = run_trial(runner, trial_dir, scenario,
                                        direction, turn_mode, speed,
                                        rest_sec, reset_cmd)
        except Exception as e:  # Ctrl-C still propagates
            entry["status"] = "aborted"
            entry["error"] = f"{type(e).__name__}: {e}"
            break
    return results


def write_results(results, out_root):
    """Write the ledger of every planned trial and its status."""
    (Path(out_root) / RESULTS_NAME).write_text(
        json.dumps({"trials": results}, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")


def aggregate(results, out_root):
    """Aggregate the evaluated trials with the existing aggregate_suite."""
    dirs = [r["trial_dir"] for r in results if r["status"] == "evaluated"]
    entries = aggregate_suite.collect_entries(dirs, [], out_root)
    tables = aggregate_suite.build_tables(entries)
    (Path(out_root) / TABLES_NAME).write_text(
        json.dumps(tables, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    return tables


def main(argv=None, runner=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--out-root", required=True)
    p.add_argument("--scenarios", nargs="+", default=list(SCENARIOS),
                   choices=SCENARIOS)
    p.add_argument("--trials", type=int, default=10)
    p.add_argument("--direction", default="ccw", choices=sorted(DIRECTIONS))
    p.add_argument("--turn-mode", default="return", choices=TURN_MODES)
    p.add_argument("--speed", type=float, default=0.15)
    p.add_argument("--rest-sec", type=float, default=2.0)
    p.add_argument("--reset-cmd", default=None)
    p.add_argument("--dry-run", action="store_true")
    args = p.parse_args(argv)
    args.scenarios = list(dict.fromkeys(args.scenarios))  # one dir each
    if args.trials < 1 or not 0.0 < args.speed <= 0.20:
        print("error: --trials >= 1 and 0 < --speed <= 0.20 required",
              file=sys.stderr)
        return 2
    if args.dry_run:
        for s in args.scenarios:
            for n in range(1, args.trials + 1):
                print(f"{Path(args.out_root) / f'{s.lower()}-t{n:02d}'}: "
                      f"{s} {args.direction}"
                      + (f" {args.turn_mode}" if s == "S03" else ""))
        return 0
    try:
        results = run_batch(args.out_root, args.scenarios, args.trials,
                            runner or SubprocessRunner(), args.direction,
                            args.turn_mode, args.speed, args.rest_sec,
                            args.reset_cmd)
    except FileExistsError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    write_results(results, args.out_root)
    for r in results:
        print(f"{r['scenario']} {r['trial_dir']}: {r['status']}"
              + (f" ({r['error']})" if "error" in r else ""))
    if any(r["status"] == "evaluated" for r in results):
        print(aggregate_suite.render_markdown(
            aggregate(results, args.out_root)))
    return 0 if all(r["status"] == "evaluated" for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
