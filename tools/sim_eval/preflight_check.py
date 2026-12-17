"""Read-only check of the seven conditions before a real run.

Each is reported on its own; machine-confirmable ones are kept apart
from operator-only ones. Statuses: pass, fail, error (could not be
determined; never read as pass), manual (never confirmed here),
not_checked (belongs to the other mode).

  1 occupancy record free (not occupied / stale / unreadable)
  2 no Unity / DDPlayer / Runner.Worker process on the Mac host
  3 no sim process in the container (run_session CHECK_PATTERN)
  4 other track told about the window             -- manual
  5 default occupancy file; planned == registered minutes
  6 own run_id still holds the occupancy (--run-id, during a run)
  7 manual batch acquired / released              -- manual

Reads one JSON file, `ps` and `docker exec ... pgrep` only; never
acquires, releases, updates, kills or contacts anyone; nothing calls
it. Exit codes: 1 a condition failed, 2 usage error, 3 no failure but
a check could not run, 4 every machine check of the mode passed and
the manual ones remain open. Never 0: 4 and 7 cannot be confirmed by
a machine, so "go" stays a human decision.
"""

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path

from tools.sim_eval import run_session, sim_occupancy

PASS, FAIL, ERROR = "pass", "fail", "error"
MANUAL, NOT_CHECKED = "manual", "not_checked"
# Deliberately broad substrings (fail-closed): every hit is shown.
HOST_PATTERN = re.compile(r"Unity|DDPlayer|Runner\.Worker")
NAMES = {1: "occupancy record is free",
         2: "no Unity / DDPlayer / Runner.Worker on host",
         3: "no sim process in container",
         4: "other track informed",
         5: "default occupancy file, minutes match registration",
         6: "own run_id keeps the occupancy",
         7: "manual batch acquired / released"}
KINDS = {4: "manual", 6: "during-run", 7: "manual"}


def run_command(argv):
    """(returncode, stdout, stderr); the one place a process starts."""
    try:
        done = subprocess.run(argv, capture_output=True, text=True,
                              timeout=15)
    except (OSError, subprocess.SubprocessError) as e:
        return 127, "", f"{type(e).__name__}: {e}"
    return done.returncode, done.stdout, done.stderr


def _item(number, status, detail):
    return {"id": number, "name": NAMES[number],
            "kind": KINDS.get(number, "machine"),
            "status": status, "detail": detail}


def _read(path):
    """(document, None) or (None, problem); absence is a problem."""
    try:
        document = sim_occupancy.load_record(path)
    except (OSError, ValueError) as e:
        return None, f"record unreadable: {e}"
    if document is None:
        return None, (f"no record file at {path} (first use and a "
                      "wrong path cannot be told apart)")
    return document, None


def _stale(document):
    """True / False, or None when expected_end_at cannot be read."""
    try:
        return sim_occupancy.is_stale(document)
    except (KeyError, TypeError, ValueError):
        return None


def check_occupancy_free(path):
    document, problem = _read(path)
    if problem:
        return _item(1, ERROR, problem)
    state = document.get("state")
    if state == sim_occupancy.STATE_RELEASED:
        return _item(1, PASS, f"released (run_id "
                              f"{document.get('run_id')!r})")
    if state != sim_occupancy.STATE_OCCUPIED:
        return _item(1, ERROR, f"unknown state {state!r}")
    how = {True: "stale candidate: confirm with the holder, do not "
                 "take over", False: "in force",
           None: "expected_end_at unreadable"}[_stale(document)]
    return _item(1, FAIL, f"occupied by {document.get('holder')!r} "
                          f"run_id {document.get('run_id')!r}; {how}")


def check_host_processes(run):
    code, out, err = run(["ps", "-axo", "pid=,command="])
    if code != 0 or not out.strip():
        return _item(2, ERROR, f"process list unavailable (exit "
                               f"{code}): {err.strip()}")
    me = str(os.getpid())  # this checker's own command line is no hit
    hits = [ln.strip()[:160] for ln in out.splitlines()
            if HOST_PATTERN.search(ln) and ln.split()[:1] != [me]]
    if hits:
        return _item(2, FAIL, f"{len(hits)} match(es): {hits}")
    return _item(2, PASS, "no matching process")


def check_container_processes(run, container, docker_bin):
    code, out, err = run([docker_bin, "exec", container, "pgrep", "-af",
                          run_session.RealComponents.CHECK_PATTERN])
    if code == 0 and out.strip():
        lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
        return _item(3, FAIL, f"{len(lines)} process(es): {lines}")
    # pgrep exits 1 with empty stderr on "no match"; docker's own
    # failures (no such container ...) also exit 1 but write stderr.
    if code == 1 and not out.strip() and not err.strip():
        return _item(3, PASS, f"no match in {container}")
    return _item(3, ERROR, f"check did not run cleanly (exit {code}): "
                           f"{(err or out).strip()}")


def check_plan(path, planned, registered):
    problems = []
    if Path(path).expanduser() != sim_occupancy.DEFAULT_FILE:
        problems.append(f"file {path} is not "
                        f"{sim_occupancy.DEFAULT_FILE}")
    if planned != registered:
        problems.append(f"planned {planned} min != registered "
                        f"{registered} min")
    note = " (declared values; the real command line is not seen)"
    return _item(5, FAIL if problems else PASS,
                 ("; ".join(problems) or f"default file, {planned} min")
                 + note)


def check_own_run(path, run_id):
    document, problem = _read(path)
    if problem:
        return _item(6, ERROR, problem)
    if (document.get("state") != sim_occupancy.STATE_OCCUPIED
            or document.get("run_id") != run_id):
        return _item(6, FAIL, f"not held by {run_id!r}: state "
                              f"{document.get('state')!r}, run_id "
                              f"{document.get('run_id')!r}")
    stale = _stale(document)
    if stale is None:
        return _item(6, ERROR, "expected_end_at unreadable")
    if stale:
        return _item(6, FAIL, "held but expected_end_at has passed")
    return _item(6, PASS, f"held by {run_id!r}")


def _safe(number, check, *args):
    """An unexpected exception is an error item, not a traceback
    (whose exit code 1 would read as a failed condition)."""
    try:
        return check(*args)
    except Exception as e:  # noqa: BLE001
        return _item(number, ERROR,
                     f"check crashed: {type(e).__name__}: {e}")


def collect(args, run=run_command):
    """The seven items in order; --run-id mode evaluates only 6."""
    manual4 = _item(4, MANUAL, "not done or confirmed here; ask the "
                    "sim-base side about container/player/Unity use")
    manual7 = _item(7, MANUAL, "not done or confirmed here; "
                    "run_odom_batch does not see occupancy: operator "
                    "runs sim_occupancy acquire first, release "
                    "--run-id after")
    if args.run_id is not None:
        off = "not evaluated in --run-id mode"
        return [_item(1, NOT_CHECKED, off), _item(2, NOT_CHECKED, off),
                _item(3, NOT_CHECKED, off), manual4,
                _item(5, NOT_CHECKED, off),
                _safe(6, check_own_run, args.file, args.run_id), manual7]
    return [_safe(1, check_occupancy_free, args.file),
            _safe(2, check_host_processes, run),
            _safe(3, check_container_processes, run, args.container,
                  args.docker_bin),
            manual4,
            _safe(5, check_plan, args.file, args.planned_minutes,
                  args.registered_minutes),
            _item(6, NOT_CHECKED, "during-run check: rerun with "
                                  "--run-id <run_id>"),
            manual7]


def exit_code(items):
    statuses = {i["status"] for i in items}
    return 1 if FAIL in statuses else 3 if ERROR in statuses else 4


def render(items, code):
    verdict = {1: "FAIL: at least one condition not met",
               3: "ERROR: a check could not run; nothing assumed free",
               4: "INCOMPLETE: machine checks of this mode passed, "
                  "manual ones are open; this is NOT a go signal"}
    return "\n".join(
        [f"[{i['status'].upper():11}] {i['id']} {i['name']} "
         f"({i['kind']}): {i['detail']}" for i in items]
        + [f"RESULT {code}: {verdict[code]}"])


def main(argv=None, run=run_command, out=sys.stdout):
    parser = argparse.ArgumentParser(
        description="Read-only check of the seven pre-run conditions.")
    parser.add_argument("--file", default=str(sim_occupancy.DEFAULT_FILE),
                        help="occupancy file the run will use "
                             "(read here, never written)")
    parser.add_argument("--container",
                        default=run_session.DEFAULT_CONTAINER)
    parser.add_argument("--docker-bin", default="docker")
    parser.add_argument("--planned-minutes", type=float,
                        help="--expected-minutes the run will be given")
    parser.add_argument("--registered-minutes", type=float,
                        help="minutes in the registration")
    parser.add_argument("--run-id", help="during-run mode: check that "
                        "this run still holds the occupancy")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    if args.run_id is None and None in (args.planned_minutes,
                                        args.registered_minutes):
        parser.error("--planned-minutes and --registered-minutes are "
                     "required unless --run-id is given")
    items = collect(args, run)
    code = exit_code(items)
    if args.json:
        print(json.dumps({"exit_code": code, "items": items},
                         indent=2, ensure_ascii=False), file=out)
    else:
        print(render(items, code), file=out)
    return code


if __name__ == "__main__":
    sys.exit(main())
