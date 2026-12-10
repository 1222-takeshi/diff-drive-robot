"""Build, launch and stop the DDPlayer for a scenario (Issue #261).

Stage-2 design (docs/psim-lsim-stage2-design.md, design 4): the
player's scenario is fixed at build time by the DD_SCENARIO
environment variable, so plain / obstacles / house / dynamic /
dynamic_probe / dynamic_crossing_probe / dynamic_clear
need separate builds, and the build must run the scene generation
(Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildScene) before
the player build (BuildMacPlayer) -- BuildMacPlayer does not
regenerate an existing scene, so skipping the scene step silently
builds whatever scenario the stale scene holds.

This module is the component the session runner (Issue #264) calls
for the player phase:

- build: run BuildScene -> BuildMacPlayer in that order, unless the
  previous build record shows the same robots-unity-sim commit and
  scenario and the app still exists (the skip condition of the
  design). A build leaves a record (commit, scenario, Unity version,
  built_at) in unity/Builds/ddplayer-build.json -- the Builds
  directory is git-ignored in robots-unity-sim -- which also feeds
  the player.* fields of run_manifest.json (Issue #250) through the
  info subcommand, instead of the operator supplying them by hand.
- launch: build if needed, (re)launch the player, then wait for the
  connection to settle. Right after launch the player's TCP
  connection is unstable, so the settle wait is part of the launch:
  a fixed wait (default 20 s) during which the player process must
  stay alive, checked once a second; a player that dies during the
  wait is an error, not a settled launch.
- stop: terminate the player started by launch (pid file next to
  the build record).

The build and launch themselves run Unity and a GUI app on the Mac;
the decision logic (skip condition, command construction, settle
handling, record handling) is plain Python and unit-tested with
injected command runners. Nothing here changes the run scripts or
the evaluation tools.
"""

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

if __package__:
    from . import wall_clock
else:
    import wall_clock

SCENARIOS = ("plain", "obstacles", "house", "dynamic",
             "dynamic_probe", "dynamic_crossing_probe",
             "dynamic_clear")
SETUP_CLASS = "Robots.DiffDrive.Editor.DiffDriveProjectSetup"
DEFAULT_REPO = "~/workspace/robots-unity-sim"
BUILD_RECORD_NAME = "ddplayer-build.json"
PID_FILE_NAME = "ddplayer.pid"
PLAYER_PRODUCT_NAME = "DDPlayer"
DEFAULT_SETTLE_SEC = 20.0


def builds_dir(repo):
    return Path(repo) / "unity" / "Builds"


def app_path(repo):
    return builds_dir(repo) / (PLAYER_PRODUCT_NAME + ".app")


def build_record_path(repo):
    return builds_dir(repo) / BUILD_RECORD_NAME


def pid_file_path(repo):
    return builds_dir(repo) / PID_FILE_NAME


def unity_version(repo):
    """Editor version the player project pins (ProjectVersion.txt)."""
    text = (Path(repo) / "unity" / "ProjectSettings"
            / "ProjectVersion.txt").read_text()
    for line in text.splitlines():
        if line.startswith("m_EditorVersion:"):
            return line.split(":", 1)[1].strip()
    raise ValueError("m_EditorVersion not found in ProjectVersion.txt")


def default_unity_editor(version):
    return (Path("/Applications/Unity/Hub/Editor") / version
            / "Unity.app" / "Contents" / "MacOS" / "Unity")


def head_commit(repo, runner):
    result = runner(["git", "-C", str(repo), "rev-parse", "HEAD"])
    if result.returncode != 0:
        raise RuntimeError(f"git rev-parse failed in {repo}")
    return result.stdout.strip()


def load_build_record(repo):
    path = build_record_path(repo)
    if not path.is_file():
        return None
    try:
        record = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    return record if isinstance(record, dict) else None


def write_build_record(repo, record):
    path = build_record_path(repo)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(record, indent=2) + "\n")


def needs_build(record, commit, scenario, app_exists):
    """The skip condition of design 4: rebuild unless the previous
    build was for the same commit and scenario and the app is there."""
    if record is None or not app_exists:
        return True
    return (record.get("commit") != commit
            or record.get("scenario") != scenario)


def build_commands(unity, project_dir, scenario):
    """The two batchmode invocations, scene generation first."""
    base = [str(unity), "-batchmode", "-quit",
            "-projectPath", str(project_dir)]
    return [
        ({"DD_SCENARIO": scenario},
         base + ["-executeMethod", SETUP_CLASS + ".BuildScene",
                 "-logFile", "Builds/build-scene.log"]),
        ({},
         base + ["-executeMethod", SETUP_CLASS + ".BuildMacPlayer",
                 "-logFile", "Builds/build-player.log"]),
    ]


def build_player(repo, scenario, unity=None, runner=None, now=None,
                 force=False):
    """Build the player for scenario unless the skip condition holds.

    Returns (record, built): the build record in both cases, and
    whether a build actually ran. Raises RuntimeError on a Unity
    failure. Errors during the build carry the current timing and
    attempted steps in their ``build`` attribute.
    """
    runner = runner or _default_runner
    now = now or wall_clock.utc_now
    repo = Path(repo).expanduser()
    version = unity_version(repo)
    unity = Path(unity) if unity else default_unity_editor(version)
    commit = head_commit(repo, runner)
    record = load_build_record(repo)
    if not force and not needs_build(record, commit, scenario,
                                     app_path(repo).is_dir()):
        return record, False
    started = wall_clock.start(now)
    steps = []
    try:
        for env, argv in build_commands(unity, repo / "unity", scenario):
            step_started = wall_clock.start(now)
            rc = None
            try:
                rc = runner(argv, env=env).returncode
            finally:
                steps.append({"name": argv[-3].rsplit(".", 1)[-1],
                              "status": "ok" if rc == 0 else "failed",
                              "exit_code": rc,
                              "timing": wall_clock.finish(step_started, now)})
            if rc != 0:
                raise RuntimeError(
                    f"Unity batchmode failed ({argv[-1]}): exit {rc}")
        if not app_path(repo).is_dir():
            raise RuntimeError("BuildMacPlayer finished but "
                               f"{app_path(repo)} was not created")
        timing = wall_clock.finish(started, now)
        record = {
            "commit": commit,
            "scenario": scenario,
            "unity_version": version,
            "built_at": timing["finished_at"],
            "app": str(app_path(repo)),
            "timing": timing,
            "steps": steps,
        }
        write_build_record(repo, record)
    except Exception as e:
        e.build = {"timing": wall_clock.finish(started, now), "steps": steps}
        raise
    return record, True


def player_binary(repo):
    return (app_path(repo) / "Contents" / "MacOS" / PLAYER_PRODUCT_NAME)


def launch_player(repo, profile=None, popen=None):
    """Start the player and record its pid; returns the pid.

    `profile` is the host path of an individual profile YAML
    (Issue #293): the player reads it through its ``-profile``
    command-line argument (DiffDrivePlayerConfig). Without it the
    player runs on its built-in type defaults, exactly as before.
    The profile is a launch-time input, not a build input, so it
    plays no part in the build record or the skip condition.
    """
    popen = popen or subprocess.Popen
    repo = Path(repo).expanduser()
    binary = player_binary(repo)
    if not binary.is_file():
        raise RuntimeError(f"player binary not found: {binary}")
    argv = [str(binary)]
    if profile is not None:
        argv += ["-profile", str(profile)]
    process = popen(argv, stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL, start_new_session=True)
    pid_file_path(repo).write_text(str(process.pid) + "\n")
    return process.pid


def read_pid(repo):
    path = pid_file_path(Path(repo).expanduser())
    if not path.is_file():
        return None
    try:
        return int(path.read_text().strip())
    except ValueError:
        return None


def pid_alive(pid):
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def wait_settled(pid, settle_sec=DEFAULT_SETTLE_SEC, alive=None,
                 sleep=None):
    """Wait settle_sec while the player must stay alive.

    Returns True when the player survived the whole wait. The
    connection instability right after launch has no external signal
    to poll (the player is a TCP client of an endpoint the container
    side starts later), so the defined check is the fixed wait plus
    aliveness, polled once a second so a crashed player fails fast.
    """
    alive = alive or pid_alive
    sleep = sleep or time.sleep
    waited = 0.0
    while waited < settle_sec:
        if not alive(pid):
            return False
        step = min(1.0, settle_sec - waited)
        sleep(step)
        waited += step
    return alive(pid)


def stop_player(repo, kill=None):
    """Terminate the launched player; returns True if one was stopped."""
    kill = kill or os.kill
    pid = read_pid(repo)
    if pid is None:
        return False
    try:
        kill(pid, 15)
    except OSError:
        stopped = False
    else:
        stopped = True
    try:
        pid_file_path(Path(repo).expanduser()).unlink()
    except OSError:
        pass
    return stopped


def player_info(repo):
    """The player.* values for run_manifest.json (Issue #250)."""
    record = load_build_record(Path(repo).expanduser())
    if record is None:
        return {"commit": None, "scenario": None,
                "unity_version": None, "built_at": None}
    return {"commit": record.get("commit"),
            "scenario": record.get("scenario"),
            "unity_version": record.get("unity_version"),
            "built_at": record.get("built_at")}


def _default_runner(argv, env=None):
    full_env = dict(os.environ)
    if env:
        full_env.update(env)
    return subprocess.run(argv, env=full_env, capture_output=True,
                          text=True)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Build, launch and stop the DDPlayer for a "
                    "scenario (stage-2 design 4).")
    parser.add_argument("--repo", default=DEFAULT_REPO,
                        help="robots-unity-sim clone "
                             f"(default {DEFAULT_REPO})")
    parser.add_argument("--unity", default=None,
                        help="Unity editor binary (default: the "
                             "Hub editor matching ProjectVersion.txt)")
    sub = parser.add_subparsers(dest="command", required=True)
    p_build = sub.add_parser("build", help="build unless skippable")
    p_build.add_argument("--scenario", required=True,
                         choices=SCENARIOS)
    p_build.add_argument("--force", action="store_true",
                         help="build even if the skip condition holds")
    p_launch = sub.add_parser("launch",
                              help="build if needed, launch, settle")
    p_launch.add_argument("--scenario", required=True,
                          choices=SCENARIOS)
    p_launch.add_argument("--force", action="store_true",
                          help="build even if the skip condition holds")
    p_launch.add_argument("--settle-sec", type=float,
                          default=DEFAULT_SETTLE_SEC,
                          help="settle wait after launch "
                               f"(default {DEFAULT_SETTLE_SEC})")
    p_launch.add_argument("--profile", default=None,
                          help="individual profile YAML passed to "
                               "the player as -profile (Issue #293; "
                               "default: the player's type defaults)")
    sub.add_parser("stop", help="stop the launched player")
    sub.add_parser("info", help="print the build record as JSON "
                                "(player.* for run_manifest.json)")
    args = parser.parse_args(argv)
    repo = Path(args.repo).expanduser()
    try:
        if args.command == "build":
            record, built = build_player(repo, args.scenario,
                                         unity=args.unity,
                                         force=args.force)
            print(("built" if built else "build skipped")
                  + f": scenario={record['scenario']} "
                    f"commit={record['commit']}")
            return 0
        if args.command == "launch":
            record, built = build_player(repo, args.scenario,
                                         unity=args.unity,
                                         force=args.force)
            stop_player(repo)
            pid = launch_player(repo, profile=args.profile)
            if not wait_settled(pid, settle_sec=args.settle_sec):
                print(f"player_control: player (pid {pid}) exited "
                      "during the settle wait", file=sys.stderr)
                return 1
            print(("built" if built else "build skipped")
                  + f"; player launched: pid={pid} "
                    f"scenario={record['scenario']} "
                    f"commit={record['commit']}")
            return 0
        if args.command == "stop":
            print("player stopped" if stop_player(repo)
                  else "no launched player recorded")
            return 0
        if args.command == "info":
            print(json.dumps(player_info(repo), indent=2))
            return 0
    except (RuntimeError, ValueError, OSError) as e:
        print(f"player_control: {e}", file=sys.stderr)
        return 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
