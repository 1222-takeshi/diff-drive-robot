"""Deploy the target revision into the sim container (Issue #262).

Stage-2 design (docs/psim-lsim-stage2-design.md, process (b)): a run
is measured against the revision named by the execution directive's
`target.commit`. Until now, putting that revision in place was manual:
refresh the container-side copy of this repository at /tmp/i145 and
rebuild the /ddr_ws workspace from it. This module is the deploy step
as a tool the stage-2 runner (Issue #264) can call:

1. resolve the requested commit in the host checkout (a commit that
   does not exist fails here, before the container is touched);
2. confirm the shared container rus-ros-jazzy is running (this tool
   never creates, starts, restarts or stops it);
3. probe the container state and, when the workspace is missing
   (the container was recreated), prepare it again: create /ddr_ws
   and, when the ROS packages the workspace build needs are missing,
   reinstall them with apt (the Nav2 set and the other apt-provided
   dependencies of ros2_ws);
4. export the target commit's tree, stage it into the container and
   swap it in as /tmp/i145;
5. replace /ddr_ws/src with the deployed tree's ros2_ws/src and run
   colcon build in /ddr_ws;
6. record the deployment (requested and resolved commit, container,
   time, per-step outcome) as JSON on stdout, optionally in a
   --record file on the host, and in the container at
   /tmp/deploy_record.json, so what is deployed can be checked
   against the run manifest's `target.commit` afterwards.

Every failure here is an infrastructure-side failure in the sense of
the stage-2 design (design 6): the deploy happens before a session
starts, so a failure means no session is started and nothing is
recorded as a run. Failures are reported with exit code 2 (the
repo-wide convention for usage / input / environment errors) and a
record whose `failure_class` is "infrastructure". Only /tmp/i145 and
/ddr_ws inside the container are touched; other tracks share the
container, so nothing else in it is modified.

`--dry-run` resolves the commit and prints the planned steps without
touching the container.
"""

import argparse
import json
import shutil
import subprocess
import sys
import tarfile
import tempfile
from datetime import datetime
from pathlib import Path

DEFAULT_CONTAINER = "rus-ros-jazzy"
CONTAINER_REPO_DIR = "/tmp/i145"
CONTAINER_STAGING_DIR = "/tmp/i145.staging"
CONTAINER_WS_DIR = "/ddr_ws"
CONTAINER_RECORD_PATH = "/tmp/deploy_record.json"
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
# ROS packages the /ddr_ws build needs from /opt/ros (the apt-provided
# dependencies of ros2_ws, e.g. ddr_navigation's nav2_bringup /
# rtabmap_slam / slam_toolbox). Presence is probed by share directory.
REQUIRED_ROS_PACKAGES = ("nav2_bringup", "rtabmap_slam", "slam_toolbox")
APT_PACKAGES = ("ros-jazzy-navigation2", "ros-jazzy-nav2-bringup",
                "ros-jazzy-rtabmap-slam", "ros-jazzy-slam-toolbox")


class DeployError(Exception):
    """An infrastructure-side deploy failure (design 6).

    Carries the partial deploy record so the caller can still report
    which step failed.
    """

    def __init__(self, message, record=None):
        super().__init__(message)
        self.record = record


class SubprocessRunner:
    """Runs commands on the host; tests substitute a fake."""

    def run(self, argv):
        return subprocess.run(argv, capture_output=True, text=True)


def now_iso():
    """Current wall-clock time, ISO 8601 with timezone."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _tail(text, lines=20):
    if not text:
        return ""
    return "\n".join(text.strip().splitlines()[-lines:])


def _checked(result, step, record):
    """Return stdout of a command, or fail the deploy at `step`."""
    if result.returncode != 0:
        detail = _tail(result.stderr) or _tail(result.stdout)
        raise DeployError(f"{step} failed (exit {result.returncode})"
                          + (f": {detail}" if detail else ""), record)
    return result.stdout


def resolve_commit(repo_dir, ref, runner):
    """Resolve `ref` to a full commit hash in the host checkout."""
    result = runner.run(["git", "-C", str(repo_dir), "rev-parse",
                         "--verify", f"{ref}^{{commit}}"])
    if result.returncode != 0:
        raise DeployError(
            f"commit {ref!r} does not exist in {repo_dir}")
    return result.stdout.strip()


def container_running(runner, docker_bin, container):
    """True when the container exists and is running (never started)."""
    result = runner.run([docker_bin, "inspect", "-f",
                         "{{.State.Running}}", container])
    return result.returncode == 0 and result.stdout.strip() == "true"


def probe_state(runner, docker_bin, container, record):
    """Probe /tmp/i145, /ddr_ws and the required ROS packages."""
    checks = {
        "repo_dir": _is_dir(runner, docker_bin, container,
                            CONTAINER_REPO_DIR),
        "ws_dir": _is_dir(runner, docker_bin, container,
                          CONTAINER_WS_DIR),
    }
    checks["ros_packages"] = {
        name: _is_dir(runner, docker_bin, container,
                      f"/opt/ros/jazzy/share/{name}")
        for name in REQUIRED_ROS_PACKAGES
    }
    return checks


def _is_dir(runner, docker_bin, container, path):
    result = runner.run([docker_bin, "exec", container,
                         "test", "-d", path])
    return result.returncode == 0


def _exec(runner, docker_bin, container, command, step, record):
    result = runner.run([docker_bin, "exec", container,
                         "bash", "-c", command])
    return _checked(result, step, record)


def export_tree(repo_dir, commit, dest_dir, runner, record):
    """Export the commit's tree from the host checkout into dest_dir."""
    dest_dir = Path(dest_dir)
    with tempfile.NamedTemporaryFile(suffix=".tar", delete=False) as f:
        tar_path = f.name
    try:
        result = runner.run(["git", "-C", str(repo_dir), "archive",
                             "--format=tar", "-o", tar_path, commit])
        _checked(result, "git archive", record)
        with tarfile.open(tar_path) as tar:
            tar.extractall(dest_dir, filter="data")
    finally:
        Path(tar_path).unlink(missing_ok=True)


def deploy(commit_ref, repo_dir, container=DEFAULT_CONTAINER,
           docker_bin="docker", runner=None, dry_run=False):
    """Deploy `commit_ref` of repo_dir into the container.

    Returns the deploy record on success. Raises DeployError (with
    the partial record attached) on any infrastructure-side failure.
    With dry_run, only the commit is resolved and the record holds
    the planned steps in `planned_steps`; the container is untouched.
    """
    runner = runner if runner is not None else SubprocessRunner()
    repo_dir = Path(repo_dir)
    record = {"tool": "tools.sim_eval.deploy_target",
              "requested_commit": commit_ref,
              "target_commit": None,
              "container": container,
              "deployed_at": None,
              "result": None,
              "failure_class": None,
              "steps": []}

    def done(step):
        record["steps"].append({"name": step, "status": "ok"})

    try:
        record["target_commit"] = resolve_commit(
            repo_dir, commit_ref, runner)
        done("resolve_commit")
        if dry_run:
            record["planned_steps"] = [
                "check_container", "probe_state", "prepare_workspace "
                "(only if the workspace or ROS packages are missing)",
                "stage_tree", "swap_tree", "sync_workspace_src",
                "build_workspace", "write_record"]
            record["result"] = "dry_run"
            return record
        if not container_running(runner, docker_bin, container):
            raise DeployError(
                f"container {container} is not running "
                "(this tool never starts it)", record)
        done("check_container")
        state = probe_state(runner, docker_bin, container, record)
        done("probe_state")
        missing_ros = [name for name, present
                       in state["ros_packages"].items() if not present]
        if not state["ws_dir"] or missing_ros:
            _prepare_workspace(runner, docker_bin, container,
                               missing_ros, record)
            done("prepare_workspace")
            state = probe_state(runner, docker_bin, container, record)
            missing_ros = [name for name, present
                           in state["ros_packages"].items()
                           if not present]
            if missing_ros:
                raise DeployError(
                    "ROS packages still missing after preparation: "
                    + ", ".join(missing_ros), record)
        with tempfile.TemporaryDirectory() as tmp:
            export_tree(repo_dir, record["target_commit"], tmp,
                        runner, record)
            _exec(runner, docker_bin, container,
                  f"rm -rf {CONTAINER_STAGING_DIR} && "
                  f"mkdir -p {CONTAINER_STAGING_DIR}",
                  "stage_tree", record)
            result = runner.run(
                [docker_bin, "cp", f"{tmp}/.",
                 f"{container}:{CONTAINER_STAGING_DIR}"])
            _checked(result, "stage_tree (docker cp)", record)
        done("stage_tree")
        _exec(runner, docker_bin, container,
              f"rm -rf {CONTAINER_REPO_DIR}.prev && "
              f"if [ -d {CONTAINER_REPO_DIR} ]; then "
              f"mv {CONTAINER_REPO_DIR} {CONTAINER_REPO_DIR}.prev; fi && "
              f"mv {CONTAINER_STAGING_DIR} {CONTAINER_REPO_DIR} && "
              f"rm -rf {CONTAINER_REPO_DIR}.prev",
              "swap_tree", record)
        done("swap_tree")
        _exec(runner, docker_bin, container,
              f"rm -rf {CONTAINER_WS_DIR}/src && "
              f"cp -a {CONTAINER_REPO_DIR}/ros2_ws/src "
              f"{CONTAINER_WS_DIR}/src",
              "sync_workspace_src", record)
        done("sync_workspace_src")
        _exec(runner, docker_bin, container,
              f"source {ROS_SETUP} && cd {CONTAINER_WS_DIR} && "
              "colcon build",
              "build_workspace", record)
        done("build_workspace")
        if not _is_dir(runner, docker_bin, container,
                       f"{CONTAINER_WS_DIR}/install"):
            raise DeployError(
                f"{CONTAINER_WS_DIR}/install missing after the build",
                record)
        record["deployed_at"] = now_iso()
        record["result"] = "ok"
        done("write_record")
        # Writing the record into the container is part of the
        # deploy itself (step 6 above), so every caller -- the CLI
        # and the session runner alike -- leaves it there. Best
        # effort: a failed copy does not fail the deploy.
        try:
            write_container_record(runner, docker_bin, container,
                                   record)
        except OSError:
            pass
    except DeployError as e:
        if e.record is None:
            e.record = record
        raise
    except OSError as e:
        raise DeployError(f"host-side failure: {e}", record)
    return record


def _prepare_workspace(runner, docker_bin, container, missing_ros,
                       record):
    """Recreate /ddr_ws and reinstall missing ROS packages."""
    _exec(runner, docker_bin, container,
          f"mkdir -p {CONTAINER_WS_DIR}", "prepare_workspace", record)
    if missing_ros:
        _exec(runner, docker_bin, container,
              "apt-get update && DEBIAN_FRONTEND=noninteractive "
              "apt-get install -y " + " ".join(APT_PACKAGES),
              "prepare_workspace (apt)", record)


def write_container_record(runner, docker_bin, container, record):
    """Copy the deploy record into the container (best effort)."""
    with tempfile.NamedTemporaryFile(
            "w", suffix=".json", delete=False) as f:
        json.dump(record, f, ensure_ascii=False, indent=2)
        tmp_path = f.name
    try:
        runner.run([docker_bin, "cp", tmp_path,
                    f"{container}:{CONTAINER_RECORD_PATH}"])
    finally:
        Path(tmp_path).unlink(missing_ok=True)


def default_repo_dir():
    """The checkout this module belongs to (two levels up)."""
    return Path(__file__).resolve().parents[2]


def main(argv=None, runner=None):
    parser = argparse.ArgumentParser(
        description="Deploy the target revision of diff-drive-robot "
                    "into the sim container (/tmp/i145 and /ddr_ws).")
    parser.add_argument("commit",
                        help="target commit (hash or ref) to deploy")
    parser.add_argument("--container", default=DEFAULT_CONTAINER,
                        help=f"container name (default {DEFAULT_CONTAINER})")
    parser.add_argument("--repo", default=None,
                        help="host checkout of diff-drive-robot "
                             "(default: the checkout this tool is in)")
    parser.add_argument("--docker-bin", default=None,
                        help="docker command (default: docker on PATH)")
    parser.add_argument("--record", default=None,
                        help="also write the deploy record JSON here")
    parser.add_argument("--dry-run", action="store_true",
                        help="resolve the commit and print the plan "
                             "without touching the container")
    args = parser.parse_args(argv)
    runner = runner if runner is not None else SubprocessRunner()
    docker_bin = args.docker_bin or shutil.which("docker") or "docker"
    repo_dir = Path(args.repo) if args.repo else default_repo_dir()
    try:
        record = deploy(args.commit, repo_dir, container=args.container,
                        docker_bin=docker_bin, runner=runner,
                        dry_run=args.dry_run)
        exit_code = 0
    except DeployError as e:
        record = e.record or {"requested_commit": args.commit}
        record["result"] = "infra_failure"
        record["failure_class"] = "infrastructure"
        record["message"] = str(e)
        if record.get("deployed_at") is None:
            record["deployed_at"] = now_iso()
        print(f"deploy_target: {e}", file=sys.stderr)
        exit_code = 2
    print(json.dumps(record, ensure_ascii=False, indent=2))
    if args.record:
        Path(args.record).write_text(
            json.dumps(record, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
    # A successful deploy() writes the record into the container
    # itself; a failed deploy is written here instead, when the
    # target commit could be resolved, so the container still
    # shows what was attempted.
    if exit_code != 0 and not args.dry_run and record.get(
            "target_commit"):
        write_container_record(runner, docker_bin, args.container,
                               record)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
