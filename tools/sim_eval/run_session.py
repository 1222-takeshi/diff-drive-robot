"""Batch session runner for the registered scenarios (Issue #264).

Stage-2 design (docs/psim-lsim-stage2-design.md, designs 2, 3 and
6): the runner is the Mac-side orchestrator that takes one
execution directive (one YAML file per session, format_version 1
or 2) and runs the registered flow end to end, from outside the
existing run scripts (run_mapping.sh / run_arrival.sh), whose
internals and preflights it does not change:

    validate -> acquire occupancy -> player -> deploy -> mapping
    -> mapping_eval -> arrival -> cleanup -> archive -> release

The steps are the components built for the stage-2 split:
player_control (#261) builds, launches and stops the DDPlayer,
deploy_target (#262) puts the directive's target.commit into the
shared container (rus-ros-jazzy; never created, restarted or
stopped by anything here), sim_occupancy (#263) is the occupancy
record, and the run scripts produce the stage-1 records (RUN_DIR,
phase_results.json, run_manifest.json, result JSONs) exactly as
in manual operation. The directive's player.* / target.commit
values are supplied to the run scripts through the environment,
so the manifest the scripts write carries the directive's values
(design 3).

Connection points left for the follow-up split items:

- mapping_eval (G, #265): mapping_eval_hook(run_id) -> bool.
  main() connects the real hook (make_mapping_eval_hook):
  RealComponents.run_mapping_eval judges the mapping run from
  RUN_DIR's own records and returns the result JSON's
  overall_pass. While no hook is connected (run_session called
  without one) the phase is recorded as "not_connected" and the
  flow proceeds. A connected hook returning False closes the
  gate: arrival is skipped; cleanup and archive still run. A
  hook that raises (the judgement could not be established)
  closes the gate too.
- archive (I, #267): archive_hook(run_id). main() connects
  archive_run.archive_run: the records are copied to the archive
  root and the result summary is generated in the archived copy.
  While no hook is connected (programmatic use) the phase is
  recorded as "not_connected" and the records stay in the
  container's /tmp/<run_id>. A connected hook's return value is
  recorded as the phase's detail.
- retry (H, #266): no hook; H builds on this report and on the
  result JSONs, whose state vocabulary the runner never
  reinterprets. A retry session is an ordinary session whose
  directive is format_version 2 and carries a ``retry`` block
  (of_run_id / root_run_id / reason / attempt); the runner
  records the block in its report and supplies it to the run
  scripts' manifest writing through the environment
  (DDR_RETRY_*), so the new run's run_manifest.json carries the
  lineage (design 6). A ``retry`` block in a format_version 1
  directive is refused: the field belongs to version 2, and
  silently dropping lineage would lose the record.
- bag recording (#296): when the operator sets DDR_RECORD_BAG=1
  in the runner's own environment, the mapping phase also records
  a rosbag2 (MCAP) bag into RUN_DIR/bag (passed through to
  run_mapping.sh as RECORD_BAG=1). The directive format is
  unchanged, and so are the CSV recording and the judgement
  flow; bag_to_eval_input.py converts a recorded bag back into
  the evaluation inputs.
- suite (#290): no hook and no directive field; the suite
  runner (run_suite.py) passes a ``suite`` argument
  ({id, index}) when it runs a session as one element of a
  suite. The runner records it in its report and supplies it to
  the run scripts' manifest writing through the environment
  (DDR_SUITE_*), so the run's run_manifest.json carries the
  suite membership (stage-3 design 1). A standalone session
  passes nothing and its manifest has no ``suite`` block.
- supply (#293): a format_version 2 directive may carry a
  ``player.profile`` (a host path to an individual profile YAML,
  handed to the player as its ``-profile`` argument) and a
  ``params`` mapping (parameter-file kind -> host path) naming
  replacement sim parameter files. Before the mapping phase the
  runner copies the files into the container's run directory
  (/tmp/<run_id>/params/), where they are archived with the
  run's records, and supplies their container paths to the run
  scripts through the environment (DDR_PARAMS_*), which pass
  them to the launches' ``params_file`` arguments. The deployed
  target tree itself is never rewritten. In a format_version 1
  directive the fields are refused rather than silently dropped,
  like the retry block. Unsupplied kinds keep the registered
  defaults, so a directive without the fields runs exactly as
  before.
- sweep (#293): like the suite membership, the suite runner
  passes a ``sweep`` argument ({id, point, parameters}) when it
  runs a session as one grid point of a sweep; the runner
  records it in its report and supplies it to the manifest
  writing through the environment (DDR_SWEEP_*), so the run's
  run_manifest.json carries the sweep block (the sweep's
  identifier and the grid point's parameter values). A
  standalone session passes nothing and its manifest has no
  ``sweep`` block.

Failure handling (design 6): a failure in the player or deploy
step is an infrastructure-side failure -- the session is not
started and nothing is recorded as a run; the report carries
failure_class "infrastructure". The mapping / arrival exit codes
are recorded in the report but never reinterpreted: the result
JSONs stay authoritative for the measurement verdicts. Cleanup
(stopping what the session left in the container, stopping a
player this runner launched, releasing the occupancy) runs once
the occupancy is acquired, whatever happened before it; a cleanup
failure is reported separately from the run's own outcome.

Exit codes: 0 the selected phases completed; 1 refused (the
container is occupied); 2 the directive is invalid (unknown
format_version, scenario mismatch, a commit that does not
exist, ...); 3 infrastructure failure (player / deploy, or
cleanup); 4 aborted (a run phase returned non-zero and the
sequence stopped).

Exercising the runner against the real player and container is
Issue #268 (riding on this runner's first real run); the unit
tests cover the sequencing, validation and failure branches with
fake components. Nothing here changes the run scripts or the
evaluation tools.
"""

import argparse
import json
import os
import re
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from tools.sim_eval import (archive_run, deploy_target,
                            player_control, run_id, scenario_def,
                            sim_occupancy, sweep_params, wall_clock)

FORMAT_VERSION = 2
KNOWN_FORMAT_VERSIONS = (1, 2)
RETRY_REASONS = ("error", "invalid")
SCENARIOS = player_control.SCENARIOS
PHASES = ("player", "deploy", "mapping", "mapping_eval", "arrival",
          "cleanup", "archive")
SESSION_PHASES = ("player", "deploy", "mapping", "mapping_eval",
                  "arrival")
DEFAULT_CONTAINER = deploy_target.DEFAULT_CONTAINER
DEFAULT_HOLDER = "diff-drive-robot runner"
DEFAULT_PLAYER_REPO = player_control.DEFAULT_REPO
DEFAULT_ARCHIVE_ROOT = Path.home() / "workspace" / "ddr-wt"
DEFAULT_EXPECTED_MINUTES = 60.0
CONTAINER_REPO_DIR = deploy_target.CONTAINER_REPO_DIR

EXIT_OK = 0
EXIT_REFUSED = 1
EXIT_INVALID = 2
EXIT_INFRA = 3
EXIT_ABORTED = 4

_ISSUE_REF_RE = re.compile(r"#(\d+)")


def now_iso():
    """Current wall-clock time, ISO 8601 with timezone."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def default_target_repo():
    """The checkout this module belongs to (two levels up)."""
    return Path(__file__).resolve().parents[2]


class DirectiveError(ValueError):
    """The execution directive is invalid; the session never starts."""


@dataclass
class Directive:
    """A validated execution directive (design 3).

    format_version 1 is the original form; format_version 2 adds
    the optional ``retry`` block (design 6, Issue #266), held here
    normalized as {of_run_id, root_run_id, reason, attempt} or
    None for an ordinary (non-retry) session. Format_version 2
    also adds the optional supply fields (Issue #293):
    ``player_profile`` (the player.profile host path, or None)
    and ``params`` (a mapping of parameter-file kind to host
    path, or None), the session-side supply a sweep substitutes.
    """

    format_version: int
    scenario: str
    target_ref: str        # target.commit as written in the directive
    target_commit: str     # resolved full hash in the target repo
    player_commit: str     # resolved full hash in the player repo
    player_scenario: str
    phases: tuple = PHASES
    run_id: str = None
    memo: str = None
    retry: dict = None
    player_profile: str = None
    params: dict = None


# --- Directive loading and validation -------------------------------


def load_directive(path):
    """Read an execution directive YAML file into a dict."""
    import yaml

    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError as e:
        raise DirectiveError(f"cannot read directive {path}: {e}")
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise DirectiveError(f"{path}: invalid YAML: {e}")
    if not isinstance(data, dict):
        raise DirectiveError(f"{path}: not an execution directive "
                             "(expected a mapping)")
    return data


def _require(mapping, key, where):
    value = mapping.get(key)
    if value is None:
        raise DirectiveError(f"{where}.{key}: required")
    return value


def _validate_phases(raw):
    if raw is None:
        return PHASES
    if not isinstance(raw, list) or not raw:
        raise DirectiveError("phases: must be a non-empty list")
    unknown = [p for p in raw if p not in PHASES]
    if unknown:
        raise DirectiveError(
            f"phases: unknown phase(s) {unknown}; vocabulary is "
            f"{list(PHASES)}")
    return tuple(p for p in PHASES if p in raw)


def _validate_run_id(raw):
    return run_id.validate_run_id(raw, DirectiveError)


def _validate_retry(raw, version):
    """Validate the retry block (format_version 2, design 6).

    Returns the normalized block {of_run_id, root_run_id, reason,
    attempt}, or None when the directive is not a retry. The block
    exists only in format_version 2: in a version 1 directive it
    is refused rather than silently dropped, because the block is
    the lineage record of the new run.
    """
    block = raw.get("retry")
    if block is None:
        return None
    if version < 2:
        raise DirectiveError(
            "retry: the retry block belongs to format_version 2; "
            "refusing to drop the lineage by reading this as "
            "version 1")
    if not isinstance(block, dict):
        raise DirectiveError("retry: required mapping with "
                             "of_run_id and reason")
    of_run_id = block.get("of_run_id")
    if of_run_id is None:
        raise DirectiveError("retry.of_run_id: required")
    of_run_id = _validate_run_id(of_run_id)
    reason = block.get("reason")
    if reason not in RETRY_REASONS:
        raise DirectiveError(
            f"retry.reason: {reason!r} is not one of "
            f"{list(RETRY_REASONS)} (only an error or invalid run "
            "is retried; design 6)")
    attempt = block.get("attempt", 1)
    if isinstance(attempt, bool) or not isinstance(attempt, int) \
            or attempt < 1:
        raise DirectiveError(
            f"retry.attempt: a positive integer (1 for the first "
            f"retry); got {attempt!r}")
    root_run_id = block.get("root_run_id")
    if root_run_id is not None:
        root_run_id = _validate_run_id(root_run_id)
    else:
        root_run_id = of_run_id
    return {"of_run_id": of_run_id, "root_run_id": root_run_id,
            "reason": reason, "attempt": attempt}


def _validate_supply_file(value, where):
    """A supplied file (profile / parameter file) must exist."""
    if not isinstance(value, str) or not value.strip():
        raise DirectiveError(
            f"{where}: a path to an existing file; got {value!r}")
    if not Path(value).expanduser().is_file():
        raise DirectiveError(
            f"{where}: no such file: {value}")
    return value


def _validate_player_profile(player, version):
    """Validate player.profile (format_version 2, Issue #293).

    The individual profile the player is launched with. Like the
    retry block, the field belongs to format_version 2: in a
    version 1 directive it is refused rather than silently
    dropped, because the profile decides what the player runs.
    """
    profile = player.get("profile")
    if profile is None:
        return None
    if version < 2:
        raise DirectiveError(
            "player.profile: the profile supply belongs to "
            "format_version 2; refusing to drop it by reading "
            "this as version 1")
    return _validate_supply_file(profile, "player.profile")


def _validate_params(raw, version):
    """Validate the params supply (format_version 2, Issue #293).

    A mapping of parameter-file kind (base_driver / rtabmap /
    synthetic_grid / go_to_goal) to the host path of the
    replacement file. Kinds not named keep the deployed defaults.
    Returns the normalized mapping, or None when unsupplied.
    """
    block = raw.get("params")
    if block is None:
        return None
    if version < 2:
        raise DirectiveError(
            "params: the parameter-file supply belongs to "
            "format_version 2; refusing to drop it by reading "
            "this as version 1")
    if not isinstance(block, dict):
        raise DirectiveError(
            "params: required mapping of parameter-file kind to "
            "file path")
    params = {}
    for kind, value in block.items():
        if kind not in sweep_params.PARAMS_KINDS:
            raise DirectiveError(
                f"params.{kind}: unknown parameter-file kind "
                f"(known: {list(sweep_params.PARAMS_KINDS)})")
        params[kind] = _validate_supply_file(value, f"params.{kind}")
    return params or None


def generate_run_id(scenario, memo, exists, today=None):
    """The default run_id (design 3): the existing naming practice.

    <prefix>-run-<YYYYMMDD>, where the prefix is i<issue number>
    when the memo names an issue (#145 style), else the scenario
    name. A name that is already used gets a numeric suffix (-2,
    -3, ...). `exists(run_id)` reports names already taken.
    """
    today = today or datetime.now().astimezone()
    prefix = scenario
    if memo:
        match = _ISSUE_REF_RE.search(str(memo))
        if match:
            prefix = f"i{match.group(1)}"
    base = f"{prefix}-run-{today.strftime('%Y%m%d')}"
    candidate = base
    suffix = 2
    while exists(candidate):
        candidate = f"{base}-{suffix}"
        suffix += 1
    return candidate


def validate_directive(raw, components):
    """Validate a raw directive against both repositories.

    `components` supplies resolve_commit(repo, ref) and
    run_id_exists(run_id). Returns a Directive with resolved
    commits and the final run_id.
    """
    version = raw.get("format_version")
    if isinstance(version, bool) or not isinstance(version, int):
        raise DirectiveError(
            f"format_version: required, an integer (known: "
            f"{list(KNOWN_FORMAT_VERSIONS)}); got {version!r}")
    if version not in KNOWN_FORMAT_VERSIONS:
        raise DirectiveError(
            f"format_version: unknown version {version} (known: "
            f"{list(KNOWN_FORMAT_VERSIONS)}); refusing to "
            "reinterpret it")
    scenario = _require(raw, "scenario", "directive")
    if scenario not in SCENARIOS:
        raise DirectiveError(
            f"scenario: {scenario!r} is not one of {list(SCENARIOS)}")
    if scenario != "plain":
        path = Path(__file__).resolve().parent / "scenarios" / f"{scenario}.yaml"
        try:
            doc = scenario_def.load(path)
        except ValueError as exc:
            raise DirectiveError(f"scenario {scenario}: {exc}") from exc
        errors = scenario_def.validate(doc)
        if errors:
            raise DirectiveError(f"scenario {scenario}: " + "; ".join(errors))
        unsupported = scenario_def.unsupported_features(doc)
        if unsupported:
            raise DirectiveError(f"scenario {scenario}: unsupported features "
                                 + ", ".join(sorted(unsupported)))
    target = raw.get("target")
    if not isinstance(target, dict):
        raise DirectiveError("target: required mapping with commit")
    target_ref = _require(target, "commit", "target")
    player = raw.get("player")
    if not isinstance(player, dict):
        raise DirectiveError("player: required mapping with commit "
                             "and scenario")
    player_ref = _require(player, "commit", "player")
    player_scenario = _require(player, "scenario", "player")
    if player_scenario != scenario:
        raise DirectiveError(
            f"player.scenario ({player_scenario!r}) must equal "
            f"scenario ({scenario!r}): the registered flow builds "
            "the player for the run's scenario")
    target_commit = components.resolve_commit(
        components.target_repo, str(target_ref))
    if target_commit is None:
        raise DirectiveError(
            f"target.commit: {target_ref!r} does not exist in "
            f"{components.target_repo}")
    player_commit = components.resolve_commit(
        components.player_repo, str(player_ref))
    if player_commit is None:
        raise DirectiveError(
            f"player.commit: {player_ref!r} does not exist in "
            f"{components.player_repo}")
    head = components.resolve_commit(components.player_repo, "HEAD")
    if head != player_commit:
        raise DirectiveError(
            f"player.commit: {player_ref!r} resolves to "
            f"{player_commit}, but the player repo HEAD is {head}; "
            "the player is built from the checkout, so check out "
            "the requested commit first (the runner does not move "
            "the checkout)")
    phases = _validate_phases(raw.get("phases"))
    memo = raw.get("memo")
    retry = _validate_retry(raw, version)
    player_profile = _validate_player_profile(player, version)
    params = _validate_params(raw, version)
    run_id = raw.get("run_id")
    if run_id is not None:
        run_id = _validate_run_id(run_id)
    else:
        run_id = generate_run_id(
            scenario, memo,
            lambda candidate: components.run_id_exists(candidate))
    return Directive(format_version=version, scenario=scenario,
                     target_ref=str(target_ref),
                     target_commit=target_commit,
                     player_commit=player_commit,
                     player_scenario=player_scenario, phases=phases,
                     run_id=run_id, memo=memo, retry=retry,
                     player_profile=player_profile, params=params)


# --- Components -------------------------------------------------------


class InfraError(RuntimeError):
    """An infrastructure-side failure in a runner component."""


@dataclass
class RealComponents:
    """The real components: the stage-2 tools and docker exec.

    Every method is a thin wrapper; the sequencing logic in
    run_session is what the unit tests exercise, through fakes
    with the same method set.
    """

    target_repo: Path = field(default_factory=default_target_repo)
    player_repo: Path = field(
        default_factory=lambda: Path(DEFAULT_PLAYER_REPO).expanduser())
    container: str = DEFAULT_CONTAINER
    docker_bin: str = "docker"
    occupancy_file: str = str(sim_occupancy.DEFAULT_FILE)
    archive_root: Path = DEFAULT_ARCHIVE_ROOT
    settle_sec: float = player_control.DEFAULT_SETTLE_SEC
    sleep: object = time.sleep

    # -- git ------------------------------------------------------
    def resolve_commit(self, repo, ref):
        """Full hash of ref in repo, or None when it does not exist."""
        result = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--verify",
             f"{ref}^{{commit}}"],
            capture_output=True, text=True)
        if result.returncode != 0:
            return None
        return result.stdout.strip() or None

    def run_id_exists(self, run_id):
        return (Path(self.archive_root) / run_id).exists()

    # -- occupancy --------------------------------------------------
    def occupancy_acquire(self, scenario, run_id, expected_minutes):
        started = sim_occupancy.now_iso()
        expected_end = sim_occupancy.expected_end_at(
            started, expected_minutes)
        return sim_occupancy.acquire(
            self.occupancy_file, DEFAULT_HOLDER, scenario, run_id,
            expected_end, started_at=started)

    def occupancy_release(self, run_id):
        return sim_occupancy.release(self.occupancy_file,
                                     run_id=run_id)

    # -- player -----------------------------------------------------
    def player_launch(self, scenario, profile=None):
        """Build (unless skippable), launch and settle the player.

        `profile` is the host path of an individual profile YAML
        supplied by the directive (Issue #293); the player reads
        it through its -profile argument. None keeps the player's
        built-in type defaults, exactly as before.
        """
        try:
            record, built = player_control.build_player(
                self.player_repo, scenario)
        except (RuntimeError, ValueError, OSError) as e:
            error = InfraError(f"player build failed: {e}")
            error.build = getattr(e, "build", None) or {
                "timing": wall_clock.finish(), "steps": []}
            raise error
        current_build = {
            "timing": record.get("timing") if built else wall_clock.finish(),
            "steps": record.get("steps", []) if built else [],
        }
        try:
            player_control.stop_player(self.player_repo)
            try:
                pid = player_control.launch_player(
                    self.player_repo, profile=profile)
            except (RuntimeError, OSError) as e:
                raise InfraError(f"player launch failed: {e}")
            if not player_control.wait_settled(
                    pid, settle_sec=self.settle_sec):
                raise InfraError(
                    f"player (pid {pid}) exited during the settle wait")
            return {"build_record": record, "built": built, "pid": pid,
                    "info": player_control.player_info(self.player_repo),
                    "build": current_build}
        except Exception as e:
            e.build = current_build
            raise

    def player_stop(self):
        return player_control.stop_player(self.player_repo)

    # -- deploy -----------------------------------------------------
    def deploy(self, commit):
        return deploy_target.deploy(
            commit, Path(self.target_repo), container=self.container,
            docker_bin=self.docker_bin)

    # -- archive ------------------------------------------------------
    def archive(self, run_id):
        """Archive the run's records and generate the summary.

        The archive phase (Issue #267), delegated to archive_run
        with this component set's container, docker binary and
        archive root. Raises archive_run.ArchiveError on failure,
        which the runner records as the archive phase's own outcome,
        separate from the run's verdict.
        """
        return archive_run.archive_run(
            run_id, container=self.container,
            archive_root=self.archive_root, docker_bin=self.docker_bin)

    # -- supply (Issue #293) ------------------------------------------
    def _docker_cp(self, host_path, container_path):
        result = subprocess.run(
            [self.docker_bin, "cp", str(host_path),
             f"{self.container}:{container_path}"],
            capture_output=True, text=True)
        return result.returncode, result.stdout, result.stderr

    def supply_files(self, run_id, profile=None, params=None):
        """Copy the supplied files into the run's container dir.

        The files land in /tmp/<run_id>/params/ -- inside the run
        directory, so the archive keeps the exact files the run
        used -- and their container paths are returned as
        {"profile": path or None, "params": {kind: path}}. The
        player reads the profile from the host path; the copy
        here is the run's record of it. The parameter files are
        read by the launches from the returned paths (the run
        scripts receive them as DDR_PARAMS_*). Raises InfraError
        when a copy fails: a session that cannot run with the
        supplied values must not silently run with the defaults.
        """
        container_dir = f"/tmp/{run_id}/params"
        returncode, _out, err = self._docker_exec(
            ["mkdir", "-p", container_dir])
        if returncode != 0:
            raise InfraError(
                f"supply: cannot create {container_dir}: "
                f"{err.strip()}")
        supplied = {"profile": None, "params": {}}
        copies = []
        if profile is not None:
            copies.append(("profile", profile,
                           f"{container_dir}/profile.yaml"))
        for kind, host_path in (params or {}).items():
            copies.append((kind, host_path,
                           f"{container_dir}/{kind}.yaml"))
        for kind, host_path, container_path in copies:
            returncode, _out, err = self._docker_cp(
                host_path, container_path)
            if returncode != 0:
                raise InfraError(
                    f"supply: cannot copy the {kind} file "
                    f"{host_path} into the container: {err.strip()}")
            if kind == "profile":
                supplied["profile"] = container_path
            else:
                supplied["params"][kind] = container_path
        return supplied

    # -- container-side run scripts ---------------------------------
    def _docker_exec(self, argv, env=None):
        command = [self.docker_bin, "exec"]
        for key, value in (env or {}).items():
            command += ["-e", f"{key}={value}"]
        command += [self.container] + argv
        result = subprocess.run(command, capture_output=True,
                                text=True)
        return result.returncode, result.stdout, result.stderr

    def _run_script(self, script, env):
        argv = ["bash", f"{CONTAINER_REPO_DIR}/tools/sim_eval/{script}"]
        returncode, _out, _err = self._docker_exec(argv, env=env)
        return returncode

    def run_mapping(self, run_id, scenario, manifest_env):
        env = {"RUN_DIR": f"/tmp/{run_id}", "SCENARIO": scenario,
               "KEEP_STACK": "1"}
        env.update(manifest_env)
        if os.environ.get("DDR_RECORD_BAG") == "1":
            # Opt-in rosbag2 (MCAP) recording of the mapping phase
            # (Issue #296): an operator-side switch in the runner's
            # environment, passed through to the run script. The
            # directive format is unchanged.
            env["RECORD_BAG"] = "1"
        return self._run_script("run_mapping.sh", env)

    def run_arrival(self, run_id, scenario, env=None):
        argv_env = {"RUN_DIR": f"/tmp/{run_id}", "SCENARIO": scenario}
        argv_env.update(env or {})
        return self._run_script("run_arrival.sh", argv_env)

    # -- mapping evaluation (G, #265) ------------------------------
    def _container_python(self, argv):
        """Run a python -m command in the container repo dir.

        The run scripts cd to CONTAINER_REPO_DIR before their
        python -m calls; the runner's own container-side tool
        calls do the same, so module resolution matches.
        """
        command = "cd {} && {}".format(
            CONTAINER_REPO_DIR, shlex.join(argv))
        return self._docker_exec(["bash", "-c", command])

    def run_mapping_eval(self, run_id, scenario):
        """Judge the mapping run of /tmp/<run_id> (design 7).

        eval_mapping runs on the run's own records only -- the
        synthetic grid PGM included, snapshotted into RUN_DIR by
        run_mapping.sh (Issue #258) -- and writes its result to
        the fixed name mapping_result.json (the Issue #252
        convention). The phase exit code is recorded in
        phase_results.json and the manifest refreshed, mirroring
        the run scripts; the recording is best effort and never
        changes the verdict. Returns True only when the result
        JSON's overall_pass is true: the result JSON is
        authoritative, not the exit code. Raises RuntimeError
        when the judgement cannot be established (eval exit
        code 2, or no readable result JSON) -- a gate that
        cannot answer does not open. The judgement itself is
        unchanged, and stays re-runnable offline against the
        same records.
        """
        run_dir = f"/tmp/{run_id}"
        argv = ["python3", "-m", "tools.sim_eval.eval_mapping",
                "--truth", f"{run_dir}/truth.csv",
                "--odom", f"{run_dir}/odom.csv",
                "--map-pose", f"{run_dir}/map_pose.csv",
                "--info", f"{run_dir}/info",
                "--grid", f"{run_dir}/synthetic_grid.pgm",
                "--phases", f"{run_dir}/phases.json"]
        if scenario != "plain":
            argv += ["--scenario", scenario]
        argv += ["--out", f"{run_dir}/mapping_result.json"]
        returncode, _out, err = self._container_python(argv)
        self._container_python(
            ["python3", "-m", "tools.sim_eval.record_phase_result",
             f"{run_dir}/phase_results.json",
             "--phase", "mapping_eval",
             "--tool", "tools.sim_eval.eval_mapping",
             "--command", " ".join(argv),
             "--exit-code", str(returncode),
             "--result-file", "mapping_result.json"])
        self._container_python(
            ["python3", "-m", "tools.sim_eval.write_run_manifest",
             run_dir, "--scenario", scenario,
             "--phase", "mapping_eval"])
        if returncode not in (0, 1):
            raise RuntimeError(
                f"eval_mapping exited {returncode}: {err.strip()}")
        rc, out, _err = self._docker_exec(
            ["cat", f"{run_dir}/mapping_result.json"])
        if rc != 0:
            raise RuntimeError(
                "eval_mapping produced no readable "
                "mapping_result.json")
        try:
            result = json.loads(out)
        except ValueError as e:
            raise RuntimeError(
                f"mapping_result.json is not valid JSON: {e}")
        return result.get("overall_pass") is True

    # -- cleanup ------------------------------------------------------
    # The kill patterns are the run scripts' own (cleanup_nodes in
    # run_mapping.sh, the arrival teardown in run_arrival.sh),
    # reused verbatim: full command lines, never a bare "ros2
    # launch", which would match unrelated processes.
    KILL_PATTERNS = (
        "lib/ddr_base_driver/base_driver_node",
        "lib/rtabmap_slam/rtabmap",
        "lib/ddr_navigation/synthetic_grid_node",
        "lib/ddr_navigation/go_to_goal_node",
        "tools.sim_eval.record",
        "tools.sim_eval.drive_mapping",
        "tools.sim_eval.verify_arrival",
        "tools.sim_eval.drive_arrival_probe",
        "ros2 launch ddr_bringup sim.launch.py",
        "ros2 launch ddr_navigation",
    )
    CHECK_PATTERN = ("base_driver_node|rtabmap_slam/rtabmap|"
                     "synthetic_grid_node|go_to_goal_node|"
                     "tools.sim_eval.drive_mapping|"
                     "tools.sim_eval.verify_arrival|"
                     "tools.sim_eval.drive_arrival_probe")

    def cleanup_container(self):
        """Stop what a session leaves behind; verify nothing remains.

        Returns {"ok": bool, "remaining": [process lines],
        "detail": str}. pkill's own exit code is not an outcome
        (1 only means nothing matched); the pgrep check afterwards
        is the verdict, mirroring the run scripts' preflights.
        """
        for pattern in self.KILL_PATTERNS:
            self._docker_exec(["pkill", "-9", "-f", pattern])
        self.sleep(2)
        returncode, stdout, stderr = self._docker_exec(
            ["pgrep", "-af", self.CHECK_PATTERN])
        if returncode == 0:
            remaining = [line for line in stdout.splitlines()
                         if line.strip()]
            return {"ok": not remaining, "remaining": remaining,
                    "detail": "leftover sim processes remain"}
        if returncode == 1:
            # pgrep exits 1 with empty stderr on "no match"; a
            # failure of the exec itself (no such container ...)
            # also exits 1 but writes stderr (same reading as the
            # pre-run container check).
            if stderr.strip():
                return {"ok": False, "remaining": [],
                        "detail": f"pgrep check failed (exit "
                                  f"{returncode}): {stderr.strip()}"}
            return {"ok": True, "remaining": [],
                    "detail": "no sim processes remain"}
        return {"ok": False, "remaining": [],
                "detail": f"pgrep check failed (exit {returncode}): "
                          f"{stderr.strip()}"}


# --- Session sequencing -----------------------------------------------


def _phase_entry(phase, status, exit_code=None, detail=None, *,
                 started=None):
    return {"phase": phase, "status": status, "exit_code": exit_code,
            "detail": detail, "timing": wall_clock.finish(started)}


def _normalize_suite(suite):
    """Normalize the suite membership argument (None: standalone).

    The suite runner (run_suite.py) is the only caller that
    passes one; the shape is the manifest's ``suite`` block
    ({id, index}, stage-3 design 1). A malformed value is a
    caller error, not a directive problem, so it raises
    ValueError instead of producing an invalid-session report.
    """
    if suite is None:
        return None
    if not isinstance(suite, dict):
        raise ValueError(f"suite: expected a mapping {{id, index}}; "
                         f"got {suite!r}")
    suite_id = suite.get("id")
    if not isinstance(suite_id, str) or not suite_id.strip():
        raise ValueError(f"suite.id: a non-empty string; "
                         f"got {suite_id!r}")
    index = suite.get("index")
    if isinstance(index, bool) or not isinstance(index, int) \
            or index < 0:
        raise ValueError(f"suite.index: a non-negative integer; "
                         f"got {index!r}")
    return {"id": suite_id, "index": index}


def _normalize_sweep(sweep):
    """Normalize the sweep argument (None: not a sweep point).

    The suite runner (run_suite.py) is the only caller that
    passes one; the shape is the manifest's ``sweep`` block
    ({id, point, parameters}, stage-3 design 2). A malformed
    value is a caller error, not a directive problem, so it
    raises ValueError instead of producing an invalid-session
    report.
    """
    if sweep is None:
        return None
    if not isinstance(sweep, dict):
        raise ValueError(f"sweep: expected a mapping {{id, point, "
                         f"parameters}}; got {sweep!r}")
    sweep_id = sweep.get("id")
    if not isinstance(sweep_id, str) or not sweep_id.strip():
        raise ValueError(f"sweep.id: a non-empty string; "
                         f"got {sweep_id!r}")
    point = sweep.get("point")
    if not isinstance(point, str) or not point.strip():
        raise ValueError(f"sweep.point: a non-empty string (the "
                         f"grid point identifier); got {point!r}")
    parameters = sweep.get("parameters")
    if not isinstance(parameters, dict) or not parameters:
        raise ValueError(f"sweep.parameters: a non-empty mapping "
                         f"of parameter name to value; "
                         f"got {parameters!r}")
    for name, value in parameters.items():
        if isinstance(value, bool) \
                or isinstance(value, (int, float, str)):
            continue
        raise ValueError(f"sweep.parameters[{name!r}]: value "
                         f"{value!r} is not a scalar")
    return {"id": sweep_id, "point": point,
            "parameters": dict(parameters)}


# The environment variables the run scripts read for the supplied
# parameter files (Issue #293): each names the container path of
# the run's copy of that kind's file.
SUPPLY_ENV = {"base_driver": "DDR_PARAMS_BASE_DRIVER",
              "rtabmap": "DDR_PARAMS_RTABMAP",
              "synthetic_grid": "DDR_PARAMS_SYNTHETIC_GRID",
              "go_to_goal": "DDR_PARAMS_GO_TO_GOAL"}


def _supply_env(supplied):
    """The DDR_PARAMS_* env for a supply_files result."""
    env = {}
    for kind, container_path in (supplied or {}).get(
            "params", {}).items():
        env[SUPPLY_ENV[kind]] = container_path
    return env


def _manifest_env(directive, player_result, suite=None, sweep=None):
    """The values the run scripts' manifest writing reads (design 3)."""
    env = {"DDR_TARGET_COMMIT": directive.target_commit}
    info = (player_result or {}).get("info") or {}
    supplied = {"PLAYER_COMMIT": info.get("commit"),
                "PLAYER_SCENARIO": info.get("scenario"),
                "PLAYER_UNITY_VERSION": info.get("unity_version"),
                "PLAYER_BUILT_AT": info.get("built_at")}
    env.update({k: v for k, v in supplied.items() if v is not None})
    if directive.retry:
        # The lineage of a retry run (design 6): the manifest the
        # run scripts write carries it as the retry block.
        env.update({
            "DDR_RETRY_OF_RUN_ID": directive.retry["of_run_id"],
            "DDR_RETRY_ROOT_RUN_ID": directive.retry["root_run_id"],
            "DDR_RETRY_REASON": directive.retry["reason"],
            "DDR_RETRY_ATTEMPT": str(directive.retry["attempt"]),
        })
    if suite is not None:
        # The suite membership of a suite element (stage-3
        # design 1): the manifest the run scripts write carries
        # it as the suite block.
        env.update({
            "DDR_SUITE_ID": suite["id"],
            "DDR_SUITE_INDEX": str(suite["index"]),
        })
    if sweep is not None:
        # The sweep membership of a grid point (stage-3 design
        # 2): the manifest the run scripts write carries it as
        # the sweep block, with the point's parameter values.
        env.update({
            "DDR_SWEEP_ID": sweep["id"],
            "DDR_SWEEP_POINT": sweep["point"],
            "DDR_SWEEP_PARAMETERS": json.dumps(
                sweep["parameters"], ensure_ascii=False),
        })
    return env


def run_session(raw_directive, components, mapping_eval_hook=None,
                archive_hook=None,
                expected_minutes=DEFAULT_EXPECTED_MINUTES,
                log=None, suite=None, sweep=None):
    """Run one session; return (exit_code, report).

    mapping_eval_hook(run_id) -> bool and archive_hook(run_id)
    are the connection points for G (#265) and I (#267); both
    default to None (not connected). `log` receives progress
    lines (default: stderr). `suite` is the suite membership
    ({id, index}) when the suite runner (run_suite.py, #290)
    runs this session as one element of a suite; it is recorded
    in the report and supplied to the manifest writing, and is
    None for a standalone session. `sweep` is the sweep
    membership ({id, point, parameters}) when the suite runner
    runs this session as one grid point of a sweep (Issue #293);
    it is recorded and supplied the same way, and is None
    otherwise.
    """
    suite = _normalize_suite(suite)
    sweep = _normalize_sweep(sweep)
    log = log or (lambda line: print(line, file=sys.stderr))
    report = {"tool": "tools.sim_eval.run_session",
              "started_at": now_iso(), "result": None,
              "failure_class": None, "phases": [], "cleanup": None}
    if suite is not None:
        report["suite"] = suite
    if sweep is not None:
        report["sweep"] = sweep
    try:
        directive = validate_directive(raw_directive, components)
    except DirectiveError as e:
        report["result"] = "invalid"
        report["detail"] = str(e)
        report["finished_at"] = now_iso()
        return EXIT_INVALID, report
    report["run_id"] = directive.run_id
    report["scenario"] = directive.scenario
    report["target_commit"] = directive.target_commit
    report["player_commit"] = directive.player_commit
    if directive.retry:
        report["retry"] = directive.retry
    if directive.player_profile is not None \
            or directive.params is not None:
        report["supply"] = {"profile": directive.player_profile,
                            "params": directive.params}
    report["phases_selected"] = list(directive.phases)
    phases = directive.phases
    log(f"run_session: run_id={directive.run_id} "
        f"scenario={directive.scenario} "
        f"target={directive.target_commit[:8]} "
        f"player={directive.player_commit[:8]}")

    acquired = False
    if any(p in phases for p in SESSION_PHASES):
        try:
            document = components.occupancy_acquire(
                directive.scenario, directive.run_id,
                expected_minutes)
        except sim_occupancy.OccupiedError as e:
            report["result"] = "refused"
            report["detail"] = ("container already occupied; "
                                "not starting")
            report["occupancy"] = sim_occupancy.describe(e.document)
            report["finished_at"] = now_iso()
            return EXIT_REFUSED, report
        except Exception as e:
            # A broken occupancy record (unknown version, unreadable
            # file) is never read as "free": refuse with an error.
            report["result"] = "error"
            report["detail"] = f"occupancy record: {e}"
            report["finished_at"] = now_iso()
            return EXIT_INVALID, report
        acquired = True
        report["occupancy"] = document

    exit_code = EXIT_OK
    sequence_ok = True
    player_started = False
    player_result = None
    supply_env = {}
    try:
        if "player" in phases:
            started = wall_clock.start()
            try:
                player_result = components.player_launch(
                    directive.scenario,
                    profile=directive.player_profile)
                player_started = True
                entry = _phase_entry(
                    "player", "ok", started=started,
                    detail={"built": player_result.get("built"),
                            "pid": player_result.get("pid")})
                entry["build"] = player_result.get("build") or {
                    "timing": wall_clock.finish(), "steps": []}
            except Exception as e:
                entry = _phase_entry(
                    "player", "failed", detail=str(e), started=started)
                entry["build"] = getattr(e, "build", None) or {
                    "timing": wall_clock.finish(), "steps": []}
                report["result"] = "infra_failure"
                report["failure_class"] = "infrastructure"
                exit_code = EXIT_INFRA
                sequence_ok = False
            report["phases"].append(entry)
        if sequence_ok and "deploy" in phases:
            started = wall_clock.start()
            try:
                record = components.deploy(directive.target_commit)
                report["phases"].append(_phase_entry(
                    "deploy", "ok", started=started,
                    detail={"deployed_commit":
                            record.get("target_commit"),
                            "deployed_at": record.get("deployed_at"),
                            "steps": record.get("steps")}))
            except Exception as e:
                report["phases"].append(_phase_entry(
                    "deploy", "failed", detail=str(e),
                    started=started))
                report["result"] = "infra_failure"
                report["failure_class"] = "infrastructure"
                exit_code = EXIT_INFRA
                sequence_ok = False
        if sequence_ok and (directive.player_profile is not None
                            or directive.params is not None) \
                and any(p in phases for p in ("mapping", "arrival")):
            # The supply step (Issue #293): copy the supplied
            # files into the run's container directory before a
            # run phase reads them. A failure here is an
            # infrastructure failure -- running on with the
            # defaults would silently change what is measured.
            started = wall_clock.start()
            try:
                supplied = components.supply_files(
                    directive.run_id,
                    profile=directive.player_profile,
                    params=directive.params)
            except Exception as e:
                report["phases"].append(_phase_entry(
                    "supply", "failed", detail=str(e),
                    started=started))
                report["result"] = "infra_failure"
                report["failure_class"] = "infrastructure"
                exit_code = EXIT_INFRA
                sequence_ok = False
            else:
                supply_env = _supply_env(supplied)
                report["phases"].append(_phase_entry(
                    "supply", "ok", detail=supplied, started=started))
                report["supply"].update(
                    {"container": supplied})
        if sequence_ok and "mapping" in phases:
            started = wall_clock.start()
            try:
                env = _manifest_env(directive, player_result,
                                    suite=suite, sweep=sweep)
                env.update(supply_env)
                rc = components.run_mapping(
                    directive.run_id, directive.scenario, env)
            except Exception as e:
                report["phases"].append(_phase_entry(
                    "mapping", "failed", detail=str(e),
                    started=started))
                rc = None
            else:
                report["phases"].append(_phase_entry(
                    "mapping", "ok" if rc == 0 else "failed",
                    exit_code=rc, started=started))
            if rc != 0:
                # The stack the arrival phase attaches to is not
                # there; the sequence stops. The mapping outcome
                # itself is judged from the run's records, not here.
                report["result"] = "aborted"
                exit_code = EXIT_ABORTED
                sequence_ok = False
        if sequence_ok and "mapping_eval" in phases:
            if mapping_eval_hook is None:
                report["phases"].append(_phase_entry(
                    "mapping_eval", "not_connected",
                    detail="no hook connected (Issue #265); the "
                           "mapping verdict is not gating arrival"))
            else:
                started = wall_clock.start()
                try:
                    verdict = mapping_eval_hook(directive.run_id)
                except Exception as e:
                    # A gate that cannot answer does not open.
                    report["phases"].append(_phase_entry(
                        "mapping_eval", "failed", detail=str(e),
                        started=started))
                    verdict = False
                else:
                    report["phases"].append(_phase_entry(
                        "mapping_eval", "ok", started=started,
                        detail={"verdict": "pass" if verdict
                                else "fail"}))
                if not verdict:
                    sequence_ok = False
                    if "arrival" in phases:
                        report["phases"].append(_phase_entry(
                            "arrival", "skipped",
                            detail="mapping_eval gate: mapping did "
                                   "not pass"))
        if sequence_ok and "arrival" in phases:
            started = wall_clock.start()
            try:
                rc = components.run_arrival(directive.run_id,
                                            directive.scenario,
                                            supply_env)
                report["phases"].append(_phase_entry(
                    "arrival", "ok" if rc == 0 else "failed",
                    exit_code=rc, started=started))
            except Exception as e:
                report["phases"].append(_phase_entry(
                    "arrival", "failed", detail=str(e),
                    started=started))
        if report["result"] is None:
            report["result"] = "completed"
    finally:
        # Cleanup and release always run once the occupancy is
        # acquired (design 2): the next session's preflight must
        # find a clean process table whatever happened above.
        cleanup = {"container": None, "player_stopped": None}
        if acquired:
            started = wall_clock.start()
            try:
                cleanup["container"] = components.cleanup_container()
            except Exception as e:
                cleanup["container"] = {
                    "ok": False, "remaining": [], "detail": str(e)}
            if player_started:
                try:
                    cleanup["player_stopped"] = components.player_stop()
                except Exception as e:
                    cleanup["player_stopped"] = False
                    cleanup["player_error"] = str(e)
            cleanup["timing"] = wall_clock.finish(started)
            if "archive" in phases:
                if archive_hook is None:
                    report["phases"].append(_phase_entry(
                        "archive", "not_connected",
                        detail="no hook connected (Issue #267); "
                               "records stay in the container's "
                               f"/tmp/{directive.run_id}"))
                else:
                    started = wall_clock.start()
                    try:
                        detail = archive_hook(directive.run_id)
                    except Exception as e:
                        report["phases"].append(_phase_entry(
                            "archive", "failed", detail=str(e),
                            started=started))
                    else:
                        report["phases"].append(_phase_entry(
                            "archive", "ok", detail=detail,
                            started=started))
            report["cleanup"] = cleanup
            container_cleanup = cleanup.get("container") or {}
            if container_cleanup.get("ok") is False:
                # Reported separately from the run's own outcome
                # (design 6); the exit code still flags it.
                report["cleanup_failed"] = True
                if exit_code == EXIT_OK:
                    exit_code = EXIT_INFRA
            try:
                components.occupancy_release(directive.run_id)
            except Exception as e:
                report["release_error"] = str(e)
    report["finished_at"] = now_iso()
    return exit_code, report


def make_mapping_eval_hook(components, scenario):
    """The real mapping_eval hook (G, #265), connected by main().

    The scenario comes from the directive as loaded; run_session
    validates the directive before any phase runs, so an invalid
    scenario never reaches the hook.
    """
    def hook(run_id):
        return components.run_mapping_eval(run_id, scenario)
    return hook


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Run one registered sim session from an "
                    "execution directive (stage-2 design 2/3).")
    parser.add_argument("directive",
                        help="execution directive YAML "
                             "(format_version 1 or 2)")
    parser.add_argument("--container", default=DEFAULT_CONTAINER,
                        help=f"container name (default "
                             f"{DEFAULT_CONTAINER})")
    parser.add_argument("--target-repo", default=None,
                        help="host checkout of diff-drive-robot "
                             "(default: the checkout this tool is in)")
    parser.add_argument("--player-repo", default=DEFAULT_PLAYER_REPO,
                        help="robots-unity-sim clone "
                             f"(default {DEFAULT_PLAYER_REPO})")
    parser.add_argument("--occupancy-file",
                        default=str(sim_occupancy.DEFAULT_FILE),
                        help="occupancy record file (default "
                             f"{sim_occupancy.DEFAULT_FILE})")
    parser.add_argument("--archive-root", default=str(
                            DEFAULT_ARCHIVE_ROOT),
                        help="run archive root, for run_id "
                             f"collision checks (default "
                             f"{DEFAULT_ARCHIVE_ROOT})")
    parser.add_argument("--expected-minutes", type=float,
                        default=DEFAULT_EXPECTED_MINUTES,
                        help="expected session duration recorded in "
                             "the occupancy (an estimate the holder "
                             "extends as needed, not a limit; "
                             f"default {DEFAULT_EXPECTED_MINUTES})")
    parser.add_argument("--settle-sec", type=float,
                        default=player_control.DEFAULT_SETTLE_SEC,
                        help="player settle wait after launch "
                             f"(default "
                             f"{player_control.DEFAULT_SETTLE_SEC})")
    parser.add_argument("--docker-bin", default="docker",
                        help="docker command (default docker)")
    parser.add_argument("--report", default=None,
                        help="also write the session report JSON "
                             "to this path")
    args = parser.parse_args(argv)
    components = RealComponents(
        target_repo=Path(args.target_repo) if args.target_repo
        else default_target_repo(),
        player_repo=Path(args.player_repo).expanduser(),
        container=args.container, docker_bin=args.docker_bin,
        occupancy_file=args.occupancy_file,
        archive_root=Path(args.archive_root).expanduser(),
        settle_sec=args.settle_sec)
    try:
        raw = load_directive(args.directive)
    except DirectiveError as e:
        report = {"tool": "tools.sim_eval.run_session",
                  "result": "invalid", "detail": str(e)}
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return EXIT_INVALID
    scenario = raw.get("scenario")
    mapping_eval_hook = None
    if isinstance(scenario, str):
        mapping_eval_hook = make_mapping_eval_hook(
            components, scenario)
    exit_code, report = run_session(
        raw, components, mapping_eval_hook=mapping_eval_hook,
        archive_hook=components.archive,
        expected_minutes=args.expected_minutes)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if args.report:
        Path(args.report).write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
