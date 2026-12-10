import json
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tools.sim_eval import player_control as pc

COMMIT = "a" * 40
OTHER_COMMIT = "b" * 40
NOW = datetime(2026, 12, 6, 12, 0, tzinfo=timezone.utc)


def make_repo(directory, version="6000.0.85f1"):
    repo = Path(directory) / "robots-unity-sim"
    project_settings = repo / "unity" / "ProjectSettings"
    project_settings.mkdir(parents=True)
    (project_settings / "ProjectVersion.txt").write_text(
        f"m_EditorVersion: {version}\n")
    return repo


def make_app(repo):
    binary = pc.player_binary(repo)
    binary.parent.mkdir(parents=True, exist_ok=True)
    binary.write_text("fake player")
    return pc.app_path(repo)


class FakeRunner:
    """Records invocations; git returns COMMIT, Unity succeeds and
    (optionally) produces the app bundle."""

    def __init__(self, repo, create_app=True, fail_on=None):
        self.repo = repo
        self.create_app = create_app
        self.fail_on = fail_on
        self.calls = []

    def __call__(self, argv, env=None):
        self.calls.append((list(argv), dict(env or {})))
        if argv[0] == "git":
            return SimpleNamespace(returncode=0, stdout=COMMIT + "\n")
        if self.fail_on and any(self.fail_on in arg for arg in argv):
            return SimpleNamespace(returncode=1, stdout="")
        if any(arg.endswith("BuildMacPlayer") for arg in argv) \
                and self.create_app:
            make_app(self.repo)
        return SimpleNamespace(returncode=0, stdout="")

    def unity_methods(self):
        return [argv[-3] for argv, _ in self.calls if argv[0] != "git"]


class UnityVersion(unittest.TestCase):
    def test_reads_project_version(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            self.assertEqual("6000.0.85f1", pc.unity_version(repo))

    def test_default_editor_path_uses_version(self):
        path = pc.default_unity_editor("6000.0.85f1")
        self.assertIn("6000.0.85f1", str(path))
        self.assertTrue(str(path).endswith("MacOS/Unity"))


class NeedsBuild(unittest.TestCase):
    def test_no_record_needs_build(self):
        self.assertTrue(pc.needs_build(None, COMMIT, "plain", True))

    def test_missing_app_needs_build(self):
        record = {"commit": COMMIT, "scenario": "plain"}
        self.assertTrue(pc.needs_build(record, COMMIT, "plain", False))

    def test_same_commit_and_scenario_skips(self):
        record = {"commit": COMMIT, "scenario": "house"}
        self.assertFalse(pc.needs_build(record, COMMIT, "house", True))

    def test_different_commit_or_scenario_rebuilds(self):
        record = {"commit": COMMIT, "scenario": "plain"}
        self.assertTrue(pc.needs_build(record, OTHER_COMMIT, "plain", True))
        self.assertTrue(pc.needs_build(record, COMMIT, "house", True))


class BuildPlayer(unittest.TestCase):
    def build(self, repo, runner, **kwargs):
        return pc.build_player(repo, "obstacles", runner=runner,
                               now=lambda: NOW, **kwargs)

    def test_builds_scene_then_player_and_records(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo)
            with patch("time.monotonic", side_effect=[0, 1, 3, 4, 7, 8]):
                record, built = self.build(repo, runner)
            self.assertTrue(built)
            self.assertEqual(
                ["Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildScene",
                 "Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildMacPlayer"],
                runner.unity_methods())
            scene_env = runner.calls[1][1]
            self.assertEqual("obstacles", scene_env.get("DD_SCENARIO"))
            self.assertEqual(COMMIT, record["commit"])
            self.assertEqual("obstacles", record["scenario"])
            self.assertEqual("6000.0.85f1", record["unity_version"])
            self.assertEqual(NOW.isoformat(), record["built_at"])
            self.assertEqual(str(pc.app_path(repo)), record["app"])
            expected_timing = {"clock": "wall", "started_at": NOW.isoformat(),
                               "finished_at": NOW.isoformat(), "duration_sec": 8}
            self.assertEqual(expected_timing, record["timing"])
            self.assertEqual([
                {"name": name, "status": "ok", "exit_code": 0,
                 "timing": dict(expected_timing, duration_sec=duration)}
                for name, duration in [("BuildScene", 2), ("BuildMacPlayer", 3)]
            ], record["steps"])
            saved = json.loads(pc.build_record_path(repo).read_text())
            self.assertEqual(record, saved)

    def test_second_build_is_skipped(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo)
            self.build(repo, runner)
            calls_after_first = len(runner.calls)
            record, built = self.build(repo, runner)
            self.assertFalse(built)
            self.assertEqual(calls_after_first + 1, len(runner.calls))

    def test_force_rebuilds(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo)
            self.build(repo, runner)
            _, built = self.build(repo, runner, force=True)
            self.assertTrue(built)

    def test_scene_failure_stops_before_player_build(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo, fail_on="BuildScene")
            with self.assertRaises(RuntimeError) as failure:
                self.build(repo, runner)
            build = failure.exception.build
            self.assertEqual(["BuildScene"],
                             [step["name"] for step in build["steps"]])
            step = build["steps"][0]
            self.assertEqual(("failed", 1), (step["status"], step["exit_code"]))
            self.assertGreaterEqual(step["timing"]["duration_sec"], 0)
            self.assertGreaterEqual(build["timing"]["duration_sec"],
                                    step["timing"]["duration_sec"])
            self.assertEqual(
                ["Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildScene"],
                runner.unity_methods())
            self.assertIsNone(pc.load_build_record(repo))

    def test_player_failure_keeps_both_attempted_steps(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo, fail_on="BuildMacPlayer")
            with self.assertRaises(RuntimeError) as failure:
                self.build(repo, runner)
            self.assertEqual(
                [("BuildScene", "ok", 0), ("BuildMacPlayer", "failed", 1)],
                [(s["name"], s["status"], s["exit_code"])
                 for s in failure.exception.build["steps"]])

    def test_old_build_record_without_timing_still_skips(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            make_app(repo)
            old = {"commit": COMMIT, "scenario": "obstacles",
                   "unity_version": "6000.0.85f1",
                   "built_at": NOW.isoformat(),
                   "app": str(pc.app_path(repo))}
            pc.write_build_record(repo, old)
            record, built = self.build(repo, FakeRunner(repo))
            self.assertFalse(built)
            self.assertEqual(old, record)
            self.assertEqual(
                {"commit": COMMIT, "scenario": "obstacles",
                 "unity_version": "6000.0.85f1",
                 "built_at": NOW.isoformat()},
                pc.player_info(repo))

    def test_missing_app_after_build_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo, create_app=False)
            with self.assertRaises(RuntimeError) as failure:
                self.build(repo, runner)
            self.assertEqual(["BuildScene", "BuildMacPlayer"],
                             [s["name"]
                              for s in failure.exception.build["steps"]])


class FakeProcess:
    def __init__(self, pid):
        self.pid = pid


class LaunchAndStop(unittest.TestCase):
    def test_launch_writes_pid_file(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            make_app(repo)
            pid = pc.launch_player(repo, popen=lambda argv, **kw: FakeProcess(4242))
            self.assertEqual(4242, pid)
            self.assertEqual(4242, pc.read_pid(repo))

    def test_launch_without_app_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            with self.assertRaises(RuntimeError):
                pc.launch_player(repo, popen=lambda argv, **kw: FakeProcess(1))

    def test_launch_passes_a_supplied_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            make_app(repo)
            launched = []

            def popen(argv, **kwargs):
                launched.append(list(argv))
                return FakeProcess(4242)

            pc.launch_player(repo, profile="/tmp/profiles/unit-2.yaml",
                             popen=popen)
            self.assertEqual(
                [[str(pc.player_binary(repo)), "-profile",
                  "/tmp/profiles/unit-2.yaml"]], launched)

    def test_launch_without_a_profile_keeps_the_plain_argv(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            make_app(repo)
            launched = []

            def popen(argv, **kwargs):
                launched.append(list(argv))
                return FakeProcess(4242)

            pc.launch_player(repo, popen=popen)
            self.assertEqual([[str(pc.player_binary(repo))]], launched)

    def test_stop_kills_recorded_pid_and_clears_file(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            make_app(repo)
            pc.launch_player(repo, popen=lambda argv, **kw: FakeProcess(777))
            killed = []
            self.assertTrue(pc.stop_player(repo, kill=lambda p, s: killed.append((p, s))))
            self.assertEqual([(777, 15)], killed)
            self.assertIsNone(pc.read_pid(repo))

    def test_stop_without_pid_file_is_false(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            self.assertFalse(pc.stop_player(repo, kill=lambda p, s: None))


class WaitSettled(unittest.TestCase):
    def test_surviving_the_wait_is_settled(self):
        sleeps = []
        self.assertTrue(pc.wait_settled(1, settle_sec=3.0,
                                        alive=lambda pid: True,
                                        sleep=sleeps.append))
        self.assertEqual([1.0, 1.0, 1.0], sleeps)

    def test_dying_during_the_wait_is_not_settled(self):
        states = iter([True, False])
        self.assertFalse(pc.wait_settled(1, settle_sec=5.0,
                                         alive=lambda pid: next(states),
                                         sleep=lambda s: None))


class PlayerInfo(unittest.TestCase):
    def test_info_without_record_is_nulls(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            self.assertEqual({"commit": None, "scenario": None,
                              "unity_version": None, "built_at": None},
                             pc.player_info(repo))

    def test_info_reads_the_build_record(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            runner = FakeRunner(repo)
            pc.build_player(repo, "plain", runner=runner, now=lambda: NOW)
            info = pc.player_info(repo)
            self.assertEqual(COMMIT, info["commit"])
            self.assertEqual("plain", info["scenario"])
            self.assertEqual("6000.0.85f1", info["unity_version"])
            self.assertEqual(NOW.isoformat(), info["built_at"])


class Scenarios(unittest.TestCase):
    def test_probe_scenarios_are_buildable(self):
        self.assertEqual(("plain", "obstacles", "house", "dynamic",
                          "dynamic_probe", "dynamic_crossing_probe",
                          "dynamic_clear"),
                         pc.SCENARIOS)


class Main(unittest.TestCase):
    def test_info_subcommand_prints_json(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = make_repo(directory)
            self.assertEqual(0, pc.main(["--repo", str(repo), "info"]))



if __name__ == "__main__":
    unittest.main()
