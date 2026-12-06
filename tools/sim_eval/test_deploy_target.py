import io
import json
import tarfile
import tempfile
import unittest
from pathlib import Path

from tools.sim_eval.deploy_target import (APT_PACKAGES, DeployError,
                                          deploy, main, resolve_commit)

FULL = "0123456789abcdef0123456789abcdef01234567"
ROS_DIRS = {"/opt/ros/jazzy/share/nav2_bringup",
            "/opt/ros/jazzy/share/rtabmap_slam",
            "/opt/ros/jazzy/share/slam_toolbox"}


class Result:
    def __init__(self, returncode=0, stdout="", stderr=""):
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr


class FakeRunner:
    """Simulates the host git and the container's filesystem state."""

    def __init__(self, dirs=None, running=True, fail_build=False,
                 apt_works=True):
        self.calls = []
        self.dirs = set(dirs) if dirs is not None else (
            {"/tmp/i145", "/ddr_ws", "/ddr_ws/install"} | ROS_DIRS)
        self.running = running
        self.fail_build = fail_build
        self.apt_works = apt_works

    def run(self, argv):
        self.calls.append(list(argv))
        if argv[0] == "git":
            return self._git(argv)
        if "inspect" in argv:
            return Result(0, "true\n") if self.running else Result(1)
        if "cp" in argv:
            return Result(0)
        if "exec" in argv:
            return self._exec(argv)
        raise AssertionError(f"unexpected command: {argv}")

    def _git(self, argv):
        if "rev-parse" in argv:
            ref = argv[-1].split("^{")[0]
            if ref == "missing":
                return Result(1, stderr="fatal: Needed a single revision")
            return Result(0, FULL + "\n")
        if "archive" in argv:
            tar_path = argv[argv.index("-o") + 1]
            with tarfile.open(tar_path, "w") as tar:
                info = tarfile.TarInfo("ros2_ws/src/pkg/package.xml")
                info.size = 0
                tar.addfile(info, io.BytesIO(b""))
            return Result(0)
        raise AssertionError(f"unexpected git command: {argv}")

    def _exec(self, argv):
        rest = argv[argv.index("exec") + 2:]
        if rest[0] == "test":
            return Result(0) if rest[2] in self.dirs else Result(1)
        command = rest[-1]
        if "apt-get" in command:
            if self.apt_works:
                self.dirs |= ROS_DIRS
            return Result(0)
        if "mkdir -p /ddr_ws" in command:
            self.dirs.add("/ddr_ws")
            return Result(0)
        if "i145.staging" in command and "mkdir" in command:
            self.dirs.add("/tmp/i145.staging")
            return Result(0)
        if "mv /tmp/i145.staging /tmp/i145" in command:
            self.dirs.discard("/tmp/i145.staging")
            self.dirs.add("/tmp/i145")
            return Result(0)
        if "cp -a /tmp/i145/ros2_ws/src" in command:
            self.dirs.add("/ddr_ws/src")
            return Result(0)
        if "colcon build" in command:
            if self.fail_build:
                return Result(1, stderr="Failed <<< ddr_navigation")
            self.dirs.add("/ddr_ws/install")
            return Result(0)
        raise AssertionError(f"unexpected exec command: {command}")

    def commands(self):
        return [" ".join(argv) for argv in self.calls]

    def exec_commands(self):
        return [c for c in self.commands() if " exec " in c]


def record_copies(runner):
    """docker cp calls that write the deploy record into the container."""
    return [argv for argv in runner.calls
            if "cp" in argv
            and argv[-1].endswith(":/tmp/deploy_record.json")]


class ResolveCommit(unittest.TestCase):
    def test_resolves_to_full_hash(self):
        runner = FakeRunner()
        self.assertEqual(FULL, resolve_commit("/repo", "abc123", runner))

    def test_missing_commit_fails(self):
        runner = FakeRunner()
        with self.assertRaises(DeployError):
            resolve_commit("/repo", "missing", runner)


class Deploy(unittest.TestCase):
    def test_happy_path(self):
        runner = FakeRunner()
        record = deploy("abc123", "/repo", runner=runner)
        self.assertEqual("ok", record["result"])
        self.assertEqual(FULL, record["target_commit"])
        self.assertIsNone(record["failure_class"])
        joined = "\n".join(runner.commands())
        self.assertIn("colcon build", joined)
        self.assertIn("cp -a /tmp/i145/ros2_ws/src /ddr_ws/src", joined)
        # A healthy container needs no preparation and no apt.
        self.assertNotIn("apt-get", joined)
        step_names = [s["name"] for s in record["steps"]]
        self.assertEqual(
            ["resolve_commit", "check_container", "probe_state",
             "stage_tree", "swap_tree", "sync_workspace_src",
             "build_workspace", "write_record"], step_names)
        # The deploy itself leaves its record in the container, so
        # callers other than the CLI (the session runner) get it too.
        copies = record_copies(runner)
        self.assertEqual(1, len(copies))
        self.assertEqual("rus-ros-jazzy:/tmp/deploy_record.json",
                         copies[0][-1])

    def test_missing_commit_touches_no_container(self):
        runner = FakeRunner()
        with self.assertRaises(DeployError) as ctx:
            deploy("missing", "/repo", runner=runner)
        self.assertFalse(any("docker" in argv for argv in runner.calls))
        self.assertIsNotNone(ctx.exception.record)

    def test_container_not_running_fails(self):
        runner = FakeRunner(running=False)
        with self.assertRaises(DeployError):
            deploy("abc123", "/repo", runner=runner)
        self.assertNotIn("colcon build", "\n".join(runner.commands()))

    def test_recreated_container_is_prepared(self):
        runner = FakeRunner(dirs={"/tmp/i145"})
        record = deploy("abc123", "/repo", runner=runner)
        self.assertEqual("ok", record["result"])
        joined = "\n".join(runner.commands())
        self.assertIn("mkdir -p /ddr_ws", joined)
        for package in APT_PACKAGES:
            self.assertIn(package, joined)
        step_names = [s["name"] for s in record["steps"]]
        self.assertIn("prepare_workspace", step_names)

    def test_unpreparable_container_fails(self):
        runner = FakeRunner(dirs={"/tmp/i145"}, apt_works=False)
        with self.assertRaises(DeployError) as ctx:
            deploy("abc123", "/repo", runner=runner)
        self.assertIn("still missing", str(ctx.exception))
        # The build must not be attempted on an unprepared workspace.
        self.assertNotIn("colcon build", "\n".join(runner.commands()))

    def test_build_failure_is_infrastructure_failure(self):
        runner = FakeRunner(fail_build=True)
        with self.assertRaises(DeployError) as ctx:
            deploy("abc123", "/repo", runner=runner)
        self.assertIn("build_workspace", str(ctx.exception))
        record = ctx.exception.record
        step_names = [s["name"] for s in record["steps"]]
        self.assertNotIn("build_workspace", step_names)
        self.assertEqual("sync_workspace_src", step_names[-1])

    def test_dry_run_touches_no_container(self):
        runner = FakeRunner()
        record = deploy("abc123", "/repo", runner=runner, dry_run=True)
        self.assertEqual("dry_run", record["result"])
        self.assertEqual(FULL, record["target_commit"])
        self.assertFalse(any("docker" in argv for argv in runner.calls))
        self.assertTrue(record["planned_steps"])


class Main(unittest.TestCase):
    def test_success_exit_zero_and_record_file(self):
        runner = FakeRunner()
        with tempfile.TemporaryDirectory() as directory:
            record_path = Path(directory) / "deploy.json"
            code = main(["abc123", "--repo", "/repo",
                         "--record", str(record_path)], runner=runner)
            self.assertEqual(0, code)
            record = json.loads(record_path.read_text())
            self.assertEqual("ok", record["result"])
            self.assertEqual(FULL, record["target_commit"])
            # deploy() wrote the container record; main must not
            # write it a second time.
            self.assertEqual(1, len(record_copies(runner)))

    def test_failure_exit_two_and_infrastructure_class(self):
        runner = FakeRunner()
        with tempfile.TemporaryDirectory() as directory:
            record_path = Path(directory) / "deploy.json"
            code = main(["missing", "--repo", "/repo",
                         "--record", str(record_path)], runner=runner)
            self.assertEqual(2, code)
            record = json.loads(record_path.read_text())
            self.assertEqual("infra_failure", record["result"])
            self.assertEqual("infrastructure", record["failure_class"])
            # The commit never resolved, so there is no record to
            # leave in the container.
            self.assertEqual(0, len(record_copies(runner)))

    def test_failure_after_resolve_records_in_container(self):
        runner = FakeRunner(running=False)
        code = main(["abc123", "--repo", "/repo"], runner=runner)
        self.assertEqual(2, code)
        # The deploy failed after the commit resolved; main leaves
        # the failure record in the container instead.
        self.assertEqual(1, len(record_copies(runner)))


if __name__ == "__main__":
    unittest.main()
