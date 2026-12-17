import ast
import io
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from tools.sim_eval import preflight_check as pc
from tools.sim_eval import run_session, sim_occupancy

START = "2026-12-17T10:00:00+09:00"
FUTURE = "2999-01-01T00:00:00+09:00"
PAST = "2026-12-17T10:30:00+09:00"
CLEAN_PS = "  101 /sbin/launchd\n  202 /usr/bin/python3 -m x\n"


def write(path, **over):
    doc = {"format_version": 1, "holder": "h", "scenario": "plain",
           "run_id": "r1", "started_at": START, "expected_end_at": FUTURE,
           "state": "occupied", "released_at": None, "note": None,
           "history": []}
    doc.update(over)
    Path(path).write_text(json.dumps(doc), encoding="utf-8")


class FakeRun:
    """Synthetic command runner; records every argv it is given."""

    def __init__(self, ps=(0, CLEAN_PS, ""), pgrep=(1, "", "")):
        self.ps, self.pgrep, self.calls = ps, pgrep, []

    def __call__(self, argv):
        self.calls.append(list(argv))
        return self.ps if argv[0] == "ps" else self.pgrep


class Base(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.file = self.dir / "sim-occupancy.json"
        # Condition 5 compares with the default; never read the real one.
        patch = mock.patch.object(sim_occupancy, "DEFAULT_FILE", self.file)
        patch.start()
        self.addCleanup(patch.stop)

    def main(self, run, *args):
        out = io.StringIO()
        code = pc.main(["--file", str(self.file), "--json", *args],
                       run=run, out=out)
        data = json.loads(out.getvalue())
        self.assertEqual(code, data["exit_code"])
        return code, {i["id"]: i["status"] for i in data["items"]}

    def status(self, check, *args):
        return check(*args)["status"]


MIN = ("--planned-minutes", "120", "--registered-minutes", "120")


class OccupancyTests(Base):
    def test_released_passes_occupied_and_stale_fail(self):
        write(self.file, state="released", released_at=PAST)
        self.assertEqual(self.status(pc.check_occupancy_free, self.file),
                         pc.PASS)
        write(self.file)
        self.assertEqual(self.status(pc.check_occupancy_free, self.file),
                         pc.FAIL)
        write(self.file, expected_end_at=PAST)
        item = pc.check_occupancy_free(self.file)
        self.assertEqual(item["status"], pc.FAIL)
        self.assertIn("stale", item["detail"])

    def test_broken_or_missing_never_read_as_free(self):
        check = pc.check_occupancy_free
        self.assertEqual(self.status(check, self.file), pc.ERROR)  # absent
        for text in ("{not json", "[]", "", json.dumps({"x": 1})):
            self.file.write_text(text, encoding="utf-8")
            self.assertEqual(self.status(check, self.file), pc.ERROR, text)
        for over in ({"format_version": 9}, {"state": "garbage"},
                     {"state": None}):
            write(self.file, **over)
            self.assertEqual(self.status(check, self.file), pc.ERROR, over)
        self.assertEqual(self.status(check, self.dir), pc.ERROR)  # a dir

    def test_occupied_with_unreadable_end_is_fail_not_crash(self):
        for bad in (None, "soon", 5):
            write(self.file, expected_end_at=bad)
            self.assertEqual(
                self.status(pc.check_occupancy_free, self.file), pc.FAIL)
            self.assertEqual(
                self.status(pc.check_own_run, self.file, "r1"), pc.ERROR)
        doc = json.loads(self.file.read_text())
        del doc["expected_end_at"]
        self.file.write_text(json.dumps(doc))
        self.assertEqual(self.status(pc.check_occupancy_free, self.file),
                         pc.FAIL)


class ProcessTests(Base):
    def test_host_matches_fail(self):
        for line in ("1 /Applications/Unity/Editor/Unity.app/x -batchmode",
                     "2 /x/DDPlayer.app/Contents/MacOS/DDPlayer",
                     "3 /r/bin/Runner.Worker spawnclient 1 2"):
            run = FakeRun(ps=(0, CLEAN_PS + line + "\n", ""))
            self.assertEqual(self.status(pc.check_host_processes, run),
                             pc.FAIL, line)

    def test_host_listener_and_lowercase_paths_do_not_match(self):
        ps = CLEAN_PS + "7 /x/actions-runners/robots-unity-sim/Runner.Listener\n"
        self.assertEqual(
            self.status(pc.check_host_processes, FakeRun(ps=(0, ps, ""))),
            pc.PASS)

    def test_host_own_process_is_not_a_hit_but_others_are(self):
        me = os.getpid()
        own = f"{me} python3 -m preflight_check --file /Unity/DDPlayer\n"
        self.assertEqual(self.status(
            pc.check_host_processes, FakeRun(ps=(0, CLEAN_PS + own, ""))),
            pc.PASS)
        other = own.replace(str(me), str(me + 1), 1)
        self.assertEqual(self.status(
            pc.check_host_processes, FakeRun(ps=(0, CLEAN_PS + other, ""))),
            pc.FAIL)

    def test_host_clean_pass_and_unavailable_error(self):
        self.assertEqual(self.status(pc.check_host_processes, FakeRun()),
                         pc.PASS)
        for bad in ((1, "", "denied"), (0, "", ""), (127, "", "no ps")):
            self.assertEqual(
                self.status(pc.check_host_processes, FakeRun(ps=bad)),
                pc.ERROR)

    def test_container_uses_run_session_pattern(self):
        run = FakeRun()
        self.assertEqual(
            self.status(pc.check_container_processes, run, "c1", "docker"),
            pc.PASS)
        self.assertEqual(run.calls, [[
            "docker", "exec", "c1", "pgrep", "-af",
            run_session.RealComponents.CHECK_PATTERN]])

    def test_container_leftover_fails_and_infra_is_error(self):
        left = FakeRun(pgrep=(0, "55 ros2 launch go_to_goal_node\n", ""))
        self.assertEqual(
            self.status(pc.check_container_processes, left, "c", "d"),
            pc.FAIL)
        for bad in ((1, "", "Error: No such container: c"),
                    (125, "", "daemon down"), (127, "", "OSError"),
                    (2, "", ""), (0, "", ""), (1, "noise", "")):
            self.assertEqual(self.status(
                pc.check_container_processes, FakeRun(pgrep=bad), "c", "d"),
                pc.ERROR, bad)


class PlanAndRunTests(Base):
    def test_plan(self):
        d = sim_occupancy.DEFAULT_FILE
        self.assertEqual(self.status(pc.check_plan, d, 120, 120), pc.PASS)
        self.assertEqual(self.status(pc.check_plan, d, 60, 120), pc.FAIL)
        self.assertEqual(
            self.status(pc.check_plan, self.dir / "other.json", 120, 120),
            pc.FAIL)

    def test_own_run(self):
        write(self.file)
        self.assertEqual(self.status(pc.check_own_run, self.file, "r1"),
                         pc.PASS)
        self.assertEqual(self.status(pc.check_own_run, self.file, "x"),
                         pc.FAIL)
        write(self.file, state="released")
        self.assertEqual(self.status(pc.check_own_run, self.file, "r1"),
                         pc.FAIL)
        write(self.file, expected_end_at=PAST)
        self.assertEqual(self.status(pc.check_own_run, self.file, "r1"),
                         pc.FAIL)
        self.file.write_text("junk", encoding="utf-8")
        self.assertEqual(self.status(pc.check_own_run, self.file, "r1"),
                         pc.ERROR)


class MainTests(Base):
    def test_machine_pass_is_exit_4_never_0_and_not_go(self):
        write(self.file, state="released")
        code, st = self.main(FakeRun(), *MIN)
        self.assertEqual(code, 4)
        self.assertEqual([st[n] for n in (1, 2, 3, 5)], [pc.PASS] * 4)
        self.assertEqual((st[4], st[7]), (pc.MANUAL, pc.MANUAL))
        self.assertEqual(st[6], pc.NOT_CHECKED)
        out = io.StringIO()
        pc.main(["--file", str(self.file), *MIN], run=FakeRun(), out=out)
        self.assertIn("NOT a go signal", out.getvalue())
        self.assertIn("[MANUAL", out.getvalue())

    def test_precedence_fail_then_error_then_pending(self):
        write(self.file)
        code, st = self.main(FakeRun(pgrep=(125, "", "x")), *MIN)
        self.assertEqual((code, st[1], st[3]), (1, pc.FAIL, pc.ERROR))
        write(self.file, state="released")
        code, _ = self.main(FakeRun(pgrep=(125, "", "x")), *MIN)
        self.assertEqual(code, 3)

    def test_one_failure_does_not_hide_the_others(self):
        write(self.file, state="released")
        run = FakeRun(ps=(0, CLEAN_PS + "9 /x/Unity\n", ""),
                      pgrep=(0, "5 base_driver_node\n", ""))
        code, st = self.main(run, "--planned-minutes", "60",
                             "--registered-minutes", "120")
        self.assertEqual(code, 1)
        self.assertEqual([st[n] for n in (1, 2, 3, 5)],
                         [pc.PASS, pc.FAIL, pc.FAIL, pc.FAIL])

    def test_minutes_required_in_pre_run_mode(self):
        for args in ((), ("--planned-minutes", "120"),
                     ("--registered-minutes", "120")):
            with self.assertRaises(SystemExit) as ctx, \
                    mock.patch("sys.stderr", io.StringIO()):
                pc.main(["--file", str(self.file), *args], run=FakeRun())
            self.assertEqual(ctx.exception.code, 2)

    def test_crashing_check_is_error_not_traceback(self):
        write(self.file, state="released")
        code, st = self.main(lambda argv: None, *MIN)  # not a 3-tuple
        self.assertEqual((code, st[2], st[3]), (3, pc.ERROR, pc.ERROR))

    def test_run_id_mode_reads_only_condition_6(self):
        write(self.file)
        run = FakeRun()
        code, st = self.main(run, "--run-id", "r1")
        self.assertEqual((run.calls, code, st[6]), ([], 4, pc.PASS))
        self.assertEqual([st[n] for n in (1, 2, 3, 5)],
                         [pc.NOT_CHECKED] * 4)
        code, st = self.main(run, "--run-id", "lost")
        self.assertEqual((code, st[6]), (1, pc.FAIL))


class ReadOnlyTests(Base):
    def snapshot(self):
        return (self.file.read_bytes(), self.file.stat().st_mtime_ns,
                sorted(p.name for p in self.dir.iterdir()))

    def test_file_and_directory_unchanged_in_every_mode(self):
        for doc in ({"state": "occupied"},
                    {"state": "occupied", "expected_end_at": PAST},
                    {"state": "released"}):
            write(self.file, **doc)
            before = self.snapshot()
            self.main(FakeRun(), *MIN)
            self.main(FakeRun(), "--run-id", "r1")
            self.assertEqual(self.snapshot(), before)
        self.file.write_text("{broken", encoding="utf-8")
        before = self.snapshot()
        self.main(FakeRun(), *MIN)
        self.assertEqual(self.snapshot(), before)

    def test_only_read_commands_are_issued(self):
        write(self.file, state="released")
        run = FakeRun()
        self.main(run, *MIN)
        self.assertEqual(len(run.calls), 2)
        self.assertEqual(run.calls[0], ["ps", "-axo", "pid=,command="])
        self.assertEqual(run.calls[1][:5],
                         ["docker", "exec", run_session.DEFAULT_CONTAINER,
                          "pgrep", "-af"])

    def test_no_write_or_kill_path_in_module(self):
        tree = ast.parse(Path(pc.__file__).read_text(encoding="utf-8"))
        names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
        names |= {n.attr for n in ast.walk(tree)
                  if isinstance(n, ast.Attribute)}
        names |= {a.name for n in ast.walk(tree)
                  if isinstance(n, (ast.Import, ast.ImportFrom))
                  for a in n.names}
        forbidden = {"acquire", "release", "update_expected_end",
                     "save_record", "write_text", "write_bytes", "open",
                     "replace", "unlink", "remove", "rename", "kill",
                     "killpg", "signal", "cleanup_container"}
        self.assertEqual(names & forbidden, set())
        strings = {n.value for n in ast.walk(tree)
                   if isinstance(n, ast.Constant)
                   and isinstance(n.value, str)}
        self.assertFalse({"pkill", "kill", "acquire", "release"} & strings)

    def test_nothing_else_imports_the_checker(self):
        root = Path(pc.__file__).parents[2]
        users = [p for p in (root / "tools").rglob("*.py")
                 if "preflight_check" in p.read_text(encoding="utf-8")
                 and not p.name.endswith("preflight_check.py")]
        self.assertEqual(users, [])


if __name__ == "__main__":
    unittest.main()
