import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from reevaluate_run import (  # noqa: E402
    build_manifest, check_out_dir, main, resolve_scenario)


def write_run_dir(run_dir, scenario="plain"):
    """A minimal recorded run: stationary poses, no loop closures."""
    run_dir.mkdir(parents=True)
    pose_rows = ["sec,nanosec,x,y,yaw"]
    map_rows = ["sec,nanosec,opt_x,opt_y,opt_yaw,"
                "corr_x,corr_y,corr_yaw"]
    for sec in range(11):
        pose_rows.append(f"{sec},0,0.0,0.0,0.0")
        map_rows.append(f"{sec},0,0.0,0.0,0.0,0.0,0.0,0.0")
    (run_dir / "truth.csv").write_text(
        "\n".join(pose_rows) + "\n", encoding="utf-8")
    (run_dir / "odom.csv").write_text(
        "\n".join(pose_rows) + "\n", encoding="utf-8")
    (run_dir / "map_pose.csv").write_text(
        "\n".join(map_rows) + "\n", encoding="utf-8")
    (run_dir / "info.csv").write_text(
        "sec,nanosec,ref_id,loop_closure_id\n", encoding="utf-8")
    (run_dir / "info_stats.json").write_text("[]", encoding="utf-8")
    (run_dir / "phases.json").write_text(
        json.dumps({"lap2_start": 5.0, "run_end": 10.0}),
        encoding="utf-8")
    (run_dir / "sonar_stamps.csv").write_text(
        "topic,stamp_sec,range_m,tf_fallback\n"
        "/sonar/front,5.000000,1.000000,0\n", encoding="utf-8")
    if scenario is not None:
        (run_dir / "scenario.txt").write_text(
            scenario + "\n", encoding="utf-8")
    return run_dir


class ResolveScenario(unittest.TestCase):
    def test_plain_and_missing(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = write_run_dir(Path(directory) / "run")
            self.assertIsNone(resolve_scenario(run_dir, None))
            (run_dir / "scenario.txt").unlink()
            self.assertIsNone(resolve_scenario(run_dir, None))

    def test_registered_name(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = write_run_dir(Path(directory) / "run",
                                    scenario="obstacles")
            self.assertEqual("obstacles",
                             resolve_scenario(run_dir, None))

    def test_explicit_wins(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = write_run_dir(Path(directory) / "run")
            self.assertEqual("house",
                             resolve_scenario(run_dir, "house"))


class CheckOutDir(unittest.TestCase):
    def test_rejects_run_dir_and_inside(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = Path(directory) / "run"
            run_dir.mkdir()
            with self.assertRaises(ValueError):
                check_out_dir(run_dir, run_dir)
            with self.assertRaises(ValueError):
                check_out_dir(run_dir, run_dir / "reeval")
            check_out_dir(run_dir, Path(directory) / "elsewhere")


class BuildManifest(unittest.TestCase):
    def test_shape(self):
        manifest = build_manifest(
            Path("/runs/i268-run-20261206"), Path("/tmp/out-reeval"),
            None, ["python", "-m", "eval"], 1,
            "2026-12-10T00:00:00+09:00", "2026-12-10T00:01:00+09:00")
        self.assertEqual("out-reeval", manifest["run_id"])
        self.assertEqual("plain", manifest["scenario"]["name"])
        record = manifest["phase_results"][0]
        self.assertEqual("mapping", record["phase"])
        self.assertEqual("eval_mapping.py", record["tool"])
        self.assertEqual(1, record["exit_code"])
        self.assertEqual("mapping_result.json", record["result_file"])
        self.assertEqual("i268-run-20261206",
                         manifest["reevaluation"]["source_run_id"])


class EndToEnd(unittest.TestCase):
    def test_flow_produces_the_record_set(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = write_run_dir(Path(directory) / "i000-run-20000101")
            out_dir = Path(directory) / "reeval-out"
            code = main([str(run_dir), "--out-dir", str(out_dir)])
            self.assertEqual(0, code)
            for name in ("synthetic_grid.pgm", "reconstruction.json",
                         "mapping_result.json", "run_manifest.json",
                         "result_summary.json", "reeval_result.json"):
                self.assertTrue((out_dir / name).is_file(), name)
            record = json.loads(
                (out_dir / "reeval_result.json").read_text(
                    encoding="utf-8"))
            # No loop closures were recorded, so the re-judgement
            # completes with a FAIL verdict in the records.
            self.assertEqual(1, record["eval_exit_code"])
            self.assertFalse(record["overall_pass"])
            # The reconstruction window ends at the phases' run_end.
            self.assertEqual(10.0, record["until"])
            summary = json.loads(
                (out_dir / "result_summary.json").read_text(
                    encoding="utf-8"))
            self.assertEqual("result-summary", summary["format"])
            self.assertEqual(1, summary["version"])
            mapping = [entry for entry in summary["entries"]
                       if entry["evaluation"]["kind"] == "mapping"]
            self.assertEqual(1, len(mapping))
            self.assertEqual("fail", mapping[0]["verdict"]["status"])
            # The recorded run itself was not modified.
            self.assertFalse((run_dir / "mapping_result.json").exists())

    def test_out_dir_inside_run_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = write_run_dir(Path(directory) / "run")
            code = main([str(run_dir), "--out-dir",
                         str(run_dir / "reeval")])
            self.assertEqual(2, code)


if __name__ == "__main__":
    unittest.main()
