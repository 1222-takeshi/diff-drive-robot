import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

from tools.sim_eval.arrival_odom_coverage import main, observe


class ArrivalOdomCoverageTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def csv(self, name, milliseconds, trials=None):
        header = "sec,nanosec,x,y,yaw\n"
        if trials is not None:
            header = "trial," + header
        lines = []
        for i, ms in enumerate(milliseconds):
            sec, remainder = divmod(ms, 1000)
            prefix = "" if trials is None else f"{trials[i]},"
            lines.append(f"{prefix}{sec},{remainder * 1000000},0,0,0\n")
        (self.root / name).write_text(header + "".join(lines), encoding="utf-8")

    def odom(self, *ms):
        self.csv("arrival_odom.csv", ms)

    def test_missing_and_empty_odom(self):
        for present in (False, True):
            if present:
                self.odom()
            with self.subTest(present=present):
                odom = observe(self.root)["odom"]
                self.assertIs(odom["present"], present)
                self.assertEqual(odom["rows"], 0)
                self.assertIsNone(odom["first_stamp_s"])
                self.assertEqual(odom["gaps_at_least_timeout"], [])

    def result(self, data):
        (self.root / "arrival_result.json").write_text(data, encoding="utf-8")

    def test_missing_and_empty_odom_leave_terminal_indeterminate(self):
        self.csv("arrival_truth.csv", [0, 100], [1, 1])
        self.result('{"trials": [{"timing": {"start_stamp_s": 0, "end_stamp_s": 1}}]}')
        for present in (False, True):
            if present:
                self.odom()
            with self.subTest(present=present):
                report = observe(self.root)
                self.assertIs(report["odom"]["present"], present)
                trial, = report["trials"]
                for interval in (report["truth"]["range"], trial):
                    self.assertTrue(interval["indeterminate_terminal"])
                    self.assertEqual(interval["odom_rows_within"], 0)

    def test_skipped_result_trials_keep_usable_intervals(self):
        self.odom(0, 100, 200)
        self.csv("arrival_truth.csv", [0, 200], [9, 9])
        cases = [
            ("7", "trial_not_object"),
            ('{}', "timing_missing_or_not_object"),
            ('{"timing": []}', "timing_missing_or_not_object"),
            ('{"timing": {"start_stamp_s": 0}}', "stamp_missing_or_not_number"),
            ('{"timing": {"start_stamp_s": "0", "end_stamp_s": 1}}',
             "stamp_missing_or_not_number"),
            ('{"timing": {"start_stamp_s": false, "end_stamp_s": 1}}',
             "stamp_missing_or_not_number"),
            ('{"timing": {"start_stamp_s": 2, "end_stamp_s": 1}}', "start_after_end"),
            ('{"timing": {"start_stamp_s": 0, "end_stamp_s": 1e9999}}',
             "stamp_not_finite"),
            ('{"timing": {"start_stamp_s": -1e999999999, "end_stamp_s": 1}}',
             "stamp_not_finite"),
        ]
        usable = '{"index": 4, "timing": {"start_stamp_s": 0, "end_stamp_s": 0.1}}'
        self.result('{"trials": [%s]}' % ", ".join([usable] + [c[0] for c in cases]))
        report = observe(self.root)
        self.assertEqual([t["index"] for t in report["trials"]], [4])
        self.assertEqual(report["result_trial_diagnostics"], [
            {"position": position, "index": position, "reason": reason}
            for position, (_, reason) in enumerate(cases, 1)
        ])

    def test_all_result_trials_skipped_falls_back_to_truth(self):
        self.csv("arrival_truth.csv", [0, 200], [9, 9])
        self.result('{"trials": [{"index": 4}]}')
        report = observe(self.root)
        self.assertEqual([t["index"] for t in report["trials"]], [9])
        self.assertEqual(report["result_trial_diagnostics"], [
            {"position": 0, "index": 4, "reason": "timing_missing_or_not_object"},
        ])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main([str(self.root)]), 0)

    def test_unexpected_result_structure(self):
        self.assertEqual(observe(self.root)["result_trial_diagnostics"], [])
        self.result('{"trials": []}')
        self.assertEqual(observe(self.root)["result_trial_diagnostics"], [])
        for data, reason in (("[]", "data_not_object"),
                             ("{}", "trials_missing_or_not_list"),
                             ('{"trials": {}}', "trials_missing_or_not_list")):
            with self.subTest(data=data):
                self.result(data)
                self.assertEqual(observe(self.root)["result_trial_diagnostics"], [
                    {"position": None, "index": None, "reason": reason},
                ])

    def test_coverage_with_result_timing(self):
        self.odom(0, 100, 100, 200, 300)
        self.csv("arrival_truth.csv", [25, 350], [9, 9])
        (self.root / "arrival_result.json").write_text(json.dumps({"trials": [{
            "index": 4, "timing": {"start_stamp_s": 0.05, "end_stamp_s": 0.25},
        }]}), encoding="utf-8")
        report = observe(self.root)
        self.assertEqual(report["trials"], [{
            "index": 4, "start_s": 0.05, "end_s": 0.25, "odom_rows_within": 3,
            "odom_first_within_s": 0.1, "odom_last_within_s": 0.2,
            "start_offset_s": 0.05, "end_offset_s": 0.05,
            "has_odom_at_or_before_start": True, "has_odom_at_or_after_end": True,
            "indeterminate_terminal": False,
        }])
        self.assertTrue(report["truth"]["range"]["indeterminate_terminal"])
        self.assertEqual(report["truth"]["range"]["end_offset_s"], 0.05)
        self.assertEqual(report["odom"]["gaps_at_least_timeout"], [])

    def test_candidate_after_timeout(self):
        self.odom(0, 300, 300, 325, 375, 425, 500)
        odom = observe(self.root)["odom"]
        self.assertEqual(odom["distinct_stamps"], 6)
        self.assertEqual(odom["repeated_stamp_rows"], 1)
        self.assertEqual(odom["gaps_at_least_timeout"], [{
            "from_s": 0.0, "to_s": 0.3, "gap_s": 0.3,
            "classification": "silent_candidate", "following_distinct_rows": 5,
            "pose_changed_across_gap": False,
        }])

    def test_short_terminal_and_irregular_followup(self):
        for following in ([], [450], [425, 450, 475, 500], [410, 470, 530, 600]):
            with self.subTest(following=following):
                self.odom(0, 400, *following)
                gap, = observe(self.root)["odom"]["gaps_at_least_timeout"]
                self.assertEqual(gap["classification"], "indeterminate")
                self.assertEqual(gap["following_distinct_rows"], 1 + len(following))

    def test_pose_change_uses_rows_adjacent_to_gap(self):
        (self.root / "arrival_odom.csv").write_text(
            "sec,nanosec,x,y,yaw\n0,0,0,0,0\n0,0,1,0,0\n0,300000000,0,0,0\n",
            encoding="utf-8",
        )
        gap, = observe(self.root)["odom"]["gaps_at_least_timeout"]
        self.assertTrue(gap["pose_changed_across_gap"])

    def test_backward_stamp_preserves_receipt_order_gaps(self):
        self.odom(100, 400, 100, 400, 400, 450)
        odom = observe(self.root)["odom"]
        self.assertFalse(odom["monotonic_non_decreasing"])
        self.assertEqual(odom["backward_steps"], 1)
        self.assertEqual(odom["max_backward_s"], 0.3)
        self.assertEqual(odom["repeated_stamp_rows"], 3)
        self.assertEqual(odom["max_distinct_gap_s"], 0.3)
        self.assertEqual([(g["from_s"], g["to_s"]) for g in
                          odom["gaps_at_least_timeout"]], [(0.1, 0.4)] * 2)

    def test_truth_derived_trials(self):
        self.odom(10, 20, 35)
        self.csv("arrival_truth.csv", [30, 5, 25, 40], [2, 1, 1, 2])
        (self.root / "arrival_result.json").write_text('{"trials": [{}]}')
        report = observe(self.root)
        self.assertEqual(report["result_trial_diagnostics"], [
            {"position": 0, "index": 0, "reason": "timing_missing_or_not_object"},
        ])
        trials = {trial["index"]: trial for trial in report["trials"]}
        self.assertEqual((trials[1]["start_s"], trials[1]["end_s"]), (0.005, 0.025))
        self.assertEqual(trials[1]["odom_rows_within"], 2)
        self.assertEqual(trials[2]["odom_rows_within"], 1)
        self.assertTrue(trials[2]["indeterminate_terminal"])

    def test_truth_without_trial_and_no_judgement_keys(self):
        self.odom(0, 300)
        self.csv("probe.csv", [0, 300])
        self.result('{"trials": [{}]}')
        report = observe(self.root, truth=self.root / "probe.csv")
        self.assertEqual(report["trials"], [])
        self.assertEqual(report["truth"]["range"]["odom_rows_within"], 2)

        def check_keys(value):
            if isinstance(value, dict):
                for key, child in value.items():
                    self.assertFalse(any(word in key for word in
                                         ("pass", "fail", "valid", "verdict")), key)
                    check_keys(child)
            elif isinstance(value, list):
                for child in value:
                    check_keys(child)

        check_keys(report)

    def test_cli_json_with_missing_odom(self):
        with contextlib.redirect_stdout(io.StringIO()) as stdout:
            self.assertEqual(main([str(self.root)]), 0)
        self.assertFalse(json.loads(stdout.getvalue())["odom"]["present"])

    def test_malformed_inputs_name_file_and_exit_two(self):
        files = {"arrival_odom.csv": "sec,nanosec,x,y,yaw\n1,0,0\n",
                 "arrival_result.json": '{"trials":'}
        for name, data in files.items():
            with self.subTest(name=name):
                path = self.root / name
                path.write_text(data, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, name):
                    observe(self.root)
                with contextlib.redirect_stderr(io.StringIO()) as stderr:
                    with self.assertRaises(SystemExit) as caught:
                        main([str(self.root)])
                self.assertEqual(caught.exception.code, 2)
                self.assertIn(name, stderr.getvalue())
                path.unlink()


if __name__ == "__main__":
    unittest.main()
