import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from verify_nav2 import (  # noqa: E402
    GOALS,
    GOALS_BY_NAME,
    build_payload,
    contact_seen,
    dump_results,
    format_summary,
    goal_sequence,
    judge_run,
    judge_trial,
    pose_error,
    resolve_trial_timing,
    wrap_angle,
)

G1 = GOALS_BY_NAME["G1"]
G3 = GOALS_BY_NAME["G3"]


def ok_trial(goal=G1, **overrides):
    """A trial that satisfies every criterion, unless overridden."""
    args = dict(status="SUCCEEDED", duration_s=12.0,
                final_pose=(goal.x, goal.y, goal.yaw), min_scan_m=0.7)
    args.update(overrides)
    return judge_trial(goal, **args)


class GoalTable(unittest.TestCase):
    def test_goals_match_the_registered_criteria(self):
        # Issue #115: G1 (1.2, 1.2, 0), G2 (-1.2, 1.0, pi/2),
        # G3 (-1.0, -1.2, pi) in map coordinates.
        self.assertEqual(["G1", "G2", "G3"], [g.name for g in GOALS])
        self.assertEqual((1.2, 1.2, 0.0),
                         (G1.x, G1.y, G1.yaw))
        g2 = GOALS_BY_NAME["G2"]
        self.assertEqual((-1.2, 1.0), (g2.x, g2.y))
        self.assertAlmostEqual(math.pi / 2.0, g2.yaw)
        self.assertEqual((-1.0, -1.2), (G3.x, G3.y))
        self.assertAlmostEqual(math.pi, G3.yaw)


class GoalSequence(unittest.TestCase):
    def test_default_is_three_rounds_of_all_goals(self):
        seq = goal_sequence()
        self.assertEqual(9, len(seq))
        self.assertEqual(["G1", "G2", "G3"] * 3, [g.name for g in seq])

    def test_subset_keeps_canonical_order(self):
        seq = goal_sequence(repeats=1, names=["G3", "G1"])
        self.assertEqual(["G1", "G3"], [g.name for g in seq])

    def test_single_goal_repeats(self):
        seq = goal_sequence(repeats=2, names=["G2"])
        self.assertEqual(["G2", "G2"], [g.name for g in seq])


class WrapAngle(unittest.TestCase):
    def test_plain_angles_pass_through(self):
        self.assertAlmostEqual(0.3, wrap_angle(0.3))
        self.assertAlmostEqual(-0.3, wrap_angle(-0.3))

    def test_wraps_across_pi(self):
        self.assertAlmostEqual(math.pi, wrap_angle(3.0 * math.pi))
        # pi + 0.14159... wraps to -pi + 0.14159..., which is -3.0.
        self.assertAlmostEqual(-3.0, wrap_angle(math.pi + 0.14159265358979312))
        self.assertAlmostEqual(0.1, wrap_angle(2.0 * math.pi + 0.1))


class PoseError(unittest.TestCase):
    def test_zero_at_the_goal(self):
        pos, yaw = pose_error(G1, (1.2, 1.2, 0.0))
        self.assertEqual(0.0, pos)
        self.assertEqual(0.0, yaw)

    def test_position_and_yaw(self):
        pos, yaw = pose_error(G1, (1.35, 1.2, 0.1))
        self.assertAlmostEqual(0.15, pos)
        self.assertAlmostEqual(0.1, yaw)

    def test_yaw_error_wraps(self):
        # Goal yaw pi, final yaw -pi + 0.1: the error is 0.1, not 2pi-0.1.
        _, yaw = pose_error(G3, (-1.0, -1.2, -math.pi + 0.1))
        self.assertAlmostEqual(0.1, yaw)


class ContactSeen(unittest.TestCase):
    def test_below_threshold_is_a_touch(self):
        self.assertTrue(contact_seen(0.049))
        self.assertTrue(contact_seen(0.0))

    def test_at_threshold_is_not_a_touch(self):
        # The criterion is "below 0.05 m"; exactly 0.05 m is no touch.
        self.assertFalse(contact_seen(0.05))
        self.assertFalse(contact_seen(0.7))

    def test_no_sample_is_not_a_touch(self):
        self.assertFalse(contact_seen(None))


class JudgeTrial(unittest.TestCase):
    def test_success(self):
        trial = ok_trial(final_pose=(1.28, 1.14, 0.05), duration_s=12.25)
        self.assertTrue(trial.success)
        self.assertEqual([], trial.reasons)
        self.assertAlmostEqual(0.1, trial.pos_error_m)
        self.assertFalse(trial.contact)

    def test_non_succeeded_status_fails(self):
        trial = ok_trial(status="ABORTED")
        self.assertFalse(trial.success)
        self.assertTrue(any("ABORTED" in r for r in trial.reasons))

    def test_timeout_fails(self):
        trial = ok_trial(duration_s=120.1)
        self.assertFalse(trial.success)
        self.assertTrue(any("duration" in r for r in trial.reasons))

    def test_duration_exactly_at_limit_passes(self):
        self.assertTrue(ok_trial(duration_s=120.0).success)

    def test_position_error_fails(self):
        trial = ok_trial(final_pose=(1.36, 1.2, 0.0))
        self.assertFalse(trial.success)
        self.assertAlmostEqual(0.16, trial.pos_error_m)

    def test_yaw_error_fails(self):
        trial = ok_trial(final_pose=(1.2, 1.2, 0.21))
        self.assertFalse(trial.success)
        self.assertAlmostEqual(0.21, trial.yaw_error_rad)

    def test_contact_fails_even_when_pose_is_fine(self):
        trial = ok_trial(min_scan_m=0.03)
        self.assertFalse(trial.success)
        self.assertTrue(trial.contact)
        self.assertTrue(any("contact" in r for r in trial.reasons))

    def test_missing_final_pose_fails(self):
        trial = ok_trial(final_pose=None)
        self.assertFalse(trial.success)
        self.assertIsNone(trial.pos_error_m)

    def test_recorded_errors_do_not_change_the_verdict(self):
        # Errors are part of the record; the verdict follows the
        # fixed criteria only.
        trial = ok_trial(errors=["TF lookup failed 2 times"], tf_errors=2)
        self.assertTrue(trial.success)
        self.assertEqual(["TF lookup failed 2 times"], trial.errors)
        self.assertEqual(2, trial.tf_errors)


class ResolveTrialTiming(unittest.TestCase):
    def test_clock_and_stamps_agreeing_uses_stamp_duration(self):
        timing = resolve_trial_timing(100.0, 110.5, 100.2, 111.0)
        self.assertIsNone(timing.invalid_reason)
        self.assertEqual(10.5, timing.duration_s)
        self.assertEqual([], timing.notes)
        self.assertEqual({
            "duration_source": "scan stamps",
            "start_stamp_s": 100.0,
            "end_stamp_s": 110.5,
            "clock_start_s": 100.2,
            "clock_end_s": 111.0,
        }, timing.to_dict())

    def test_zero_start_clock_still_uses_stamps_and_records_note(self):
        timing = resolve_trial_timing(100.0, 110.5, 0.0, 111.0)
        self.assertIsNone(timing.invalid_reason)
        self.assertEqual(10.5, timing.duration_s)
        self.assertEqual("scan stamps", timing.source)
        self.assertTrue(any("/clock" in note for note in timing.notes))

    def test_no_clock_still_uses_stamps(self):
        timing = resolve_trial_timing(100.0, 110.5, None, None)
        self.assertIsNone(timing.invalid_reason)
        self.assertEqual(10.5, timing.duration_s)

    def test_missing_start_stamp_is_invalid(self):
        timing = resolve_trial_timing(None, 110.5, 100.0, 110.5)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)

    def test_missing_end_stamp_is_invalid(self):
        timing = resolve_trial_timing(100.0, None, 100.0, 110.5)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)

    def test_negative_stamp_duration_is_invalid(self):
        timing = resolve_trial_timing(110.5, 100.0, None, None)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)

    def test_clock_disagreeing_beyond_slack_is_invalid(self):
        timing = resolve_trial_timing(100.0, 110.5, 100.0, 116.0)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)


class JudgeTrialTiming(unittest.TestCase):
    def test_invalid_timing_skips_criteria_and_keeps_measurements(self):
        timing = {"duration_source": "none"}
        trial = ok_trial(status="ABORTED", duration_s=None,
                         final_pose=(2.2, 1.2, 0.5), min_scan_m=0.01,
                         timing_invalid="stamps disagree", timing=timing)
        self.assertFalse(trial.valid)
        self.assertFalse(trial.success)
        self.assertEqual(["measurement invalid: stamps disagree"],
                         trial.reasons)
        self.assertAlmostEqual(1.0, trial.pos_error_m)
        self.assertAlmostEqual(0.5, trial.yaw_error_rad)
        self.assertTrue(trial.contact)
        self.assertEqual(timing, trial.to_dict()["timing"])

    def test_normal_trial_reports_valid(self):
        trial = ok_trial()
        self.assertTrue(trial.valid)
        self.assertTrue(trial.to_dict()["valid"])

    def test_invalid_trial_blocks_run_and_is_reported(self):
        trials = [ok_trial(), ok_trial(timing_invalid="stamps disagree")]
        trials[1].index = 2
        judgement = judge_run(trials, min_successes=1)
        self.assertFalse(judgement.ok)
        self.assertEqual(1, judgement.invalid)
        self.assertEqual(1, judgement.successes)
        self.assertIn("1 trial(s) measurement-invalid; re-run the verification",
                      judgement.reasons)
        payload = build_payload(trials, judgement)
        self.assertEqual(1, payload["overall"]["invalid"])
        self.assertFalse(payload["trials"][1]["valid"])
        lines = format_summary(payload).splitlines()
        self.assertTrue(any(line.startswith(" 2 G1")
                            and line.endswith("INVALID") for line in lines))
        self.assertIn("OVERALL: INVALID", lines)


class JudgeRun(unittest.TestCase):
    def test_eight_of_nine_passes(self):
        trials = [ok_trial() for _ in range(8)] + [ok_trial(status="ABORTED")]
        result = judge_run(trials)
        self.assertTrue(result.ok)
        self.assertEqual(8, result.successes)

    def test_seven_of_nine_fails(self):
        trials = [ok_trial() for _ in range(7)] + [ok_trial(status="ABORTED")
                                                   for _ in range(2)]
        result = judge_run(trials)
        self.assertFalse(result.ok)
        self.assertTrue(any("successes 7" in r for r in result.reasons))

    def test_any_contact_fails_the_run(self):
        trials = [ok_trial() for _ in range(8)] + [ok_trial(min_scan_m=0.01)]
        result = judge_run(trials)
        self.assertFalse(result.ok)
        self.assertEqual(1, result.contacts)

    def test_min_successes_is_a_parameter(self):
        trials = [ok_trial()]
        self.assertTrue(judge_run(trials, min_successes=1).ok)
        self.assertFalse(judge_run(trials, min_successes=8).ok)


class PayloadAndSummary(unittest.TestCase):
    def setUp(self):
        self.trials = [ok_trial(), ok_trial(status="ABORTED")]
        for i, trial in enumerate(self.trials, start=1):
            trial.index = i
        self.judgement = judge_run(self.trials, min_successes=1)
        self.payload = build_payload(
            self.trials, self.judgement, setup={"amcl_converged": True})

    def test_payload_shape(self):
        self.assertEqual(0.15, self.payload["criteria"]["pos_tolerance_m"])
        self.assertEqual(0.20, self.payload["criteria"]["yaw_tolerance_rad"])
        self.assertEqual(0.05, self.payload["criteria"]["contact_range_m"])
        self.assertEqual(2, len(self.payload["trials"]))
        self.assertEqual("G1", self.payload["trials"][0]["goal"]["name"])
        self.assertTrue(self.payload["trials"][0]["success"])
        self.assertFalse(self.payload["trials"][1]["success"])
        self.assertTrue(self.payload["overall"]["ok"])
        self.assertEqual({"amcl_converged": True}, self.payload["setup"])

    def test_run_errors_force_overall_fail(self):
        payload = build_payload(self.trials, self.judgement,
                                run_errors=["AMCL did not settle"])
        self.assertFalse(payload["overall"]["ok"])
        self.assertIn("AMCL did not settle", payload["overall"]["reasons"])

    def test_dump_results_writes_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "result.json")
            payload = dump_results(path, self.trials, self.judgement)
            with open(path, encoding="utf-8") as f:
                self.assertEqual(payload, json.load(f))

    def test_summary_text(self):
        text = format_summary(self.payload)
        self.assertIn("OVERALL: PASS", text)
        self.assertIn("G1", text)
        self.assertIn("SUCCEEDED", text)
        self.assertIn("successes: 1", text)


if __name__ == "__main__":
    unittest.main()
