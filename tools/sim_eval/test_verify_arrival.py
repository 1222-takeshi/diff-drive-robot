import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from verify_arrival import (  # noqa: E402
    GOALS,
    GOALS_BY_NAME,
    SONAR_TOPICS,
    SonarTracker,
    TrialResult,
    TruthTrack,
    arrival_plan,
    build_payload,
    collapse_status_transitions,
    contact_seen,
    dump_results,
    dump_truth_csv,
    format_summary,
    goal_sequence,
    judge_constraint_trial,
    judge_run,
    judge_trial,
    load_scenario,
    pose_error,
    resolve_trial_timing,
    wrap_angle,
)

G1 = GOALS_BY_NAME["G1"]
G3 = GOALS_BY_NAME["G3"]

SCENARIOS_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "scenarios")


def load_registered(name):
    return load_scenario(os.path.join(SCENARIOS_DIR, name + ".yaml"))


def ok_trial(goal=G1, **overrides):
    """A trial that satisfies every criterion, unless overridden."""
    args = dict(status="DONE", duration_s=12.0,
                final_pose=(goal.x, goal.y, goal.yaw), min_sonar_m=0.7)
    args.update(overrides)
    return judge_trial(goal, **args)


class GoalTable(unittest.TestCase):
    def test_goals_match_the_registered_criteria(self):
        # Registered for Issue #146 (same coordinates as the Nav2
        # verification): G1 (1.2, 1.2, 0), G2 (-1.2, 1.0, pi/2),
        # G3 (-1.0, -1.2, pi) in map coordinates.
        self.assertEqual(["G1", "G2", "G3"], [g.name for g in GOALS])
        self.assertEqual((1.2, 1.2, 0.0),
                         (G1.x, G1.y, G1.yaw))
        g2 = GOALS_BY_NAME["G2"]
        self.assertEqual((-1.2, 1.0), (g2.x, g2.y))
        self.assertAlmostEqual(math.pi / 2.0, g2.yaw)
        self.assertEqual((-1.0, -1.2), (G3.x, G3.y))
        self.assertAlmostEqual(math.pi, G3.yaw)

    def test_sonar_topics_match_the_sim_configuration(self):
        self.assertEqual(
            ("/sonar/front", "/sonar/front_left", "/sonar/front_right"),
            SONAR_TOPICS)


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
        # Goal yaw pi, final yaw -pi + 0.1: the error is 0.1.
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


class SonarTrackerTest(unittest.TestCase):
    def test_minimum_spans_all_topics(self):
        tracker = SonarTracker()
        tracker.feed("/sonar/front", 1.2, 0.0)
        tracker.feed("/sonar/front_left", 0.8, 0.1)
        tracker.feed("/sonar/front_right", 1.5, 0.2)
        self.assertAlmostEqual(0.8, tracker.min_range_m)
        self.assertFalse(tracker.contact)
        self.assertEqual([], tracker.contact_events)

    def test_non_finite_ranges_are_ignored(self):
        tracker = SonarTracker()
        tracker.feed("/sonar/front", math.inf, 0.0)
        tracker.feed("/sonar/front", math.nan, 0.1)
        tracker.feed("/sonar/front", None, 0.2)
        self.assertIsNone(tracker.min_range_m)
        self.assertFalse(tracker.contact)

    def test_contact_event_recorded_once_per_dip(self):
        tracker = SonarTracker()
        self.assertFalse(tracker.feed("/sonar/front", 0.30, 0.0))
        self.assertTrue(tracker.feed("/sonar/front", 0.04, 0.1))
        # Staying below the threshold does not add more events.
        self.assertFalse(tracker.feed("/sonar/front", 0.03, 0.2))
        self.assertTrue(tracker.contact)
        self.assertEqual(1, len(tracker.contact_events))
        event = tracker.contact_events[0]
        self.assertEqual("/sonar/front", event["topic"])
        self.assertAlmostEqual(0.04, event["range_m"])
        self.assertAlmostEqual(0.1, event["t_s"])

    def test_recovery_then_new_dip_is_a_second_event(self):
        tracker = SonarTracker()
        tracker.feed("/sonar/front", 0.04, 0.0)
        tracker.feed("/sonar/front", 0.50, 0.1)
        tracker.feed("/sonar/front", 0.02, 0.2)
        self.assertEqual(2, len(tracker.contact_events))

    def test_topics_have_independent_dip_state(self):
        tracker = SonarTracker()
        tracker.feed("/sonar/front", 0.04, 0.0)
        tracker.feed("/sonar/front_left", 0.04, 0.0)
        self.assertEqual(2, len(tracker.contact_events))

    def test_reset_clears_everything(self):
        tracker = SonarTracker()
        tracker.feed("/sonar/front", 0.01, 0.0)
        tracker.reset()
        self.assertIsNone(tracker.min_range_m)
        self.assertEqual([], tracker.contact_events)
        self.assertFalse(tracker.contact)


class TruthTrackTest(unittest.TestCase):
    def test_poses_and_path_length(self):
        track = TruthTrack()
        self.assertIsNone(track.start_pose)
        self.assertIsNone(track.final_pose)
        track.feed(10, 0, 0.0, 0.0, 0.0)
        track.feed(10, 500_000_000, 0.3, 0.4, 0.1)
        track.feed(11, 0, 0.3, 0.4, 0.2)
        self.assertEqual((0.0, 0.0, 0.0), track.start_pose)
        self.assertEqual((0.3, 0.4, 0.2), track.final_pose)
        self.assertAlmostEqual(0.5, track.path_length_m)

    def test_stamp_properties(self):
        track = TruthTrack()
        self.assertIsNone(track.first_stamp_s)
        self.assertIsNone(track.last_stamp_s)
        track.feed(449, 550_000_000, 0.0, 0.0, 0.0)
        track.feed(461, 200_000_000, 1.0, 1.0, 0.0)
        self.assertAlmostEqual(449.55, track.first_stamp_s)
        self.assertAlmostEqual(461.20, track.last_stamp_s)

    def test_csv_rows_carry_the_trial_index(self):
        track = TruthTrack()
        track.feed(10, 5, 1.0, 2.0, 0.5)
        rows = track.csv_rows(7)
        self.assertEqual([[7, 10, 5, 1.0, 2.0, 0.5]], rows)

    def test_dump_truth_csv_writes_the_record_header(self):
        track = TruthTrack()
        track.feed(10, 5, 1.0, 2.0, 0.5)
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "truth.csv")
            count = dump_truth_csv(path, track.csv_rows(1))
            self.assertEqual(1, count)
            with open(path, encoding="utf-8") as f:
                lines = f.read().splitlines()
        self.assertEqual("trial,sec,nanosec,x,y,yaw", lines[0])
        self.assertEqual("1,10,5,1.0,2.0,0.5", lines[1])


class JudgeTrial(unittest.TestCase):
    def test_success(self):
        trial = ok_trial(final_pose=(1.28, 1.14, 0.05), duration_s=12.25)
        self.assertTrue(trial.success)
        self.assertEqual([], trial.reasons)
        self.assertAlmostEqual(0.1, trial.pos_error_m)
        self.assertFalse(trial.contact)

    def test_non_done_status_fails(self):
        trial = ok_trial(status="TIMEOUT")
        self.assertFalse(trial.success)
        self.assertTrue(any("TIMEOUT" in r for r in trial.reasons))

    def test_not_accepted_status_fails(self):
        trial = ok_trial(status="NOT_ACCEPTED", duration_s=9.0)
        self.assertFalse(trial.success)

    def test_duration_over_limit_fails(self):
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
        trial = ok_trial(min_sonar_m=0.03)
        self.assertFalse(trial.success)
        self.assertTrue(trial.contact)
        self.assertTrue(any("contact" in r for r in trial.reasons))

    def test_missing_final_pose_fails(self):
        trial = ok_trial(final_pose=None)
        self.assertFalse(trial.success)
        self.assertIsNone(trial.pos_error_m)

    def test_contact_events_are_kept_in_the_record(self):
        events = [{"t_s": 3.0, "topic": "/sonar/front",
                   "range_m": 0.03}]
        trial = ok_trial(min_sonar_m=0.03, contact_events=events)
        self.assertEqual(events, trial.to_dict()["contact_events"])

    def test_recorded_errors_do_not_change_the_verdict(self):
        # Errors are part of the record; the verdict follows the
        # fixed criteria only.
        trial = ok_trial(errors=["controller status arrived late"])
        self.assertTrue(trial.success)
        self.assertEqual(["controller status arrived late"],
                         trial.errors)


class ResolveTrialTiming(unittest.TestCase):
    def test_filming_session_reproduction(self):
        # 2026-11-29 filming session: the node clock had not
        # received /clock at the trial start (read 0), so the
        # old code recorded the end clock reading itself,
        # 460.2 s, as the duration. The truth stamps bracket
        # the real arrival: 449.55 s to 460.20 s.
        timing = resolve_trial_timing(
            start_stamp_s=449.55, end_stamp_s=460.20,
            truth_span_s=11.65, clock_start_s=0.0,
            clock_end_s=460.2)
        self.assertIsNone(timing.invalid_reason)
        self.assertAlmostEqual(10.65, timing.duration_s)
        self.assertEqual("truth stamps", timing.source)
        self.assertTrue(any("/clock" in n for n in timing.notes))

    def test_clock_and_stamps_agreeing_is_valid(self):
        timing = resolve_trial_timing(
            start_stamp_s=473.85, end_stamp_s=484.65,
            truth_span_s=11.75, clock_start_s=473.90,
            clock_end_s=484.70)
        self.assertIsNone(timing.invalid_reason)
        self.assertAlmostEqual(10.80, timing.duration_s)
        self.assertEqual([], timing.notes)

    def test_no_clock_at_all_still_uses_stamps(self):
        timing = resolve_trial_timing(
            start_stamp_s=10.0, end_stamp_s=22.0,
            truth_span_s=12.5, clock_start_s=None,
            clock_end_s=None)
        self.assertIsNone(timing.invalid_reason)
        self.assertAlmostEqual(12.0, timing.duration_s)

    def test_missing_start_stamp_is_invalid(self):
        timing = resolve_trial_timing(
            start_stamp_s=None, end_stamp_s=460.20,
            truth_span_s=11.65, clock_start_s=449.55,
            clock_end_s=460.2)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)

    def test_missing_end_stamp_is_invalid(self):
        timing = resolve_trial_timing(
            start_stamp_s=449.55, end_stamp_s=None,
            truth_span_s=11.65, clock_start_s=449.55,
            clock_end_s=460.2)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)

    def test_negative_duration_is_invalid(self):
        timing = resolve_trial_timing(
            start_stamp_s=100.0, end_stamp_s=99.0,
            truth_span_s=11.65, clock_start_s=None,
            clock_end_s=None)
        self.assertIsNotNone(timing.invalid_reason)

    def test_duration_beyond_the_truth_window_is_invalid(self):
        # A start stamp that cannot belong to this trial: the
        # stamp difference claims 460 s while the tracked truth
        # samples of the trial span only 11.65 s.
        timing = resolve_trial_timing(
            start_stamp_s=10.0, end_stamp_s=470.0,
            truth_span_s=11.65, clock_start_s=None,
            clock_end_s=None)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)

    def test_clock_disagreeing_with_stamps_is_invalid(self):
        timing = resolve_trial_timing(
            start_stamp_s=449.55, end_stamp_s=460.20,
            truth_span_s=11.65, clock_start_s=100.0,
            clock_end_s=200.0)
        self.assertIsNotNone(timing.invalid_reason)
        self.assertIsNone(timing.duration_s)


class JudgeTrialTiming(unittest.TestCase):
    def test_invalid_timing_is_not_a_criteria_failure(self):
        trial = ok_trial(timing_invalid="start stamp unavailable")
        self.assertFalse(trial.success)
        self.assertFalse(trial.valid)
        self.assertEqual(1, len(trial.reasons))
        self.assertTrue(
            trial.reasons[0].startswith("measurement invalid"))

    def test_invalid_timing_skips_criteria_reasons(self):
        # Even with a pose outside the tolerances, an invalid
        # measurement reports only the invalid reason: the
        # criteria are not judged on untrustworthy input.
        trial = ok_trial(final_pose=(3.0, 3.0, 1.0),
                         timing_invalid="stamps disagree")
        self.assertFalse(trial.valid)
        self.assertEqual(1, len(trial.reasons))

    def test_valid_trials_report_valid(self):
        trial = ok_trial()
        self.assertTrue(trial.valid)
        self.assertTrue(trial.to_dict()["valid"])


class JudgeRun(unittest.TestCase):
    def test_eight_of_nine_passes(self):
        trials = [ok_trial() for _ in range(8)] + [
            ok_trial(status="TIMEOUT")]
        result = judge_run(trials)
        self.assertTrue(result.ok)
        self.assertEqual(8, result.successes)

    def test_seven_of_nine_fails(self):
        trials = [ok_trial() for _ in range(7)] + [
            ok_trial(status="TIMEOUT") for _ in range(2)]
        result = judge_run(trials)
        self.assertFalse(result.ok)
        self.assertTrue(any("successes 7" in r for r in result.reasons))

    def test_any_contact_fails_the_run(self):
        contact_trial = TrialResult(
            goal=G1, status="DONE", duration_s=10.0, success=True,
            contact=True)
        trials = [ok_trial() for _ in range(8)] + [contact_trial]
        result = judge_run(trials)
        self.assertFalse(result.ok)
        self.assertEqual(1, result.contacts)

    def test_min_successes_is_a_parameter(self):
        trials = [ok_trial()]
        self.assertTrue(judge_run(trials, min_successes=1).ok)
        self.assertFalse(judge_run(trials, min_successes=8).ok)

    def test_invalid_trial_blocks_the_run_without_failing_it(self):
        trials = [ok_trial() for _ in range(8)] + [
            ok_trial(timing_invalid="start stamp unavailable")]
        result = judge_run(trials)
        self.assertFalse(result.ok)
        self.assertEqual(1, result.invalid)
        self.assertEqual(8, result.successes)
        self.assertTrue(
            any("measurement-invalid" in r for r in result.reasons))

    def test_invalid_is_reported_in_payload_and_summary(self):
        trials = [ok_trial(timing_invalid="stamps disagree")]
        trials[0].index = 1
        judgement = judge_run(trials, min_successes=1)
        payload = build_payload(trials, judgement)
        self.assertEqual(1, payload["overall"]["invalid"])
        self.assertFalse(payload["trials"][0]["valid"])
        text = format_summary(payload)
        self.assertIn("OVERALL: INVALID", text)
        self.assertIn("INVALID", text)


class PayloadAndSummary(unittest.TestCase):
    def setUp(self):
        self.trials = [ok_trial(), ok_trial(status="TIMEOUT")]
        for i, trial in enumerate(self.trials, start=1):
            trial.index = i
        self.judgement = judge_run(self.trials, min_successes=1)
        self.payload = build_payload(
            self.trials, self.judgement, setup={"ready": {"tf": True}})

    def test_payload_shape(self):
        criteria = self.payload["criteria"]
        self.assertEqual(0.15, criteria["pos_tolerance_m"])
        self.assertEqual(0.20, criteria["yaw_tolerance_rad"])
        self.assertEqual(0.05, criteria["contact_range_m"])
        self.assertEqual(list(SONAR_TOPICS), criteria["sonar_topics"])
        self.assertEqual(2, len(self.payload["trials"]))
        self.assertEqual("G1", self.payload["trials"][0]["goal"]["name"])
        self.assertTrue(self.payload["trials"][0]["success"])
        self.assertFalse(self.payload["trials"][1]["success"])
        self.assertTrue(self.payload["overall"]["ok"])
        self.assertEqual({"ready": {"tf": True}}, self.payload["setup"])

    def test_run_errors_force_overall_fail(self):
        payload = build_payload(self.trials, self.judgement,
                                run_errors=["environment not ready: tf"])
        self.assertFalse(payload["overall"]["ok"])
        self.assertIn("environment not ready: tf",
                      payload["overall"]["reasons"])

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
        self.assertIn("DONE", text)
        self.assertIn("ultrasonic", text)
        self.assertIn("successes: 1", text)


class ScenarioPlan(unittest.TestCase):
    """Goal sequences of the additional scenarios (Issue #182)."""

    def test_obstacles_plan(self):
        plan = arrival_plan(load_registered("obstacles"))
        self.assertEqual(["G1", "G2", "G3"] * 3,
                         [g.name for g in plan.goals])
        self.assertEqual(8, plan.min_successes)
        c1 = plan.constraint_goal
        self.assertIsNotNone(c1)
        self.assertEqual("C1", c1.name)
        self.assertEqual((1.28, -0.24), (c1.x, c1.y))

    def test_house_plan_is_three_tours(self):
        plan = arrival_plan(load_registered("house"))
        self.assertEqual(27, len(plan.goals))
        self.assertEqual([f"T{i}" for i in range(1, 10)] * 3,
                         [g.name for g in plan.goals])
        self.assertEqual(24, plan.min_successes)
        self.assertIsNone(plan.constraint_goal)
        t2 = plan.goals[1]
        self.assertEqual((0.65, 1.30), (t2.x, t2.y))
        self.assertAlmostEqual(math.pi / 2.0, t2.yaw, places=3)


class ConstraintTrial(unittest.TestCase):
    """The unscored constraint-check trial C1 (Issue #182)."""

    def _c1(self):
        return arrival_plan(load_registered("obstacles")).constraint_goal

    def test_established_when_blocked_until_timeout(self):
        established, reasons = judge_constraint_trial("TIMEOUT", False)
        self.assertTrue(established)
        self.assertEqual([], reasons)

    def test_not_established_when_goal_reached(self):
        established, reasons = judge_constraint_trial("DONE", False)
        self.assertFalse(established)
        self.assertTrue(any("done" in r for r in reasons))

    def test_not_established_on_contact(self):
        established, reasons = judge_constraint_trial("TIMEOUT", True)
        self.assertFalse(established)
        self.assertTrue(any("contact" in r for r in reasons))

    def test_judge_trial_marks_the_constraint_trial(self):
        trial = judge_trial(
            self._c1(), status="TIMEOUT", duration_s=120.0,
            final_pose=(0.2, -0.5, 0.0), min_sonar_m=0.7,
            constraint=True, status_history=["align", "blocked",
                                             "timeout"])
        self.assertTrue(trial.constraint)
        self.assertTrue(trial.constraint_established)
        # Not a scored success, whatever the establishment.
        self.assertFalse(trial.success)
        record = trial.to_dict()
        self.assertTrue(record["constraint"])
        self.assertTrue(record["constraint_established"])
        self.assertEqual(["align", "blocked", "timeout"],
                         record["status_history"])

    def test_judge_trial_constraint_reached(self):
        trial = judge_trial(
            self._c1(), status="DONE", duration_s=30.0,
            final_pose=(1.28, -0.24, 0.0), min_sonar_m=0.7,
            constraint=True)
        self.assertFalse(trial.constraint_established)

    def test_constraint_trial_is_unscored_in_judge_run(self):
        constraint = judge_trial(
            self._c1(), status="TIMEOUT", duration_s=120.0,
            final_pose=(0.2, -0.5, 0.0), min_sonar_m=0.03,
            constraint=True)
        # Even a constraint trial with contact does not enter
        # the scored counts.
        trials = [ok_trial() for _ in range(9)] + [constraint]
        result = judge_run(trials)
        self.assertTrue(result.ok)
        self.assertEqual(9, result.trials)
        self.assertEqual(9, result.successes)
        self.assertEqual(0, result.contacts)

    def test_constraint_section_in_payload_and_summary(self):
        constraint = judge_trial(
            self._c1(), status="TIMEOUT", duration_s=120.0,
            final_pose=(0.2, -0.5, 0.0), min_sonar_m=0.7,
            constraint=True)
        constraint.index = 10
        trials = [ok_trial() for _ in range(9)] + [constraint]
        for i, trial in enumerate(trials[:9], start=1):
            trial.index = i
        payload = build_payload(trials, judge_run(trials))
        self.assertTrue(payload["constraint"]["established"])
        self.assertEqual("C1", payload["constraint"]["goal"]["name"])
        text = format_summary(payload)
        self.assertIn("constraint check C1: ESTABLISHED", text)
        self.assertIn("CONSTR-OK", text)


class StatusTransitionTimes(unittest.TestCase):
    def test_first_message_times_each_transition_and_none_stays_none(self):
        self.assertEqual(
            [{"state": "align", "sim_time": None},
             {"state": "drive", "sim_time": 10.0},
             {"state": "estop", "sim_time": 12.5},
             {"state": "drive", "sim_time": 14.0},
             {"state": "estop", "sim_time": 15.0},
             {"state": "done", "sim_time": 18.0}],
            collapse_status_transitions([
                ("align", None), ("align", 9.0), ("drive", 10.0),
                ("estop", 12.5), ("drive", 14.0), ("estop", 15.0),
                ("done", 18.0)]))

    def test_record_does_not_change_judgement_summary_or_tables(self):
        from tools.sim_eval import aggregate_suite, convert_result_summary
        history = ["align", "drive", "estop", "drive", "done"]
        transitions = collapse_status_transitions([
            ("align", 10.0), ("drive", 11.0), ("estop", 13.0),
            ("drive", 15.0), ("done", 20.0)])

        def payload(recorded):
            first = ok_trial(
                status_history=history,
                status_transitions=transitions if recorded else ())
            trials = [first] + [ok_trial() for _ in range(8)]
            return build_payload(trials, judge_run(trials))

        plain, timed = payload(False), payload(True)
        self.assertEqual(plain["criteria"], timed["criteria"])
        self.assertEqual(plain["overall"], timed["overall"])
        self.assertEqual(history, timed["trials"][0]["status_history"])
        self.assertEqual(transitions,
                         timed["trials"][0]["status_transitions"])
        for before, after in zip(plain["trials"], timed["trials"]):
            before = {k: v for k, v in before.items()
                      if k != "status_transitions"}
            after = {k: v for k, v in after.items()
                     if k != "status_transitions"}
            self.assertEqual(before, after)
        run = {"run_id": "r1", "path": "/archive/r1",
               "started_at": "2026-12-10T00:00:00+09:00",
               "scenario": {"name": "plain"},
               "subject": {"git_sha": "a" * 40}}
        entries = [convert_result_summary.build_entry(
            run, "arrival", "arrival_result.json", item, True, 0,
            "/nonexistent") for item in (plain, timed)]
        self.assertEqual(entries[0], entries[1])
        self.assertEqual(
            aggregate_suite.build_tables([entries[0]], "fixed"),
            aggregate_suite.build_tables([entries[1]], "fixed"))


if __name__ == "__main__":
    unittest.main()
