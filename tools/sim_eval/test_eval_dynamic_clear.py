import contextlib
import io
import json
import shutil
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import eval_dynamic_clear

SCENARIO = (Path(__file__).parent / "scenarios"
            / "dynamic_clear.yaml")
MAPPING_WINDOW = (100.0, 140.0)
# Nine 5 s trials 6 s apart from 200 s: the window is 200 to 253.
ARRIVAL_WINDOW = (200.0, 253.0)


def _samples(start, end, origin=None, low=-0.50, high=0.50,
             y=1.75, step=0.25):
    """The declared pingpong motion, sampled every step seconds."""
    origin = start if origin is None else origin
    span = high - low
    samples = []
    for index in range(round((end - start) / step) + 1):
        t = start + index * step
        travelled = (t - origin) * 0.15 % (2 * span)
        x = (low + travelled if travelled <= span
             else high - (travelled - span))
        samples.append((t, x, y, 0.0))
    return samples


def _write_csv(path, samples):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["sec,nanosec,x,y,yaw"]
    for t, x, y, yaw in samples:
        sec = int(t)
        lines.append(f"{sec},{round((t - sec) * 1e9)},"
                     f"{x},{y},{yaw}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _write_json(path, data):
    path.write_text(json.dumps(data), encoding="utf-8")


def _edit_json(path, change):
    data = json.loads(path.read_text(encoding="utf-8"))
    change(data)
    _write_json(path, data)


def write_run(directory):
    run = Path(directory)
    shutil.copy(SCENARIO, run / "scenario.yaml")
    _write_json(run / "phases.json",
                {"route": "dynamic_clear",
                 "run_start": MAPPING_WINDOW[0],
                 "lap1_start": MAPPING_WINDOW[0],
                 "run_end": MAPPING_WINDOW[1], "segments": []})
    _write_json(run / "mapping_result.json", {
        "scenario": "dynamic_clear",
        "checks": {"reproduction": True},
        "overall_pass": True,
        "targets": {name: {"occupied": 90, "total": 100,
                           "rate": 0.9}
                    for name in ("east", "west", "north", "south")},
        "records": {"loop_closures": {}}})
    _write_json(run / "arrival_result.json", {
        "criteria": {"goal_timeout_s": 120.0, "min_successes": 8},
        "setup": {"scenario": "dynamic_clear"},
        "trials": [{"timing": {"start_stamp_s": 200.0 + 6 * i,
                               "end_stamp_s": 205.0 + 6 * i}}
                   for i in range(9)],
        "overall": {"ok": True, "successes": 9, "trials": 9,
                    "contacts": 0, "min_successes": 8, "invalid": 0,
                    "reasons": []}})
    _write_csv(run / "actor_A1.csv", _samples(*MAPPING_WINDOW))
    _write_csv(run / "arrival_dynamic" / "actor_A1.csv",
               _samples(*ARRIVAL_WINDOW))
    return run


def run_main(run):
    with contextlib.redirect_stdout(io.StringIO()), \
            contextlib.redirect_stderr(io.StringIO()):
        code = eval_dynamic_clear.main([str(run)])
    out = Path(run) / "dynamic_clear_result.json"
    return code, (json.loads(out.read_text(encoding="utf-8"))
                  if out.is_file() else None)


class DynamicClearVerdict(unittest.TestCase):
    def test_pass_records_validity_and_nested_summaries(self):
        with TemporaryDirectory() as temp:
            code, result = run_main(write_run(temp))
        self.assertEqual(code, 0)
        self.assertEqual(result["verdict"], "pass")
        self.assertEqual(result["actor"],
                         {"name": "A1",
                          "waypoints": [[-0.5, 1.75], [0.5, 1.75]],
                          "speed": 0.15})
        validity = result["validity"]
        self.assertTrue(validity["valid"])
        self.assertEqual(validity["reasons"], [])
        for phase, window in (("mapping", MAPPING_WINDOW),
                              ("arrival", ARRIVAL_WINDOW)):
            with self.subTest(phase=phase):
                record = validity[phase]
                self.assertTrue(record["valid"])
                self.assertEqual(record["window"],
                                 {"start": window[0],
                                  "end": window[1]})
                self.assertEqual(
                    record["measurements"]["max_sample_interval_s"],
                    0.25)
        # Copies of the existing summaries, nested, so the result
        # summary converter's top-level shape is not reproduced.
        self.assertTrue(result["mapping"]["overall_pass"])
        self.assertEqual(sorted(result["mapping"]["targets"]),
                         ["east", "north", "south", "west"])
        self.assertNotIn("records", result["mapping"])
        self.assertTrue(result["arrival"]["overall"]["ok"])
        for key in ("overall_pass", "targets", "wall_reproduction"):
            self.assertNotIn(key, result)

    def test_either_existing_judgement_failing_is_a_fail(self):
        for name, change in (
                ("mapping_result.json",
                 lambda d: d.update(overall_pass=False)),
                ("arrival_result.json",
                 lambda d: d["overall"].update(ok=False,
                                               successes=7))):
            with self.subTest(name=name), \
                    TemporaryDirectory() as temp:
                run = write_run(temp)
                _edit_json(run / name, change)
                code, result = run_main(run)
                self.assertEqual(code, 1)
                self.assertEqual(result["verdict"], "fail")
                self.assertTrue(result["validity"]["valid"])

    def test_invalid_reasons(self):
        def mapping_csv(samples):
            return lambda run: _write_csv(run / "actor_A1.csv",
                                          samples)

        start, end = MAPPING_WINDOW
        gapped = [s for s in _samples(start, end)
                  if not 119.0 < s[0] < 120.0]
        slow = [(t, -0.5 + (t - start) / (end - start), 1.75, 0.0)
                for t, *_ in _samples(start, end)]
        cases = (
            ("no samples", mapping_csv([]),
             "no actor samples inside"),
            ("start gap",
             mapping_csv(_samples(start + 0.75, end, origin=start)),
             "after the window start"),
            ("end gap",
             mapping_csv(_samples(start, end - 0.75)),
             "before the window end"),
            ("sample interval", mapping_csv(gapped),
             "largest sample interval"),
            ("segment distance",
             mapping_csv(_samples(start, end, y=1.78)),
             "from the declared segment"),
            ("waypoint approach",
             mapping_csv(_samples(start, end, low=-0.30,
                                  high=0.30)),
             "approached only within"),
            ("path length", mapping_csv(slow), "path length"),
            ("mapping window",
             lambda run: _edit_json(
                 run / "phases.json", lambda d: d.pop("run_end")),
             "no usable run_start / run_end"),
            ("arrival timing",
             lambda run: _edit_json(
                 run / "arrival_result.json",
                 lambda d: d["trials"][4].update(timing=None)),
             "no usable timing"),
            ("invalid trial",
             lambda run: _edit_json(
                 run / "arrival_result.json",
                 lambda d: d["overall"].update(ok=False, invalid=1)),
             "measurement-invalid"),
            ("mapping judgement",
             lambda run: _edit_json(
                 run / "mapping_result.json",
                 lambda d: d.pop("overall_pass")),
             "no overall_pass judgement"),
        )
        for name, change, reason in cases:
            with self.subTest(name=name), \
                    TemporaryDirectory() as temp:
                run = write_run(temp)
                change(run)
                code, result = run_main(run)
                self.assertEqual(code, 2)
                self.assertEqual(result["verdict"], "invalid")
                self.assertFalse(result["validity"]["valid"])
                self.assertIn(reason,
                              "\n".join(result["validity"]["reasons"]))

    def test_missing_required_files_are_invalid(self):
        for name in ("scenario.yaml", "phases.json",
                     "mapping_result.json", "arrival_result.json",
                     "actor_A1.csv", "arrival_dynamic/actor_A1.csv"):
            with self.subTest(name=name), \
                    TemporaryDirectory() as temp:
                run = write_run(temp)
                (run / name).unlink()
                code, result = run_main(run)
                self.assertEqual(code, 2)
                self.assertEqual(result["verdict"], "invalid")
                self.assertIn("missing", "\n".join(
                    result["validity"]["reasons"]))

    def test_samples_outside_the_window_do_not_make_it_valid(self):
        # A full declared motion before and after the window, and
        # only its first half inside: the end gap stays.
        with TemporaryDirectory() as temp:
            run = write_run(temp)
            start, end = MAPPING_WINDOW
            _write_csv(run / "actor_A1.csv",
                       _samples(start - 40.0, start - 0.25)
                       + _samples(start, start + 20.0)
                       + _samples(end + 0.25, end + 40.0,
                                  origin=start))
            code, result = run_main(run)
        self.assertEqual(code, 2)
        self.assertEqual(result["verdict"], "invalid")
        mapping = result["validity"]["mapping"]
        self.assertEqual(mapping["sample_count"], 81)
        self.assertIn("before the window end",
                      "\n".join(mapping["reasons"]))

    def test_a_different_declaration_is_an_input_error(self):
        with TemporaryDirectory() as temp:
            run = write_run(temp)
            path = run / "scenario.yaml"
            path.write_text(path.read_text(encoding="utf-8")
                            .replace("mode: pingpong", "mode: once"),
                            encoding="utf-8")
            code, result = run_main(run)
            self.assertEqual((code, result), (2, None))
            self.assertEqual(run_main(run / "absent"), (2, None))


if __name__ == "__main__":
    unittest.main()
