import contextlib
import io
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import eval_mapping, scenario_def, verify_arrival

SCENARIOS = Path(__file__).parent / "scenarios"


def _segment_distance(point, start, end):
    """The distance from a point to the closest point of a segment."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_sq = dx * dx + dy * dy
    fraction = (0.0 if not length_sq else max(0.0, min(1.0, (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy)
        / length_sq)))
    return math.hypot(point[0] - (start[0] + fraction * dx),
                      point[1] - (start[1] + fraction * dy))


def _segment_intersection(first, second):
    """The point where two segments meet, or None when they do not."""
    (a, b), (c, d) = first, second
    r = (b[0] - a[0], b[1] - a[1])
    s = (d[0] - c[0], d[1] - c[1])
    cross = r[0] * s[1] - r[1] * s[0]
    if not cross:
        return None
    offset = (c[0] - a[0], c[1] - a[1])
    t = (offset[0] * s[1] - offset[1] * s[0]) / cross
    u = (offset[0] * r[1] - offset[1] * r[0]) / cross
    if not 0.0 <= t <= 1.0 or not 0.0 <= u <= 1.0:
        return None
    return (a[0] + t * r[0], a[1] + t * r[1])


class ScenarioDefinition(unittest.TestCase):
    def test_load_reports_source_for_unreadable_and_invalid_yaml(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / "scenario.yaml"
            with self.assertRaisesRegex(ValueError, "scenario.yaml"):
                scenario_def.load(path)
            for content in ("[", "[]", "scenario: !!bool nope"):
                with self.subTest(content=content):
                    path.write_text(content, encoding="utf-8")
                    with self.assertRaisesRegex(ValueError, "scenario.yaml"):
                        scenario_def.load(path)

    def test_scenario_files(self):
        for name, features in (
            ("dynamic", {"actors", "events", "hidden_objects"}),
            ("dynamic_probe",
             {"actors", "door_panels", "events", "hidden_objects"}),
            ("dynamic_crossing_probe",
             {"actors", "events", "hidden_objects"}),
            ("dynamic_clear", {"actors"}),
            ("obstacles", set()),
            ("house", set()),
        ):
            with self.subTest(name=name):
                doc = scenario_def.load(SCENARIOS / f"{name}.yaml")
                self.assertEqual(scenario_def.validate(doc), [])
                self.assertEqual(scenario_def.dynamic_features(doc), features)
                self.assertEqual(scenario_def.is_dynamic(doc), bool(features))
                self.assertEqual(scenario_def.unsupported_features(doc), set())

    def test_dynamic_scenario_e1_trigger_time(self):
        doc = scenario_def.load(SCENARIOS / "dynamic.yaml")
        e1_events = [event for event in doc["events"] if event["name"] == "E1"]
        self.assertEqual(len(e1_events), 1)
        self.assertEqual(e1_events[0]["trigger"], {"type": "time", "at": 120.0})

    def test_dynamic_probe_declaration(self):
        # The fixed probe specification of Issue #329, shared with
        # the Unity mirror; the room and route are dynamic's.
        doc = scenario_def.load(SCENARIOS / "dynamic_probe.yaml")
        dynamic = scenario_def.load(SCENARIOS / "dynamic.yaml")
        self.assertEqual(doc["room"], dynamic["room"])
        self.assertEqual(doc["mapping_route"], dynamic["mapping_route"])
        self.assertEqual(doc["objects"], [
            {"name": "B1", "kind": "box", "center": [-0.55, -0.55],
             "size": [0.20, 0.20], "height": 0.40,
             "initially_hidden": False}])
        box = {"kind": "box", "size": [0.20, 0.20], "height": 0.40}
        self.assertEqual(doc["actors"], [
            {"name": "T1", **box,
             "waypoints": [[0.55, -0.55],
                           {"at": [0.55, 0.0], "speed": 0.10,
                            "dwell": 3.0},
                           [0.55, 0.55]],
             "speed": 0.20, "mode": "once", "initial_yaw": 0.7,
             "face_motion": False,
             "start": {"type": "triggered",
                       "trigger": {"type": "ego_within",
                                   "center": [1.2, 0.0],
                                   "radius": 0.25}}},
            {"name": "H1", **box,
             "waypoints": [[-0.65, 0.65], [-0.25, 0.65],
                           [-0.25, 0.25], [-0.65, 0.25]],
             "speed": 0.20, "mode": "loop",
             "start": {"type": "hidden"}},
            {"name": "DP1", "kind": "box", "size": [0.40, 0.06],
             "height": 1.0,
             "waypoints": [[0.0, -0.65], [0.45, -0.65]],
             "speed": 0.15, "mode": "once",
             "start": {"type": "at_start"}}])
        self.assertEqual(doc["doorways"], [
            {"name": "D1", "rect": [-0.20, -0.68, 0.20, -0.62],
             "panel": "DP1"}])

        def within(center):
            return {"type": "ego_within", "center": center,
                    "radius": 0.25}

        self.assertEqual(doc["events"], [
            {"name": "E_SHOW_H1", "trigger": within([1.2, 1.2]),
             "actions": [{"type": "show", "target": "H1"}]},
            {"name": "E_OPEN_D1", "trigger": within([-1.2, 1.2]),
             "actions": [{"type": "set_door", "doorway": "D1",
                          "open": True}]},
            {"name": "E_HIDE_H1", "trigger": within([-1.2, -1.2]),
             "actions": [{"type": "hide", "target": "H1"}]},
            {"name": "E_CLOSE_D1", "trigger": within([1.2, -1.2]),
             "actions": [{"type": "set_door", "doorway": "D1",
                          "open": False}]},
            {"name": "E_REPEAT",
             "trigger": {"type": "time", "at": 120.0},
             "repeat_every": 30.0,
             "actions": [{"type": "show", "target": "B1"}]}])

    def test_dynamic_crossing_probe_declaration_and_geometry(self):
        # The fixed probe specification of Issue #333, shared with
        # the Unity mirror; the room and route are dynamic's, and
        # there are no objects or doorways.
        doc = scenario_def.load(SCENARIOS / "dynamic_crossing_probe.yaml")
        dynamic = scenario_def.load(SCENARIOS / "dynamic.yaml")
        self.assertEqual(set(doc), {"scenario", "room", "actors",
                                    "events", "mapping_route",
                                    "arrival_probe"})
        self.assertEqual(doc["room"], {"inner_width": 4.0,
                                       "inner_depth": 4.0,
                                       "wall_thickness": 0.05,
                                       "wall_height": 1.0})
        self.assertEqual(doc["room"], dynamic["room"])
        self.assertEqual(doc["mapping_route"], dynamic["mapping_route"])
        self.assertEqual(doc["actors"], [
            {"name": "X1", "kind": "box", "size": [0.20, 0.20],
             "height": 0.40,
             "waypoints": [[0.45, 1.15], [1.15, 0.45]],
             "speed": 0.15, "mode": "once",
             "start": {"type": "hidden"}}])
        self.assertEqual(doc["events"], [
            {"name": "E_SHOW_X1",
             "trigger": {"type": "ego_within", "center": [0.35, 0.35],
                         "radius": 0.15},
             "actions": [{"type": "show", "target": "X1"}]}])
        self.assertEqual(doc["arrival_probe"], {"goals": [
            {"name": "C1", "x": 1.2, "y": 1.2, "yaw": 0.7854}]})

        # Declared geometry only: the trigger circle meets no
        # mapping segment -- the origin start, every lap segment
        # and the returns to the origin, in driven order -- while
        # the arrival diagonal passes through it and the actor
        # segment crosses that diagonal at [0.80, 0.80].
        trigger = doc["events"][0]["trigger"]
        route = doc["mapping_route"]
        points = [[0.0, 0.0]] + route["lap_waypoints"] * route["laps"]
        for start, end in zip(points, points[1:]):
            with self.subTest(segment=(start, end)):
                self.assertGreater(
                    _segment_distance(trigger["center"], start, end),
                    trigger["radius"])
        goal = doc["arrival_probe"]["goals"][0]
        diagonal = ([0.0, 0.0], [goal["x"], goal["y"]])
        self.assertLessEqual(
            _segment_distance(trigger["center"], *diagonal),
            trigger["radius"])
        crossing = _segment_intersection(
            doc["actors"][0]["waypoints"], diagonal)
        self.assertIsNotNone(crossing)
        self.assertAlmostEqual(crossing[0], 0.80)
        self.assertAlmostEqual(crossing[1], 0.80)

    def test_dynamic_clear_declaration_and_geometry(self):
        # The registered specification of Issue #361, shared with
        # the Unity mirror; the room and route are dynamic's, and
        # there are no objects, doorways, events, arrival probe or
        # constraint goal.
        doc = scenario_def.load(SCENARIOS / "dynamic_clear.yaml")
        dynamic = scenario_def.load(SCENARIOS / "dynamic.yaml")
        self.assertEqual(set(doc), {"scenario", "room", "actors",
                                    "mapping_route", "arrival"})
        self.assertEqual(doc["room"], {"inner_width": 4.0,
                                       "inner_depth": 4.0,
                                       "wall_thickness": 0.05,
                                       "wall_height": 1.0})
        self.assertEqual(doc["room"], dynamic["room"])
        self.assertEqual(doc["mapping_route"],
                         dynamic["mapping_route"])
        self.assertEqual(doc["actors"], [
            {"name": "A1", "kind": "box", "size": [0.20, 0.20],
             "height": 0.40,
             "waypoints": [[-0.50, 1.75], [0.50, 1.75]],
             "speed": 0.15, "mode": "pingpong",
             "start": {"type": "at_start"}}])
        self.assertEqual(doc["arrival"],
                         {"goals": ["G1", "G2", "G3"], "repeats": 3})

        # No objects, so the mapping judgement's targets are the
        # four outer walls alone; the arrival plan is the existing
        # G1/G2/G3 table three times, 8 of 9, with no constraint.
        self.assertEqual(eval_mapping.scenario_targets(doc),
                         eval_mapping.wall_cells())
        plan = verify_arrival.arrival_plan(doc)
        self.assertEqual(plan.goals, list(verify_arrival.GOALS) * 3)
        self.assertEqual(
            [(g.name, g.x, g.y, g.yaw) for g in plan.goals[:3]],
            [("G1", 1.2, 1.2, 0.0), ("G2", -1.2, 1.0, math.pi / 2),
             ("G3", -1.0, -1.2, math.pi)])
        self.assertEqual((len(plan.goals), plan.min_successes,
                          plan.constraint_goal), (9, 8, None))

        # Declared geometry only (not a driven-trajectory or
        # placement guarantee): the swept rectangle clears the
        # mapping square's north edge by 0.45 m and the closest
        # declared arrival segment, G1 -> G2, by 0.498 m at the
        # rectangle's near corner.
        actor = doc["actors"][0]
        half = [value / 2 for value in actor["size"]]
        swept = (min(p[0] for p in actor["waypoints"]) - half[0],
                 min(p[1] for p in actor["waypoints"]) - half[1],
                 max(p[0] for p in actor["waypoints"]) + half[0],
                 max(p[1] for p in actor["waypoints"]) + half[1])
        self.assertEqual(swept, (-0.60, 1.65, 0.60, 1.85))
        self.assertAlmostEqual(swept[1] - 1.2, 0.45)
        g1, g2 = plan.goals[:2]
        self.assertAlmostEqual(
            _segment_distance((swept[2], swept[1]),
                              (g1.x, g1.y), (g2.x, g2.y)),
            0.498, places=3)

    def test_is_dynamic_cli_keys_the_recording_on_the_declaration(self):
        # run_mapping.sh starts record_dynamic on exit code 0:
        # obstacles and house declare no dynamic features (plain
        # has no YAML and never reaches the check), so no dynamic
        # recording is started for them, as before Issue #329,
        # while the registered dynamic_clear actor is recorded.
        for name, code in (("obstacles", 1), ("house", 1),
                           ("dynamic", 0), ("dynamic_probe", 0),
                           ("dynamic_crossing_probe", 0),
                           ("dynamic_clear", 0)):
            with self.subTest(name=name):
                self.assertEqual(scenario_def.main(
                    ["--is-dynamic", str(SCENARIOS / f"{name}.yaml")]),
                    code)
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(scenario_def.main(
                ["--is-dynamic", str(SCENARIOS / "plain.yaml")]), 2)
            self.assertEqual(scenario_def.main([]), 2)
        script = (SCENARIOS.parent / "run_mapping.sh").read_text()
        self.assertIn("scenario_def --is-dynamic", script)
        self.assertIn('dynamic_probe) ROUTE_ARG="--route dynamic_probe"',
                      script)
        self.assertIn("dynamic_crossing_probe) ROUTE_ARG="
                      '"--route dynamic_crossing_probe"', script)
        self.assertIn('dynamic_clear) ROUTE_ARG="--route dynamic_clear"',
                      script)
        self.assertNotIn('"$SCENARIO" = "dynamic"', script)

    def test_feature_detection_requires_an_actor_list(self):
        doc = {"scenario": "test", "actors": {"name": "A"},
               "objects": None, "doorways": None}
        self.assertEqual(scenario_def.dynamic_features(doc), set())

    def test_unimplemented_declarations(self):
        fault = {"name": "F1", "target": "sonar", "kind": "drop",
                 "trigger": {"type": "time", "at": 0}}
        for key, value in (("faults", [fault]), ("environment", {"lighting": 1})):
            with self.subTest(key=key):
                doc = {"scenario": "test", key: value}
                self.assertEqual(scenario_def.validate(doc), [])
                self.assertEqual(scenario_def.dynamic_features(doc), {key})
                self.assertEqual(scenario_def.unsupported_features(doc), {key})

    def test_set_environment_action_is_unsupported(self):
        doc = {"scenario": "test", "events": [
            {"name": "E1", "trigger": {"type": "time", "at": 0},
             "actions": [{"type": "set_environment", "key": "lighting", "value": 1}]},
        ]}
        self.assertEqual(scenario_def.validate(doc), [])
        self.assertEqual(scenario_def.dynamic_features(doc), {"events", "environment"})
        self.assertEqual(scenario_def.unsupported_features(doc), {"environment"})

    def test_invalid_declarations(self):
        actor = {"name": "A", "kind": "box", "size": [1, 1],
                 "height": 1, "waypoints": [[0, 0]]}
        obj = {"name": "A", "kind": "box", "size": [1, 1],
               "height": 1, "center": [0, 0]}
        door = {"name": "D", "rect": [0, 0, 1, 1]}
        event = {"name": "E", "trigger": {"type": "time", "at": 0},
                 "actions": [{"type": "show", "target": "A"}]}
        for field, declarations in (
            ("duplicate", {"objects": [obj], "actors": [actor]}),
            ("target", {"events": [event]}),
            ("panel", {"doorways": [dict(door, panel="A")]}),
            ("waypoints", {"doorways": [dict(door, panel="A")], "actors": [actor]}),
            ("speed", {"actors": [dict(actor, waypoints=[[0, 0], [1, 1]])]}),
            (".at", {"actors": [dict(actor, waypoints=[{"dwell": 0}])]}),
            ("trigger", {"events": [dict(event, trigger={"type": "unknown"})]}),
            ("radius", {"events": [dict(event, trigger={"type": "ego_within",
                                                       "center": [0, 0]})]}),
            ("actions", {"events": [dict(event, actions=[])]}),
            ("panel", {"doorways": [door], "events": [dict(event, actions=[
                {"type": "set_door", "doorway": "D", "open": True},
            ])]}),
        ):
            with self.subTest(declarations=declarations):
                errors = scenario_def.validate({"scenario": "test", **declarations})
                self.assertIn(field, "\n".join(errors))


class ArrivalDeclaration(unittest.TestCase):
    def test_scenario_arrival_modes_and_dynamic_features(self):
        # Issue #331: run_arrival.sh keys both the driver and the
        # dynamic recording on the declaration. Obstacles and
        # house stay scored and non-dynamic (plain has no YAML and
        # never reaches the check), dynamic_clear is scored and
        # dynamic, dynamic declares no arrival at all, and the
        # probes only a probe.
        for name, mode, dynamic in (
                ("obstacles", "scored", False),
                ("house", "scored", False),
                ("dynamic", "none", True),
                ("dynamic_probe", "probe", True),
                ("dynamic_crossing_probe", "probe", True),
                ("dynamic_clear", "scored", True)):
            with self.subTest(name=name):
                doc = scenario_def.load(SCENARIOS / f"{name}.yaml")
                self.assertEqual(scenario_def.validate(doc), [])
                self.assertEqual(scenario_def.arrival_mode(doc), mode)
                self.assertEqual(scenario_def.is_dynamic(doc), dynamic)

    def test_arrival_mode_cli(self):
        for name, mode in (("obstacles", "scored"), ("house", "scored"),
                           ("dynamic", "none"),
                           ("dynamic_probe", "probe"),
                           ("dynamic_crossing_probe", "probe"),
                           ("dynamic_clear", "scored")):
            with self.subTest(name=name):
                out = io.StringIO()
                with contextlib.redirect_stdout(out):
                    code = scenario_def.main(
                        ["--arrival-mode",
                         str(SCENARIOS / f"{name}.yaml")])
                self.assertEqual(code, 0)
                self.assertEqual(out.getvalue().strip(), mode)
        with TemporaryDirectory() as temp:
            both = Path(temp) / "both.yaml"
            both.write_text(
                "scenario: test\narrival: {}\narrival_probe:\n"
                "  goals: [{name: P1, x: 0, y: 0, yaw: 0}]\n",
                encoding="utf-8")
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(scenario_def.main(
                    ["--arrival-mode", str(both)]), 2)
                self.assertEqual(scenario_def.main(
                    ["--arrival-mode",
                     str(SCENARIOS / "plain.yaml")]), 2)

    def test_invalid_arrival_probe_declarations(self):
        goal = {"name": "P1", "x": 0, "y": 0, "yaw": 0}
        for field, declarations in (
            ("mutually exclusive",
             {"arrival": {}, "arrival_probe": {"goals": [goal]}}),
            ("arrival_probe: expected a mapping",
             {"arrival_probe": []}),
            ("arrival_probe.goals", {"arrival_probe": {}}),
            ("arrival_probe.goals", {"arrival_probe": {"goals": []}}),
            ("arrival_probe.goals", {"arrival_probe": {"goals": {}}}),
            ("goals[0]: expected a mapping",
             {"arrival_probe": {"goals": [[0, 0]]}}),
            ("goals[0].name",
             {"arrival_probe": {"goals": [dict(goal, name=" ")]}}),
            ("goals[0].x",
             {"arrival_probe": {"goals": [dict(goal, x="1.2")]}}),
            ("goals[0].y",
             {"arrival_probe": {"goals": [dict(goal, y=True)]}}),
            ("goals[0].yaw",
             {"arrival_probe": {"goals": [
                 {k: v for k, v in goal.items() if k != "yaw"}]}}),
        ):
            with self.subTest(declarations=declarations):
                doc = {"scenario": "test", **declarations}
                self.assertIn(field, "\n".join(scenario_def.validate(doc)))
        with self.assertRaises(ValueError):
            scenario_def.arrival_mode(
                {"arrival": {}, "arrival_probe": {"goals": [goal]}})
