import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import scenario_def

SCENARIOS = Path(__file__).parent / "scenarios"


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
