import json
import tempfile
import unittest
from pathlib import Path

from .check_mn1 import check


class IntakeTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        # Relevant subset of the kit's interrupted and resumed ABC mock.
        (self.root / "mock.jpg").write_bytes(b"mock")
        values = {"A.cells": "mock", "A.board": "mock"}
        for i, w in enumerate(("left", "right")):
            values.update({
                f"A.{w}.mark": "mock", f"A.{w}.photo": {"media": "mock.jpg"},
                f"A.{w}.slits": {"各回": [24, 23, 24], "目視代表値": 24},
                f"B.{w}.stats": {"各回": [24] * 3, "代表値（中央値）": 24},
                f"C.{w}.sweep.48": {"設定 V": 4.8, "電圧 V": 4.8, "電流 A": .2,
                                    "回転": True, "CC": False},
                f"C.{w}.done": "確認済み",
            })
            for trial in range(1, 4):
                values[f"B.{w}.{trial}"] = [0, 24] if i else [24, 0]
            for limit, voltage in ((.3, 2.9), (.5, 3.0)):
                values[f"C.{w}.stall.{limit}"] = {
                    "制限 A": limit, "電圧 V": voltage, "電流 A": .2, "CC": limit == .3}
        self.items = {k: {"label": k, "value": v} for k, v in values.items()}

    def read(self):
        data = {"mock": True, "items": self.items}
        (self.root / "state.json").write_text(json.dumps(data))
        return check(self.root)

    def test_before_d(self):
        data = self.read()
        self.assertTrue(data["mock"])
        self.assertEqual(data["left"]["no_load_current_a"], .2)
        self.assertEqual(data["right"]["pulses"], [24] * 3)
        self.assertEqual([p["CC"] for p in data["left"]["stall"]], [True, False])

    def test_pending_stall(self):
        for limit in (.5, .8, 1.0):
            row = {"制限 A": limit, "電圧 V": 2.9, "電流 A": .2, "CC": True}
            self.items[f"C.left.stall.{limit}"] = {"value": row}
        row["不足"] = "保留"
        self.assertEqual(self.read()["left"]["stall"][-1]["不足"], "保留")

    def test_bad_items(self):
        sweep = self.items["C.left.sweep.48"]["value"]
        slits = self.items["A.left.slits"]["value"]
        for key, bad in [("A.left.mark", {"missing": "欠測"}),
                         ("B.right.2", {"value": [0, 22]}),
                         ("C.left.sweep.48", {"value": {**sweep, "電流 A": False}}),
                         ("C.left.sweep.48", {"value": {**sweep, "回転": False}}),
                         ("A.left.slits", {"value": {**slits, "各回": [24, 23]}}),
                         ("A.right.photo", {"value": {"media": "../mock.jpg"}}),
                         ("C.right.stall.0.5", None)]:
            with self.subTest(key=key):
                old = self.items.pop(key)
                if bad:
                    self.items[key] = bad
                with self.assertRaisesRegex(ValueError, key):
                    self.read()
                self.items[key] = old
