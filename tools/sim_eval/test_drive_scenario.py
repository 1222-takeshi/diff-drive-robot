import math
import unittest

from tools.sim_eval.drive_scenario import (
    _parse_argv, build_segments, clamp, drive_command, turn_command, wrap_angle)


class WrapAngle(unittest.TestCase):
    def test_wraps_into_open_closed_interval(self):
        self.assertAlmostEqual(-math.pi + 0.1, wrap_angle(math.pi + 0.1))
        self.assertEqual(math.pi, wrap_angle(-math.pi))
        self.assertEqual(math.pi, wrap_angle(math.pi))


class Clamp(unittest.TestCase):
    def test_bounds(self):
        self.assertEqual(0.5, clamp(2.0, -0.5, 0.5))
        self.assertEqual(-0.5, clamp(-2.0, -0.5, 0.5))
        self.assertEqual(0.1, clamp(0.1, -0.5, 0.5))


class Segments(unittest.TestCase):
    def test_straight_and_reverse(self):
        self.assertEqual([("drive", 1.0)], build_segments("S01"))
        self.assertEqual([("drive", 1.0), ("drive", -1.0)], build_segments("S02"))

    def test_turn_sequences(self):
        for direction in (1, -1):
            for mode, second_sign in (("return", -1), ("same", 1)):
                with self.subTest(direction=direction, mode=mode):
                    angle = direction * math.pi
                    self.assertEqual([("turn", angle), ("turn", second_sign * angle)],
                                     build_segments("S03", direction, mode))

    def test_forward_turn_return(self):
        for direction in (1, -1):
            with self.subTest(direction=direction):
                pair = [("drive", 1.0), ("turn", direction * math.pi)]
                self.assertEqual(pair * 2, build_segments("S04", direction))

    def test_unknown_scenario_and_turn_mode(self):
        with self.assertRaises(ValueError):
            build_segments("S10")
        with self.assertRaises(ValueError):
            build_segments("S03", turn_mode="unknown")


class DriveCommand(unittest.TestCase):
    def test_done_at_tolerance(self):
        for target in (0.02, -0.02):
            self.assertEqual((0.0, 0.12, True), drive_command(0.0, target, 0.1))

    def test_signed_velocity_and_cap(self):
        for sign in (1, -1):
            with self.subTest(sign=sign):
                self.assertEqual((sign * 0.15, 0.0, False),
                                 drive_command(0.0, sign, 0.0))
                self.assertEqual((sign * 0.20, 0.0, False),
                                 drive_command(0.0, sign, 0.0, 0.20))

    def test_minimum_and_heading_correction(self):
        self.assertEqual((0.03, 0.3, False), drive_command(0.0, 0.021, 1.0))
        self.assertEqual((-0.03, -0.3, False), drive_command(0.0, -0.021, -1.0))
        v, omega, done = drive_command(0.0, 0.1, -0.1)
        self.assertAlmostEqual(0.09, v)
        self.assertEqual(-0.12, omega)
        self.assertFalse(done)


class TurnCommand(unittest.TestCase):
    def test_done_at_tolerance(self):
        for target in (0.03, -0.03):
            self.assertEqual((0.0, True), turn_command(0.0, target))

    def test_signed_cap_and_minimum(self):
        for sign in (1, -1):
            with self.subTest(sign=sign):
                self.assertEqual((sign * 0.5, False), turn_command(0.0, sign * math.pi))
                self.assertEqual((sign * 0.15, False), turn_command(0.0, sign * 0.031))
                self.assertEqual((sign * 0.3, False), turn_command(0.0, sign * 0.25))


class ParseArgv(unittest.TestCase):
    def test_defaults(self):
        self.assertEqual(("record.json", "S01", "ccw", "return", 0.15),
                         _parse_argv(["record.json"]))

    def test_explicit_options(self):
        args = ["--speed", "0.20", "--scenario", "S03", "record.json",
                "--direction", "cw", "--turn-mode", "same"]
        self.assertEqual(("record.json", "S03", "cw", "same", 0.20),
                         _parse_argv(args))

    def test_turn_mode_is_only_for_s03(self):
        for scenario in ("S01", "S02", "S04"):
            args = ["--scenario", scenario, "--turn-mode", "return", "record.json"]
            self.assertIsNone(_parse_argv(args))

    def test_invalid_speed(self):
        for speed in ("0", "-0.1", "0.201", "nan", "inf", "bad"):
            with self.subTest(speed=speed):
                self.assertIsNone(_parse_argv(["--speed", speed, "record.json"]))

    def test_missing_record_path_and_unknown_argument(self):
        self.assertIsNone(_parse_argv(["--scenario", "S01"]))
        self.assertIsNone(_parse_argv(["--unknown"]))
        self.assertIsNone(_parse_argv(["record.json", "--speed"]))


if __name__ == "__main__":
    unittest.main()
