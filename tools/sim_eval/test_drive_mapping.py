import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from drive_mapping import (  # noqa: E402
    LAP_WAYPOINTS, _parse_argv, align_command, build_segments, clamp,
    goto_command, lap2_segment_index, load_lap_waypoints, spin_command,
    wrap_angle)


class WrapAngle(unittest.TestCase):
    def test_wraps_into_open_closed_interval(self):
        self.assertAlmostEqual(-math.pi + 0.1, wrap_angle(math.pi + 0.1))
        self.assertEqual(math.pi, wrap_angle(-math.pi))
        self.assertEqual(math.pi, wrap_angle(math.pi))
        self.assertAlmostEqual(0.3, wrap_angle(0.3))


class Clamp(unittest.TestCase):
    def test_bounds(self):
        self.assertEqual(0.5, clamp(2.0, -0.5, 0.5))
        self.assertEqual(-0.5, clamp(-2.0, -0.5, 0.5))
        self.assertEqual(0.1, clamp(0.1, -0.5, 0.5))


class Segments(unittest.TestCase):
    def test_route_shape(self):
        segments = build_segments()
        # spin + lap + spin + lap + align
        self.assertEqual(2 * (1 + len(LAP_WAYPOINTS)) + 1, len(segments))
        self.assertEqual(("spin",), segments[0])
        self.assertEqual(("align", 0.0), segments[-1])

    def test_lap2_starts_at_second_spin(self):
        segments = build_segments()
        self.assertEqual(("spin",), segments[lap2_segment_index()])


class GotoCommand(unittest.TestCase):
    def test_reached_within_tolerance(self):
        self.assertEqual((0.0, 0.0, True),
                         goto_command((0.01, 0.0, 0.0), (0.0, 0.0)))

    def test_drives_forward_when_facing_target(self):
        v, omega, done = goto_command((0.0, 0.0, 0.0), (1.0, 0.0))
        self.assertFalse(done)
        self.assertEqual(0.15, v)
        self.assertEqual(0.0, omega)

    def test_rotates_in_place_when_target_behind(self):
        v, omega, done = goto_command((0.0, 0.0, 0.0), (-1.0, 0.0))
        self.assertFalse(done)
        self.assertEqual(0.0, v)
        self.assertEqual(0.5, omega)


class SpinCommand(unittest.TestCase):
    def test_done_after_full_turn(self):
        self.assertEqual((0.0, True), spin_command(2.0 * math.pi))

    def test_spins_at_bounded_speed(self):
        omega, done = spin_command(0.0)
        self.assertFalse(done)
        self.assertEqual(0.5, omega)


class AlignCommand(unittest.TestCase):
    def test_done_within_tolerance(self):
        self.assertEqual((0.0, True), align_command(0.01, 0.0))

    def test_turns_toward_target(self):
        omega, done = align_command(0.0, 1.0)
        self.assertFalse(done)
        self.assertGreater(omega, 0.0)


class RouteSelection(unittest.TestCase):
    """Lap routes of the additional scenarios (Issue #182)."""

    def test_default_route_is_the_square_circuit(self):
        self.assertEqual(LAP_WAYPOINTS, load_lap_waypoints("default"))
        self.assertEqual(build_segments(),
                         build_segments(load_lap_waypoints("default")))

    def test_obstacles_route_keeps_the_default(self):
        # Scenario A's registration keeps the default route.
        self.assertEqual(LAP_WAYPOINTS, load_lap_waypoints("obstacles"))

    def test_house_route_shape(self):
        waypoints = load_lap_waypoints("house")
        self.assertEqual(14, len(waypoints))
        self.assertEqual((0.65, -0.40), waypoints[0])
        self.assertEqual((0.0, 0.0), waypoints[-1])
        segments = build_segments(waypoints)
        # spin + lap + spin + lap + align, as with the default.
        self.assertEqual(2 * (1 + 14) + 1, len(segments))
        self.assertEqual(("spin",),
                         segments[lap2_segment_index(waypoints)])
        self.assertEqual(("align", 0.0), segments[-1])

    def test_unknown_route_raises(self):
        with self.assertRaises(ValueError):
            load_lap_waypoints("no-such-route")


class ParseArgv(unittest.TestCase):
    def test_phases_only(self):
        self.assertEqual(("phases.json", "default"),
                         _parse_argv(["phases.json"]))

    def test_route_option(self):
        self.assertEqual(("p.json", "house"),
                         _parse_argv(["--route", "house", "p.json"]))
        self.assertEqual(("p.json", "house"),
                         _parse_argv(["p.json", "--route", "house"]))

    def test_misuse(self):
        self.assertEqual((None, None), _parse_argv([]))
        self.assertEqual((None, None), _parse_argv(["--route"]))
        self.assertEqual((None, None), _parse_argv(["a.json", "b.json"]))


if __name__ == "__main__":
    unittest.main()
