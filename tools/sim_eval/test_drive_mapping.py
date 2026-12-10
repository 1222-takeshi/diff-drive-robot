import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from drive_mapping import (  # noqa: E402
    LAP_WAYPOINTS, _parse_argv, align_command, build_lap_segments,
    build_segments, clamp, goto_command, lap2_segment_index,
    lap_start_segment_index, latched_turn, load_lap_waypoints,
    load_route_laps, spin_command, wrap_angle)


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
        self.assertEqual((0.0, 0.0, True, None),
                         goto_command((0.01, 0.0, 0.0), (0.0, 0.0)))

    def test_drives_forward_when_facing_target(self):
        v, omega, done, latch = goto_command((0.0, 0.0, 0.0), (1.0, 0.0))
        self.assertFalse(done)
        self.assertEqual(0.15, v)
        self.assertEqual(0.0, omega)
        self.assertIsNone(latch)

    def test_rotates_in_place_when_target_behind(self):
        v, omega, done, latch = goto_command((0.0, 0.0, 0.0), (-1.0, 0.0))
        self.assertFalse(done)
        self.assertEqual(0.0, v)
        self.assertEqual(0.5, omega)
        self.assertEqual(1.0, latch)


class SpinCommand(unittest.TestCase):
    def test_done_after_full_turn(self):
        self.assertEqual((0.0, True), spin_command(2.0 * math.pi))

    def test_spins_at_bounded_speed(self):
        omega, done = spin_command(0.0)
        self.assertFalse(done)
        self.assertEqual(0.5, omega)


class AlignCommand(unittest.TestCase):
    def test_done_within_tolerance(self):
        self.assertEqual((0.0, True, None), align_command(0.01, 0.0))

    def test_turns_toward_target(self):
        omega, done, latch = align_command(0.0, 1.0)
        self.assertFalse(done)
        self.assertGreater(omega, 0.0)


class TurnLatch(unittest.TestCase):
    """Regression tests for the wrap-discontinuity deadlock (Issue #200).

    With the target almost exactly behind, the wrapped yaw error sits
    on the +/-pi boundary and odometry noise flips its sign between
    samples. Without a latched direction the commanded rotation
    reverses from sample to sample and the robot stalls in place
    (observed: ~58 s in segment 9 of lap 2 of the scenario A rerun).
    """

    def test_latched_turn_keeps_the_latched_sign(self):
        omega, latch = latched_turn(-3.13, None)
        self.assertEqual(-1.0, latch)
        self.assertLess(omega, 0.0)
        # The wrapped error flips sign across the boundary; the
        # command must not.
        omega, latch = latched_turn(3.13, latch)
        self.assertEqual(-1.0, latch)
        self.assertLess(omega, 0.0)

    def test_goto_keeps_direction_while_reported_yaw_straddles(self):
        latch = None
        signs = set()
        for reported_yaw in (3.13, -3.13, 3.14, -3.12, 3.13):
            v, omega, done, latch = goto_command(
                (0.0, 0.0, reported_yaw), (1.2, 0.0), latch)
            self.assertFalse(done)
            self.assertEqual(0.0, v)
            signs.add(1 if omega > 0 else -1)
        self.assertEqual(1, len(signs))

    def test_goto_opposite_turn_completes_under_wrap_noise(self):
        # Integrate the true heading under the commanded rotation
        # while the reported heading straddles the wrap boundary
        # (an alternating +/-0.04 rad reporting offset around +/-pi,
        # as the odometry did in the observed stall).
        true_yaw = math.pi - 0.02
        latch = None
        signs = set()
        steps = 0
        while steps < 400:
            offset = 0.04 if steps % 2 == 0 else -0.04
            reported = wrap_angle(true_yaw + offset)
            if abs(wrap_angle(0.0 - reported)) <= 0.35:
                break  # rotate phase over; the drive phase follows
            v, omega, done, latch = goto_command(
                (0.0, 0.0, reported), (1.2, 0.0), latch)
            self.assertFalse(done)
            self.assertEqual(0.0, v)
            signs.add(1 if omega > 0 else -1)
            true_yaw += omega * 0.05
            steps += 1
        self.assertLess(steps, 400)
        self.assertGreater(steps, 10)  # the turn really happened
        self.assertEqual(1, len(signs))

    def test_align_keeps_direction_while_reported_yaw_straddles(self):
        latch = None
        signs = set()
        for reported_yaw in (-3.13, 3.13, -3.14, 3.12):
            omega, done, latch = align_command(reported_yaw, 0.0, latch)
            self.assertFalse(done)
            signs.add(1 if omega > 0 else -1)
        self.assertEqual(1, len(signs))

    def test_latch_clears_outside_the_rotate_phase(self):
        v, omega, done, latch = goto_command(
            (0.0, 0.0, 0.1), (1.2, 0.0), -1.0)
        self.assertFalse(done)
        self.assertGreater(v, 0.0)
        self.assertIsNone(latch)


class RouteSelection(unittest.TestCase):
    """Lap routes of the additional scenarios (Issue #182)."""

    def test_default_route_is_the_square_circuit(self):
        self.assertEqual(LAP_WAYPOINTS, load_lap_waypoints("default"))
        self.assertEqual(build_segments(),
                         build_segments(load_lap_waypoints("default")))

    def test_obstacles_lap_keeps_the_default_square_circuit(self):
        # Scenario A's normal laps keep the default square circuit;
        # the 2026-11-29 amendment appends a reverse lap (below).
        self.assertEqual(LAP_WAYPOINTS, load_lap_waypoints("obstacles"))

    def test_default_route_laps_are_the_square_circuit_twice(self):
        laps = load_route_laps("default")
        self.assertEqual([LAP_WAYPOINTS, LAP_WAYPOINTS], laps)
        self.assertEqual(build_segments(), build_lap_segments(laps))

    def test_house_route_laps_repeat_the_house_lap(self):
        waypoints = load_lap_waypoints("house")
        laps = load_route_laps("house")
        self.assertEqual([waypoints, waypoints], laps)
        self.assertEqual(build_segments(waypoints),
                         build_lap_segments(laps))

    def test_obstacles_route_appends_the_reverse_lap(self):
        laps = load_route_laps("obstacles")
        self.assertEqual(3, len(laps))
        self.assertEqual(LAP_WAYPOINTS, laps[0])
        self.assertEqual(LAP_WAYPOINTS, laps[1])
        # The reverse lap is the square circuit mirrored in y: the
        # same lines traversed in the opposite direction.
        mirrored = [(x, -y) for x, y in LAP_WAYPOINTS]
        self.assertEqual(mirrored, laps[2])
        segments = build_lap_segments(laps)
        # (spin + lap) per lap, plus the final alignment.
        self.assertEqual(3 * (1 + len(LAP_WAYPOINTS)) + 1, len(segments))
        self.assertEqual(("spin",), segments[0])
        self.assertEqual(("align", 0.0), segments[-1])
        lap2_index = lap_start_segment_index(laps, 1)
        lap3_index = lap_start_segment_index(laps, 2)
        self.assertEqual(lap2_segment_index(), lap2_index)
        self.assertEqual(("spin",), segments[lap2_index])
        self.assertEqual(("spin",), segments[lap3_index])
        reverse_gotos = [tuple(segment[1:]) for segment in
                         segments[lap3_index + 1:-1]]
        self.assertEqual(mirrored, reverse_gotos)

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

    def test_dynamic_routes_are_the_dynamic_square_twice(self):
        for name in ("dynamic_probe", "dynamic_crossing_probe",
                     "dynamic_clear"):
            with self.subTest(name=name):
                self.assertEqual(load_route_laps("dynamic"),
                                 load_route_laps(name))
                self.assertEqual([LAP_WAYPOINTS, LAP_WAYPOINTS],
                                 load_route_laps(name))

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
