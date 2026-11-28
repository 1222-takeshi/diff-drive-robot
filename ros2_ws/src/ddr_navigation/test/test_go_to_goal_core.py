import importlib.util
import math
import os
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_CORE = os.path.join(
    _HERE, os.pardir, "ddr_navigation", "go_to_goal_core.py"
)


def _load_core():
    spec = importlib.util.spec_from_file_location(
        "go_to_goal_core", _CORE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gg = _load_core()

# Grid geometry identical to the simulator maps: 0.05 m cells,
# origin (-2.5, -2.5), 100x100.
RES = 0.05
SIZE = 100
ORIGIN = -2.5


def make_grid(occupied_points=(), fill=gg.UNKNOWN):
    data = [fill] * (SIZE * SIZE)
    for x, y in occupied_points:
        col = int(math.floor((x - ORIGIN) / RES))
        row = int(math.floor((y - ORIGIN) / RES))
        data[row * SIZE + col] = gg.OCCUPIED
    return gg.GridView(RES, SIZE, SIZE, ORIGIN, ORIGIN, data)


def make_controller(**overrides):
    params = gg.GoToGoalParams(**overrides)
    return gg.GoToGoalController(params)


class TestWrapAngle(unittest.TestCase):
    def test_zero(self):
        self.assertEqual(gg.wrap_angle(0.0), 0.0)

    def test_pi_wraps_to_minus_pi(self):
        self.assertEqual(gg.wrap_angle(math.pi), -math.pi)

    def test_three_half_pi(self):
        self.assertAlmostEqual(gg.wrap_angle(3 * math.pi / 2),
                               -math.pi / 2)

    def test_negative(self):
        self.assertAlmostEqual(gg.wrap_angle(-3 * math.pi / 2),
                               math.pi / 2)


class TestGridView(unittest.TestCase):
    def test_value_at(self):
        grid = make_grid(occupied_points=[(0.0, 0.0)], fill=gg.FREE)
        self.assertEqual(grid.value_at(0.0, 0.0), gg.OCCUPIED)
        self.assertEqual(grid.value_at(1.0, 1.0), gg.FREE)

    def test_value_outside_is_none(self):
        grid = make_grid()
        self.assertIsNone(grid.value_at(3.0, 0.0))
        self.assertIsNone(grid.value_at(0.0, -3.0))

    def test_blocked_rules(self):
        grid = make_grid(occupied_points=[(0.5, 0.0)], fill=gg.FREE)
        self.assertTrue(grid.is_blocked(0.5, 0.0))
        self.assertFalse(grid.is_blocked(0.0, 0.0))
        # Outside the grid counts as blocked.
        self.assertTrue(grid.is_blocked(9.0, 9.0))

    def test_unknown_is_not_blocked(self):
        grid = make_grid()
        self.assertFalse(grid.is_blocked(0.0, 0.0))

    def test_segment_clear(self):
        grid = make_grid(fill=gg.FREE)
        self.assertIsNone(
            grid.segment_blocked_distance(0.0, 0.0, 1.0, 0.0))

    def test_segment_blocked_distance(self):
        grid = make_grid(occupied_points=[(0.5, 0.0)], fill=gg.FREE)
        distance = grid.segment_blocked_distance(0.0, 0.0, 1.0, 0.0)
        self.assertIsNotNone(distance)
        self.assertAlmostEqual(distance, 0.5, delta=RES)

    def test_segment_ignores_off_path_cells(self):
        grid = make_grid(occupied_points=[(0.5, 0.5)], fill=gg.FREE)
        self.assertIsNone(
            grid.segment_blocked_distance(0.0, 0.0, 1.0, 0.0))

    def test_bad_data_length_rejected(self):
        with self.assertRaises(ValueError):
            gg.GridView(RES, SIZE, SIZE, ORIGIN, ORIGIN, [0])


class TestParams(unittest.TestCase):
    def test_inverted_sonar_hysteresis_rejected(self):
        with self.assertRaises(ValueError):
            gg.GoToGoalParams(sonar_stop_distance_m=0.30,
                              sonar_resume_distance_m=0.20)

    def test_non_positive_rejected(self):
        with self.assertRaises(ValueError):
            gg.GoToGoalParams(max_linear_speed=0.0)


class TestControllerBasics(unittest.TestCase):
    def test_idle_without_goal(self):
        controller = make_controller()
        result = controller.update((0.0, 0.0, 0.0), None, None, 0.0)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_IDLE))

    def test_no_pose_no_motion(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        linear, angular, _ = controller.update(None, None, None, 0.1)
        self.assertEqual((linear, angular), (0.0, 0.0))

    def test_drive_straight_ahead(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        linear, angular, state = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_linear_speed_capped(self):
        controller = make_controller()
        controller.set_goal(2.0, 0.0, 0.0, 0.0)
        linear, _, _ = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(linear,
                         controller.params.max_linear_speed)

    def test_linear_speed_proportional_near_goal(self):
        controller = make_controller()
        controller.set_goal(0.15, 0.0, 0.0, 0.0)
        linear, _, state = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)
        self.assertAlmostEqual(
            linear, controller.params.linear_gain * 0.15)

    def test_goal_behind_aligns_first(self):
        controller = make_controller()
        controller.set_goal(-1.0, 0.0, 0.0, 0.0)
        linear, angular, state = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_ALIGN)
        self.assertEqual(linear, 0.0)
        # Turning the short way around: heading error wraps to -pi
        # boundary; either direction is acceptable at exactly pi,
        # but the magnitude must be the capped P output.
        self.assertAlmostEqual(
            abs(angular), controller.params.max_angular_speed)

    def test_align_direction(self):
        controller = make_controller()
        controller.set_goal(0.0, 1.0, 0.0, 0.0)  # goal to the left
        _, angular, state = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_ALIGN)
        self.assertGreater(angular, 0.0)  # counterclockwise

    def test_arrival_then_final_align_then_done(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, math.pi / 2, 0.0)
        # Inside the xy tolerance but facing the wrong way.
        linear, angular, state = controller.update(
            (0.97, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_FINAL_ALIGN)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)
        # Facing the goal yaw: done, and done latches.
        result = controller.update(
            (0.97, 0.0, math.pi / 2), None, None, 0.2)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_DONE))
        result = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.3)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_DONE))

    def test_timeout_latches(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        result = controller.update(
            (0.0, 0.0, 0.0), None, None, 120.1)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_TIMEOUT))
        result = controller.update(
            (0.0, 0.0, 0.0), None, None, 121.0)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_TIMEOUT))

    def test_clear_goal_returns_to_idle(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        controller.clear_goal()
        result = controller.update((0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_IDLE))


class TestControllerEstop(unittest.TestCase):
    def test_estop_and_hysteresis(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        pose = (0.0, 0.0, 0.0)
        result = controller.update(pose, None, 0.10, 0.1)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_ESTOP))
        # Between stop (0.20) and resume (0.30): still stopped.
        result = controller.update(pose, None, 0.25, 0.2)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_ESTOP))
        # Above the resume distance: driving again.
        _, _, state = controller.update(pose, None, 0.35, 0.3)
        self.assertEqual(state, gg.STATE_DRIVE)

    def test_no_return_range_does_not_estop(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        _, _, state = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)


class TestControllerBlocked(unittest.TestCase):
    def test_wall_on_segment_blocks(self):
        controller = make_controller()
        controller.set_goal(1.2, 0.0, 0.0, 0.0)
        grid = make_grid(occupied_points=[(0.5, 0.0)], fill=gg.FREE)
        result = controller.update((0.0, 0.0, 0.0), grid, None, 0.1)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_BLOCKED))

    def test_wall_beyond_lookahead_does_not_block(self):
        controller = make_controller()
        controller.set_goal(1.8, 0.0, 0.0, 0.0)
        grid = make_grid(occupied_points=[(1.5, 0.0)], fill=gg.FREE)
        _, _, state = controller.update(
            (0.0, 0.0, 0.0), grid, None, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)

    def test_blocked_clears_when_grid_updates(self):
        controller = make_controller()
        controller.set_goal(1.2, 0.0, 0.0, 0.0)
        pose = (0.0, 0.0, 0.0)
        wall = make_grid(occupied_points=[(0.5, 0.0)], fill=gg.FREE)
        _, _, state = controller.update(pose, wall, None, 0.1)
        self.assertEqual(state, gg.STATE_BLOCKED)
        clear = make_grid(fill=gg.FREE)
        linear, _, state = controller.update(pose, clear, None, 0.2)
        self.assertEqual(state, gg.STATE_DRIVE)
        self.assertGreater(linear, 0.0)

    def test_unknown_grid_does_not_block(self):
        controller = make_controller()
        controller.set_goal(1.2, 0.0, 0.0, 0.0)
        grid = make_grid()  # all unknown
        _, _, state = controller.update(
            (0.0, 0.0, 0.0), grid, None, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)

    def test_no_grid_does_not_block(self):
        controller = make_controller()
        controller.set_goal(1.2, 0.0, 0.0, 0.0)
        _, _, state = controller.update(
            (0.0, 0.0, 0.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)


if __name__ == "__main__":
    unittest.main()
