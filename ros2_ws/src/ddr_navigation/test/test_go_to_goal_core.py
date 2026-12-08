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


class TestControllerSonarFreshness(unittest.TestCase):
    def setUp(self):
        self.controller = make_controller()
        self.controller.set_goal(1.0, 0.0, 0.0, 0.0)
        self.pose = (0.0, 0.0, 0.0)

    def test_drive_stops_without_fresh_data(self):
        result = self.controller.update(
            self.pose, None, None, 0.1, sonar_data_ok=False)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_ESTOP))

    def test_align_can_rotate_without_fresh_data(self):
        self.controller.set_goal(-1.0, 0.0, 0.0, 0.0)
        linear, angular, state = self.controller.update(
            self.pose, None, None, 0.1, sonar_data_ok=False)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        self.assertEqual(state, gg.STATE_ESTOP)

    def test_drive_resumes_with_fresh_far_range(self):
        self.controller.update(
            self.pose, None, None, 0.1, sonar_data_ok=False)
        linear, _, state = self.controller.update(self.pose, None, 0.35, 0.2)
        self.assertGreater(linear, 0.0)
        self.assertEqual(state, gg.STATE_DRIVE)

    def test_missing_data_does_not_set_distance_latch(self):
        for now, reading in ((0.1, None), (0.2, 0.10)):
            self.controller.update(
                self.pose, None, reading, now, sonar_data_ok=False)
        _, _, state = self.controller.update(self.pose, None, 0.25, 0.3)
        self.assertEqual(state, gg.STATE_DRIVE)

    def test_missing_data_does_not_clear_distance_latch(self):
        result = self.controller.update(self.pose, None, 0.10, 0.1)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_ESTOP))
        self.controller.update(
            self.pose, None, 0.35, 0.2, sonar_data_ok=False)
        result = self.controller.update(self.pose, None, 0.25, 0.3)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_ESTOP))
        _, _, state = self.controller.update(self.pose, None, 0.35, 0.4)
        self.assertEqual(state, gg.STATE_DRIVE)

    def test_done_wins_over_missing_data(self):
        result = self.controller.update(
            (0.95, 0.0, 0.0), None, None, 0.1, sonar_data_ok=False)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_DONE))

    def test_missing_pose_and_sonar_reports_estop(self):
        result = self.controller.update(
            None, None, None, 0.1, sonar_data_ok=False)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_ESTOP))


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


class TestControllerEstopRecovery(unittest.TestCase):
    """Issue #212: a latched emergency stop must not deadlock.

    The stop inhibits forward motion only. Rotation in place
    stays available while latched, and a goal already reached
    completes (DONE) instead of timing out.
    """

    def test_rotation_available_while_estopped_in_align(self):
        controller = make_controller()
        # Goal behind the robot: ALIGN wants a half turn.
        controller.set_goal(-1.0, 0.0, 0.0, 0.0)
        linear, angular, state = controller.update(
            (0.0, 0.0, 0.0), None, 0.181, 0.1)
        self.assertEqual(state, gg.STATE_ESTOP)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)

    def test_forward_motion_stays_inhibited_while_estopped(self):
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        pose = (0.0, 0.0, 0.0)
        # Far from any obstacle: driving.
        linear, _, state = controller.update(pose, None, 1.0, 0.1)
        self.assertEqual(state, gg.STATE_DRIVE)
        self.assertGreater(linear, 0.0)
        # The obstacle closes in below the stop distance: the
        # forward command is inhibited from that update on, and
        # stays inhibited while the range does not recover.
        for step in range(5):
            linear, angular, state = controller.update(
                pose, None, 0.19, 0.2 + 0.1 * step)
            self.assertEqual(state, gg.STATE_ESTOP)
            self.assertEqual(linear, 0.0)
            self.assertEqual(angular, 0.0)

    def test_done_wins_over_estop(self):
        # Scenario B trial 25: the goal is the current pose
        # itself, 0.181 m from a wall. It must complete, not
        # time out behind the latched stop.
        controller = make_controller()
        controller.set_goal(-0.929, -1.555, 0.0, 0.0)
        result = controller.update(
            (-0.929, -1.555, 0.0), None, 0.181, 0.1)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_DONE))

    def test_final_align_rotates_while_estopped_then_done(self):
        controller = make_controller()
        controller.set_goal(0.0, 0.0, 0.0, 0.0)
        # At the goal position, yaw off by 0.5 rad, range latched.
        linear, angular, state = controller.update(
            (0.0, 0.0, 0.5), None, 0.181, 0.1)
        self.assertEqual(state, gg.STATE_ESTOP)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        # Once the yaw is aligned, the goal completes.
        result = controller.update(
            (0.0, 0.0, 0.0), None, 0.181, 0.2)
        self.assertEqual(result, (0.0, 0.0, gg.STATE_DONE))

    def test_relatch_on_new_goal_still_recovers(self):
        # set_goal clears the latch, but at a pose still inside
        # the stop band the first update re-latches. Rotation
        # toward the new goal must still be available.
        controller = make_controller()
        controller.set_goal(1.0, 0.0, 0.0, 0.0)
        controller.update((0.0, 0.0, 0.0), None, 0.181, 0.1)
        controller.set_goal(-1.0, 0.0, 0.0, 1.0)
        linear, angular, state = controller.update(
            (0.0, 0.0, 0.0), None, 0.181, 1.1)
        self.assertEqual(state, gg.STATE_ESTOP)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)

    def test_deadlock_recovery_simulation(self):
        # Closed-loop reproduction of the scenario B deadlock
        # (trials 16-17): the robot ends a tour leg at
        # (-0.929, -1.555, yaw 0) facing the west face of P2
        # (plane x = -0.65) with a front-sonar reading of
        # 0.181 m, inside the stop band. The next goal requires
        # turning away; the tour must proceed to DONE.
        wall_x = -0.65
        sonar_offset = 0.10  # sonar sits ahead of the centre

        def front_range(x, y, yaw):
            cos_yaw = math.cos(yaw)
            if cos_yaw <= 0.05:
                return None
            sx = x + sonar_offset * cos_yaw
            rng = (wall_x - sx) / cos_yaw
            if rng < 0.0 or rng > 4.0:
                return None
            return rng

        controller = make_controller()
        x, y, yaw = -0.929, -1.555, 0.0
        goal = (-1.6, -0.4, 0.0)
        controller.set_goal(goal[0], goal[1], goal[2], 0.0)
        dt = 0.1
        state = None
        min_wall_gap = wall_x - x
        for step in range(1200):
            now = step * dt
            rng = front_range(x, y, yaw)
            linear, angular, state = controller.update(
                (x, y, yaw), None, rng, now)
            if rng is not None and rng < 0.20:
                # Safety invariant: no forward motion while the
                # measured range is inside the stop distance.
                self.assertEqual(linear, 0.0)
            if step == 0:
                self.assertEqual(state, gg.STATE_ESTOP)
                self.assertNotEqual(angular, 0.0)
            x += linear * math.cos(yaw) * dt
            y += linear * math.sin(yaw) * dt
            yaw = gg.wrap_angle(yaw + angular * dt)
            min_wall_gap = min(min_wall_gap, wall_x - x)
            if state == gg.STATE_DONE:
                break
        self.assertEqual(state, gg.STATE_DONE)
        # The centre never got closer to the wall than it started.
        self.assertGreaterEqual(min_wall_gap, wall_x - (-0.929))


class TestFinalAlignOvershoot(unittest.TestCase):
    """Issue #218: final_align must not overshoot the goal yaw
    when the pose and the command path are delayed.

    In scenario B (issue #188) every failing arrival was a
    final_align trial stopping 0.21-0.37 rad past the goal yaw.
    The overshoot is the turning speed times the loop's total
    effective latency (stale pose, control period, the base
    driver's 5 Hz command forwarding), and there is no coasting
    after the stop: the simulator's motor model time constant
    is 0 and the recorded yaw did not move after DONE. The
    plant below reproduces that loop with pure delays; with the
    general 1.0 rad/s cap the same setup stops about 0.35 rad
    past the goal, matching the recorded runs.
    """

    def run_final_align(self, yaw_error0, pose_delay,
                        command_delay, **overrides):
        """Closed loop: controller ticking at 10 Hz on a pose
        delayed by pose_delay, commands taking effect
        command_delay later, plant integrating at 100 Hz with
        instant response. The robot starts at the goal position
        with its yaw off by yaw_error0. Returns (final signed
        yaw error, peak |angular command|, final state).
        """
        controller = make_controller(**overrides)
        controller.set_goal(0.0, 0.0, 0.0, 0.0)
        dt = 0.01
        true_yaw = -yaw_error0
        yaw_history = [(0.0, true_yaw)]
        command_queue = []  # (apply time, angular)
        active_angular = 0.0
        peak_angular = 0.0
        state = None
        done_at = None
        next_tick = 0.0
        for step in range(3000):
            t = step * dt
            while command_queue and command_queue[0][0] <= t:
                active_angular = command_queue.pop(0)[1]
            true_yaw = gg.wrap_angle(true_yaw + active_angular * dt)
            yaw_history.append((t, true_yaw))
            if t >= next_tick - 1e-9:
                next_tick += 0.1
                delayed_yaw = yaw_history[0][1]
                for stamp, yaw in yaw_history:
                    if stamp <= t - pose_delay:
                        delayed_yaw = yaw
                    else:
                        break
                _, angular, state = controller.update(
                    (0.0, 0.0, delayed_yaw), None, None, t)
                peak_angular = max(peak_angular, abs(angular))
                command_queue.append((t + command_delay, angular))
                if state == gg.STATE_DONE and done_at is None:
                    done_at = t
            if done_at is not None and \
                    t > done_at + command_delay + 0.5:
                break
        return (gg.wrap_angle(0.0 - true_yaw), peak_angular, state)

    def test_small_correction_does_not_overshoot(self):
        # The recorded failures included a 0.21 rad correction
        # overshooting by 0.22 rad: the overshoot does not
        # shrink with the correction, it is set by speed x
        # latency.
        err, _, state = self.run_final_align(0.21, 0.45, 0.25)
        self.assertEqual(state, gg.STATE_DONE)
        self.assertLessEqual(abs(err), 0.15)

    def test_recorded_failures_stop_within_tolerance(self):
        for yaw_error0 in (0.55, -0.55, 0.9, -0.9):
            with self.subTest(yaw_error0=yaw_error0):
                err, _, state = self.run_final_align(
                    yaw_error0, 0.45, 0.25)
                self.assertEqual(state, gg.STATE_DONE)
                self.assertLessEqual(abs(err), 0.15)

    def test_pessimistic_latency_stays_within_judged_band(self):
        # Total effective latency 0.9 s (pose 0.6 + command 0.3),
        # beyond anything recorded: the stop error must still
        # stay inside the judged 0.20 rad band.
        err, _, state = self.run_final_align(0.9, 0.6, 0.3)
        self.assertEqual(state, gg.STATE_DONE)
        self.assertLessEqual(abs(err), 0.20)

    def test_final_align_command_capped(self):
        _, peak, _ = self.run_final_align(0.9, 0.45, 0.25)
        self.assertLessEqual(peak, 0.25)
        # A single update from a large yaw error saturates at
        # the final_align cap, not at the general cap.
        controller = make_controller()
        controller.set_goal(0.0, 0.0, 0.0, 0.0)
        _, angular, state = controller.update(
            (0.0, 0.0, -1.0), None, None, 0.1)
        self.assertEqual(state, gg.STATE_FINAL_ALIGN)
        self.assertEqual(abs(angular), 0.25)

    def test_half_turn_completes(self):
        err, _, state = self.run_final_align(
            math.pi - 0.01, 0.45, 0.25)
        self.assertEqual(state, gg.STATE_DONE)
        self.assertLessEqual(abs(err), 0.15)


if __name__ == "__main__":
    unittest.main()
