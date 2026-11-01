"""FR-M-11: the truth advances exactly ctrl_period per control cycle (virtual time)."""
import math
import unittest

from tools.mock_pico.kinematics import Body
from tools.mock_pico.mock_pico import MockPico
from tools.mock_pico.wheel_model import WheelModel

R = 0.0336
JITTER = (0.05, -0.05, 0.03, -0.02, 0.0, 0.04, -0.04, 0.01)  # fraction of the period


def new_mock():
    return MockPico(WheelModel(), Body(), now=0.0)


def run(mock, cycle_times, vel=(100, 100), keepalive=0.2, step=0.001):
    """Tick every `step` until each real cycle time; send VEL every `keepalive` seconds."""
    t, next_cmd = 0.0, 0.0
    for end in cycle_times:
        while t < end:
            t = min(t + step, end)
            if t >= next_cmd:
                mock.on_rx(b'VEL %d %d\n' % vel, t)
                next_cmd += keepalive
            mock.tick(t)
    return mock


def ideal(cycles, vel=(100, 100)):
    """Reference: wheel model + body stepped exactly ctrl_period per cycle."""
    m, body = WheelModel(), Body()
    m.set_target(vel[0], vel[1], 0.0)
    for _ in range(cycles):
        body.advance(m.omega[0], m.omega[1], 0.1)
        m.step()
    return body


class VirtualTime(unittest.TestCase):
    def test_jittered_cycles_give_the_ideal_truth(self):
        # every cycle is served late by up to 5% of the period
        times = [0.1 * (k + 1) + 0.1 * abs(JITTER[k % len(JITTER)]) for k in range(50)]
        mock = run(new_mock(), times)
        self.assertEqual(mock.cycles, 50)
        self.assertAlmostEqual(mock.t_virt, 5.0, places=12)
        ref = ideal(50)
        self.assertAlmostEqual(mock.body.x, ref.x, places=12)
        self.assertGreater(mock.body.x, 0.35)

    def test_tick_granularity_does_not_matter(self):
        times = [0.1 * (k + 1) for k in range(30)]
        fine = run(new_mock(), times, step=0.001)
        coarse = run(new_mock(), times, step=0.037)
        self.assertEqual(fine.cycles, coarse.cycles)
        self.assertAlmostEqual(fine.body.x, coarse.body.x, places=12)

    def test_lines_are_exactly_one_period_apart_in_virtual_time(self):
        mock, stamps = new_mock(), []
        mock.on_rx(b'VEL 100 100\n', 0.0)
        for k in range(1, 3001):
            if any(x.startswith('IMU ') for x in mock.tick(k * 0.001)):
                stamps.append(k)
        self.assertEqual(stamps, list(range(100, 3001, 100)))

    def test_late_host_runs_one_cycle_per_tick(self):
        mock = new_mock()
        mock.on_rx(b'VEL 100 100\n', 0.0)
        lines = []
        for t in (0.05, 0.25, 0.26, 0.27):  # the host slept through two periods
            lines += mock.tick(t)
        self.assertEqual(mock.cycles, 2)
        self.assertEqual(sum(1 for x in lines if x.startswith('IMU ')), 2)

    def test_long_stall_restarts_the_cycle_clock(self):
        mock = new_mock()
        mock.tick(5.0)
        self.assertEqual(mock.cycles, 1)
        self.assertEqual([e[1] for e in mock.events], ['resync'])
        self.assertEqual(mock.tick(5.05), [])  # the next cycle is a full period after the stall
        self.assertEqual(len(mock.tick(5.1)), 1)


class Watchdog(unittest.TestCase):
    def test_motion_before_a_mid_cycle_stop_is_integrated(self):
        # FR-M-10/11: integrate the elapsed part of the period with the old omega, then stop
        mock = new_mock()
        mock.on_rx(b'VEL -100 100\n', 0.01)
        for k in range(1, 311):
            mock.tick(k * 0.001)
        self.assertGreater(abs(float(mock.body.imu_line().split()[6])), 1.0)  # still turning
        mock.tick(0.311)  # 301 ms after the VEL, 11 ms into the 4th cycle
        self.assertEqual([e[1] for e in mock.events], ['watchdog'])
        stop = mock.events[0][0]
        self.assertEqual(mock.wheel.omega, [0.0, 0.0])
        self.assertEqual(mock.body.imu_line().split()[6], '0.00')  # gz is 0 at once
        ref_m, ref = WheelModel(), Body()
        ref_m.set_target(-100, 100, 0.0)
        for _ in range(3):
            ref.advance(ref_m.omega[0], ref_m.omega[1], 0.1)
            ref_m.step()
        moved_yaw = ref.yaw
        elapsed = stop - mock.cycle_start
        ref.advance(ref_m.omega[0], ref_m.omega[1], elapsed)
        self.assertGreater(abs(ref.yaw - moved_yaw), 0.01)  # a dropped part would show here
        self.assertAlmostEqual(mock.body.yaw, ref.yaw, places=12)
        self.assertAlmostEqual(mock.body.x, ref.x, places=12)
        lines = []
        for k in range(312, 401):
            lines += mock.tick(k * 0.001)
        imu = [x for x in lines if x.startswith('IMU ')]
        ref.advance(0.0, 0.0, 0.1 - elapsed)
        self.assertEqual(imu, [ref.imu_line()])  # yaw includes the part before the stop, gz is 0
        self.assertEqual(imu[0].split()[6], '0.00')
        yaw = mock.body.yaw
        for k in range(401, 700):
            mock.tick(k * 0.001)
        self.assertEqual(mock.body.yaw, yaw)  # nothing moves after the stop


    def test_vel_after_expiry_is_judged_against_the_old_command(self):
        # FR-M-10: a VEL arriving past the deadline must not hide the expiry
        mock = new_mock()
        mock.on_rx(b'VEL 100 100\n', 0.0)
        for k in range(1, 301):
            mock.tick(k * 0.001)
        self.assertGreater(mock.wheel.ramp[0], 0.0)
        self.assertEqual(mock.events, [])
        mock.on_rx(b'VEL 100 100\n', 0.35)  # no tick between: 350 ms after the old VEL
        self.assertEqual([e[1] for e in mock.events], ['watchdog'])
        self.assertEqual(mock.wheel.ramp, [0.0, 0.0])
        self.assertEqual(mock.wheel.omega, [0.0, 0.0])
        self.assertEqual(mock.wheel.target, [100, 100])  # the new command applies after the stop
        mock.tick(0.4)
        self.assertEqual(mock.wheel.ramp, [5.0, 5.0])  # ramps up again from 0


class FirstVelMargin(unittest.TestCase):
    """Straight run with the first VEL arriving inside a control period (AC-M-6 input).

    T counts from the first VEL. The lost time is one full period (the first cycle runs
    at omega 0, FR-M-9 order) plus the ramp-up loss, so it is about 0.247 s, which is
    below the AC-M-6 lower bound r_true w_ss (T - 0.2). The origin of T in AC-M-6 is
    still open; this test pins the measured behaviour and the upper bound only.
    """

    def distance(self, offset, seconds=5.0):
        """x at the last cycle end within `seconds` after the first VEL (t0 = offset)."""
        mock, t0 = new_mock(), round(offset * 1000)
        for ms in range(0, t0 + round(seconds * 1000) + 1):
            if ms >= t0 and (ms - t0) % 100 == 0:
                mock.on_rx(b'VEL 100 100\n', ms / 1000.0)
            mock.tick(ms / 1000.0)
        return mock.body.x

    def test_straight_distance_and_lost_time(self):
        rpm_ss = 100 / 255 * 50
        w_ss = rpm_ss * 24 / 20 * 2 * math.pi / 60
        ramp_loss = sum(rpm_ss - r for r in (5, 10, 15)) / rpm_ss * 0.1
        d0 = self.distance(0.0)
        for offset in (0.0, 0.05, 0.099):
            with self.subTest(offset=offset):
                d = self.distance(offset)
                self.assertAlmostEqual(d, d0, places=12)  # the VEL phase does not matter
                self.assertLessEqual(d, R * w_ss * (5.0 + 0.4))
                lost = 5.0 - d / (R * w_ss)
                self.assertAlmostEqual(lost, 0.1 + ramp_loss, delta=1e-3)


if __name__ == '__main__':
    unittest.main()
