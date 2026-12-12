import math
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ddr_base_driver.odometry import CommandOdometry, EncoderOdometry, EncoderParams, parse_enc

R, B, F, P = 0.0335915, 0.12873, 24, 20


def v_of(rpm):
    """Expected wheel speed from requirements section 1: R * F / P * 2*pi/60 * r."""
    return rpm * F / P * 2 * math.pi / 60 * R


def run(odom, rpm_l, rpm_r, n, t0=0.0, dt=0.1):
    for k in range(n):
        odom.update_enc(rpm_l, rpm_r, t0 + k * dt)


class ParseEncTests(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(parse_enc('ENC 12.50 0.00'), (12.5, 0.0))
        self.assertEqual(parse_enc('ENC -1.00 2.00', signed=True), (-1.0, 2.0))
        self.assertEqual(parse_enc('ENC 1e+2 2E-1'), (100.0, 0.2))

    def test_invalid(self):
        for line in ('ENC 1.0', 'ENC 1 2 3', 'IMU 1 2', 'ENC a 1', 'ENC nan 1',
                     'ENC 1_0 2', 'ENC 1 2_0', 'ENC +1 2', 'ENC 1 +2',
                     'ENC inf 1', 'ENC -1.00 2.00', 'ENC1 2 3', ''):
            with self.subTest(line=line):
                self.assertIsNone(parse_enc(line))


class EncoderOdometryTests(unittest.TestCase):
    def test_pulses_per_rev(self):
        self.assertEqual(EncoderParams().pulses_per_rev(), 20.0)
        self.assertEqual(EncoderParams(encoder_pulses_per_rev=40).pulses_per_rev(), 40.0)

    def test_straight(self):
        odom = EncoderOdometry()
        odom.set_command(100, 100)
        run(odom, 30.0, 30.0, 11)  # every sample is one encoder_period_sec
        self.assertAlmostEqual(odom.x, v_of(30.0) * 1.1, places=9)
        self.assertAlmostEqual(odom.y, 0.0, places=12)
        self.assertAlmostEqual(odom.twist(1.0)[0], v_of(30.0), places=12)

    def test_spin_in_place(self):
        odom = EncoderOdometry()
        odom.set_command(-80, 80)
        run(odom, 20.0, 20.0, 5)
        self.assertAlmostEqual(odom.x, 0.0, places=12)
        self.assertAlmostEqual(odom.theta, 2 * v_of(20.0) / B * 0.5, places=9)
        self.assertAlmostEqual(odom.twist(0.4)[1], 2 * v_of(20.0) / B, places=9)

    def test_reverse_and_sign_hold_during_ramp_down(self):
        odom = EncoderOdometry()
        odom.set_command(-100, -100)
        run(odom, 10.0, 10.0, 2)
        odom.set_command(0, 0)  # firmware ramps down, ENC stays unsigned
        run(odom, 5.0, 5.0, 2, t0=0.2)
        self.assertAlmostEqual(odom.x, -(v_of(10.0) * 0.2 + v_of(5.0) * 0.2), places=9)

    def test_signed_encoder_ignores_command_sign(self):
        odom = EncoderOdometry(EncoderParams(encoder_signed=True))
        odom.set_command(100, 100)
        run(odom, -10.0, -10.0, 1)
        self.assertLess(odom.x, 0.0)

    def test_silence_zeroes_twist(self):
        odom = EncoderOdometry()
        run(odom, 30.0, 30.0, 3)
        self.assertNotEqual(odom.twist(0.25)[0], 0.0)
        self.assertEqual(odom.twist(0.2 + 0.3), (0.0, 0.0))

    def test_gap_does_not_change_the_step(self):
        odom = EncoderOdometry(EncoderParams(encoder_timeout_sec=2.0))
        odom.update_enc(0.0, 0.0, 0.0)
        odom.update_enc(10.0, 10.0, 1.5)  # e.g. first line after a stop
        self.assertAlmostEqual(odom.x, v_of(10.0) * 0.1, places=12)

    def test_burst_arrival_gives_same_distance(self):
        """Lines delayed and delivered together (TCP) integrate like evenly spaced ones."""
        even, burst = EncoderOdometry(), EncoderOdometry()
        for odom in (even, burst):
            odom.set_command(100, 60)
        times = [0.0, 0.0, 0.0, 0.31, 0.31, 0.32, 0.6, 0.6, 0.6, 0.6]
        for k, t in enumerate(times):
            rpm = (20.0 + k, 12.0 + k)
            even.update_enc(*rpm, k * 0.1)
            burst.update_enc(*rpm, t)
        for attr in ('x', 'y', 'theta'):
            self.assertAlmostEqual(getattr(burst, attr), getattr(even, attr), places=12)
        self.assertGreater(even.x, 0.0)

    def test_custom_period(self):
        odom = EncoderOdometry(EncoderParams(encoder_period_sec=0.05))
        odom.set_command(1, 1)
        run(odom, 30.0, 30.0, 4, dt=0.05)
        self.assertAlmostEqual(odom.x, v_of(30.0) * 0.2, places=12)

    def test_twist_has_no_side_effect(self):
        odom = EncoderOdometry()
        run(odom, 30.0, 30.0, 2)
        self.assertEqual(odom.twist(5.0), (0.0, 0.0))
        self.assertAlmostEqual(odom.twist(0.15)[0], v_of(30.0), places=12)  # asked for an earlier time

    def test_diagnostics_count_missed_lines(self):
        odom = EncoderOdometry()
        times = [0.0, 0.1, 0.2, 0.4, 0.5, 2.0, 2.1, 2.3]  # 0.3 lost; stop; 2.2 lost
        for t in times:
            odom.update_enc(10.0, 10.0, t)
        self.assertEqual(odom.diagnostics()['missed_lines'], 2)

    def test_diagnostics_burst_is_not_missed_and_period_is_measured(self):
        odom = EncoderOdometry()
        for t in (0.0, 0.101, 0.202, 0.45, 0.45, 0.505):  # 0.303 and 0.404 arrive late together
            odom.update_enc(10.0, 10.0, t)
        diag = odom.diagnostics()
        self.assertEqual(diag['missed_lines'], 0)
        self.assertAlmostEqual(diag['mean_period_sec'], 0.101, places=9)
        self.assertIsNone(EncoderOdometry().diagnostics()['mean_period_sec'])

    def test_per_wheel_radius(self):
        odom = EncoderOdometry(EncoderParams(wheel_radius_left=0.03))
        self.assertAlmostEqual(odom.wheel_speed('left', 10.0), v_of(10.0) * 0.03 / R, places=12)
        self.assertAlmostEqual(odom.wheel_speed('right', 10.0), v_of(10.0), places=12)

    def test_quantized_pulses_give_whole_pulse_distance(self):
        odom = EncoderOdometry()
        for k, n in enumerate((1, 2, 3, 2)):  # pulses per 0.1 s period
            odom.update_enc(n * 60 / (F * 0.1), n * 60 / (F * 0.1), k * 0.1)
        self.assertAlmostEqual(odom.x, 8 * 2 * math.pi * R / P, places=9)


class ResetTests(unittest.TestCase):
    """reset(): the pose restarts from the origin with re-aligned baselines (#120)."""

    def test_encoder_pose_returns_to_origin(self):
        odom = EncoderOdometry()
        odom.set_command(100, 100)
        run(odom, 30.0, 30.0, 11)
        self.assertGreater(odom.x, 0.1)
        odom.reset()
        self.assertEqual((odom.x, odom.y, odom.theta), (0.0, 0.0, 0.0))
        self.assertEqual(odom.twist(1.1), (0.0, 0.0))  # silent until the next ENC line

    def test_encoder_lines_after_reset_match_a_fresh_instance(self):
        driven = EncoderOdometry()
        driven.set_command(-80, 80)
        run(driven, 20.0, 20.0, 5)  # spin in place: theta != 0
        driven.update_imu(30.0, 5.0, 0.5)  # yaw reference captured before the reset
        self.assertNotEqual(driven.theta, 0.0)
        driven.reset()
        driven.set_command(100, 100)
        fresh = EncoderOdometry()
        fresh.set_command(100, 100)
        for k in range(6):
            t = 1.0 + k * 0.1
            for odom in (driven, fresh):
                odom.update_imu(2.0, 0.0, t)
                odom.update_enc(25.0, 25.0, t)
        for attr in ('x', 'y', 'theta'):
            self.assertAlmostEqual(getattr(driven, attr), getattr(fresh, attr), places=12)
        self.assertAlmostEqual(driven.x, v_of(25.0) * 0.6 * math.cos(math.radians(2.0)), places=9)

    def test_gyro_integrated_before_reset_is_not_applied_after(self):
        odom = EncoderOdometry(yaw_source='gyro')
        odom.set_command(100, 100)
        odom.update_imu(0.0, 0.0, 0.0)
        odom.update_imu(0.0, 90.0, 0.1)  # gyro pending: 9 deg of rotation
        odom.reset()
        odom.update_enc(10.0, 10.0, 0.2)  # straight: the encoder delta is 0
        self.assertAlmostEqual(odom.theta, 0.0, places=12)

    def test_imu_yaw_reference_is_recaptured_after_reset(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(40.0, 0.0, 0.0)  # first line: theta follows it
        self.assertAlmostEqual(odom.theta, math.radians(40.0))
        odom.reset()
        odom.update_imu(3.0, 0.0, 0.1)  # a first line again after the reset
        self.assertAlmostEqual(odom.theta, math.radians(3.0))

    def test_reset_keeps_closed_segment_diagnostics(self):
        odom = EncoderOdometry()
        for t in (0.0, 0.1, 0.3, 2.0):  # 0.2 lost; the 2.0 line closes that segment
            odom.update_enc(10.0, 10.0, t)
        self.assertEqual(odom.diagnostics()['missed_lines'], 1)
        odom.reset()
        self.assertEqual(odom.diagnostics()['missed_lines'], 1)

    def test_command_pose_returns_to_origin(self):
        odom = CommandOdometry()
        odom.set_command(100, 100)
        for k in range(10):
            odom.update(0.2, k * 0.2)
        self.assertGreater(odom.x, 0.05)
        odom.reset()
        self.assertEqual((odom.x, odom.y, odom.theta, odom.v, odom.w), (0.0,) * 5)
        odom.update(0.2, 2.2)
        fresh = CommandOdometry()
        fresh.set_command(100, 100)
        fresh.update(0.2, 2.2)
        self.assertAlmostEqual(odom.x, fresh.x, places=12)


if __name__ == '__main__':
    unittest.main()
