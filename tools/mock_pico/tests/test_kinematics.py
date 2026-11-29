import math
import unittest

from tools.mock_pico.kinematics import Body
from tools.mock_pico.wheel_model import WheelModel

R, B = 0.0335915, 0.12873


def drive(vel_l, vel_r, seconds, slits=20):
    """Run wheel model + body for `seconds` at 10 Hz; return (body, wheel model)."""
    m, body = WheelModel(true_encoder_slits=slits), Body()
    m.set_target(vel_l, vel_r, now=0.0)
    for _ in range(round(seconds / 0.1)):
        m.step()
        body.advance(m.omega[0], m.omega[1], 0.1)
    return body, m


def omega_ss(vel, slits=20):
    return abs(vel) * 50 / 255 * 24 / slits * 2 * math.pi / 60


class Straight(unittest.TestCase):
    """AC-M-6 (v1.3.25): d = r*w_ss*(T - L_ramp) within 1% of r*w_ss*T, counted from t_B."""

    def test_distance(self):
        body, _ = drive(100, 100, 5.0)  # the first step is t_B
        w = omega_ss(100)
        r_ss = 100 * 50 / 255
        l_ramp = 0.1 * sum(1 - 5 * k / r_ss for k in range(1, math.ceil(r_ss / 5)))
        self.assertLessEqual(abs(body.x - R * w * (5.0 - l_ramp)), 0.01 * R * w * 5.0)
        self.assertAlmostEqual(body.y, 0.0, places=12)

    def test_slit_ratio(self):
        """AC-M-6a: distance(20 slits) / distance(24 slits) = 24/20 +-1%."""
        d20, d24 = drive(100, 100, 5.0, 20)[0].x, drive(100, 100, 5.0, 24)[0].x
        self.assertAlmostEqual(d20 / d24, 24 / 20, delta=0.012)


class Turn(unittest.TestCase):
    def test_left_turn_yaw_and_gz_positive(self):
        body, m = drive(-100, 100, 3.0)
        self.assertGreater(body.yaw, 0.0)
        gz = float(body.imu_line().split()[6])
        expected = 2 * R * omega_ss(100) / B * 180 / math.pi
        self.assertAlmostEqual(gz, expected, delta=0.01 * expected)

    def test_right_turn_negative(self):
        body, m = drive(100, -100, 1.0)
        self.assertLess(body.yaw, 0.0)
        self.assertLess(float(body.imu_line().split()[6]), 0.0)


class ImuLine(unittest.TestCase):
    """FR-M-12: 7 tokens, 2 decimals, yaw in [0, 360)."""

    def test_format_and_wrap(self):
        body = Body(imu_yaw_offset_deg=350.0)
        self.assertEqual(body.imu_line(), 'IMU 350.00 0.00 0.00 0.00 0.00 0.00\n')
        body.yaw = math.radians(20.0)
        self.assertEqual(body.imu_line().split()[1], '10.00')
        near_zero = Body()
        near_zero.yaw = math.radians(-0.001)  # 359.999 must not print as 360.00
        self.assertEqual(near_zero.imu_line().split()[1], '0.00')
        body.advance(1.0, -1.0, 0.0)
        self.assertEqual(len(body.imu_line().split()), 7)

    def test_negative_and_multi_turn_yaw_wrap(self):
        body = Body()
        for deg, text in ((-90.0, '270.00'), (3 * 360 + 30.0, '30.00'), (-(3 * 360 + 30.0), '330.00')):
            body.yaw = math.radians(deg)
            self.assertEqual(body.imu_line().split()[1], text)
        offset = Body(imu_yaw_offset_deg=30.0)
        offset.yaw = math.radians(-100.0)
        self.assertEqual(offset.imu_line().split()[1], '290.00')

    def test_full_line_with_nonzero_gz(self):
        body = Body()
        body.yaw = math.radians(-90.0)
        body.advance(-5.0, 5.0, 0.0)  # w = 0.0335915 * 10 / 0.12873 rad/s = 149.51 deg/s
        self.assertEqual(body.imu_line(), 'IMU 270.00 0.00 0.00 0.00 0.00 149.51\n')

    def test_zero_gz_is_never_negative_zero(self):
        body = Body()
        body.advance(3.0, 3.0, 0.0)
        self.assertEqual(body.imu_line().split()[6], '0.00')
        body.advance(1.0, 1.0 - 1e-9, 0.0)  # tiny negative gz rounds to -0.0
        self.assertEqual(body.imu_line().split()[6], '0.00')

    def test_gz_follows_the_last_advance_even_for_zero_dt(self):
        body = Body()
        self.assertEqual(body.imu_line().split()[6], '0.00')  # initial omega is 0
        body.advance(-5.0, 5.0, 0.1)
        self.assertEqual(body.imu_line().split()[6], '149.51')
        body.advance(0.0, 0.0, 0.0)  # the stop is visible at once; yaw keeps the motion
        self.assertEqual(body.imu_line().split()[6], '0.00')
        self.assertGreater(body.yaw, 0.0)

    def test_substeps_match_closed_form_arc(self):
        body = Body()
        body.advance(-5.0, 5.0, 0.0)
        body.advance(9.0, 11.0, 1.0)
        v, w = body.twist(9.0, 11.0)
        self.assertAlmostEqual(body.x, v / w * math.sin(w), places=7)
        self.assertAlmostEqual(body.y, v / w * (1 - math.cos(w)), places=7)


if __name__ == '__main__':
    unittest.main()
