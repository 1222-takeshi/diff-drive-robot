import math
import unittest

from tools.mock_pico.kinematics import Body
from tools.mock_pico.wheel_model import WheelModel

R, B = 0.0336, 0.1287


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
    """AC-M-6: r*w_ss*(T-0.2) <= d <= r*w_ss*(T+0.4)."""

    def test_distance(self):
        body, _ = drive(100, 100, 5.0)
        w = omega_ss(100)
        self.assertLessEqual(R * w * (5.0 - 0.2), body.x)
        self.assertLessEqual(body.x, R * w * (5.0 + 0.4))
        self.assertAlmostEqual(body.y, 0.0, places=12)

    def test_slit_ratio(self):
        """AC-M-6a: distance(20 slits) / distance(24 slits) = 24/20 +-1%."""
        d20, d24 = drive(100, 100, 5.0, 20)[0].x, drive(100, 100, 5.0, 24)[0].x
        self.assertAlmostEqual(d20 / d24, 24 / 20, delta=0.012)


class Turn(unittest.TestCase):
    def test_left_turn_yaw_and_gz_positive(self):
        body, m = drive(-100, 100, 3.0)
        self.assertGreater(body.yaw, 0.0)
        gz = float(body.imu_line(*m.omega).split()[6])
        expected = 2 * R * omega_ss(100) / B * 180 / math.pi
        self.assertAlmostEqual(gz, expected, delta=0.01 * expected)

    def test_right_turn_negative(self):
        body, m = drive(100, -100, 1.0)
        self.assertLess(body.yaw, 0.0)
        self.assertLess(float(body.imu_line(*m.omega).split()[6]), 0.0)


class ImuLine(unittest.TestCase):
    """FR-M-12: 7 tokens, 2 decimals, yaw in [0, 360)."""

    def test_format_and_wrap(self):
        body = Body(imu_yaw_offset_deg=350.0)
        self.assertEqual(body.imu_line(0.0, 0.0), 'IMU 350.00 0.00 0.00 0.00 0.00 0.00\n')
        body.yaw = math.radians(20.0)
        self.assertEqual(body.imu_line(0.0, 0.0).split()[1], '10.00')
        near_zero = Body()
        near_zero.yaw = math.radians(-0.001)  # 359.999 must not print as 360.00
        self.assertEqual(near_zero.imu_line(0.0, 0.0).split()[1], '0.00')
        self.assertEqual(len(body.imu_line(1.0, -1.0).split()), 7)

    def test_substeps_match_closed_form_arc(self):
        body = Body()
        body.advance(-5.0, 5.0, 0.0)
        body.advance(9.0, 11.0, 1.0)
        v, w = body.twist(9.0, 11.0)
        self.assertAlmostEqual(body.x, v / w * math.sin(w), places=7)
        self.assertAlmostEqual(body.y, v / w * (1 - math.cos(w)), places=7)


if __name__ == '__main__':
    unittest.main()
