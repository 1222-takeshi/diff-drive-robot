import math
import unittest

from tools.mock_pico.wheel_model import WheelModel


def enc_values(line):
    _, left, right = line.split()
    return float(left), float(right)


class RampAndSteadyState(unittest.TestCase):
    """AC-M-2: row k (k = 0, 1, ...) reports R = min(5k, R_ss)."""

    def test_ramp_rows(self):
        m = WheelModel()
        m.set_target(100, 100, now=0.0)
        r_ss = 100 * 50 / 255
        rows = [enc_values(m.step())[0] for _ in range(15)]
        for k, r in enumerate(rows):
            self.assertAlmostEqual(r, round(min(5 * k, r_ss), 2), places=6)

    def test_true_wheel_speed_uses_f_over_p_true(self):
        m = WheelModel(true_encoder_slits=20, firmware_encoder_slits=24)
        m.set_target(255, -255, now=0.0)
        for _ in range(12):
            m.step()
        w = 50 * 24 / 20 * 2 * math.pi / 60
        self.assertAlmostEqual(m.omega[0], w, places=12)
        self.assertAlmostEqual(m.omega[1], -w, places=12)
        self.assertIn('F/P_true=1.2000', m.describe())

    def test_enc_rows_are_invariant_to_true_encoder_slits(self):
        for quantize in (False, True):
            with self.subTest(quantize=quantize):
                m20 = WheelModel(true_encoder_slits=20, firmware_encoder_slits=24,
                                 quantize=quantize)
                m24 = WheelModel(true_encoder_slits=24, firmware_encoder_slits=24,
                                 quantize=quantize)
                for model in (m20, m24):
                    model.set_target(255, -128, now=0.0)

                rows20 = [m20.step() for _ in range(16)]
                rows24 = [m24.step() for _ in range(16)]
                self.assertEqual(rows20, rows24)
                self.assertEqual(enc_values(rows24[0]), (0.0, 0.0))
                steady_right = 25.0 if quantize else 25.10
                self.assertEqual(enc_values(rows24[-1]), (50.0, steady_right))
                for omega20, omega24 in zip(m20.omega, m24.omega):
                    self.assertAlmostEqual(omega20 / omega24, 24 / 20, places=12)

    def test_nonzero_target_reversal_preserves_ramp(self):
        m = WheelModel()
        m.set_target(255, -255, now=0.0)
        for _ in range(4):
            m.step()
        self.assertEqual(m.ramp, [20.0, 20.0])
        self.assertGreater(m.omega[0], 0.0)
        self.assertLess(m.omega[1], 0.0)

        m.set_target(-51, 153, now=0.4)  # New ramp goals are 10 and 30 rpm.
        self.assertEqual(enc_values(m.step()), (20.0, 20.0))
        self.assertEqual(m.ramp, [15.0, 25.0])
        rpm_to_omega = 24 / 20 * 2 * math.pi / 60
        self.assertAlmostEqual(m.omega[0], -15 * rpm_to_omega, places=12)
        self.assertAlmostEqual(m.omega[1], 25 * rpm_to_omega, places=12)
        self.assertEqual(enc_values(m.step()), (15.0, 25.0))
        self.assertEqual(m.ramp, [10.0, 30.0])


class StopAndRampDown(unittest.TestCase):
    """AC-M-3: ENC rows after the stop = ceil(R_ss/5) - 1, then silence."""

    def test_rows_after_stop(self):
        m = WheelModel()
        m.set_target(100, 100, now=0.0)
        for _ in range(20):
            m.step()
        m.set_target(0, 0, now=2.0)
        lines = [m.step() for _ in range(20)]
        sent = [l for l in lines if l is not None]
        self.assertEqual(len(sent), math.ceil((100 * 50 / 255) / 5) - 1)
        self.assertTrue(all(l is None for l in lines[len(sent):]))
        self.assertEqual(m.omega, [0.0, 0.0])

    def test_sign_is_kept_while_ramping_down(self):
        m = WheelModel()
        m.set_target(-100, 50, now=0.0)
        for _ in range(5):
            m.step()
        m.set_target(0, 0, now=0.5)
        m.step()
        self.assertLess(m.omega[0], 0.0)
        self.assertGreater(m.omega[1], 0.0)


class FirmwareStopDirection(unittest.TestCase):
    """DQ-23 --fw-stop-dir: a wheel with target 0 ramps down on the forward side."""

    def reverse_then(self, fw_stop_dir, left, right):
        m = WheelModel(fw_stop_dir=fw_stop_dir)
        m.set_target(-255, -255, now=0.0)
        for _ in range(12):
            m.step()
        m.set_target(left, right, now=1.2)
        return m, [m.step() for _ in range(3)]

    def test_default_keeps_reverse(self):
        m, _ = self.reverse_then(False, 0, 0)
        self.assertLess(m.omega[0], 0.0)
        self.assertLess(m.omega[1], 0.0)

    def test_option_turns_forward_with_same_enc(self):
        m_off, enc_off = self.reverse_then(False, 0, 0)
        m_on, enc_on = self.reverse_then(True, 0, 0)
        self.assertEqual(enc_on, enc_off)  # ENC is unsigned: the driver cannot tell
        for i in range(2):
            self.assertGreater(m_on.omega[i], 0.0)
            self.assertAlmostEqual(m_on.omega[i], -m_off.omega[i], places=12)

    def test_option_only_affects_the_wheel_with_target_zero(self):
        m, _ = self.reverse_then(True, 0, -100)
        self.assertGreater(m.omega[0], 0.0)
        self.assertLess(m.omega[1], 0.0)


class Watchdog(unittest.TestCase):
    """AC-M-4 / FR-M-10: stop at once after 300 ms without a valid VEL."""

    def test_watchdog(self):
        m = WheelModel()
        m.set_target(100, 100, now=1.0)
        for _ in range(5):
            m.step()
        self.assertFalse(m.check_watchdog(1.300))
        self.assertTrue(m.check_watchdog(1.301))
        self.assertEqual((m.omega, m.ramp), ([0.0, 0.0], [0.0, 0.0]))
        self.assertIsNone(m.step())

    def test_new_vel_recovers_after_watchdog_stop(self):
        m = WheelModel()
        m.set_target(100, -100, now=1.0)
        for _ in range(5):
            m.step()
        self.assertTrue(m.check_watchdog(1.301))
        self.assertEqual((m.ramp, m.omega), ([0.0, 0.0], [0.0, 0.0]))
        self.assertIsNone(m.step())

        m.set_target(-100, 100, now=1.4)
        self.assertFalse(m.check_watchdog(1.4))
        rpm_to_omega = 24 / 20 * 2 * math.pi / 60
        for measured, ramp in ((0.0, 5.0), (5.0, 10.0)):
            self.assertEqual(enc_values(m.step()), (measured, measured))
            self.assertEqual(m.ramp, [ramp, ramp])
            self.assertAlmostEqual(m.omega[0], -ramp * rpm_to_omega, places=12)
            self.assertAlmostEqual(m.omega[1], ramp * rpm_to_omega, places=12)

        self.assertFalse(m.check_watchdog(1.7))
        self.assertTrue(m.check_watchdog(1.701))
        self.assertEqual((m.ramp, m.omega), ([0.0, 0.0], [0.0, 0.0]))
        self.assertIsNone(m.step())


class Quantize(unittest.TestCase):
    """AC-M-11: R is a multiple of 60/(F*dt); total pulses within 1."""

    def test_quantized_rows(self):
        m = WheelModel(quantize=True)
        m.set_target(100, 100, now=0.0)
        rows = [enc_values(m.step())[0] for _ in range(100)]
        unit = 60 / (24 * 0.1)
        for r in rows:
            self.assertAlmostEqual(r / unit, round(r / unit), places=6)
        exact = sum(min(5 * k, 100 * 50 / 255) for k in range(100)) * 24 / 20 / 60 * 0.1 * 20
        self.assertLessEqual(abs(sum(rows) / unit - exact), 1.0)

    def test_stop_clears_fractional_pulses(self):
        """A restart after a ramp-down stop reports the same ENC as a fresh start."""
        m = WheelModel(quantize=True)
        m.set_target(100, 100, now=0.0)
        for _ in range(2):
            m.step()
        m.set_target(0, 0, now=0.2)
        # ramp 10 rpm -> 0 at 5 rpm per step: stopped within 3 steps (bound 10)
        for _ in range(10):
            if m.step() is None:
                break
        else:
            self.fail('wheel did not stop')
        fresh = WheelModel(quantize=True)
        fresh.set_target(100, 100, now=1.0)
        m.set_target(100, 100, now=1.0)
        self.assertEqual([m.step() for _ in range(4)],
                         [fresh.step() for _ in range(4)])

    def test_watchdog_clears_fractional_pulses(self):
        """A restart right after the watchdog stop reports the same ENC as a fresh start."""
        m = WheelModel(quantize=True)
        m.set_target(100, 100, now=0.0)
        for _ in range(5):
            m.step()
        self.assertTrue(m.check_watchdog(0.301))
        # no step() here: only the watchdog reset can clear the fractional pulses
        fresh = WheelModel(quantize=True)
        fresh.set_target(100, 100, now=0.4)
        m.set_target(100, 100, now=0.4)
        self.assertEqual([m.step() for _ in range(4)],
                         [fresh.step() for _ in range(4)])

    def test_signed_enc(self):
        m = WheelModel(signed_enc=True)
        m.set_target(-100, 100, now=0.0)
        m.step()
        left, right = enc_values(m.step())
        self.assertLess(left, 0.0)
        self.assertGreater(right, 0.0)


if __name__ == '__main__':
    unittest.main()
