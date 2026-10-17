import math
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ddr_base_driver.odometry import (
    CommandOdometry, EncoderOdometry, EncoderParams, covariance, resolve_yaw_source)


class ResolveYawSource(unittest.TestCase):
    """FR-B-6 table (requirements section 3.6)."""

    def test_table(self):
        cases = [('', True, 'imu', False), ('', False, 'encoder', False),
                 ('imu', False, 'imu', True), ('imu', True, 'imu', False),
                 ('encoder', True, 'encoder', True), ('encoder', False, 'encoder', False),
                 ('gyro', True, 'gyro', False), ('gyro', False, 'gyro', False)]
        for yaw_source, use_imu_yaw, source, warns in cases:
            with self.subTest(yaw_source=yaw_source, use_imu_yaw=use_imu_yaw):
                got, warning = resolve_yaw_source(yaw_source, use_imu_yaw)
                self.assertEqual(got, source)
                self.assertEqual(warning is not None, warns)

    def test_unknown_source_is_an_error(self):
        with self.assertRaises(ValueError):
            resolve_yaw_source('compass', True)


class Covariance(unittest.TestCase):
    def test_diagonal(self):
        m = covariance([1, 2, 3, 4, 5, 6])
        self.assertEqual((len(m), m[0], m[7], m[35], sum(m)), (36, 1.0, 2.0, 6.0, 21.0))
        with self.assertRaises(ValueError):
            covariance([0.0] * 5)


class EncoderYawSources(unittest.TestCase):
    def test_imu_yaw_then_stale_falls_back_to_encoder(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.set_command(-50, 50)
        odom.update_imu(10.0, 0.0, now=0.0)       # first IMU sets theta
        self.assertAlmostEqual(odom.theta, math.radians(10.0))
        odom.update_imu(30.0, 5.0, now=0.5)
        odom.update_enc(20.0, 20.0, now=0.55)
        self.assertAlmostEqual(odom.theta, math.radians(30.0), places=12)
        self.assertAlmostEqual(odom.twist(0.55)[1], math.radians(5.0), places=12)
        before = odom.theta
        odom.update_enc(20.0, 20.0, now=1.6)       # IMU is 1.1 s old -> encoder
        self.assertGreater(odom.theta, before)
        self.assertNotAlmostEqual(odom.twist(1.6)[1], math.radians(5.0))

    def test_imu_yaw_wraps_through_180(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(179.0, 0.0, now=0.0)
        odom.update_imu(-179.0, 0.0, now=0.1)
        odom.update_enc(0.0, 0.0, now=0.15)
        self.assertAlmostEqual(odom.theta, math.radians(-179.0), places=12)

    def test_gyro_integrates_gz(self):
        odom = EncoderOdometry(yaw_source='gyro')
        for k in range(5):
            odom.update_imu(0.0, 10.0, now=k * 0.1)  # 10 deg/s for 0.4 s
        odom.update_enc(0.0, 0.0, now=0.45)
        self.assertAlmostEqual(odom.theta, math.radians(4.0), places=12)

    def test_zero_on_start(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.imu.zero_on_start = True
        odom.update_imu(90.0, 0.0, now=0.0)
        odom.update_imu(100.0, 0.0, now=0.1)
        odom.update_enc(0.0, 0.0, now=0.15)
        self.assertAlmostEqual(odom.theta, math.radians(10.0), places=12)


def previous_dt_rule(samples, sign=(1.0, 1.0)):
    """EncoderOdometry.update_enc of #74 before the fixed-period change (dt from arrival)."""
    p, x, y, th, last = EncoderParams(), 0.0, 0.0, 0.0, None
    k = p.firmware_encoder_slits / p.pulses_per_rev() * 2 * math.pi / 60 * p.wheel_radius
    for rl, rr, now in samples:
        dt = 0.1 if last is None or now - last >= 0.3 else min(max(now - last, 0.0), 0.5)
        last = now
        vl, vr = sign[0] * rl * k, sign[1] * rr * k
        ds, dth = (vr + vl) / 2 * dt, (vr - vl) / p.wheel_separation * dt
        x += ds * math.cos(th + dth / 2)
        y += ds * math.sin(th + dth / 2)
        th = math.atan2(math.sin(th + dth), math.cos(th + dth))
    return x, y, th


class EncoderModeMatchesPreviousDtRule(unittest.TestCase):
    """With ENC every 0.1 s (no bursts) the fixed period gives the same pose as the old rule."""

    def test_even_arrival(self):
        samples = [(20.0 + k % 7, 15.0 + k % 5, k * 0.1) for k in range(60)]
        samples += [(10.0, 30.0, 6.0 + k * 0.1) for k in range(40)]  # after a 0.1 s gap
        for yaw_source in ('encoder', 'imu', 'gyro'):  # no IMU -> all use encoder yaw
            with self.subTest(yaw_source=yaw_source):
                odom = EncoderOdometry(yaw_source=yaw_source)
                odom.set_command(-100, 100)
                for rl, rr, now in samples:
                    odom.update_enc(rl, rr, now)
                ref = previous_dt_rule(samples, sign=(-1.0, 1.0))
                for got, want in zip((odom.x, odom.y, odom.theta), ref):
                    self.assertAlmostEqual(got, want, delta=1e-9)


def reference_publish(state, dt, now):
    """base_driver_node.publish_odometry at ba94817 (pose/twist part)."""
    if dt <= 0:
        return
    v_left_m = state['left_vel'] / 255 * 0.3
    v_right_m = state['right_vel'] / 255 * 0.3
    v_linear = (v_left_m + v_right_m) / 2.0
    v_angular = (v_right_m - v_left_m) / 0.14
    fresh = state['last_imu'] is not None and now - state['last_imu'] < 1.0
    if state['imu_yaw'] is not None and fresh:
        state['theta'] = state['imu_yaw']
    else:
        state['theta'] += v_angular * dt
    state['theta'] = math.atan2(math.sin(state['theta']), math.cos(state['theta']))
    state['x'] += v_linear * math.cos(state['theta']) * dt
    state['y'] += v_linear * math.sin(state['theta']) * dt
    state['w'] = state['gz'] if fresh else v_angular


class CommandModeMatchesDriver(unittest.TestCase):
    """NFR-B-3: defaults (use_imu_yaw=true -> imu) give the old result within 1e-9."""

    def test_sequence(self):
        ref = {'left_vel': 0, 'right_vel': 0, 'imu_yaw': None, 'gz': 0.0, 'last_imu': None,
               'x': 0.0, 'y': 0.0, 'theta': 0.0, 'w': 0.0}
        odom = CommandOdometry(yaw_source=resolve_yaw_source('', True)[0])
        t = 0.0
        for k in range(200):
            t = k * 0.2
            vel = (120, 200) if k < 80 else (-90, 60)
            ref['left_vel'], ref['right_vel'] = vel
            odom.set_command(*vel)
            if 20 <= k < 120 and k % 2 == 0:       # IMU for a while, then stale
                yaw, gz = 0.01 * k - 0.5, 3.0
                if ref['imu_yaw'] is None:
                    ref['theta'] = math.radians(yaw)
                ref['imu_yaw'], ref['gz'], ref['last_imu'] = math.radians(yaw), math.radians(gz), t
                odom.update_imu(yaw, gz, t)
            reference_publish(ref, 0.2, t)
            odom.update(0.2, t)
            for key, got in (('x', odom.x), ('y', odom.y), ('theta', odom.theta), ('w', odom.w)):
                self.assertAlmostEqual(got, ref[key], delta=1e-9, msg=f'{key} at step {k}')


if __name__ == '__main__':
    unittest.main()
