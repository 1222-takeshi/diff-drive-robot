import math
import re
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
REPO_ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO_ROOT))

from ddr_base_driver.odometry import (
    CommandOdometry, EncoderOdometry, EncoderParams, covariance, parse_enc,
    resolve_yaw_source)

from tools.mock_pico.kinematics import Body  # noqa: E402
from tools.mock_pico.mock_pico import MockPico  # noqa: E402
from tools.mock_pico.wheel_model import WheelModel  # noqa: E402

PKG = Path(__file__).resolve().parents[1]
MOCK_PARAMS = REPO_ROOT / 'tools' / 'mock_pico' / 'mock_params.yaml'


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


def scalars(path, indent):
    """{key: float} of the 'key: value' lines at the given indent (comments dropped)."""
    out = {}
    for line in path.read_text().splitlines():
        m = re.fullmatch(' ' * indent + r'(\w+):\s*([0-9]+(?:\.[0-9]+)?)\s*(#.*)?', line)
        if m:
            out[m.group(1)] = float(m.group(2))
    return out


class SimInPlaceRotationYaw(unittest.TestCase):
    """#87 (FU-6): encoder yaw of an in-place rotation against the mock Pico.

    The mock is the truth: its body turns with the true wheel_separation
    (mock_params.yaml, 0.1287), and its ENC lines are fed to an
    EncoderOdometry built from params_sim.yaml. Before params_sim.yaml the
    driver ran with wheel_separation 0.14 and the encoder yaw was about
    8.8% off ((0.14 - 0.1287) / 0.1287); the pass limit is a 2% relative
    error. yaw_source='encoder' because wheel_separation enters the yaw
    only on the encoder path (the IMU yaw is the true yaw by construction).
    """

    def run_rotation(self):
        truth = scalars(MOCK_PARAMS, 0)
        sim = scalars(PKG / 'config' / 'params_sim.yaml', 4)
        wheel = WheelModel(target_rpm_max_fw=truth['target_rpm_max_fw'],
                           ramp_rpm_per_step=truth['ramp_rpm_per_step'],
                           ctrl_period=truth['ctrl_period'],
                           watchdog_sec=truth['watchdog_sec'],
                           true_encoder_slits=int(truth['true_encoder_slits']),
                           firmware_encoder_slits=int(truth['firmware_encoder_slits']))
        body = Body(wheel_radius=truth['wheel_radius'],
                    wheel_separation=truth['wheel_separation'])
        mock = MockPico(wheel, body, now=0.0)
        params = EncoderParams(wheel_radius=sim['wheel_radius'],
                               wheel_separation=sim['wheel_separation'],
                               encoder_slits=int(sim['encoder_slits']),
                               firmware_encoder_slits=int(sim['firmware_encoder_slits']),
                               encoder_period_sec=truth['ctrl_period'])
        odom = EncoderOdometry(params, yaw_source='encoder')
        odom.set_command(-255, 255)  # in-place rotation, CCW
        mock.on_rx(b'VEL -255 255\n', 0.0)
        driver_yaw = prev = 0.0
        for k in range(1, 21):  # 20 control cycles = 2.0 s of virtual time
            now = k * truth['ctrl_period']
            if k % 2 == 0:
                mock.on_rx(b'VEL -255 255\n', now)  # the node resends at 5 Hz (watchdog)
            for line in mock.tick(now):
                enc = parse_enc(line)
                if enc is not None:
                    odom.update_enc(enc[0], enc[1], now)
                    d = odom.theta - prev
                    driver_yaw += math.atan2(math.sin(d), math.cos(d))  # unwrap
                    prev = odom.theta
        return body.yaw, driver_yaw

    def test_encoder_yaw_matches_true_yaw(self):
        true_yaw, driver_yaw = self.run_rotation()
        self.assertGreater(true_yaw, 3.0)  # about 273 deg: a real turn, not noise
        rel = abs(driver_yaw - true_yaw) / true_yaw
        self.assertLessEqual(rel, 0.02,
                             f'encoder yaw error {rel:.2%} with params_sim wheel_separation')


if __name__ == '__main__':
    unittest.main()
