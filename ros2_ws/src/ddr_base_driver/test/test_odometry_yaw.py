import math
import re
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
REPO_ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO_ROOT))

from ddr_base_driver.odometry import (
    CommandOdometry, EncoderOdometry, EncoderParams, ImuState, covariance,
    parse_enc, resolve_yaw_source)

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
        # the sample is 0.05 s old at the ENC line: advanced by gz * age
        self.assertAlmostEqual(odom.theta, math.radians(30.25), places=12)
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

    def test_imu_delta_theta_is_wrapped_with_nonzero_enc(self):
        """AC-B-8: +179 -> -179 deg is a +2 deg step, so the midpoint heading is 180 deg.

        Without wrapping the step is -358 deg, the midpoint heading becomes 0
        and x would advance the wrong way; theta alone cannot show it because
        the final theta is wrapped anyway.
        """
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(179.0, 0.0, now=0.0)
        odom.update_imu(-179.0, 0.0, now=0.1)
        odom.update_enc(20.0, 20.0, now=0.1)
        ds = odom.wheel_speed('right', 20.0) * odom.p.encoder_period_sec
        mid = math.radians(180.0)
        self.assertGreater(ds, 0.0)
        self.assertAlmostEqual(odom.x, ds * math.cos(mid), places=12)
        self.assertAlmostEqual(odom.y, ds * math.sin(mid), places=12)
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
    """base_driver_node.publish_odometry at ba94817 (pose/twist part), with
    the yaw_at change: theta is the IMU yaw advanced by gz over its age
    (capped at 0.25 s) instead of the raw last sample."""
    if dt <= 0:
        return
    v_left_m = state['left_vel'] / 255 * 0.3
    v_right_m = state['right_vel'] / 255 * 0.3
    v_linear = (v_left_m + v_right_m) / 2.0
    v_angular = (v_right_m - v_left_m) / 0.14
    fresh = state['last_imu'] is not None and now - state['last_imu'] < 1.0
    if state['imu_yaw'] is not None and fresh:
        state['theta'] = state['imu_yaw'] + state['gz'] * min(now - state['last_imu'], 0.25)
    else:
        state['theta'] += v_angular * dt
    state['theta'] = math.atan2(math.sin(state['theta']), math.cos(state['theta']))
    state['x'] += v_linear * math.cos(state['theta']) * dt
    state['y'] += v_linear * math.sin(state['theta']) * dt
    state['w'] = state['gz'] if fresh else v_angular


class CommandModeMatchesDriver(unittest.TestCase):
    """NFR-B-3: defaults (use_imu_yaw=true -> imu) give the old result within
    1e-9, apart from the yaw_at advance of the IMU yaw (see reference_publish)."""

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
    (mock_params.yaml, 0.12873), and its ENC lines are fed to an
    EncoderOdometry built from params_sim.yaml. Before params_sim.yaml the
    driver ran with wheel_separation 0.14 and the encoder yaw was about
    8.8% off ((0.14 - 0.12873) / 0.12873); the pass limit is a 2% relative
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


class ImuYawAt(unittest.TestCase):
    """yaw_at: the last IMU yaw advanced by its gz over the sample's age."""

    def test_none_before_first_line(self):
        self.assertIsNone(ImuState().yaw_at(1.0))

    def test_no_advance_at_or_before_the_sample_time(self):
        imu = ImuState()
        imu.update(30.0, 90.0, now=1.0)
        self.assertAlmostEqual(imu.yaw_at(1.0), math.radians(30.0))
        self.assertAlmostEqual(imu.yaw_at(0.9), math.radians(30.0))

    def test_advances_by_gz_times_age(self):
        imu = ImuState()
        imu.update(30.0, 90.0, now=1.0)
        self.assertAlmostEqual(imu.yaw_at(1.1), math.radians(39.0))

    def test_advance_is_capped(self):
        imu = ImuState()  # extrapolate_sec defaults to 0.25
        imu.update(0.0, 90.0, now=0.0)
        self.assertAlmostEqual(imu.yaw_at(1.0), math.radians(22.5))

    def test_advance_wraps(self):
        imu = ImuState()
        imu.update(179.0, 90.0, now=0.0)
        self.assertAlmostEqual(imu.yaw_at(0.1), math.radians(-172.0))

    def test_negative_extrapolate_sec_is_an_error(self):
        with self.assertRaises(ValueError):
            ImuState(extrapolate_sec=-0.1)


class ImuPairingLag(unittest.TestCase):
    """One firmware cycle sends ENC then IMU, and the IMU yaw is the yaw at
    the end of that cycle. Theta after the ENC line must be that cycle-end
    yaw in either line order: pairing ENC with the previous cycle's yaw
    (the old behaviour) lags by omega * period -- 3 deg at 30 deg/s.
    """

    OMEGA = math.radians(30.0)  # rad/s, in-place rotation
    PERIOD = 0.1

    def run_cycles(self, imu_first):
        p = EncoderParams()
        odom = EncoderOdometry(p, yaw_source='imu')
        odom.set_command(-255, 255)  # in-place rotation, CCW
        v = self.OMEGA * p.wheel_separation / 2.0  # surface speed of each wheel
        rpm = v * 60.0 / (2.0 * math.pi * p.wheel_radius) \
            * p.pulses_per_rev() / p.firmware_encoder_slits
        odom.update_imu(0.0, 30.0, now=0.0)  # first line: theta = 0, gz = 30 deg/s
        thetas = []
        for k in range(1, 21):
            now = k * self.PERIOD
            yaw_deg = math.degrees(self.OMEGA * now) % 360.0
            if imu_first:
                odom.update_imu(yaw_deg, 30.0, now)
                odom.update_enc(rpm, rpm, now)
            else:
                odom.update_enc(rpm, rpm, now)
                odom.update_imu(yaw_deg, 30.0, now)
            thetas.append(odom.theta)
        return thetas

    def test_theta_is_the_cycle_end_yaw_in_either_order(self):
        for imu_first in (False, True):
            with self.subTest(imu_first=imu_first):
                for k, theta in enumerate(self.run_cycles(imu_first), start=1):
                    self.assertAlmostEqual(theta, self.OMEGA * k * self.PERIOD,
                                           delta=math.radians(0.01),
                                           msg=f'cycle {k}')


class CommandImuYawAt(unittest.TestCase):
    def test_update_advances_the_imu_yaw_by_its_age(self):
        odom = CommandOdometry(yaw_source='imu')
        odom.update_imu(10.0, 90.0, now=0.0)  # first line: theta = 10 deg
        odom.update(0.2, now=0.1)             # tick 0.1 s after the sample
        self.assertAlmostEqual(odom.theta, math.radians(19.0))


class GyroPendingFlush(unittest.TestCase):
    """#364: gyro integrated after the last ENC line reaches theta on flush.

    The mock sends ENC then IMU and stops sending ENC once the wheels stop,
    so the final steady 2.7998 deg plus the 0.9210 deg stopping tail stayed
    pending. Silence itself is the node's decision (test_base_driver_node);
    here the flush is called directly.
    """

    def make(self, yaw_source='gyro'):
        odom = EncoderOdometry(yaw_source=yaw_source)
        odom.update_imu(0.0, 0.0, now=0.0)
        odom.update_enc(20.0, 20.0, now=0.1)   # last ENC line
        odom.update_imu(0.0, 27.998, now=0.1)  # 2.7998 deg over 0.1 s
        odom.update_imu(0.0, 9.210, now=0.2)   # 0.9210 deg tail, no more ENC
        return odom

    def test_flush_applies_steady_plus_tail_and_keeps_xy(self):
        odom = self.make()
        xy = (odom.x, odom.y)
        odom.flush_pending_gyro(now=0.4)
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)
        self.assertEqual((odom.x, odom.y), xy)

    def test_repeated_flush_does_not_double_count(self):
        odom = self.make()
        for now in (0.4, 0.5, 0.6):
            odom.flush_pending_gyro(now)
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)

    def test_new_imu_during_silence_applies_only_the_new_amount(self):
        odom = self.make()
        odom.flush_pending_gyro(now=0.4)
        odom.update_imu(0.0, 10.0, now=0.5)  # 10 deg/s over 0.3 s since 0.2
        odom.flush_pending_gyro(now=0.6)
        self.assertAlmostEqual(odom.theta, math.radians(6.7208), places=12)

    def test_enc_resumption_does_not_double_count(self):
        odom = self.make()
        odom.flush_pending_gyro(now=0.4)
        odom.update_enc(20.0, 20.0, now=0.5)  # IMU still fresh, nothing pending
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)

    def test_stale_at_exactly_one_second_keeps_theta_and_pending(self):
        odom = self.make()
        odom.flush_pending_gyro(now=1.2)  # last IMU at 0.2: exactly stale_sec
        self.assertEqual(odom.theta, 0.0)
        self.assertAlmostEqual(odom.imu.pending_gyro, math.radians(3.7208), places=12)

    def test_imu_and_encoder_modes_are_unchanged(self):
        for yaw_source in ('imu', 'encoder'):
            with self.subTest(yaw_source=yaw_source):
                odom = self.make(yaw_source)
                odom.flush_pending_gyro(now=0.4)
                self.assertEqual(odom.theta, 0.0)

    def test_before_first_enc_and_after_reset(self):
        odom = EncoderOdometry(yaw_source='gyro')
        odom.update_imu(0.0, 0.0, now=0.0)
        odom.update_imu(0.0, 10.0, now=0.1)
        odom.flush_pending_gyro(now=0.2)
        self.assertEqual(odom.theta, 0.0)
        odom = self.make()
        odom.reset()
        odom.update_imu(0.0, 0.0, now=0.3)
        odom.update_imu(0.0, 10.0, now=0.4)
        odom.flush_pending_gyro(now=0.5)
        self.assertEqual(odom.theta, 0.0)

    def test_flush_wraps_through_180(self):
        odom = EncoderOdometry(yaw_source='gyro')
        odom.update_imu(179.0, 0.0, now=0.0)
        odom.update_enc(0.0, 0.0, now=0.1)
        odom.update_imu(0.0, 20.0, now=0.1)  # 2 deg pending
        odom.flush_pending_gyro(now=0.4)
        self.assertAlmostEqual(odom.theta, math.radians(-179.0), places=12)


class ImuYawFlush(unittest.TestCase):
    """#366: the IMU yaw after the last ENC line reaches theta on flush.

    Same mock shape as GyroPendingFlush: the final steady 2.7998 deg and the
    0.9210 deg stopping tail arrive after ENC stops, so theta used to keep
    the last ENC line's extrapolated value. Silence itself is the node's
    decision (test_base_driver_node); here the flush is called directly.
    """

    def make(self, yaw_source='imu', tail_gz=9.210):
        odom = EncoderOdometry(yaw_source=yaw_source)
        odom.update_imu(0.0, 0.0, now=0.0)
        odom.update_enc(20.0, 20.0, now=0.1)       # last ENC line, theta 0
        odom.update_imu(2.7998, 27.998, now=0.1)   # steady yaw of that cycle
        odom.update_imu(3.7208, tail_gz, now=0.2)  # stopping tail, no more ENC
        return odom

    def encoder_dtheta(self, odom, rpm_left, rpm_right):
        return ((odom.wheel_speed('right', rpm_right) - odom.wheel_speed('left', rpm_left))
                / odom.p.wheel_separation * odom.p.encoder_period_sec)

    def test_flush_applies_steady_plus_tail_without_extrapolation(self):
        odom = self.make()
        before = (odom.x, odom.y, odom.v_left, odom.v_right,
                  odom.diagnostics(), odom.imu.pending_gyro)
        odom.flush_imu_yaw(now=0.4)  # gz 9.210 deg/s over the 0.2 s age is not added
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)
        self.assertEqual((odom.x, odom.y, odom.v_left, odom.v_right,
                          odom.diagnostics(), odom.imu.pending_gyro), before)

    def test_last_enc_jitter_does_not_change_the_final_theta(self):
        before, after = [], []
        for age in (0.096, 0.100, 0.104):  # IMU sample age at the last ENC line
            odom = EncoderOdometry(yaw_source='imu')
            odom.update_imu(0.0, 28.0, now=0.0)
            odom.update_enc(20.0, 20.0, now=age)  # theta = 28 deg/s extrapolated over age
            before.append(odom.theta)
            odom.update_imu(3.7208, 9.210, now=0.2)
            odom.flush_imu_yaw(now=0.4)
            after.append(odom.theta)
        self.assertEqual(len(set(before)), 3)
        self.assertEqual(after, [after[0]] * 3)
        self.assertAlmostEqual(after[0], math.radians(3.7208), places=12)

    def test_repeated_flush_is_idempotent_and_new_imu_is_followed(self):
        odom = self.make()
        for now in (0.4, 0.5, 0.6):
            odom.flush_imu_yaw(now)
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)
        odom.update_imu(10.0, 0.0, now=0.7)  # coasting / hand-pushing during the silence
        odom.flush_imu_yaw(now=0.8)
        self.assertAlmostEqual(odom.theta, math.radians(10.0), places=12)

    def test_imu_stopping_before_enc_does_not_rewind_the_extrapolation(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(0.0, 28.0, now=0.0)
        odom.update_enc(20.0, 20.0, now=0.25)  # capped extrapolation: 28 * 0.25 = 7.0 deg
        odom.flush_imu_yaw(now=0.6)  # IMU still fresh, but no line after the ENC line
        self.assertAlmostEqual(odom.theta, math.radians(7.0), places=12)

    def test_imu_consumed_by_a_later_enc_does_not_rewind_either(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(0.0, 0.0, now=0.0)
        odom.update_enc(20.0, 20.0, now=0.1)
        odom.update_imu(2.8, 28.0, now=0.1)
        odom.update_enc(20.0, 20.0, now=0.35)  # consumes it: 2.8 + 28 * 0.25 = 9.8 deg
        odom.flush_imu_yaw(now=0.7)  # still fresh, but update_enc cleared the order flag
        self.assertAlmostEqual(odom.theta, math.radians(9.8), places=12)

    def test_stale_at_exactly_one_second_keeps_theta_and_pending(self):
        odom = self.make()
        odom.flush_imu_yaw(now=1.199)  # last IMU at 0.2: just inside stale_sec
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)
        odom = self.make()
        pending = odom.imu.pending_gyro
        odom.flush_imu_yaw(now=1.2)  # exactly stale_sec: the tail is missed, not applied stale
        self.assertEqual(odom.theta, 0.0)
        self.assertEqual(odom.imu.pending_gyro, pending)

    def test_resumption_after_a_missed_tail_and_fresh_imu_recovery(self):
        odom = self.make()
        odom.flush_imu_yaw(now=1.2)  # missed (stale)
        dtheta = self.encoder_dtheta(odom, 10.0, 30.0)
        self.assertNotEqual(dtheta, 0.0)
        odom.update_enc(10.0, 30.0, now=1.3)  # stale: encoder fallback, no missed yaw back
        self.assertAlmostEqual(odom.theta, dtheta, places=12)
        odom = self.make()
        odom.flush_imu_yaw(now=1.2)  # missed, but the silence goes on
        odom.update_imu(5.0, 0.0, now=1.3)
        odom.flush_imu_yaw(now=1.4)  # a fresh line during the silence is applied again
        self.assertAlmostEqual(odom.theta, math.radians(5.0), places=12)

    def test_before_first_enc_and_after_reset(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(0.0, 0.0, now=0.0)
        odom.update_imu(10.0, 0.0, now=0.1)
        odom.flush_imu_yaw(now=0.2)
        self.assertEqual(odom.theta, 0.0)
        odom = self.make()
        odom.reset()
        odom.update_imu(0.0, 0.0, now=0.3)
        odom.update_imu(10.0, 0.0, now=0.4)
        odom.flush_imu_yaw(now=0.5)
        self.assertEqual(odom.theta, 0.0)

    def test_flush_wraps_through_180(self):
        odom = EncoderOdometry(yaw_source='imu')
        odom.update_imu(179.0, 0.0, now=0.0)
        odom.update_enc(0.0, 0.0, now=0.1)
        odom.update_imu(181.0, 0.0, now=0.2)
        odom.flush_imu_yaw(now=0.4)
        self.assertAlmostEqual(odom.theta, math.radians(-179.0), places=12)

    def test_zero_on_start(self):
        odom = EncoderOdometry(yaw_source='imu', imu=ImuState(zero_on_start=True))
        odom.update_imu(170.0, 0.0, now=0.0)
        odom.update_enc(20.0, 20.0, now=0.1)
        odom.update_imu(-170.0, 0.0, now=0.2)  # +20 deg from the start yaw
        odom.flush_imu_yaw(now=0.4)
        self.assertAlmostEqual(odom.theta, math.radians(20.0), places=12)

    def test_gyro_and_encoder_modes_are_unchanged(self):
        for yaw_source in ('gyro', 'encoder'):
            with self.subTest(yaw_source=yaw_source):
                odom = self.make(yaw_source)
                odom.flush_imu_yaw(now=0.4)
                self.assertEqual(odom.theta, 0.0)

    def test_enc_resumption_fresh_and_stale(self):
        odom = self.make(tail_gz=0.0)
        odom.flush_imu_yaw(now=0.4)
        odom.update_enc(20.0, 20.0, now=0.5)  # IMU fresh, gz 0: no jump, nothing counted twice
        self.assertAlmostEqual(odom.theta, math.radians(3.7208), places=12)
        odom = self.make(tail_gz=0.0)
        odom.flush_imu_yaw(now=0.4)
        dtheta = self.encoder_dtheta(odom, 10.0, 30.0)
        odom.update_enc(10.0, 30.0, now=1.3)  # stale: encoder yaw from the flushed theta
        self.assertAlmostEqual(odom.theta, math.radians(3.7208) + dtheta, places=12)


if __name__ == '__main__':
    unittest.main()
