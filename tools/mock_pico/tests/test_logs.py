"""FR-M-15/16: run logs, --params, and the AC-M-6 straight run read back from truth.csv."""
import ast
import contextlib
import csv
import io
import math
import os
import socket
import tempfile
import threading
import time
import unittest
from unittest import mock

from tools.mock_pico import mock_pico
from tools.mock_pico.mock_pico import Server, build_parser, make_mock

HERE = os.path.dirname(os.path.abspath(__file__))
YAML_PATH = os.path.join(os.path.dirname(HERE), 'mock_params.yaml')
R_TRUE, PERIOD = 0.0336, 0.1


def make(log_dir, *extra):
    return make_mock(build_parser().parse_args(['--log-dir', log_dir] + list(extra)), 0.0)


def run_ms(m, start_ms, end_ms, vel=b'VEL 100 100\n', first=None, keepalive=100):
    """Tick every 1 ms; send `vel` at `first` (ms) and then every `keepalive` ms."""
    for ms in range(start_ms, end_ms + 1):
        if first is not None and ms >= first and (ms - first) % keepalive == 0:
            m.on_rx(vel, ms / 1000.0)
        m.tick(ms / 1000.0)


def rows(directory, name):
    with open(os.path.join(directory, name), newline='') as f:
        return list(csv.DictReader(f))


class LogFiles(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = os.path.join(self.tmp.name, 'run', 'mock')  # not created yet

    def test_no_log_dir_writes_nothing(self):
        m = make_mock(build_parser().parse_args([]), 0.0)
        run_ms(m, 0, 300, first=0)
        m.close_logs()
        self.assertEqual(os.listdir(self.tmp.name), [])

    def test_existing_dir_is_fine(self):
        os.makedirs(self.dir)
        make(self.dir).close_logs()
        self.assertEqual(sorted(os.listdir(self.dir)), ['events.csv', 'proto.csv', 'truth.csv'])

    def test_proto_has_rx_and_tx(self):
        m = make(self.dir)
        run_ms(m, 0, 250, first=0)
        m.close_logs()
        proto = rows(self.dir, 'proto.csv')
        self.assertEqual(list(proto[0]), ['t_mono', 'dir', 'line'])
        self.assertEqual((proto[0]['dir'], proto[0]['line']), ('rx', 'VEL 100 100'))
        tx = [r['line'] for r in proto if r['dir'] == 'tx']
        self.assertTrue(any(x.startswith('IMU ') for x in tx))
        self.assertTrue(any(x.startswith('ENC ') for x in tx))

    def test_rx_line_is_cut_at_63_characters(self):
        m = make(self.dir)
        m.on_rx(b'A' * 100 + b'\n', 0.0)
        m.close_logs()
        self.assertEqual(rows(self.dir, 'proto.csv')[0]['line'], 'A' * 63)

    def test_events_watchdog_and_invalid_line(self):
        m = make(self.dir)
        m.on_rx(b'hello\nVEL 100 100\n', 0.0)
        run_ms(m, 1, 400)
        m.close_logs()
        ev = rows(self.dir, 'events.csv')
        self.assertEqual(list(ev[0]), ['t_mono', 'event', 'detail'])
        self.assertEqual([e['event'] for e in ev], ['invalid_line', 'watchdog'])

    def test_connect_and_disconnect_events(self):
        m = make(self.dir)
        server = Server(m, '127.0.0.1', 0, log=lambda s: None)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        c = socket.create_connection(('127.0.0.1', server.port), timeout=2.0)
        c.sendall(b'VEL 10 10\n')
        time.sleep(0.2)
        c.close()
        time.sleep(0.2)
        server.close()
        thread.join(2.0)
        m.close_logs()
        names = [e['event'] for e in rows(self.dir, 'events.csv')]
        self.assertEqual(names[0], 'connect')
        self.assertIn('disconnect', names)

    def test_unwritable_log_dir_does_not_crash(self):
        blocker = os.path.join(self.tmp.name, 'file')
        with open(blocker, 'w') as f:
            f.write('x')
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            m = make(os.path.join(blocker, 'sub'))  # a path below a regular file
            run_ms(m, 0, 300, first=0)
            m.close_logs()
        self.assertEqual(err.getvalue().count('\n'), 1)  # warned once
        self.assertGreater(m.cycles, 0)

    def test_write_error_warns_once_and_stops_writing(self):
        m = make(self.dir)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            run_ms(m, 0, 100, first=0)
            for f in m.runlog._files.values():
                f.close()  # later writes raise ValueError
            run_ms(m, 101, 600, first=101)
            m.close_logs()
        self.assertEqual(err.getvalue().count('\n'), 1)
        self.assertGreater(m.cycles, 5)


class TruthCsv(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def test_columns_cadence_and_virtual_time(self):
        m = make(self.tmp.name)
        run_ms(m, 0, 2000, first=0)
        m.close_logs()
        t = rows(self.tmp.name, 'truth.csv')
        self.assertEqual(list(t[0]), ['t_mono', 't_virt', 'x', 'y', 'yaw_unwrapped',
                                      'omega_l', 'omega_r', 'rampL', 'rampR'])
        mono = [float(r['t_mono']) for r in t]
        virt = [float(r['t_virt']) for r in t]
        self.assertEqual(len(t), 101)
        for a, b in zip(mono, mono[1:]):
            self.assertAlmostEqual(b - a, 0.02, delta=1e-6)
        for a, b in zip(virt, virt[1:]):
            self.assertGreaterEqual(b, a)
        for v in virt:
            self.assertAlmostEqual(v / PERIOD, round(v / PERIOD), delta=1e-6)
        self.assertEqual(sum(1 for v in virt if abs(v - 1.0) < 1e-9), 5)  # 5 rows per control period

    def test_pose_is_continuous_across_a_reconnect(self):
        m = make(self.tmp.name)
        run_ms(m, 0, 1000, first=0, vel=b'VEL -60 100\n')  # arc to the left
        run_ms(m, 1001, 1500)                              # no VEL: the watchdog stops it
        m.on_connect()                                     # a new client
        run_ms(m, 1501, 2500, first=1501, vel=b'VEL -60 100\n')
        m.close_logs()
        t = rows(self.tmp.name, 'truth.csv')
        for key in ('x', 'y', 'yaw_unwrapped'):
            v = [float(r[key]) for r in t]
            # the pose steps once per control period (about 0.103 rad of yaw here)
            self.assertLess(max(abs(b - a) for a, b in zip(v, v[1:])), 0.15)
        yaw = [float(r['yaw_unwrapped']) for r in t]
        self.assertGreater(yaw[-1], yaw[75])
        self.assertGreater(yaw[75], 0.1)
        self.assertTrue(any(float(r['rampL']) > 0 for r in t[80:]))


def l_ramp(vel=100, rpm_max=50.0, step=5.0):
    """L_ramp of requirements 2.6."""
    r_ss = vel * rpm_max / 255
    k_max = math.ceil(r_ss / step) - 1
    return PERIOD * sum(1 - step * k / r_ss for k in range(1, k_max + 1))


class StraightFromTruthCsv(unittest.TestCase):
    """AC-M-6 (v1.3.25): d = r_true w_ss (T - L_ramp), +-1% of r_true w_ss T, origin t_B."""
    T = 5.0
    PHASES = (0.0, 0.05, 0.099)

    def run_case(self, phase):
        with tempfile.TemporaryDirectory() as tmp:
            m = make(tmp)
            first = round(phase * 1000)
            run_ms(m, 0, first + 5400, first=first)
            m.close_logs()
            return rows(tmp, 'truth.csv'), rows(tmp, 'proto.csv')

    def test_ramp_loss_formula(self):
        self.assertAlmostEqual(l_ramp(), 0.147, places=9)

    def test_distance_from_t_b(self):
        w_ss = 100 * 50 / 255 * 24 / 20 * 2 * math.pi / 60
        for phase in self.PHASES:
            with self.subTest(phase=phase):
                t, _ = self.run_case(phase)
                b = next(r for r in t if float(r['rampL']) > 0)
                t_b = float(b['t_virt'])
                end = next(r for r in t if abs(float(r['t_virt']) - (t_b + self.T)) < 1e-9)
                d = math.hypot(float(end['x']) - float(b['x']), float(end['y']) - float(b['y']))
                expect = R_TRUE * w_ss * (self.T - l_ramp())
                self.assertLessEqual(abs(d - expect), 0.01 * R_TRUE * w_ss * self.T)
                print('AC-M-6 phase=%.3f d=%.6f expect=%.6f diff=%.4f%%'
                      % (phase, d, expect, 100 * (d - expect) / (R_TRUE * w_ss * self.T)))

    def test_real_time_from_vel_to_t_b(self):
        for phase in self.PHASES:
            with self.subTest(phase=phase):
                t, proto = self.run_case(phase)
                vel = next(float(r['t_mono']) for r in proto
                           if r['dir'] == 'rx' and r['line'].startswith('VEL'))
                b = next(float(r['t_mono']) for r in t if float(r['rampL']) > 0)
                self.assertLessEqual(b - vel, PERIOD + 0.03)
                print('AC-M-6 phase=%.3f VEL->t_B real time %.3f s' % (phase, b - vel))


class Params(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = os.path.join(self.tmp.name, 'p.yaml')
        with open(self.path, 'w') as f:
            f.write('port: 1\n')

    def resolve(self, argv, loaded, yaml_available=True):
        fake = mock.Mock(safe_load=lambda f: loaded) if yaml_available else None
        err = io.StringIO()
        with mock.patch.object(mock_pico, 'import_yaml', return_value=fake), \
                contextlib.redirect_stderr(err):
            try:
                args, src = mock_pico.resolve_args(build_parser(), ['--params', self.path] + argv)
            except SystemExit as e:
                self.exit_code = e.code
                return None, None, err.getvalue()
        return args, src, err.getvalue()

    def test_cli_beats_yaml_beats_default(self):
        args, src, _ = self.resolve(['--ctrl-period', '0.05'],
                                    {'ctrl_period': 0.2, 'wheel_radius': 0.04, 'fw_stop_dir': True})
        self.assertEqual((args.ctrl_period, src['ctrl_period']), (0.05, 'cli'))
        self.assertEqual((args.wheel_radius, src['wheel_radius']), (0.04, 'yaml'))
        self.assertEqual((args.fw_stop_dir, src['fw_stop_dir']), (True, 'yaml'))
        self.assertEqual((args.port, src['port']), (9000, 'default'))

    def test_cli_value_equal_to_default_still_counts_as_cli(self):
        args, src, _ = self.resolve(['--port', '9000'], {'port': 9100})
        self.assertEqual((args.port, src['port']), (9000, 'cli'))

    def test_int_is_accepted_for_a_float_key(self):
        args, _, _ = self.resolve([], {'true_encoder_slits': 24})
        self.assertEqual(args.true_encoder_slits, 24.0)

    def test_without_pyyaml_warns_and_uses_cli_and_defaults(self):
        args, src, err = self.resolve(['--port', '9100'], None, yaml_available=False)
        self.assertEqual(err.count('\n'), 1)
        self.assertIn('PyYAML', err)
        self.assertEqual((args.port, args.wheel_radius), (9100, 0.0336))
        self.assertTrue(set(src.values()) <= {'cli', 'default'})

    def test_unknown_key_is_warned_and_ignored(self):
        args, _, err = self.resolve([], {'no_such_key': 1, 'port': 9100})
        self.assertIn('no_such_key', err)
        self.assertEqual(args.port, 9100)
        self.assertFalse(hasattr(args, 'no_such_key'))

    def test_wrong_type_exits_with_2_and_no_traceback(self):
        for loaded in ({'port': 'abc'}, {'wheel_radius': 'x'}, {'quantize': 1}, {'port': True}, [1, 2]):
            with self.subTest(loaded=loaded):
                args, _, err = self.resolve([], loaded)
                self.assertIsNone(args)
                self.assertEqual(self.exit_code, 2)
                self.assertNotIn('Traceback', err)

    def test_main_without_pyyaml_starts(self):
        # the import is replaced, so this passes whether or not PyYAML is installed
        argv = ['--params', self.path, '--port', '0', '--host', '127.0.0.1']
        err = io.StringIO()
        with mock.patch.object(mock_pico, 'import_yaml', return_value=None), \
                mock.patch.object(Server, 'serve_forever', side_effect=KeyboardInterrupt), \
                contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(mock_pico.main(argv), 0)
        self.assertIn('PyYAML', err.getvalue())
        self.assertIn('port=0(cli)', err.getvalue())
        self.assertIn('ctrl_period=0.1(default)', err.getvalue())


def read_simple_yaml(path):
    """Read flat `key: value` lines without PyYAML."""
    out = {}
    with open(path) as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            key, _, text = line.partition(':')
            text = text.strip()
            if text in ('true', 'false'):
                out[key.strip()] = text == 'true'
                continue
            try:
                out[key.strip()] = ast.literal_eval(text)
            except (ValueError, SyntaxError):
                out[key.strip()] = text
    return out


class ParamsFile(unittest.TestCase):
    def test_yaml_matches_cli_defaults(self):
        defaults = vars(build_parser().parse_args([]))
        keys = read_simple_yaml(YAML_PATH)
        expected = {k: v for k, v in defaults.items() if k not in ('params', 'log_dir')}
        self.assertEqual(set(keys), set(expected))
        for k, v in expected.items():
            self.assertEqual(keys[k], v, k)
            self.assertEqual(type(keys[k]) is bool, type(v) is bool, k)
        self.assertIn('fw_stop_dir', keys)


if __name__ == '__main__':
    unittest.main()
