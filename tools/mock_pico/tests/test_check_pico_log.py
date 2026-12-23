"""FR-M-18: check_pico_log judges AC-M-1..7 and AC-M-11 from mock_pico logs."""
import contextlib
import csv
import io
import os
import tempfile
import unittest

from tools.mock_pico.check_pico_log import (
    Tolerances, evaluate, load_logs, main, read_params)
from tools.mock_pico.mock_pico import HEADERS, build_parser, make_mock

HERE = os.path.dirname(os.path.abspath(__file__))
STEP_MS = 5


def drive_hardware_free(log_dir, quantize):
    """Produce a run log with invalid line, straight run, stop, arc, reconnect, watchdog."""
    argv = ['--log-dir', log_dir] + (['--quantize'] if quantize else [])
    mock = make_mock(build_parser().parse_args(argv), 0.0)
    mock.on_connect()
    mock.event(0.0, 'connect', '127.0.0.1:1')
    straight = set(range(0, 5000, 250))
    stops = {5000, 5250, 5500, 5750}
    arc = set(range(6000, 7501, 250))
    for ms in range(0, 8101, STEP_MS):
        now = ms / 1000.0
        if ms in straight:
            mock.on_rx(b'VEL 100 100\n', now)
        elif ms in stops:
            mock.on_rx(b'VEL 0 0\n', now)
        elif ms in arc:
            mock.on_rx(b'VEL 100 200\n', now)
        if ms == 610:
            mock.on_rx(b'VEL 1.5 2\n', now)  # invalid, must not change ramp/watchdog
        if ms == 7550:
            mock.event(now, 'disconnect', 'replaced')
            mock.on_connect()
            mock.event(now, 'connect', '127.0.0.1:2')
        for line in mock.tick(now):
            mock.log_tx(now, line)
    mock.close_logs()
    return mock


class Fixture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name

    def make_run(self, quantize=False):
        directory = os.path.join(
            self.tmp, 'quantize' if quantize else 'plain', 'mock')
        drive_hardware_free(directory, quantize)
        return directory

    def write_params(self, **values):
        path = os.path.join(self.tmp, 'mock_params.yaml')
        with open(path, 'w', encoding='utf-8') as f:
            for key, value in values.items():
                if isinstance(value, bool):
                    value = 'true' if value else 'false'
                f.write(f'{key}: {value}\n')
        return path

    def statuses(self, directory, params=None, tol=None):
        return {c.name: c.status for c in evaluate(directory, params, tol)}

    def run_cli(self, argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = main(argv)
        return code, out.getvalue(), err.getvalue()

    def copy_logs(self, source, target):
        os.makedirs(target)
        for name in ('truth.csv', 'proto.csv', 'events.csv'):
            with open(os.path.join(source, name), newline='') as src, \
                    open(os.path.join(target, name), 'w', newline='') as dst:
                dst.write(src.read())
        return target

    def rewrite_csv(self, directory, name, change):
        path = os.path.join(directory, name)
        with open(path, newline='') as f:
            rows = list(csv.reader(f))
        rows[1:] = change(rows[1:])
        with open(path, 'w', newline='') as f:
            csv.writer(f).writerows(rows)


class MockLogPasses(Fixture):
    def test_default_mock_log_passes_m1_to_m7(self):
        directory = self.make_run(quantize=False)
        checks = evaluate(directory)
        by_name = {c.name: c for c in checks}
        for name in ('AC-M-1', 'AC-M-2', 'AC-M-3', 'AC-M-4', 'AC-M-5',
                     'AC-M-6', 'AC-M-7'):
            self.assertEqual(by_name[name].status, 'PASS', by_name[name].line())
        self.assertEqual(by_name['AC-M-11'].status, 'SKIP')

    def test_quantize_mock_log_passes_all_checks(self):
        directory = self.make_run(quantize=True)
        params = read_params(self.write_params(quantize=True))
        checks = evaluate(directory, params)
        for check in checks:
            self.assertEqual(check.status, 'PASS', check.line())
        self.assertEqual([c.name for c in checks], [
            'AC-M-1', 'AC-M-2', 'AC-M-3', 'AC-M-4', 'AC-M-5',
            'AC-M-6', 'AC-M-7', 'AC-M-11'])

    def test_cli_quantize_params_and_overall_pass(self):
        directory = self.make_run(quantize=True)
        params = self.write_params(quantize=True)
        code, out, err = self.run_cli([directory, '--params', params])
        self.assertEqual((code, err), (0, ''))
        self.assertIn('AC-M-11: PASS', out)
        self.assertIn('OVERALL: PASS', out)

    def test_cli_default_log_reports_skip_not_fail(self):
        directory = self.make_run(quantize=False)
        code, out, _ = self.run_cli([directory])
        self.assertEqual(code, 0)
        self.assertIn('AC-M-11: SKIP', out)
        self.assertIn('OVERALL: PASS', out)

    def test_tolerances_are_parameters(self):
        directory = self.make_run(quantize=False)
        code, out, _ = self.run_cli([
            directory, '--cadence-tolerance-sec', '0.06',
            '--watchdog-tolerance-sec', '0.06', '--ramp-tolerance-rpm', '0.02',
            '--after-stop-tolerance', '0', '--straight-tolerance', '0.02',
            '--start-delay-tolerance-sec', '0.04', '--pulse-tolerance', '2'])
        self.assertEqual(code, 0)
        self.assertIn('OVERALL: PASS', out)
        code, _, err = self.run_cli([directory, '--straight-tolerance', '-1'])
        self.assertEqual(code, 2)
        self.assertIn('straight_relative', err)
        for field in Tolerances.__dataclass_fields__:
            self.assertTrue(hasattr(Tolerances(), field))


class FailuresAndInputErrors(Fixture):
    def test_shifted_straight_end_fails_m6_and_tolerance_recovers(self):
        source = self.make_run(quantize=False)
        directory = self.copy_logs(source, os.path.join(self.tmp, 'shifted'))

        def shift(rows):
            for row in rows:
                if float(row[1]) >= 5.0 - 1e-9:
                    row[2] = f'{float(row[2]) + 0.1:.9f}'
            return rows

        self.rewrite_csv(directory, 'truth.csv', shift)
        checks = {c.name: c for c in evaluate(directory)}
        self.assertEqual(checks['AC-M-6'].status, 'FAIL')
        relaxed = evaluate(directory, tolerances=Tolerances(straight_relative=1.0))
        self.assertEqual({c.name: c.status for c in relaxed}['AC-M-6'], 'PASS')

    def test_removed_watchdog_event_fails_m4(self):
        source = self.make_run(quantize=False)
        directory = self.copy_logs(source, os.path.join(self.tmp, 'nowatch'))
        self.rewrite_csv(directory, 'events.csv',
                         lambda rows: [r for r in rows if r[1] != 'watchdog'])
        checks = {c.name: c for c in evaluate(directory)}
        self.assertEqual(checks['AC-M-4'].status, 'FAIL')

    def test_missing_file_exits_2_without_traceback(self):
        code, out, err = self.run_cli([os.path.join(self.tmp, 'missing')])
        self.assertEqual(code, 2)
        self.assertEqual(out, '')
        self.assertNotIn('Traceback', err)
        self.assertIn('check_pico_log: error:', err)

    def test_unknown_param_and_bad_csv_exit_2(self):
        params = self.write_params(no_such_key=1)
        code, _, err = self.run_cli([self.make_run(False), '--params', params])
        self.assertEqual(code, 2)
        self.assertIn('unknown parameter', err)
        directory = self.make_run(False)
        with open(os.path.join(directory, 'truth.csv'), 'w') as f:
            f.write('bad,header\n')
        code, _, err = self.run_cli([directory])
        self.assertEqual(code, 2)
        self.assertNotIn('Traceback', err)

    def test_header_and_loader_round_trip(self):
        directory = self.make_run(False)
        truth, cycles, proto, events = load_logs(directory)
        self.assertEqual(list(HEADERS['truth.csv']),
                         ['t_mono', 't_virt', 'x', 'y', 'yaw_unwrapped',
                          'omega_l', 'omega_r', 'rampL', 'rampR'])
        self.assertTrue(truth and cycles and proto and events)
        self.assertAlmostEqual(cycles[0].t_virt, 0.1, places=6)
        self.assertGreater(len(events), 1)


if __name__ == '__main__':
    unittest.main()
