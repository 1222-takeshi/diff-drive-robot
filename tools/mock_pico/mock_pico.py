"""Mock Pico TCP server and CLI (FR-M-1/2/5, FR-M-9/10/11).

Run: python3 tools/mock_pico/mock_pico.py --port 9000
Real time (time.monotonic) only paces the lines that are sent. The true pose advances in
virtual time: every control cycle moves the body by exactly ctrl_period (FR-M-11).
"""
import argparse
import csv
import math
import os
import select
import signal
import socket
import sys
import time

if __package__ in (None, ''):  # allow `python3 tools/mock_pico/mock_pico.py`
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.mock_pico.kinematics import Body  # noqa: E402
from tools.mock_pico.protocol import LineSplitter, VelCommand  # noqa: E402
from tools.mock_pico.wheel_model import WheelModel  # noqa: E402

RESYNC_SEC = 1.0  # if the host stalls longer than this, restart the cycle clock
EPS = 1e-9        # float tolerance on the cycle clock [s]
MAX_OUTBUF = 64 * 1024  # unsent bytes allowed before the client is dropped as too slow
TRUTH_PERIOD = 0.02     # truth.csv row interval [s] (50 Hz)
HEADERS = {
    'proto.csv': ('t_mono', 'dir', 'line'),
    'events.csv': ('t_mono', 'event', 'detail'),
    'truth.csv': ('t_mono', 't_virt', 'x', 'y', 'yaw_unwrapped', 'omega_l', 'omega_r', 'rampL', 'rampR'),
}


def _printable(line):
    return ''.join(chr(c) if 32 <= c < 127 else '\\x%02x' % c for c in line)


class RunLog:
    """CSV logs of one run (FR-M-15). Times are injected; a write error warns once and stops."""

    def __init__(self, directory):
        self.failed = False
        self._files, self._writers = {}, {}
        try:
            os.makedirs(directory, exist_ok=True)
            for name, header in HEADERS.items():
                f = open(os.path.join(directory, name), 'w', newline='')
                self._files[name] = f
                self._writers[name] = csv.writer(f)
                self._writers[name].writerow(header)
        except OSError as e:
            self._fail(e)

    def _fail(self, err):
        if not self.failed:
            self.failed = True
            print(f'mock_pico: log disabled ({err})', file=sys.stderr, flush=True)

    def _row(self, name, row):
        if self.failed:
            return
        try:
            self._writers[name].writerow(row)
        except (OSError, ValueError) as e:
            self._fail(e)

    def proto(self, now, direction, line):
        self._row('proto.csv', ('%.6f' % now, direction, line))

    def event(self, now, name, detail):
        self._row('events.csv', ('%.6f' % now, name, detail))

    def truth(self, now, t_virt, body, wheel):
        self._row('truth.csv', ('%.6f' % now, '%.9f' % t_virt, '%.9f' % body.x, '%.9f' % body.y,
                                '%.9f' % body.yaw, '%.6f' % wheel.omega[0], '%.6f' % wheel.omega[1],
                                '%.4f' % wheel.ramp[0], '%.4f' % wheel.ramp[1]))

    def flush(self):
        for f in self._files.values():
            try:
                f.flush()
            except (OSError, ValueError) as e:
                self._fail(e)

    def close(self):
        self.flush()
        for f in self._files.values():
            try:
                f.close()
            except OSError as e:
                self._fail(e)


class MockPico:
    """Firmware behaviour with injected time. tick(now) returns the lines to send."""

    def __init__(self, wheel, body, now=0.0, runlog=None):
        self.runlog = runlog
        self._truth_t0, self._truth_n = now, 0  # truth.csv rows are on a 20 ms grid from here
        self.wheel, self.body = wheel, body
        self.period = wheel.ctrl_period
        self.splitter = LineSplitter()
        self.cmd = VelCommand()
        self.t_virt = 0.0          # virtual time = cycles * ctrl_period
        self.cycles = 0
        self.cycle_start = now     # real time of the current cycle start
        self.done = 0.0            # seconds of the current cycle already integrated
        self.events = []           # (now, name, detail); drained by the caller

    def on_connect(self):
        self.splitter = LineSplitter()  # drop a partial line of the previous connection

    def event(self, now, name, detail=''):
        """Queue an event for the caller and write it to events.csv."""
        self.events.append((now, name, detail))
        if self.runlog is not None:
            self.runlog.event(now, name, detail)

    def close_logs(self):
        if self.runlog is not None:
            self.runlog.close()

    def log_tx(self, now, line):
        """Record a line the server has actually sent."""
        if self.runlog is not None:
            self.runlog.proto(now, 'tx', line.rstrip('\n'))

    def on_rx(self, data, now):
        """Feed received bytes (FR-M-3/6/7)."""
        self._expire_watchdog(now)  # judge the old command before a new VEL renews it
        for line in self.splitter.feed(data):
            if self.runlog is not None:
                self.runlog.proto(now, 'rx', _printable(line))
            if self.cmd.apply(line, now):
                self.wheel.set_target(self.cmd.left, self.cmd.right, now)
            else:
                self.event(now, 'invalid_line', ascii(line))

    def _integrate_to(self, upto, omega):
        if upto > self.done:
            self.body.advance(omega[0], omega[1], upto - self.done)
            self.done = upto

    def _expire_watchdog(self, now):
        omega = list(self.wheel.omega)
        if self.wheel.check_watchdog(now):
            self.event(now, 'watchdog', 'moving' if any(omega) else 'idle')
            # the motion up to the stop still counts: integrate it with the omega before the stop
            phase = now - self.cycle_start
            self._integrate_to(min(max(phase, 0.0), self.period), omega)
            self.body.advance(0.0, 0.0, 0.0)  # omega is 0 from here (gz)

    def tick(self, now):
        lines = self._run_cycle(now)
        if self.runlog is not None:
            if now >=self._truth_t0 + self._truth_n * TRUTH_PERIOD - EPS:
                self.runlog.truth(now, self.t_virt, self.body, self.wheel)
                self._truth_n += 1
                if now - (self._truth_t0 + self._truth_n * TRUTH_PERIOD) > RESYNC_SEC:
                    self._truth_t0, self._truth_n = now, 1  # the host stalled: restart the grid
        return lines

    def _run_cycle(self, now):
        self._expire_watchdog(now)
        phase = now - self.cycle_start
        if phase < self.period - EPS:
            return []
        self._integrate_to(self.period, self.wheel.omega)
        self.cycles += 1
        self.t_virt = self.cycles * self.period
        self.done = 0.0
        enc = self.wheel.step()
        self.cycle_start += self.period
        if now - self.cycle_start > RESYNC_SEC:
            self.events.append((now, 'resync', '%.3f' % (now - self.cycle_start)))
            self.cycle_start = now
        return ([enc] if enc else []) + [self.body.imu_line()]


def build_parser():
    p = argparse.ArgumentParser(description='Mock Pico (firmware-compatible TCP stand-in)')
    a = p.add_argument
    a('--host', default='0.0.0.0')
    a('--port', type=int, default=9000)
    a('--wheel-radius', type=float, default=0.0335915, help='r_true [m]')
    a('--wheel-separation', type=float, default=0.12873, help='b_true [m]')
    a('--true-encoder-slits', type=float, default=20)
    a('--true-encoder-gear-ratio', type=float, default=1.0)
    a('--encoder-edges-per-slit', type=float, default=1)
    a('--firmware-encoder-slits', type=float, default=24)
    a('--target-rpm-max-fw', type=float, default=50.0)
    a('--ramp-rpm-per-step', type=float, default=5.0)
    a('--ctrl-period', type=float, default=0.1)
    a('--watchdog-sec', type=float, default=0.3)
    a('--imu-yaw-offset', type=float, default=0.0, help='initial IMU yaw [deg]')
    a('--quantize', action='store_true')
    a('--signed-enc', action='store_true', help='signed ENC (not firmware compatible)')
    a('--fw-stop-dir', action='store_true', help='DQ-23: target 0 drives the forward side')
    a('--log-dir', default=None, help='write proto.csv, events.csv, truth.csv here (FR-M-15)')
    a('--params', default=None, help='YAML file of option values; CLI wins (needs PyYAML)')
    return p


def import_yaml():
    """PyYAML if installed, else None (FR-M-16)."""
    try:
        import yaml
    except ImportError:
        return None
    return yaml


def _check_type(parser, key, value, default):
    """Return the value as the option type, or None for a type mismatch."""
    if isinstance(default, bool):
        return value if isinstance(value, bool) else None
    if isinstance(default, str):
        return value if isinstance(value, str) else None
    if key == 'port':
        return value if isinstance(value, int) and not isinstance(value, bool) else None
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        try:
            number = float(value)
        except (OverflowError, ValueError):
            _numeric_error(parser, f'params file: {key} must be representable as a float')
        if not math.isfinite(number):
            _numeric_error(parser, f'params file: {key} must be finite')
        return number
    return None


def _numeric_error(parser, message):
    # Range errors need only a diagnostic, without argparse's usage block.
    parser.exit(2, f'{parser.prog}: error: {message}\n')


def _validate_numeric_args(parser, args, defaults, sources):
    if not 0 <= args.port <= 65535:
        key = 'port' if sources['port'] == 'yaml' else '--port'
        _numeric_error(parser, f'{key} must be between 0 and 65535')

    nonnegative = {'wheel_radius', 'target_rpm_max_fw', 'ramp_rpm_per_step'}
    for key, default in defaults.items():
        if type(default) not in (int, float) or key == 'port':
            continue
        value = getattr(args, key)
        name = key if sources[key] == 'yaml' else '--' + key.replace('_', '-')
        if not math.isfinite(value):
            _numeric_error(parser, f'{name} must be finite')
        if key in nonnegative:
            if value < 0:
                _numeric_error(parser, f'{name} must be nonnegative')
        elif key != 'imu_yaw_offset' and value <= 0:
            _numeric_error(parser, f'{name} must be positive')

    p_true = args.true_encoder_slits * args.true_encoder_gear_ratio * args.encoder_edges_per_slit
    if not math.isfinite(p_true) or p_true == 0:
        _numeric_error(parser, 'true_encoder_slits, true_encoder_gear_ratio and '
                       'encoder_edges_per_slit must give finite, positive pulses per revolution')
    if not math.isfinite(args.firmware_encoder_slits / p_true):
        _numeric_error(parser, 'firmware_encoder_slits divided by true pulses per revolution '
                       'must be finite')
    if args.quantize:
        denominator = args.firmware_encoder_slits * args.ctrl_period
        if not math.isfinite(denominator) or denominator == 0:
            _numeric_error(parser, 'firmware_encoder_slits and ctrl_period must have '
                           'a finite, positive product when quantize is enabled')


def resolve_args(parser, argv):
    """Parse argv; fill the rest from --params, then defaults. Returns (args, sources)."""
    args = parser.parse_args(argv)
    defaults = vars(build_parser().parse_args([]))
    unset = object()  # a non-str default is never passed through the option type
    given = build_parser()
    given.set_defaults(**{k: unset for k in defaults})
    explicit = {k: v for k, v in vars(given.parse_args(argv)).items() if v is not unset}
    sources = {k: 'cli' if k in explicit else 'default' for k in defaults}
    if args.params:
        yaml = import_yaml()
        if yaml is None:
            print('mock_pico: PyYAML is not installed; --params ignored (CLI and defaults only)',
                  file=sys.stderr, flush=True)
        else:
            try:
                with open(args.params) as f:
                    loaded = yaml.safe_load(f)
            except Exception as e:  # unreadable file or invalid YAML: report, no traceback
                parser.error(f'cannot read --params file: {e}')
            if loaded is None:
                loaded = {}
            if not isinstance(loaded, dict):
                parser.error('--params file must be a mapping of option names to values')
            allowed = set(defaults) - {'params', 'log_dir'}
            for key, value in loaded.items():
                if key not in allowed:
                    parser.error(f'params file: unknown key {key!r}')
                typed = _check_type(parser, key, value, defaults[key])
                if typed is None:
                    parser.error(f'params file: {key} has an invalid value {value!r}')
                if key not in explicit:
                    setattr(args, key, typed)
                    sources[key] = 'yaml'
    _validate_numeric_args(parser, args, defaults, sources)
    return args, sources


def make_mock(args, now):
    wheel = WheelModel(
        target_rpm_max_fw=args.target_rpm_max_fw, ramp_rpm_per_step=args.ramp_rpm_per_step,
        ctrl_period=args.ctrl_period, watchdog_sec=args.watchdog_sec,
        true_encoder_slits=args.true_encoder_slits,
        true_encoder_gear_ratio=args.true_encoder_gear_ratio,
        encoder_edges_per_slit=args.encoder_edges_per_slit,
        firmware_encoder_slits=args.firmware_encoder_slits,
        quantize=args.quantize, signed_enc=args.signed_enc, fw_stop_dir=args.fw_stop_dir)
    body = Body(wheel_radius=args.wheel_radius, wheel_separation=args.wheel_separation,
                imu_yaw_offset_deg=args.imu_yaw_offset)
    runlog = RunLog(args.log_dir) if args.log_dir else None
    return MockPico(wheel, body, now, runlog)


class Server:
    """One client at a time; a new connection replaces the old one (FR-M-1)."""

    def __init__(self, mock, host, port, clock=time.monotonic, log=print):
        self.mock, self.clock, self.log = mock, clock, log
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.listener.bind((host, port))
            self.listener.listen(4)
        except OSError:
            self.listener.close()
            raise
        self.port = self.listener.getsockname()[1]
        self.client = None
        self.outbuf = bytearray()  # unsent bytes of the client
        self._pending = []         # (end offset in the sent stream, line) not yet fully sent
        self._queued = self._sent = 0  # bytes queued / sent to this client so far
        self.running = True

    def _drop(self, reason):
        """Close the client only; the wheels are left to the watchdog (FR-M-5)."""
        if self.client is not None:
            self.client.close()
            self.client = None
            self.outbuf.clear()
            self._pending.clear()
            self._queued = self._sent = 0
            self.mock.event(self.clock(), 'disconnect', reason)

    def _flush(self, now):
        """Send what the socket takes now; never block. Log the lines that are fully sent."""
        if self.client is None or not self.outbuf:
            return
        try:
            sent = self.client.send(self.outbuf)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            self._drop('send_error')
            return
        del self.outbuf[:sent]
        self._sent += sent
        while self._pending and self._pending[0][0] <= self._sent:
            self.mock.log_tx(now, self._pending.pop(0)[1])

    def _accept(self, now):
        """Accept one pending connection, or return (None, None) if it is already dead.

        A client that connects and resets before the connection is picked up
        leaves a socket whose TCP state is already gone; setting TCP_NODELAY
        on it raises OSError (EINVAL on macOS), and accept itself can raise
        ECONNABORTED for such a connection. That is a property of that one
        connection, not a server error, so it must not escape serve_once:
        the dead connection is skipped and the current client is kept.
        """
        try:
            conn, peer = self.listener.accept()
        except OSError:
            self.mock.event(now, 'disconnect', 'reset_on_accept')
            return None, None
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            conn.close()
            self.mock.event(now, 'disconnect', 'reset_on_accept')
            return None, None
        return conn, peer

    def serve_once(self, timeout=0.005):
        socks = [self.listener] + ([self.client] if self.client else [])
        writing = [self.client] if self.client and self.outbuf else []
        readable, writable, _ = select.select(socks, writing, [], timeout)
        now = self.clock()
        if self.listener in readable:
            conn, peer = self._accept(now)
            if conn is not None:
                self._drop('replaced')
                conn.setblocking(False)  # a client that stops reading is dropped, not waited for
                self.client = conn
                self.mock.on_connect()
                self.mock.event(now, 'connect', '%s:%d' % peer[:2])
        if self.client is not None and self.client in readable:
            try:
                data = self.client.recv(4096)
            except (BlockingIOError, InterruptedError):
                data = None
            except OSError:
                data = b''
            if data:
                self.mock.on_rx(data, now)
            elif data is not None:
                self._drop('eof')
        lines = self.mock.tick(now)
        if self.client is not None and lines:
            self.outbuf += ''.join(lines).encode('ascii')
            for line in lines:
                self._queued += len(line)  # ASCII: one byte per character
                self._pending.append((self._queued, line))
            if len(self.outbuf) > MAX_OUTBUF:
                self._drop('slow_client')
        if self.client is not None and (writable or lines):
            self._flush(now)
        for _, name, detail in self.mock.events:
            self.log(f'{name} {detail}'.rstrip())
        self.mock.events.clear()

    def serve_forever(self):
        try:
            while self.running:
                self.serve_once()
        finally:
            self._drop('shutdown')
            self.listener.close()
            if self.mock.runlog is not None:
                self.mock.runlog.flush()

    def close(self):
        """Ask serve_forever to stop; it closes the sockets in its own thread."""
        self.running = False


def _stop_on_sigterm(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = build_parser()
    args, sources = resolve_args(parser, argv)
    signal.signal(signal.SIGTERM, _stop_on_sigterm)  # same clean exit as Ctrl-C
    mock = make_mock(args, time.monotonic())
    server = Server(mock, args.host, args.port, log=lambda s: print(s, file=sys.stderr, flush=True))
    print('mock_pico params: ' + ' '.join(f'{k}={v}({sources[k]})' for k, v in sorted(vars(args).items())),
          file=sys.stderr, flush=True)
    print(f'mock_pico listening on {args.host}:{server.port}; {mock.wheel.describe()}',
          file=sys.stderr, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        b = mock.body
        print('final truth pose: x=%.6f y=%.6f yaw_unwrapped=%.6f t_virt=%.1f'
              % (b.x, b.y, b.yaw, mock.t_virt))
        mock.close_logs()
    return 0


if __name__ == '__main__':
    sys.exit(main())
