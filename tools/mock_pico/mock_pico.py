"""Mock Pico TCP server and CLI (FR-M-1/2/5, FR-M-9/10/11).

Run: python3 tools/mock_pico/mock_pico.py --port 9000
Real time (time.monotonic) only paces the lines that are sent. The true pose advances in
virtual time: every control cycle moves the body by exactly ctrl_period (FR-M-11).
"""
import argparse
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


class MockPico:
    """Firmware behaviour with injected time. tick(now) returns the lines to send."""

    def __init__(self, wheel, body, now=0.0):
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

    def on_rx(self, data, now):
        """Feed received bytes (FR-M-3/6/7)."""
        self._expire_watchdog(now)  # judge the old command before a new VEL renews it
        for line in self.splitter.feed(data):
            if self.cmd.apply(line, now):
                self.wheel.set_target(self.cmd.left, self.cmd.right, now)
            else:
                self.events.append((now, 'invalid_line', ascii(line)))

    def _integrate_to(self, upto, omega):
        if upto > self.done:
            self.body.advance(omega[0], omega[1], upto - self.done)
            self.done = upto

    def _expire_watchdog(self, now):
        omega = list(self.wheel.omega)
        if self.wheel.check_watchdog(now):
            self.events.append((now, 'watchdog', 'moving' if any(omega) else 'idle'))
            # the motion up to the stop still counts: integrate it with the omega before the stop
            phase = now - self.cycle_start
            self._integrate_to(min(max(phase, 0.0), self.period), omega)
            self.body.advance(0.0, 0.0, 0.0)  # omega is 0 from here (gz)

    def tick(self, now):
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
    a('--wheel-radius', type=float, default=0.0336, help='r_true [m]')
    a('--wheel-separation', type=float, default=0.1287, help='b_true [m]')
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
    return p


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
    return MockPico(wheel, body, now)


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
        self.running = True

    def _drop(self, reason):
        """Close the client only; the wheels are left to the watchdog (FR-M-5)."""
        if self.client is not None:
            self.client.close()
            self.client = None
            self.outbuf.clear()
            self.mock.events.append((self.clock(), 'disconnect', reason))

    def _flush(self):
        """Send what the socket takes now; never block."""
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

    def serve_once(self, timeout=0.005):
        socks = [self.listener] + ([self.client] if self.client else [])
        writing = [self.client] if self.client and self.outbuf else []
        readable, writable, _ = select.select(socks, writing, [], timeout)
        now = self.clock()
        if self.listener in readable:
            conn, peer = self.listener.accept()
            self._drop('replaced')
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.setblocking(False)  # a client that stops reading is dropped, not waited for
            self.client = conn
            self.mock.on_connect()
            self.mock.events.append((now, 'connect', '%s:%d' % peer[:2]))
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
            if len(self.outbuf) > MAX_OUTBUF:
                self._drop('slow_client')
        if self.client is not None and (writable or lines):
            self._flush()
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

    def close(self):
        """Ask serve_forever to stop; it closes the sockets in its own thread."""
        self.running = False


def _stop_on_sigterm(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.ctrl_period <= 0 or args.watchdog_sec <= 0:
        parser.error('--ctrl-period and --watchdog-sec must be positive')
    signal.signal(signal.SIGTERM, _stop_on_sigterm)  # same clean exit as Ctrl-C
    mock = make_mock(args, time.monotonic())
    server = Server(mock, args.host, args.port, log=lambda s: print(s, file=sys.stderr, flush=True))
    print('mock_pico params: ' + ' '.join(f'{k}={v}' for k, v in sorted(vars(args).items())),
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
    return 0


if __name__ == '__main__':
    sys.exit(main())
