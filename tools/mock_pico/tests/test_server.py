"""Loopback tests of the TCP server (FR-M-1/2/5, AC-M-1/5/7, NFR-M-5). About 4 s of real time."""
import socket
import struct
import threading
import time
import unittest
from unittest import mock

from tools.mock_pico.mock_pico import Server, build_parser, make_mock


class LogCapture:
    """The server log as a list that wakes waiters on every appended line.

    Its Condition is shared with the serve pump in ServerCase: it is notified
    on each appended line and after every serve_once iteration. State changes
    happen inside serve_once and its log lines are drained at the end of the
    same call, so a waiter that observes a state change also sees the log
    lines of that iteration.
    """

    def __init__(self):
        self.cond = threading.Condition()
        self._lines = []

    def append(self, line):
        with self.cond:
            self._lines.append(line)
            self.cond.notify_all()

    def __iter__(self):
        return iter(list(self._lines))


class Client:
    def __init__(self, port):
        self.sock = socket.create_connection(('127.0.0.1', port), timeout=2.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b''
        self.eof = False

    def read(self, seconds, keepalive=None, until=None):
        """Return [(monotonic time, line)] received in at most `seconds`.

        Send `keepalive` every 100 ms. Stop early once `until(out)` is true.
        """
        start = time.monotonic()
        end, out, next_send = start + seconds, [], start
        self.sock.settimeout(0.01)
        while time.monotonic() < end and not self.eof and not (until and until(out)):
            if keepalive and time.monotonic() >= next_send:
                self.sock.sendall(keepalive)
                next_send += 0.1
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                data = b''
            if not data:
                self.eof = True
                break
            now = time.monotonic()
            self.buf += data
            *done, self.buf = self.buf.split(b'\n')
            out += [(now, d.decode()) for d in done]
        return out

    def close(self):
        self.sock.close()


class ServerCase(unittest.TestCase):
    argv = []

    def setUp(self):
        self.log = LogCapture()
        self.mock = make_mock(build_parser().parse_args(self.argv), time.monotonic())
        self.server = Server(self.mock, '127.0.0.1', 0, log=self.log.append)
        self.thread = threading.Thread(target=self._pump, daemon=True)
        self.thread.start()
        self.addCleanup(self.stop)

    def _pump(self):
        """serve_once loop standing in for serve_forever in the server thread.

        Notifies the shared Condition after every iteration, so waiters wake
        only once the iteration's state changes and log lines are both
        visible. The finally block mirrors serve_forever's cleanup.
        """
        try:
            while self.server.running:
                self.server.serve_once()
                with self.log.cond:
                    self.log.cond.notify_all()
        finally:
            self.server._drop('shutdown')
            self.server.listener.close()
            if self.server.mock.runlog is not None:
                self.server.mock.runlog.flush()

    def wait_for(self, cond, timeout=1.0):
        with self.log.cond:
            return self.log.cond.wait_for(cond, timeout)

    def stop(self):
        self.server.close()
        self.thread.join(2.0)
        self.assertFalse(self.thread.is_alive())

    def connect(self):
        c = Client(self.server.port)
        self.addCleanup(c.close)
        return c


class Stream(ServerCase):
    def test_format_and_presence(self):
        """AC-M-1 and FR-M-2: IMU from the first moment and ENC while moving (period: virtual time)."""
        c = self.connect()
        rows = c.read(2.0, keepalive=b'VEL 100 100\n',
                      until=lambda r: sum(x.startswith('IMU ') for _, x in r) >= 5
                      and sum(x.startswith('ENC ') for _, x in r) >= 5)
        imu = [x for _, x in rows if x.startswith('IMU ')]
        enc = [x for _, x in rows if x.startswith('ENC ')]
        self.assertTrue(all(len(x.split()) == 7 and len(x.split()[1].split('.')[1]) == 2 for x in imu))
        self.assertTrue(all(len(x.split()) == 3 and len(x.split()[1].split('.')[1]) == 2 for x in enc))
        self.assertEqual(len(rows), len(imu) + len(enc))
        self.assertGreaterEqual(len(imu), 5)
        self.assertGreaterEqual(len(enc), 5)

    def test_garbage_does_not_crash(self):
        """NFR-M-5: binary, a 64 KB run, a partial line, and a reset."""
        c1 = self.connect()
        c1.sock.sendall(bytes(range(256)) * 4 + b'A' * 65536 + b'\nVEL 5')
        c1.sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
        c1.close()  # RST
        c2 = self.connect()
        rows = c2.read(2.0, until=lambda r: any(x.startswith('IMU ') for _, x in r))
        self.assertTrue(any(x.startswith('IMU ') for _, x in rows))
        self.assertTrue(self.thread.is_alive())
        self.assertEqual(self.mock.wheel.target, [0, 0])

    def test_client_over_the_send_limit_is_dropped(self):
        """A client that cannot take the output is cut off, not waited for."""
        with mock.patch('tools.mock_pico.mock_pico.MAX_OUTBUF', 10):
            c = self.connect()
            c.read(2.0, until=lambda r: c.eof)
        self.assertTrue(c.eof)
        self.assertTrue(self.wait_for(lambda: any(x == 'disconnect slow_client' for x in self.log)))
        self.assertTrue(self.thread.is_alive())


class DeadSocket:
    """A socket whose TCP state is already gone: setting options on it fails."""

    def __init__(self):
        self.closed = False

    def setsockopt(self, *args):
        raise OSError(22, 'Invalid argument')

    def close(self):
        self.closed = True


class FlakyListener:
    """Listener wrapper whose first accept replays a connection that died in the queue.

    mode 'dead' returns a DeadSocket, mode 'raise' raises from accept itself.
    Later accepts delegate to the real listener.
    """

    def __init__(self, real, mode):
        self._real, self._mode = real, mode
        self.dead = DeadSocket()

    def fileno(self):
        return self._real.fileno()

    def accept(self):
        if self._mode is None:
            return self._real.accept()
        mode, self._mode = self._mode, None
        if mode == 'raise':
            raise OSError(53, 'Software caused connection abort')
        return self.dead, ('127.0.0.1', 40000)

    def close(self):
        self._real.close()


class DeadAccept(unittest.TestCase):
    """A client that resets before its connection is accepted must not kill the server.

    Regression tests: the reset leaves a queued connection whose TCP state
    is already gone. Setting TCP_NODELAY on it raises EINVAL on macOS, and
    serve_once used to let that escape, which killed the serve loop (and
    closed the listener, so the next connect was refused). How the dead
    connection shows up depends on the platform and on timing (a failed
    setsockopt, a failed accept, or a socket dropped on the first recv),
    so the failure modes are replayed deterministically through a wrapped
    listener, and the real-socket scenario asserts survival and continued
    service rather than the path taken.
    """

    def make_server(self):
        log = LogCapture()
        mockpico = make_mock(build_parser().parse_args([]), time.monotonic())
        server = Server(mockpico, '127.0.0.1', 0, log=log.append)
        self.addCleanup(server.listener.close)
        return mockpico, server

    def assert_serves_new_client(self, mockpico, server):
        c = socket.create_connection(('127.0.0.1', server.port), timeout=2.0)
        self.addCleanup(c.close)
        c.sendall(b'VEL 10 10\n')
        for _ in range(100):  # the server must still serve the new client
            server.serve_once()
            if mockpico.wheel.target == [10, 10]:
                break
        self.assertEqual(mockpico.wheel.target, [10, 10])
        server._drop('test_done')

    def test_setsockopt_failure_on_accept_is_skipped(self):
        mockpico, server = self.make_server()
        server.listener = FlakyListener(server.listener, 'dead')
        self.addCleanup(server.listener.close)
        pending = socket.create_connection(('127.0.0.1', server.port), timeout=2.0)
        pending.close()  # makes the listener readable; its content is not accepted here
        server.serve_once()  # replays the dead connection; must not raise
        self.assertTrue(server.listener.dead.closed)
        self.assertIsNone(server.client)
        self.assert_serves_new_client(mockpico, server)

    def test_accept_failure_is_skipped(self):
        mockpico, server = self.make_server()
        server.listener = FlakyListener(server.listener, 'raise')
        self.addCleanup(server.listener.close)
        pending = socket.create_connection(('127.0.0.1', server.port), timeout=2.0)
        pending.close()  # makes the listener readable; its content is not accepted here
        server.serve_once()  # accept raises for the dead connection; must not raise
        self.assertIsNone(server.client)
        self.assert_serves_new_client(mockpico, server)

    def test_reset_before_accept_and_server_survives(self):
        mockpico, server = self.make_server()
        c1 = socket.create_connection(('127.0.0.1', server.port), timeout=2.0)
        c1.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
        c1.close()  # RST while the connection is still waiting to be accepted
        server.serve_once()  # picks up the dead connection; must not raise
        self.assert_serves_new_client(mockpico, server)


class InvalidLines(ServerCase):
    argv = ['--watchdog-sec', '5']

    def invalid_count(self):
        return sum(1 for x in self.log if x.startswith('invalid_line'))

    def test_invalid_lines_change_neither_target_nor_watchdog(self):
        """AC-M-5"""
        c = self.connect()
        c.sock.sendall(b'VEL 10 10\n')
        self.assertTrue(self.wait_for(lambda: self.mock.wheel.target == [10, 10]))
        stamp = self.mock.wheel._last_cmd
        bad = [b'VEL 300 0', b'VEL 10', b'VEL 1.5 2', b'VEL 10abc 20', b' VEL 10 10', b'FOO']
        c.sock.sendall(b'\n'.join(bad) + b'\n')
        self.assertTrue(self.wait_for(lambda: self.invalid_count() == len(bad)))
        self.assertEqual(self.mock.wheel.target, [10, 10])
        self.assertEqual(self.mock.wheel._last_cmd, stamp)

    def test_long_cr_and_byte_by_byte_lines_are_valid(self):
        c = self.connect()
        c.sock.sendall(b'VEL 50 51 ' + b'x' * 100 + b'\n')  # cut at 63 characters, still VEL 50 51
        self.assertTrue(self.wait_for(lambda: self.mock.wheel.target == [50, 51]))
        c.sock.sendall(b'VEL 20 21\r')
        self.assertTrue(self.wait_for(lambda: self.mock.wheel.target == [20, 21]))
        for b in b'VEL -30 31\n':
            c.sock.sendall(bytes([b]))
        self.assertTrue(self.wait_for(lambda: self.mock.wheel.target == [-30, 31]))
        self.assertEqual(self.invalid_count(), 0)


class Reconnect(ServerCase):
    def test_new_connection_replaces_old_and_pose_is_kept(self):
        """AC-M-7, FR-M-1, FR-M-5"""
        c1 = self.connect()
        c1.sock.sendall(b'VEL -100 100\n')
        self.assertTrue(self.wait_for(lambda: self.mock.wheel.target == [-100, 100]))
        c2 = self.connect()
        c1.read(2.0)
        self.assertTrue(c1.eof)  # the old connection was closed
        self.assertTrue(self.wait_for(lambda: self.mock.wheel.target == [0, 0], 2.0))  # only the watchdog stops
        self.assertTrue(self.wait_for(lambda: any(x.startswith('watchdog') for x in self.log), 2.0))
        cycles = self.mock.cycles
        self.assertTrue(self.wait_for(lambda: self.mock.cycles >= cycles + 2, 2.0))  # the stopped cycle is done
        yaw = self.mock.body.yaw
        self.assertGreater(yaw, 0.0)
        c2.close()
        c3 = self.connect()
        rows = c3.read(2.0, until=lambda r: any(x.startswith('IMU ') for _, x in r))
        first = next(x for _, x in rows if x.startswith('IMU '))
        self.assertEqual(self.mock.body.yaw, yaw)
        self.assertEqual(first + '\n', self.mock.body.imu_line())  # same yaw as before the reconnect
        self.assertNotEqual(first.split()[1], '0.00')


if __name__ == '__main__':
    unittest.main()
