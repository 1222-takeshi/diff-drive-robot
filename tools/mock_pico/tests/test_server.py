"""Loopback tests of the TCP server (FR-M-1/2/5, AC-M-1/5/7, NFR-M-5). About 4 s of real time."""
import socket
import struct
import threading
import time
import unittest

from tools.mock_pico.mock_pico import Server, build_parser, make_mock


def wait_for(cond, timeout=1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.002)
    return cond()


class Client:
    def __init__(self, port):
        self.sock = socket.create_connection(('127.0.0.1', port), timeout=2.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b''
        self.eof = False

    def read(self, seconds, keepalive=None):
        """Return [(monotonic time, line)] received in `seconds`; send `keepalive` every 100 ms."""
        start = time.monotonic()
        end, out, next_send = start + seconds, [], start
        self.sock.settimeout(0.01)
        while time.monotonic() < end and not self.eof:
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
        self.log = []
        self.mock = make_mock(build_parser().parse_args(self.argv), time.monotonic())
        self.server = Server(self.mock, '127.0.0.1', 0, log=self.log.append)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addCleanup(self.stop)

    def stop(self):
        self.server.close()
        self.thread.join(2.0)

    def connect(self):
        c = Client(self.server.port)
        self.addCleanup(c.close)
        return c


class Stream(ServerCase):
    def test_format_and_average_period(self):
        """AC-M-1 and FR-M-2: IMU from the first moment, ENC while moving, 100 ms +-1%."""
        c = self.connect()
        rows = c.read(3.0, keepalive=b'VEL 100 100\n')
        imu = [(t, x) for t, x in rows if x.startswith('IMU ')]
        enc = [(t, x) for t, x in rows if x.startswith('ENC ')]
        self.assertTrue(all(len(x.split()) == 7 and len(x.split()[1].split('.')[1]) == 2 for _, x in imu))
        self.assertTrue(all(len(x.split()) == 3 and len(x.split()[1].split('.')[1]) == 2 for _, x in enc))
        self.assertEqual(len(rows), len(imu) + len(enc))
        for name, lines in (('IMU', imu), ('ENC', enc)):
            self.assertGreaterEqual(len(lines), 25, name)
            mean = (lines[-1][0] - lines[0][0]) / (len(lines) - 1)
            self.assertAlmostEqual(mean, 0.1, delta=0.001, msg=name)

    def test_garbage_does_not_crash(self):
        """NFR-M-5: binary, a 64 KB run, a partial line, and a reset."""
        c1 = self.connect()
        c1.sock.sendall(bytes(range(256)) * 4 + b'A' * 65536 + b'\nVEL 5')
        c1.sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
        c1.close()  # RST
        c2 = self.connect()
        self.assertTrue(any(x.startswith('IMU ') for _, x in c2.read(0.25)))
        self.assertTrue(self.thread.is_alive())
        self.assertEqual(self.mock.wheel.target, [0, 0])


class InvalidLines(ServerCase):
    argv = ['--watchdog-sec', '5']

    def invalid_count(self):
        return sum(1 for x in self.log if x.startswith('invalid_line'))

    def test_invalid_lines_change_neither_target_nor_watchdog(self):
        """AC-M-5"""
        c = self.connect()
        c.sock.sendall(b'VEL 10 10\n')
        self.assertTrue(wait_for(lambda: self.mock.wheel.target == [10, 10]))
        stamp = self.mock.wheel._last_cmd
        bad = [b'VEL 300 0', b'VEL 10', b'VEL 1.5 2', b'VEL 10abc 20', b' VEL 10 10', b'FOO']
        c.sock.sendall(b'\n'.join(bad) + b'\n')
        self.assertTrue(wait_for(lambda: self.invalid_count() == len(bad)))
        self.assertEqual(self.mock.wheel.target, [10, 10])
        self.assertEqual(self.mock.wheel._last_cmd, stamp)

    def test_long_cr_and_byte_by_byte_lines_are_valid(self):
        c = self.connect()
        c.sock.sendall(b'VEL 50 51 ' + b'x' * 100 + b'\n')  # cut at 63 characters, still VEL 50 51
        self.assertTrue(wait_for(lambda: self.mock.wheel.target == [50, 51]))
        c.sock.sendall(b'VEL 20 21\r')
        self.assertTrue(wait_for(lambda: self.mock.wheel.target == [20, 21]))
        for b in b'VEL -30 31\n':
            c.sock.sendall(bytes([b]))
        self.assertTrue(wait_for(lambda: self.mock.wheel.target == [-30, 31]))
        self.assertEqual(self.invalid_count(), 0)


class Reconnect(ServerCase):
    def test_new_connection_replaces_old_and_pose_is_kept(self):
        """AC-M-7, FR-M-1, FR-M-5"""
        c1 = self.connect()
        c1.read(0.05)
        sent = time.monotonic()
        c1.sock.sendall(b'VEL -100 100\n')
        self.assertTrue(wait_for(lambda: self.mock.wheel.target == [-100, 100]))
        c2 = self.connect()
        c1.read(0.5)
        self.assertTrue(c1.eof)  # the old connection was closed
        self.assertEqual(self.mock.wheel.target, [-100, 100])  # no stop on disconnect, only the watchdog
        self.assertTrue(wait_for(lambda: self.mock.wheel.target == [0, 0]))
        self.assertAlmostEqual(time.monotonic() - sent, 0.3, delta=0.1)
        time.sleep(0.15)  # let the stopped cycle finish
        yaw = self.mock.body.yaw
        self.assertGreater(yaw, 0.0)
        c2.close()
        c3 = self.connect()
        first = next(x for _, x in c3.read(0.25) if x.startswith('IMU '))
        self.assertEqual(self.mock.body.yaw, yaw)
        self.assertEqual(first + '\n', self.mock.body.imu_line())  # same yaw as before the reconnect
        self.assertNotEqual(first.split()[1], '0.00')


if __name__ == '__main__':
    unittest.main()
