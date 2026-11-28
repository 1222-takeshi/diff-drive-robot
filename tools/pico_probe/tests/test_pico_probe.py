import io
import os
import pty
import sys
import threading
import time
import tty
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from pico_probe import format_vel, parse_user_command, run_session


class FormatVelTest(unittest.TestCase):
    def test_valid_values(self):
        self.assertEqual(format_vel(0, 0), b'VEL 0 0\n')
        self.assertEqual(format_vel(-255, 255), b'VEL -255 255\n')

    def test_out_of_range_rejected(self):
        for left, right in ((256, 0), (0, -256), (1000, 1000)):
            with self.subTest(left=left, right=right), self.assertRaises(ValueError):
                format_vel(left, right)


class ParseUserCommandTest(unittest.TestCase):
    def test_blank_line(self):
        self.assertIsNone(parse_user_command('   '))

    def test_send_and_stop(self):
        self.assertEqual(parse_user_command('VEL 40 -40'), ('send', b'VEL 40 -40\n'))
        self.assertEqual(parse_user_command('stop'), ('send', b'VEL 0 0\n'))

    def test_stream(self):
        self.assertEqual(parse_user_command('stream 10 10 1.5'), ('stream', 10, 10, 1.5))

    def test_stream_rejects_bad_values(self):
        with self.assertRaises(ValueError):
            parse_user_command('stream 300 0 1')
        with self.assertRaises(ValueError):
            parse_user_command('stream 10 10 0')

    def test_quit_and_unknown(self):
        self.assertEqual(parse_user_command('quit'), ('quit',))
        with self.assertRaises(ValueError):
            parse_user_command('spin 10 10')


class PtyLink:
    """SerialLink stand-in backed by the slave end of a pty pair."""

    def __init__(self, path):
        self._fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self._fd)  # a real serial link has no echo/canonical mode

    def write(self, data):
        os.write(self._fd, data)

    def read_available(self):
        try:
            return os.read(self._fd, 4096)
        except (BlockingIOError, OSError):
            return b''

    def close(self):
        os.close(self._fd)


class SessionTest(unittest.TestCase):
    def test_session_against_fake_pico(self):
        master_fd, slave_fd = pty.openpty()
        slave_name = os.ttyname(slave_fd)
        received = []

        def fake_pico():
            os.set_blocking(master_fd, False)
            buffer = b''
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                try:
                    data = os.read(master_fd, 4096)
                except BlockingIOError:
                    time.sleep(0.01)
                    continue
                except OSError:
                    break
                if not data:
                    break
                buffer += data
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    text = line.decode().strip()
                    if text.startswith('VEL'):
                        received.append(text)
                        os.write(master_fd, b'ENC 1.00 1.00\n')

        pico_thread = threading.Thread(target=fake_pico, daemon=True)
        pico_thread.start()
        out = io.StringIO()
        commands = io.StringIO('VEL 40 0\nstream 20 20 0.45\nquit\n')
        run_session(PtyLink(slave_name), commands, out)
        pico_thread.join(timeout=2.0)
        os.close(master_fd)
        os.close(slave_fd)

        # one single send, at least two stream sends, and the final stop
        self.assertEqual(received[0], 'VEL 40 0')
        self.assertGreaterEqual(received.count('VEL 20 20'), 2)
        self.assertEqual(received[-1], 'VEL 0 0')
        self.assertIn('ENC 1.00 1.00', out.getvalue())
        self.assertIn('stream done', out.getvalue())


if __name__ == '__main__':
    unittest.main()
