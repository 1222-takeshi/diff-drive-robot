import unittest

from tools.mock_pico.protocol import LINE_MAX, LineSplitter, VelCommand, parse_vel


class ParseVelFirmwareCases(unittest.TestCase):
    """Same cases as firmware/pico/tests/test_protocol.cpp."""

    def test_valid(self):
        self.assertEqual(parse_vel(b'VEL 200 200'), (200, 200))
        self.assertEqual(parse_vel(b'VEL -100 -100'), (-100, -100))
        self.assertEqual(parse_vel(b'VEL -100 100'), (-100, 100))
        self.assertEqual(parse_vel(b'VEL 0 0'), (0, 0))
        self.assertEqual(parse_vel(b'VEL 255 -255'), (255, -255))

    def test_invalid(self):
        for line in (b'VEL 256 0', b'VEL 0 -256', b'STOP 0 0', b'', None,
                     b'VEL 100', b'VEL abc def'):
            with self.subTest(line=line):
                self.assertIsNone(parse_vel(line))


class ParseVelStrtolRules(unittest.TestCase):
    """FR-M-6: strncmp + strtol behaviour."""

    def test_accepted(self):
        self.assertEqual(parse_vel(b'VEL  +10 \t-20'), (10, -20))
        self.assertEqual(parse_vel(b'VEL 1 2 3'), (1, 2))  # 3rd token ignored
        self.assertEqual(parse_vel(b'VEL 10 20abc'), (10, 20))  # tail not checked
        self.assertEqual(parse_vel(b'VEL 10-20'), (10, -20))
        self.assertEqual(parse_vel('VEL 5 6'), (5, 6))

    def test_rejected(self):
        for line in (b'VEL 300 0', b'VEL 10', b'VEL 1.5 2', b'VEL 10abc 20',
                     b' VEL 10 10', b'FOO', b'vel 1 2', b'VEL', b'VEL - 5 5',
                     b'VEL 99999999999999999999 0', b'VEL \x001 2'):
            with self.subTest(line=line):
                self.assertIsNone(parse_vel(line))


class LineSplitterTests(unittest.TestCase):
    """FR-M-3/4: line endings, fragmentation, 63-character limit."""

    def test_cr_lf_and_empty_lines(self):
        s = LineSplitter()
        self.assertEqual(s.feed(b'VEL 1 1\r\nVEL 2 2\r\r\n\nVEL 3 3\r'),
                         [b'VEL 1 1', b'VEL 2 2', b'VEL 3 3'])

    def test_one_byte_at_a_time(self):
        s = LineSplitter()
        out = []
        for b in b'VEL 10 20\n':
            out += s.feed(bytes([b]))
        self.assertEqual(out, [b'VEL 10 20'])

    def test_partial_line_is_kept(self):
        s = LineSplitter()
        self.assertEqual(s.feed(b'VEL 1'), [])
        self.assertEqual(s.feed(b'0 20\nVEL'), [b'VEL 10 20'])

    def test_long_line_is_truncated_not_dropped(self):
        line = b'VEL 50 50 ' + b'x' * 80
        out = LineSplitter().feed(line + b'\n')
        self.assertEqual(out, [line[:LINE_MAX]])
        self.assertEqual(len(out[0]), 63)
        self.assertEqual(parse_vel(out[0]), (50, 50))


class VelCommandTests(unittest.TestCase):
    """FR-M-7: invalid lines keep the target and do not feed the watchdog."""

    def test_valid_then_invalid(self):
        cmd = VelCommand()
        self.assertTrue(cmd.apply(b'VEL 100 -100', now=1.0))
        self.assertFalse(cmd.apply(b'VEL 300 0', now=2.0))
        self.assertEqual((cmd.left, cmd.right, cmd.last_valid_time), (100, -100, 1.0))


if __name__ == '__main__':
    unittest.main()
