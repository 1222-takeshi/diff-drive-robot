"""base_driver_node without ROS (rclpy, msgs, pyserial stubbed): PR #81 Should-1, Should-2."""
import importlib.util
import math
import select
import socket
import sys
import time
import types
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

from ddr_base_driver.odometry import CommandOdometry, ImuState  # noqa: E402

STUBBED = ('rclpy', 'rclpy.node', 'rclpy.qos', 'geometry_msgs', 'geometry_msgs.msg',
           'nav_msgs', 'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'serial')
CLOCK_NS = [0]


class Msg:
    """Any message: attributes are created on first access."""

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = Msg()
        object.__setattr__(self, name, value)
        return value


class Duration:
    def __init__(self, ns):
        self.nanoseconds = ns


class Time:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, other):
        return Duration(self.nanoseconds - other.nanoseconds)

    def to_msg(self):
        return self.nanoseconds


class Clock:
    def now(self):
        return Time(CLOCK_NS[0])


class Logger:
    def __init__(self):
        self.records = []

    def _log(self, level, msg):
        self.records.append((level, msg))

    def debug(self, msg):
        self._log('DEBUG', msg)

    def info(self, msg):
        self._log('INFO', msg)

    def warn(self, msg):
        self._log('WARN', msg)

    def error(self, msg):
        self._log('ERROR', msg)

    def fatal(self, msg):
        self._log('FATAL', msg)


class Publisher:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class StubNode:
    overrides = {}

    def __init__(self, name):
        self._params, self._logger, self.pubs, self.timers = {}, Logger(), {}, []
        self.destroyed = False

    def declare_parameter(self, name, value):
        self._params[name] = self.overrides.get(name, value)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._params[name])

    def get_clock(self):
        return Clock()

    def get_logger(self):
        return self._logger

    def create_publisher(self, msg_type, topic, qos):
        self.pubs[topic] = Publisher()
        return self.pubs[topic]

    def create_subscription(self, *args):
        return None

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return None

    def destroy_node(self):
        self.destroyed = True


class SerialException(Exception):
    pass


def _serial(*args, **kwargs):
    raise SerialException('stub: no serial port')


def stub_modules():
    rclpy = types.ModuleType('rclpy')
    rclpy.calls = []
    rclpy.init = lambda args=None: rclpy.calls.append('init')
    rclpy.shutdown = lambda: rclpy.calls.append('shutdown')
    rclpy.spin = lambda node: rclpy.calls.append('spin')
    node = types.ModuleType('rclpy.node')
    node.Node = StubNode
    qos = types.ModuleType('rclpy.qos')
    qos.qos_profile_sensor_data = None
    qos.QoSProfile = lambda depth: None
    rclpy.node, rclpy.qos = node, qos
    mods = {'rclpy': rclpy, 'rclpy.node': node, 'rclpy.qos': qos}
    for pkg, cls in (('geometry_msgs', 'Twist'), ('nav_msgs', 'Odometry'), ('sensor_msgs', 'Imu')):
        msg = types.ModuleType(pkg + '.msg')
        setattr(msg, cls, Msg)
        mods[pkg], mods[pkg + '.msg'] = types.ModuleType(pkg), msg
    serial = types.ModuleType('serial')
    serial.SerialException, serial.Serial = SerialException, _serial
    mods['serial'] = serial
    return mods


_saved = {}
bdn = None


def setUpModule():
    global bdn
    for name in STUBBED:
        _saved[name] = sys.modules.get(name)
    sys.modules.update(stub_modules())
    spec = importlib.util.spec_from_file_location(
        'base_driver_node_under_test', PKG / 'ddr_base_driver' / 'base_driver_node.py')
    bdn = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bdn)


def tearDownModule():
    for name, mod in _saved.items():
        if mod is None:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = mod


def make_node(**overrides):
    CLOCK_NS[0] = 0
    StubNode.overrides = overrides
    try:
        return bdn.BaseDriverNode()
    finally:
        StubNode.overrides = {}


TICK_NS = 200_000_000  # command_rate_hz = odom_rate_hz = 5.0 (defaults)
TICKS = 200


def twist(v, w):
    msg = Msg()
    msg.linear.x, msg.angular.z = v, w
    return msg


def command_at(k):
    """cmd_vel for tick k (None = no message, so the 0.3 s timeout stops the wheels)."""
    if k < 5 or 60 <= k < 70 or k >= 180:
        return None
    if k < 40:
        return (0.1, 0.0)
    if k < 90:
        return (0.15, 0.6)
    if k < 140:
        return (-0.1, 0.3)
    return (0.2, -0.5)


def imu_at(k):
    """IMU line before tick k (every other tick while 20 <= k < 120; stale afterwards)."""
    if 20 <= k < 120 and k % 2 == 0:
        return f'IMU {0.5 * k - 10:.2f} 0.00 0.00 0.00 0.00 3.00'
    return None


def drive(node, order):
    """Feed the same inputs; at each tick run both timers in the given order."""
    for k in range(1, TICKS + 1):
        t = k * TICK_NS
        cmd = command_at(k)
        if cmd is not None:
            CLOCK_NS[0] = t - 50_000_000
            node.cmd_vel_callback(twist(*cmd))
        line = imu_at(k)
        if line is not None:
            CLOCK_NS[0] = t - 30_000_000
            node.parse_line(line)
        CLOCK_NS[0] = t
        if order == 'command_first':
            node.timer_callback()
            node.odom_timer_callback()
        else:
            node.odom_timer_callback()
            node.timer_callback()
    CLOCK_NS[0] = (TICKS + 1) * TICK_NS
    node.odom_timer_callback()  # publish the last integrated step in both orders
    return node.pubs['odom'].msgs


def reference_91a17fc_command_first():
    """{stamp: (x, y, theta, v, w)} that 91a17fc publishes when the command timer runs first.

    Same calls as 91a17fc: IMU -> update_imu, command timer -> timeout and set_command,
    odom timer -> dt from its previous run, set_command, update(dt), publish (stamp = now).
    """
    odom = CommandOdometry(0.14, 255, 0.3, 'imu', ImuState())
    left = right = 0
    last_cmd_ns, last_ns = 0, 0
    out = {}
    for k in range(1, TICKS + 1):
        t = k * TICK_NS
        cmd = command_at(k)
        if cmd is not None:
            v, w = cmd
            v_left, v_right = v - w * 0.07, v + w * 0.07
            scale = min(1.0, 0.3 / max(abs(v_left), abs(v_right), 0.001))
            left = max(-255, min(255, int(v_left * scale / 0.3 * 255)))
            right = max(-255, min(255, int(v_right * scale / 0.3 * 255)))
            last_cmd_ns = t - 50_000_000
        line = imu_at(k)
        if line is not None:
            parts = line.split()
            odom.update_imu(float(parts[1]), float(parts[6]), (t - 30_000_000) / 1e9)
        if (t - last_cmd_ns) / 1e9 > 0.3:
            left = right = 0
        odom.set_command(left, right)
        dt, last_ns = (t - last_ns) / 1e9, t
        odom.update(dt, t / 1e9)
        out[t] = (odom.x, odom.y, odom.theta, odom.v, odom.w)
    return out


def pose(msg):
    o = msg.pose.pose.orientation
    return (msg.pose.pose.position.x, msg.pose.pose.position.y, 2.0 * math.atan2(o.z, o.w),
            msg.twist.twist.linear.x, msg.twist.twist.angular.z)


class CommandModeTimerOrder(unittest.TestCase):
    """Should-1 (a): integrate in the command timer; the odom timer only publishes."""

    def test_odom_is_the_same_in_both_timer_orders_and_matches_91a17fc(self):
        ref = reference_91a17fc_command_first()
        moving = [s for s, p in ref.items() if p[3] != 0.0]
        self.assertGreater(len(moving), 100)
        finals = {}
        for order in ('command_first', 'odom_first'):
            with self.subTest(order=order):
                msgs = drive(make_node(), order)
                by_stamp = {m.header.stamp: m for m in msgs if m.header.stamp in ref}
                # every integrated step is published (odom_first one tick later) ...
                self.assertEqual(sorted(by_stamp), sorted(ref))
                for stamp, msg in by_stamp.items():
                    x, y, theta, v, w = ref[stamp]
                    got = pose(msg)
                    half = theta / 2.0
                    expected = (x, y, 2.0 * math.atan2(math.sin(half), math.cos(half)), v, w)
                    self.assertEqual(got, expected, f'stamp {stamp}')
                # ... and nothing else (only the start pose, before the first step)
                others = [m for m in msgs if m.header.stamp not in ref]
                self.assertTrue(all(m.header.stamp == 0 and pose(m)[:3] == (0.0, 0.0, 0.0)
                                    for m in others))
                finals[order] = pose(msgs[-1])
        self.assertEqual(finals['command_first'], finals['odom_first'])

    def test_odom_timer_only_publishes(self):
        node = make_node()
        CLOCK_NS[0] = TICK_NS
        node.cmd_vel_callback(twist(0.1, 0.0))
        node.timer_callback()
        before = (node.odom.x, node.odom.y, node.odom.theta)
        for k in range(2, 6):
            CLOCK_NS[0] = k * TICK_NS
            node.odom_timer_callback()
        self.assertEqual((node.odom.x, node.odom.y, node.odom.theta), before)
        stamps = {m.header.stamp for m in node.pubs['odom'].msgs}
        self.assertEqual(stamps, {TICK_NS})  # stamp = node-clock time of the last integration


class EncoderModeStamp(unittest.TestCase):
    """encoder mode: /odom is stamped with the node-clock time of the ENC line integrated last."""

    def test_stamp_is_the_enc_time(self):
        CLOCK_NS[0] = 7 * TICK_NS  # startup
        StubNode.overrides = {'odom_source': 'encoder', 'encoder_signed': True}
        try:
            node = bdn.BaseDriverNode()
        finally:
            StubNode.overrides = {}
        CLOCK_NS[0] = 9 * TICK_NS
        node.odom_timer_callback()  # no ENC yet: still published, stamped with the startup time
        CLOCK_NS[0] = 10 * TICK_NS
        node.parse_line('ENC 20.00 20.00')
        CLOCK_NS[0] = 10 * TICK_NS + 150_000_000  # publish 0.15 s after the ENC line
        node.odom_timer_callback()
        first, second = node.pubs['odom'].msgs
        self.assertEqual((first.header.stamp, first.pose.pose.position.x), (7 * TICK_NS, 0.0))
        self.assertEqual(second.header.stamp, 10 * TICK_NS)
        self.assertGreater(second.pose.pose.position.x, 0.0)
        self.assertGreater(second.twist.twist.linear.x, 0.0)  # within encoder_timeout_sec


class StartupParameterCheck(unittest.TestCase):
    """Should-2: invalid values stop the node at startup with a clear FATAL log, no exception."""

    cases = [
        ({'encoder_period_sec': 0.0}, 'encoder_period_sec must be > 0'),
        ({'encoder_period_sec': -0.1}, 'encoder_period_sec must be > 0'),
        ({'encoder_timeout_sec': 0.1}, 'encoder_timeout_sec must be > encoder_period_sec'),
        ({'encoder_timeout_sec': 0.05}, 'encoder_timeout_sec must be > encoder_period_sec'),
        ({'odom_rate_hz': 0.0}, 'odom_rate_hz must be > 0'),
        ({'odom_rate_hz': -5.0}, 'odom_rate_hz must be > 0'),
    ]

    def test_invalid_values_log_fatal_and_create_nothing(self):
        for overrides, text in self.cases:
            with self.subTest(**overrides):
                node = make_node(**overrides)
                fatal = [m for level, m in node.get_logger().records if level == 'FATAL']
                self.assertEqual(len(fatal), 1)
                self.assertIn(text, fatal[0])
                self.assertEqual(node.timers, [])
                self.assertEqual(node.pubs, {})

    def test_main_returns_nonzero_without_spinning(self):
        for overrides, _ in self.cases:
            with self.subTest(**overrides):
                StubNode.overrides = overrides
                try:
                    bdn.rclpy.calls.clear()
                    rc = bdn.main()
                finally:
                    StubNode.overrides = {}
                self.assertEqual(rc, 1)
                self.assertEqual(bdn.rclpy.calls, ['init', 'shutdown'])

    def test_defaults_start(self):
        node = make_node()
        self.assertEqual(node.startup_errors, [])
        self.assertEqual(len(node.timers), 3)
        self.assertFalse([m for level, m in node.get_logger().records if level == 'FATAL'])


class FakeSerial:
    """pyserial stand-in: bytes arrive with feed(); read() would block if asked for more."""

    def __init__(self):
        self.pending = b''
        self.reads = []

    def feed(self, data):
        self.pending += data

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, size):
        self.reads.append(size)
        if size > len(self.pending):
            raise AssertionError('read() would block: asked %d, %d waiting'
                                 % (size, len(self.pending)))
        data, self.pending = self.pending[:size], self.pending[size:]
        return data

    def close(self):
        pass


class NonBlockingRead(unittest.TestCase):
    """read_callback takes only the bytes already received (TCP, serial); keeps partial lines."""

    def setUp(self):
        self.node = make_node()
        self.lines = []
        self.node.parse_line = self.lines.append

    def tcp(self):
        a, b = socket.socketpair()
        a.settimeout(0.1)  # same as connect(): a blocking recv would wait up to 0.1 s
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        self.node.use_tcp, self.node.conn = True, a
        return a, b

    def wait_readable(self, sock):
        self.assertTrue(select.select([sock], [], [], 1.0)[0])

    def test_tcp_returns_at_once_when_nothing_arrived(self):
        self.tcp()
        t0 = time.monotonic()
        for _ in range(10):
            self.node.read_callback()
        self.assertLess(time.monotonic() - t0, 0.05)  # 10 blocking reads would take 1 s
        self.assertEqual(self.lines, [])
        self.assertIsNotNone(self.node.conn)

    def test_tcp_partial_line_is_carried_over(self):
        a, b = self.tcp()
        b.sendall(b'ENC 10 2')
        self.wait_readable(a)
        self.node.read_callback()
        self.assertEqual(self.lines, [])
        b.sendall(b'0\nIMU 1.00 0.00 0.00 0.00 0.00 2.00\nENC')
        self.wait_readable(a)
        self.node.read_callback()
        self.assertEqual(self.lines, ['ENC 10 20', 'IMU 1.00 0.00 0.00 0.00 0.00 2.00'])
        b.sendall(b' 3 4\n')
        self.wait_readable(a)
        self.node.read_callback()
        self.assertEqual(self.lines[-1], 'ENC 3 4')

    def test_tcp_takes_every_line_that_arrived(self):
        a, b = self.tcp()
        b.sendall(b''.join(b'ENC %d %d\n' % (k, k) for k in range(50)))
        self.wait_readable(a)
        time.sleep(0.01)
        self.node.read_callback()
        self.assertEqual(self.lines, ['ENC %d %d' % (k, k) for k in range(50)])

    def test_tcp_close_after_data(self):
        a, b = self.tcp()
        b.sendall(b'ENC 1 1\n')
        b.close()
        self.wait_readable(a)
        self.node.read_callback()
        self.assertEqual(self.lines, ['ENC 1 1'])
        self.node.read_callback()
        self.assertIsNone(self.node.conn)
        self.assertTrue(self.node.needs_stop_on_reconnect)

    def test_serial_reads_only_what_is_waiting_and_keeps_partial_lines(self):
        ser = FakeSerial()
        self.node.use_tcp, self.node.ser = False, ser
        self.node.read_callback()
        self.assertEqual(ser.reads, [])  # nothing waiting: read() is not called
        parts = [b'IMU 1.00 0.00 0.00 0.0', b'0 0.00 2.00\nENC 5 ', b'6\n']
        ser.feed(parts[0])
        self.node.read_callback()
        self.assertEqual(self.lines, [])
        ser.feed(parts[1])
        self.node.read_callback()
        self.assertEqual(self.lines, ['IMU 1.00 0.00 0.00 0.00 0.00 2.00'])
        ser.feed(parts[2])
        self.node.read_callback()
        self.assertEqual(self.lines, ['IMU 1.00 0.00 0.00 0.00 0.00 2.00', 'ENC 5 6'])
        self.assertEqual(ser.reads, [len(p) for p in parts])

    def test_tcp_one_byte_at_a_time(self):
        # AC-B-12: one byte per recv gives the same lines as one recv; no fragment is a line
        data = b'ENC 1.00 2.00\nIMU 1.00 0.00 0.00 0.00 0.00 2.00\n'
        a, b = self.tcp()
        for k in range(len(data)):
            b.sendall(data[k:k + 1])
            self.wait_readable(a)
            self.node.read_callback()
            self.assertEqual(len(self.lines), data[:k + 1].count(b'\n'))
        self.assertEqual(self.lines, ['ENC 1.00 2.00', 'IMU 1.00 0.00 0.00 0.00 0.00 2.00'])

    def test_serial_one_byte_at_a_time(self):
        data = b'ENC 1.00 2.00\nIMU 1.00 0.00 0.00 0.00 0.00 2.00\n'
        ser = FakeSerial()
        self.node.use_tcp, self.node.ser = False, ser
        for k in range(len(data)):
            ser.feed(data[k:k + 1])
            self.node.read_callback()
            self.assertEqual(len(self.lines), data[:k + 1].count(b'\n'))
        self.assertEqual(self.lines, ['ENC 1.00 2.00', 'IMU 1.00 0.00 0.00 0.00 0.00 2.00'])
        self.assertEqual(ser.reads, [1] * len(data))


if __name__ == '__main__':
    unittest.main()
