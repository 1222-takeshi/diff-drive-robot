"""base_driver_node without ROS (rclpy, msgs, pyserial stubbed): PR #81 Should-1, Should-2."""
import importlib.util
import math
import select
import socket
import sys
import time
import types
import unittest
from unittest import mock
import xml.etree.ElementTree as ET
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

from ddr_base_driver.odometry import CommandOdometry, ImuState  # noqa: E402

STUBBED = ('diagnostic_msgs', 'diagnostic_msgs.msg', 'rclpy', 'rclpy.clock', 'rclpy.node', 'rclpy.qos', 'geometry_msgs', 'geometry_msgs.msg',
           'nav_msgs', 'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs',
           'std_msgs.msg', 'serial', 'tf2_ros')
CLOCK_NS = [0]


class Msg:
    """Any message: attributes are created on first access."""

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = Msg()
        object.__setattr__(self, name, value)
        return value


TransformStamped = type('TransformStamped', (Msg,), {})
DiagnosticArray = type('DiagnosticArray', (Msg,), {})
DiagnosticStatus = type('DiagnosticStatus', (Msg,), {'OK': 10, 'ERROR': 20})


class KeyValue:
    def __init__(self, key='', value=''):
        self.key, self.value = key, value


class TransformBroadcaster:
    """Records every TransformStamped passed to sendTransform in node.tf_sent."""

    def __init__(self, node):
        self.sent = node.tf_sent = []

    def sendTransform(self, transform):
        self.sent.append(transform)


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
        self.timer_clocks = []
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

    def create_timer(self, period, callback, clock=None):
        self.timers.append((period, callback))
        self.timer_clocks.append(clock)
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
    rclpy.context_ok = True
    rclpy.init = lambda args=None: rclpy.calls.append('init')
    rclpy.ok = lambda: rclpy.context_ok
    rclpy.shutdown = lambda: rclpy.calls.append('shutdown')
    rclpy.spin = lambda node: rclpy.calls.append('spin')
    node = types.ModuleType('rclpy.node')
    node.Node = StubNode
    qos = types.ModuleType('rclpy.qos')
    qos.qos_profile_sensor_data = None
    qos.QoSProfile = lambda depth: None
    clock = types.ModuleType('rclpy.clock')
    clock.ClockType = types.SimpleNamespace(STEADY_TIME='STEADY_TIME')
    clock.Clock = lambda clock_type=None: types.SimpleNamespace(clock_type=clock_type)
    rclpy.node, rclpy.qos, rclpy.clock = node, qos, clock
    mods = {'rclpy': rclpy, 'rclpy.clock': clock, 'rclpy.node': node, 'rclpy.qos': qos}
    for pkg, cls in (('geometry_msgs', 'Twist'), ('nav_msgs', 'Odometry'), ('sensor_msgs', 'Imu'),
                     ('std_msgs', 'Header')):
        msg = types.ModuleType(pkg + '.msg')
        setattr(msg, cls, Msg)
        mods[pkg], mods[pkg + '.msg'] = types.ModuleType(pkg), msg
    mods['geometry_msgs.msg'].TransformStamped = TransformStamped
    diag = types.ModuleType('diagnostic_msgs.msg')
    diag.DiagnosticArray, diag.DiagnosticStatus, diag.KeyValue = (
        DiagnosticArray, DiagnosticStatus, KeyValue)
    mods['diagnostic_msgs'], mods['diagnostic_msgs.msg'] = types.ModuleType('diagnostic_msgs'), diag
    mods['tf2_ros'] = types.ModuleType('tf2_ros')
    mods['tf2_ros'].TransformBroadcaster = TransformBroadcaster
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


ENCODER = {'odom_source': 'encoder', 'encoder_signed': True}


class EncoderModeStamp(unittest.TestCase):
    """FR-B-12 / AC-B-15: ENC time while running, publish-time now() before the first ENC and
    after encoder_timeout_sec; never behind the previous publish."""

    def setUp(self):
        self.node = make_node(**ENCODER)

    def publish(self, ns):
        CLOCK_NS[0] = ns
        self.node.odom_timer_callback()
        return self.node.pubs['odom'].msgs[-1]

    def enc(self, ns):
        CLOCK_NS[0] = ns
        self.node.parse_line('ENC 20.00 20.00')

    def test_stamp_rules(self):
        self.assertEqual(self.publish(9 * TICK_NS).header.stamp, 9 * TICK_NS)  # before the first ENC
        self.assertEqual(self.publish(10 * TICK_NS).header.stamp, 10 * TICK_NS)  # advances while idle
        self.enc(11 * TICK_NS)
        self.assertEqual(self.publish(11 * TICK_NS + 150_000_000).header.stamp, 11 * TICK_NS)  # running
        stopped = self.publish(11 * TICK_NS + 500_000_000)  # > encoder_timeout_sec
        self.assertEqual((stopped.header.stamp, stopped.twist.twist.linear.x), (11 * TICK_NS + 500_000_000, 0.0))

    def test_timeout_boundary_gives_the_same_answer_for_stamp_and_twist(self):
        self.enc(1_100_000_000)  # 1.4 - 1.1 is 0.2999999999999998 in float seconds
        for ns, stopped in ((1_399_999_999, False), (1_400_000_000, True)):
            msg = self.publish(ns)
            self.assertEqual((msg.header.stamp == ns, msg.twist.twist.linear.x == 0.0), (stopped, stopped), ns)

    def test_enc_between_timers_after_a_stop_does_not_move_the_stamp_back(self):
        self.enc(1_100_000_000)
        stopped = self.publish(1_600_000_000)
        self.enc(1_650_000_000)
        resumed = self.publish(1_700_000_000)
        self.assertEqual((stopped.header.stamp, resumed.header.stamp), (1_600_000_000, 1_650_000_000))
        self.assertGreater(resumed.twist.twist.linear.x, 0.0)

    def test_stamp_follows_the_latest_enc_over_varied_intervals(self):
        # ENC lines 20 ms, 90 ms and 40 ms apart: each publish carries the latest ENC time
        times = (1_000_000_000, 1_020_000_000, 1_110_000_000, 1_150_000_000)
        for ns in times:
            self.enc(ns)
            self.assertEqual(self.publish(ns + 10_000_000).header.stamp, ns)
        self.enc(1_200_000_000)
        self.enc(1_250_000_000)  # two ENC lines between publishes: the later one counts
        self.assertEqual(self.publish(1_300_000_000).header.stamp, 1_250_000_000)
        self.assertEqual(self.publish(1_320_000_000).header.stamp, 1_250_000_000)  # no new ENC

    def test_imu_lines_do_not_move_the_stamp_including_the_first_one_that_sets_theta(self):
        node = make_node(yaw_source='imu', **ENCODER)
        CLOCK_NS[0] = 1_000_000_000
        node.parse_line('ENC 20.00 20.00')
        self.assertEqual(node.odom.theta, 0.0)
        for ns, line in ((1_040_000_000, 'IMU 30.00 0.00 0.00 0.00 0.00 3.00'),  # first IMU
                         (1_080_000_000, 'IMU 35.00 0.00 0.00 0.00 0.00 3.00')):
            CLOCK_NS[0] = ns
            node.parse_line(line)
            CLOCK_NS[0] = ns + 10_000_000
            node.odom_timer_callback()
            self.assertEqual(node.pubs['odom'].msgs[-1].header.stamp, 1_000_000_000)
        self.assertNotEqual(node.odom.theta, 0.0)  # the IMU did overwrite theta


class CommandModeStamp(unittest.TestCase):
    def test_stamp_stays_the_integration_time(self):
        node = make_node()
        CLOCK_NS[0] = 2 * TICK_NS
        node.timer_callback()
        for ns in (2 * TICK_NS + 30_000_000, 2 * TICK_NS + 90_000_000):
            CLOCK_NS[0] = ns
            node.odom_timer_callback()
        self.assertEqual({m.header.stamp for m in node.pubs['odom'].msgs}, {2 * TICK_NS})


MODES = {'command': {}, 'encoder': ENCODER}


def run_mixed(mode, ticks=40, **extra):
    """20 Hz odom timer; 5 Hz command timer (command) or 10 Hz ENC lines (encoder)."""
    node = make_node(odom_rate_hz=20.0, **MODES[mode], **extra)
    for k in range(1, ticks + 1):
        CLOCK_NS[0] = k * 50_000_000
        if mode == 'command' and k % 4 == 0:
            node.timer_callback()
        if mode == 'encoder' and k % 2 == 0:
            node.parse_line('ENC 20.00 20.00')
        node.odom_timer_callback()
    return node


class OdomTf(unittest.TestCase):
    """FR-B-11/14, AC-B-6, AC-B-13: odom -> base_link TF next to /odom."""

    def test_parameters_and_imu_frame(self):
        node = make_node()
        self.assertEqual((node.get_parameter('publish_tf').value,
                          node.get_parameter('imu_frame').value), (True, 'imu_link'))
        for overrides, frame in (({}, 'imu_link'), ({'imu_frame': 'imu_x'}, 'imu_x')):
            node = make_node(**overrides)
            node.parse_line('IMU 10.00 0.00 0.00 0.00 0.00 3.00')
            self.assertEqual(node.pubs['imu'].msgs[-1].header.frame_id, frame)

    def test_tf_has_the_pose_and_stamp_of_odom(self):
        node = make_node(odom_frame='odom2', base_frame='base2')
        for k in range(1, 6):
            CLOCK_NS[0] = k * TICK_NS
            node.cmd_vel_callback(twist(0.1, 0.6))
            node.timer_callback()
        node.odom_timer_callback()
        odom, (tf,) = node.pubs['odom'].msgs[-1], node.tf_sent
        self.assertIsInstance(tf, TransformStamped)
        self.assertEqual((tf.header.frame_id, tf.child_frame_id), ('odom2', 'base2'))
        self.assertEqual(tf.header.stamp, odom.header.stamp)
        p, o = odom.pose.pose.position, odom.pose.pose.orientation
        t, r = tf.transform.translation, tf.transform.rotation
        self.assertGreater(p.x, 0.0)
        self.assertEqual((t.x, t.y, t.z, r.x, r.y, r.z, r.w), (p.x, p.y, 0.0, 0.0, 0.0, o.z, o.w))

    def test_same_stamp_is_not_sent_twice_but_odom_is_and_publish_tf_false_sends_no_tf(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                node = run_mixed(mode)
                stamps = [m.header.stamp for m in node.pubs['odom'].msgs]
                self.assertEqual(len(stamps), 40)
                self.assertLess(len(set(stamps)), 40)  # repeated stamps do occur
                self.assertEqual([m.header.stamp for m in node.tf_sent], list(dict.fromkeys(stamps)))
                off = run_mixed(mode, publish_tf=False)
                self.assertFalse(hasattr(off, 'tf_sent'))
                self.assertEqual(len(off.pubs['odom'].msgs), 40)

    def test_package_xml_depends_on_tf2_ros(self):
        root = ET.parse(PKG / 'package.xml').getroot()
        self.assertIn('tf2_ros', [d.text for d in root.findall('depend')])


class StartupParameterCheck(unittest.TestCase):
    """Should-2: invalid values stop the node at startup with a clear FATAL log, no exception."""

    cases = [
        ({'encoder_period_sec': 0.0}, 'encoder_period_sec must be > 0'),
        ({'encoder_period_sec': -0.1}, 'encoder_period_sec must be > 0'),
        ({'encoder_timeout_sec': 0.1}, 'encoder_timeout_sec must be > encoder_period_sec'),
        ({'encoder_timeout_sec': 0.05}, 'encoder_timeout_sec must be > encoder_period_sec'),
        ({'odom_rate_hz': 0.0}, 'odom_rate_hz must be > 0'),
        ({'odom_rate_hz': -5.0}, 'odom_rate_hz must be > 0'),
        ({'odom_source': 'unknown'}, 'Invalid parameter: odom_source '),
        ({'yaw_source': 'unknown'}, 'Invalid parameter: yaw_source '),
        ({'pose_covariance_diagonal': [0.0] * 5}, 'Invalid parameter: pose_covariance_diagonal '),
        ({'pose_covariance_diagonal': [0.0] * 7}, 'Invalid parameter: pose_covariance_diagonal '),
        ({'twist_covariance_diagonal': [0.0] * 5}, 'Invalid parameter: twist_covariance_diagonal '),
        ({'twist_covariance_diagonal': [0.0] * 7}, 'Invalid parameter: twist_covariance_diagonal '),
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

    def test_invalid_timing_parameters(self):
        for name in ('command_rate_hz', 'odom_rate_hz', 'encoder_timeout_sec',
                     'timeout_sec', 'encoder_period_sec'):
            for value in (0.0, -1.0, math.nan, math.inf, -math.inf):
                with self.subTest(parameter=name, value=value):
                    node = make_node(**{name: value})
                    fatal = [m for level, m in node.get_logger().records if level == 'FATAL']
                    self.assertEqual(len(fatal), 1)
                    self.assertTrue(fatal[0].startswith(f'Invalid parameter: {name} '), fatal)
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
        self.assertEqual(len(node.timers), 4)
        self.assertFalse([m for level, m in node.get_logger().records if level == 'FATAL'])

    def test_timer_periods_follow_their_own_rate_parameters(self):
        node = make_node(command_rate_hz=4.0, odom_rate_hz=20.0)
        self.assertEqual(node.timers, [
            (0.25, node.timer_callback),
            (0.02, node.read_callback),
            (0.05, node.odom_timer_callback),
            (1.0, node.diagnostics_callback),
        ])

    def test_only_the_read_timer_uses_the_steady_clock(self):
        node = make_node()
        by_callback = {cb: clk for (_, cb), clk in zip(node.timers, node.timer_clocks)}
        self.assertEqual(by_callback[node.read_callback].clock_type, 'STEADY_TIME')
        for cb in (node.timer_callback, node.odom_timer_callback, node.diagnostics_callback):
            self.assertIsNone(by_callback[cb])

    def test_read_callback_reads_lines_while_the_node_clock_is_stopped(self):
        node = make_node(odom_source='encoder')
        node._raw_recv = lambda: b'ENC 10 10\n'
        CLOCK_NS[0] = 0  # use_sim_time with no /clock: the node clock does not advance
        node.read_callback()
        self.assertEqual(node.read_buffer, b'')
        self.assertIsNotNone(node.last_enc_time)  # the line was parsed (stamped with the node clock)
        self.assertEqual(node.last_enc_time.nanoseconds, 0)


class ConnectionDiagnostics(unittest.TestCase):
    def published(self, node):
        node.diagnostics_callback()
        msg = node.pubs['/diagnostics'].msgs[-1]
        self.assertEqual(len(msg.status), 1)
        return msg, msg.status[0], {kv.key: kv.value for kv in msg.status[0].values}

    def test_disconnected_serial_is_error(self):
        node = make_node()  # the serial stub cannot open: node.ser is None
        _, status, values = self.published(node)
        self.assertEqual(status.level, DiagnosticStatus.ERROR)
        self.assertEqual(status.message, 'disconnected')
        self.assertEqual(values, {'transport': 'serial', 'connected': 'false'})

    def test_connected_tcp_is_ok(self):
        node = make_node()
        a, b = socket.socketpair()
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        node.use_tcp, node.conn = True, a
        _, status, values = self.published(node)
        self.assertEqual(status.level, DiagnosticStatus.OK)
        self.assertEqual(status.message, 'connected')
        self.assertEqual(values, {'transport': 'tcp', 'connected': 'true'})

    def test_name_hardware_id_and_stamp(self):
        node = make_node()
        CLOCK_NS[0] = 1_234_000_000
        msg, status, _ = self.published(node)
        self.assertEqual(status.name, 'base_driver_node: connection')
        self.assertEqual(status.hardware_id, 'pico')
        self.assertEqual(msg.header.stamp, 1_234_000_000)


class MainShutdown(unittest.TestCase):
    """main() must not call rclpy.shutdown() on an already-shut-down context.

    Under ros2 launch, SIGINT shuts the rclpy context down before spin()
    unwinds; a second shutdown() raises RCLError (rcl_shutdown already
    called) and the process exits with code 1 after an otherwise clean run.
    """

    def test_main_shuts_down_once_on_normal_exit(self):
        bdn.rclpy.calls.clear()
        rc = bdn.main()
        self.assertIsNone(rc)
        self.assertEqual(bdn.rclpy.calls, ['init', 'spin', 'shutdown'])

    def test_main_skips_shutdown_when_context_already_down(self):
        def spin_after_external_shutdown(node):
            bdn.rclpy.calls.append('spin')
            bdn.rclpy.context_ok = False
            raise KeyboardInterrupt

        original_spin = bdn.rclpy.spin
        bdn.rclpy.spin = spin_after_external_shutdown
        try:
            bdn.rclpy.calls.clear()
            rc = bdn.main()
        finally:
            bdn.rclpy.spin = original_spin
            bdn.rclpy.context_ok = True
        self.assertIsNone(rc)
        self.assertEqual(bdn.rclpy.calls, ['init', 'spin'])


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


class ReadBufferBacklog(unittest.TestCase):
    """A backlog larger than MAX_READ_BUFFER loses no complete line; only the partial tail is capped."""

    def setUp(self):
        self.node = make_node()
        self.lines = []
        self.node.parse_line = self.lines.append

    def feed(self, data):
        self.node._raw_recv = lambda: data
        self.node.read_callback()

    def test_backlog_over_cap_processes_every_line_in_order(self):
        expected = ['ENC %d %d' % (k, k) for k in range(600)]
        data = b''.join(l.encode() + b'\n' for l in expected)
        self.assertGreater(len(data), bdn.MAX_READ_BUFFER)
        self.feed(data + b'ENC 9')
        self.assertEqual(self.lines, expected)
        self.assertEqual(self.node.read_buffer, b'ENC 9')

    def test_partial_tail_is_capped_to_most_recent_bytes(self):
        n = bdn.MAX_READ_BUFFER
        self.feed(b'ENC 1 1\n' + b'x' * (n + 100) + b'y' * 10)
        self.assertEqual(self.lines, ['ENC 1 1'])
        self.assertEqual(len(self.node.read_buffer), n)
        self.assertTrue(self.node.read_buffer.endswith(b'x' * (n - 10) + b'y' * 10))

    def test_line_longer_than_cap_without_newline_is_bounded(self):
        self.feed(b'z' * (3 * bdn.MAX_READ_BUFFER))
        self.assertEqual(self.lines, [])
        self.assertEqual(len(self.node.read_buffer), bdn.MAX_READ_BUFFER)

    def test_serial_reconnect_clears_stale_partial(self):
        self.node.use_tcp = False
        self.node.read_buffer = b'ENC 12'
        old, bdn.serial.Serial = bdn.serial.Serial, lambda *a, **k: FakeSerial()
        self.addCleanup(setattr, bdn.serial, 'Serial', old)
        self.node.connect()
        self.assertEqual(self.node.read_buffer, b'')
        self.feed(b'ENC 3 4\n')
        self.assertEqual(self.lines, ['ENC 3 4'])

    def test_tcp_reconnect_clears_stale_partial(self):
        class FakeSock:
            def __init__(self, *a):
                pass

            def settimeout(self, t):
                pass

            def connect(self, addr):
                pass

        self.node.use_tcp = True
        self.node.read_buffer = b'ENC 12'
        with mock.patch.object(bdn.socket, 'socket', FakeSock):
            self.node.connect()
        self.assertEqual(self.node.read_buffer, b'')

    def test_failed_connect_keeps_buffer_untouched(self):
        self.node.use_tcp = False
        self.node.read_buffer = b'ENC 12'
        self.node.connect()  # stub serial raises SerialException
        self.assertEqual(self.node.read_buffer, b'ENC 12')


class ClockRestartStamp(unittest.TestCase):
    """#97: a /clock restart (use_sim_time) can move the node clock back. The published
    stamps must not follow it back, and a stamp already used must not be sent as TF again
    (TF_REPEATED_DATA)."""

    def test_encoder_before_the_first_enc_keeps_the_stamp_until_the_clock_passes_it(self):
        node = make_node(**ENCODER)

        def publish(ns):
            CLOCK_NS[0] = ns
            node.odom_timer_callback()
            return node.pubs['odom'].msgs[-1]

        self.assertEqual(publish(10_000_000_000).header.stamp, 10_000_000_000)
        # the clock restarts behind the last stamp: /odom keeps publishing, stamp stays
        self.assertEqual(publish(5_000_000_000).header.stamp, 10_000_000_000)
        self.assertEqual(publish(9_000_000_000).header.stamp, 10_000_000_000)
        # the clock passes the last stamp again: stamps advance as usual
        self.assertEqual(publish(10_500_000_000).header.stamp, 10_500_000_000)
        # one TF per new stamp: nothing repeated, nothing going back
        self.assertEqual([m.header.stamp for m in node.tf_sent],
                         [10_000_000_000, 10_500_000_000])

    def test_encoder_stamps_stay_monotonic_without_tf(self):
        node = make_node(publish_tf=False, **ENCODER)
        stamps = []
        for ns in (10_000_000_000, 5_000_000_000, 11_000_000_000):
            CLOCK_NS[0] = ns
            node.odom_timer_callback()
            stamps.append(node.pubs['odom'].msgs[-1].header.stamp)
        self.assertEqual(stamps, [10_000_000_000, 10_000_000_000, 11_000_000_000])
        self.assertFalse(hasattr(node, 'tf_sent'))

    def test_command_mode_repassing_an_old_stamp_does_not_resend_tf(self):
        node = make_node()
        stamps = []

        def step(ns):
            CLOCK_NS[0] = ns
            node.timer_callback()
            node.odom_timer_callback()
            stamps.append(node.pubs['odom'].msgs[-1].header.stamp)

        step(2 * TICK_NS)   # integrate and publish at 0.4 s
        step(1 * TICK_NS)   # the clock restarts at 0.2 s: no integration (dt < 0)
        step(300_000_000)   # integrating again, but still behind the last stamp
        step(2 * TICK_NS)   # the clock reaches the old stamp again
        step(3 * TICK_NS)   # and passes it: normal publishing resumes
        self.assertEqual(stamps, [2 * TICK_NS] * 4 + [3 * TICK_NS])
        self.assertEqual([m.header.stamp for m in node.tf_sent], [2 * TICK_NS, 3 * TICK_NS])


class GyroFlushOnEncSilence(unittest.TestCase):
    """#364: the integer-ns silence decision also flushes pending gyro, so
    the first silent /odom (and its TF) already carries the final yaw."""

    def test_timeout_boundary_tf_and_resumption(self):
        node = make_node(yaw_source='gyro', **ENCODER)

        def at(ns, line=None):
            CLOCK_NS[0] = ns
            if line is not None:
                node.parse_line(line)
                return None
            node.odom_timer_callback()
            return node.pubs['odom'].msgs[-1]

        def yaw(msg):
            o = msg.pose.pose.orientation
            return 2.0 * math.atan2(o.z, o.w)

        at(1_000_000_000, 'IMU 0.00 0.00 0.00 0.00 0.00 0.00')
        at(1_100_000_000, 'ENC 20.00 20.00')  # last ENC line
        at(1_100_000_000, 'IMU 0.00 0.00 0.00 0.00 0.00 27.998')  # 2.7998 deg
        at(1_200_000_000, 'IMU 0.00 0.00 0.00 0.00 0.00 9.210')   # 0.9210 deg tail
        running = at(1_399_999_999)  # 1 ns before the timeout: not flushed
        self.assertEqual((running.header.stamp, yaw(running)), (1_100_000_000, 0.0))
        self.assertGreater(running.twist.twist.linear.x, 0.0)
        silent = at(1_400_000_000)   # exactly the timeout: flushed, now, zero twist
        self.assertEqual(silent.header.stamp, 1_400_000_000)
        self.assertAlmostEqual(yaw(silent), math.radians(3.7208), places=12)
        self.assertEqual((silent.twist.twist.linear.x, silent.twist.twist.angular.z), (0.0, 0.0))
        tf = node.tf_sent[-1]
        self.assertEqual(tf.header.stamp, silent.header.stamp)
        o, r = silent.pose.pose.orientation, tf.transform.rotation
        self.assertEqual((r.z, r.w), (o.z, o.w))
        at(1_500_000_000, 'ENC 20.00 20.00')  # resumption: nothing counted twice
        resumed = at(1_500_000_000)
        self.assertEqual(resumed.header.stamp, 1_500_000_000)
        self.assertAlmostEqual(yaw(resumed), math.radians(3.7208), places=12)


class ImuYawFlushOnEncSilence(unittest.TestCase):
    """#366: the integer-ns silence decision also applies the last raw IMU yaw,
    so the first silent /odom (and its TF) already carries the stopping tail."""

    def test_timeout_boundary_tf_and_resumption(self):
        node = make_node(yaw_source='imu', **ENCODER)

        def at(ns, line=None):
            CLOCK_NS[0] = ns
            if line is not None:
                node.parse_line(line)
                return None
            node.odom_timer_callback()
            return node.pubs['odom'].msgs[-1]

        def yaw(msg):
            o = msg.pose.pose.orientation
            return 2.0 * math.atan2(o.z, o.w)

        at(1_000_000_000, 'IMU 0.00 0.00 0.00 0.00 0.00 0.00')
        at(1_100_000_000, 'ENC 20.00 20.00')  # last ENC line
        at(1_100_000_000, 'IMU 2.7998 0.00 0.00 0.00 0.00 27.998')
        at(1_200_000_000, 'IMU 3.7208 0.00 0.00 0.00 0.00 0.00')  # stopping tail, stopped
        running = at(1_399_999_999)  # 1 ns before the timeout: not flushed
        self.assertEqual((running.header.stamp, yaw(running)), (1_100_000_000, 0.0))
        self.assertGreater(running.twist.twist.linear.x, 0.0)
        silent = at(1_400_000_000)   # exactly the timeout: flushed, now, zero twist
        self.assertEqual(silent.header.stamp, 1_400_000_000)
        self.assertAlmostEqual(yaw(silent), math.radians(3.7208), places=12)
        self.assertEqual((silent.twist.twist.linear.x, silent.twist.twist.angular.z), (0.0, 0.0))
        tf = node.tf_sent[-1]
        self.assertEqual(tf.header.stamp, silent.header.stamp)
        p, o = silent.pose.pose.position, silent.pose.pose.orientation
        t, r = tf.transform.translation, tf.transform.rotation
        self.assertEqual((t.x, t.y, t.z, r.x, r.y, r.z, r.w),
                         (p.x, p.y, 0.0, 0.0, 0.0, o.z, o.w))
        at(1_500_000_000, 'ENC 20.00 20.00')  # resumption, IMU fresh: no jump back or twice
        resumed = at(1_500_000_000)
        self.assertEqual(resumed.header.stamp, 1_500_000_000)
        self.assertAlmostEqual(yaw(resumed), math.radians(3.7208), places=12)


if __name__ == '__main__':
    unittest.main()
