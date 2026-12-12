"""base_driver_node /sim/reset_done handling (#120), with ROS stubbed.

Same stub approach as test_base_driver_node.py, except that subscriptions
are recorded so the reset callback can be invoked directly.
"""
import importlib.util
import math
import sys
import types
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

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


class TransformBroadcaster:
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
        self.subs = {}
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

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subs[topic] = callback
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
    diag.DiagnosticArray = diag.DiagnosticStatus = diag.KeyValue = Msg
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
        'base_driver_node_sim_reset_under_test', PKG / 'ddr_base_driver' / 'base_driver_node.py')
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


def make_sim_node():
    return make_node(odom_source='encoder', yaw_source='imu', reset_odom_on_sim_reset=True)


def reset_done(seq, stamp_ns):
    """A /sim/reset_done message: a std_msgs/Header itself (no .header member)."""
    return types.SimpleNamespace(
        frame_id=str(seq),
        stamp=types.SimpleNamespace(sec=stamp_ns // 1_000_000_000,
                                    nanosec=stamp_ns % 1_000_000_000))


def drive_ticks(node, t0_ns, count):
    """Feed one IMU + ENC line per 0.1 s tick and publish odometry each tick."""
    node.odom.set_command(100, 100)
    for k in range(count):
        CLOCK_NS[0] = t0_ns + k * 100_000_000
        node.parse_line('IMU 0.00 0.00 0.00 0.00 0.00 0.00')
        node.parse_line('ENC 50.00 50.00')
        node.odom_timer_callback()


def last_pose(node):
    msg = node.pubs['odom'].msgs[-1]
    o = msg.pose.pose.orientation
    return (msg.pose.pose.position.x, msg.pose.pose.position.y, 2.0 * math.atan2(o.z, o.w))


STEP_X = 50.0 * 24 / 20 * 2 * math.pi / 60 * 0.0335915 * 0.1  # one ENC line at 50 rpm


class SimResetTests(unittest.TestCase):
    def test_no_subscription_by_default(self):
        node = make_node(odom_source='encoder', yaw_source='imu')
        self.assertNotIn('/sim/reset_done', node.subs)

    def test_pose_returns_to_origin_and_integrates_from_there(self):
        node = make_sim_node()
        drive_ticks(node, 1_000_000_000, 11)
        x, y, theta = last_pose(node)
        self.assertAlmostEqual(x, 11 * STEP_X, places=9)
        self.assertEqual((y, theta), (0.0, 0.0))

        CLOCK_NS[0] = 2_200_000_000
        node.subs['/sim/reset_done'](reset_done(7, 5_000_000_000))
        node.odom_timer_callback()
        self.assertEqual(last_pose(node), (0.0, 0.0, 0.0))

        drive_ticks(node, 2_300_000_000, 5)
        x, y, theta = last_pose(node)
        self.assertAlmostEqual(x, 5 * STEP_X, places=9)
        self.assertEqual((y, theta), (0.0, 0.0))

    def test_replayed_response_does_not_erase_a_moved_pose(self):
        node = make_sim_node()
        drive_ticks(node, 1_000_000_000, 5)
        CLOCK_NS[0] = 1_600_000_000
        node.subs['/sim/reset_done'](reset_done(7, 5_000_000_000))
        drive_ticks(node, 1_700_000_000, 5)
        self.assertAlmostEqual(last_pose(node)[0], 5 * STEP_X, places=9)

        # Same stamp again (the caller re-sent the finished seq): ignored.
        CLOCK_NS[0] = 2_300_000_000
        node.subs['/sim/reset_done'](reset_done(7, 5_000_000_000))
        node.odom_timer_callback()
        self.assertAlmostEqual(last_pose(node)[0], 5 * STEP_X, places=9)

        # A newer stamp is a new reset: the pose restarts from the origin.
        CLOCK_NS[0] = 2_400_000_000
        node.subs['/sim/reset_done'](reset_done(8, 6_000_000_000))
        node.odom_timer_callback()
        self.assertEqual(last_pose(node), (0.0, 0.0, 0.0))

    def test_stamps_stay_monotonic_and_tf_matches_odom(self):
        node = make_sim_node()
        drive_ticks(node, 1_000_000_000, 5)
        CLOCK_NS[0] = 1_600_000_000
        node.subs['/sim/reset_done'](reset_done(7, 5_000_000_000))
        node.odom_timer_callback()
        drive_ticks(node, 1_700_000_000, 5)
        stamps = [m.header.stamp for m in node.pubs['odom'].msgs]
        self.assertEqual(stamps, sorted(stamps))
        tf_stamps = [t.header.stamp for t in node.tf_sent]
        self.assertEqual(len(tf_stamps), len(set(tf_stamps)))  # one TF per stamp
        self.assertTrue(set(tf_stamps) <= set(stamps))


if __name__ == '__main__':
    unittest.main()
