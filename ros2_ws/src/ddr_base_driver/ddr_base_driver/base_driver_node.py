import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

import select
import socket
import serial
import math
import os

from ddr_base_driver.config import tcp_parameters_from_environment
from ddr_base_driver.odometry import (
    IMU_YAW_EXTRAPOLATE_SEC, YAW_SOURCES, CommandOdometry, EncoderOdometry, EncoderParams, ImuState,
    covariance, parse_enc, resolve_yaw_source)

MAX_READ_BUFFER = 4096


def startup_parameter_errors(encoder_period_sec, encoder_timeout_sec, odom_rate_hz,
                             command_rate_hz, timeout_sec, odom_source, yaw_source,
                             pose_covariance_diagonal, twist_covariance_diagonal):
    """Return messages for parameter values the node cannot run with (empty if all valid)."""
    errors = []
    for name, value in (
        ('encoder_period_sec', encoder_period_sec),
        ('encoder_timeout_sec', encoder_timeout_sec),
        ('odom_rate_hz', odom_rate_hz),
        ('command_rate_hz', command_rate_hz),
        ('timeout_sec', timeout_sec),
    ):
        if not math.isfinite(value) or value <= 0:
            errors.append(f'{name} must be > 0 and finite, got {value}')
    if 0 < encoder_timeout_sec <= encoder_period_sec < math.inf:
        errors.append(f'encoder_timeout_sec must be > encoder_period_sec ({encoder_period_sec}), '
                      f'got {encoder_timeout_sec}')
    if odom_source not in ('command', 'encoder'):
        errors.append(f"odom_source must be 'command' or 'encoder', got {odom_source!r}")
    if yaw_source and yaw_source not in YAW_SOURCES:
        errors.append(f'yaw_source must be one of {YAW_SOURCES} or empty, got {yaw_source!r}')
    for name, diagonal in (
        ('pose_covariance_diagonal', pose_covariance_diagonal),
        ('twist_covariance_diagonal', twist_covariance_diagonal),
    ):
        if len(diagonal) != 6:
            errors.append(f'{name} needs 6 values, got {len(diagonal)}')
    return errors


class BaseDriverNode(Node):
    def __init__(self):
        super().__init__('base_driver_node')

        self.declare_parameter('serial_port', os.environ.get('PICO_SERIAL_PORT', '/dev/ttyACM0'))
        self.declare_parameter('baud_rate', 115200)
        tcp_host_default, tcp_port_default = tcp_parameters_from_environment()
        self.declare_parameter('tcp_host', tcp_host_default)
        self.declare_parameter('tcp_port', tcp_port_default)
        # wheel_separation default: the real-robot value, kept until calibration
        # (#69-#72) decides it. Simulation overrides it with params_sim.yaml (0.12873) (#87).
        self.declare_parameter('wheel_separation', 0.14)
        self.declare_parameter('max_vel_value', 255)
        self.declare_parameter('max_linear_speed', 0.3)
        self.declare_parameter('command_rate_hz', 5.0)
        self.declare_parameter('timeout_sec', 0.3)
        self.declare_parameter('use_imu_yaw', True)
        # Odometry (defaults keep the previous behaviour: odom_source=command)
        self.declare_parameter('odom_source', 'command')
        self.declare_parameter('yaw_source', '')
        self.declare_parameter('wheel_radius', 0.0335915)
        self.declare_parameter('wheel_radius_left', 0.0)
        self.declare_parameter('wheel_radius_right', 0.0)
        self.declare_parameter('encoder_slits', 20)
        self.declare_parameter('encoder_gear_ratio', 1.0)
        self.declare_parameter('encoder_edges_per_slit', 1)
        self.declare_parameter('firmware_encoder_slits', 24)
        self.declare_parameter('encoder_pulses_per_rev', 0.0)
        self.declare_parameter('encoder_signed', False)
        self.declare_parameter('encoder_timeout_sec', 0.3)
        self.declare_parameter('encoder_period_sec', 0.1)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_rate_hz', 5.0)
        self.declare_parameter('imu_yaw_zero_on_start', False)
        self.declare_parameter('imu_yaw_extrapolate_sec', IMU_YAW_EXTRAPOLATE_SEC)
        # Sim only (params_sim.yaml): restart odometry from the origin when the
        # simulator reports a reset on /sim/reset_done (see sim_reset.md in
        # robots-unity-sim). Never published outside the simulator.
        self.declare_parameter('reset_odom_on_sim_reset', False)
        self.declare_parameter('pose_covariance_diagonal', [0.0] * 6)
        self.declare_parameter('twist_covariance_diagonal', [0.0] * 6)

        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        self.tcp_host = self.get_parameter('tcp_host').value
        self.tcp_port = self.get_parameter('tcp_port').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.max_vel_value = self.get_parameter('max_vel_value').value
        self.max_linear_speed = self.get_parameter('max_linear_speed').value
        self.command_rate = self.get_parameter('command_rate_hz').value
        self.timeout_sec = self.get_parameter('timeout_sec').value
        self.use_imu_yaw = self.get_parameter('use_imu_yaw').value
        self.startup_errors = startup_parameter_errors(
            self.get_parameter('encoder_period_sec').value,
            self.get_parameter('encoder_timeout_sec').value,
            self.get_parameter('odom_rate_hz').value,
            self.command_rate, self.timeout_sec,
            self.get_parameter('odom_source').value,
            self.get_parameter('yaw_source').value,
            self.get_parameter('pose_covariance_diagonal').value,
            self.get_parameter('twist_covariance_diagonal').value)
        if self.startup_errors:
            for error in self.startup_errors:
                self.get_logger().fatal(f'Invalid parameter: {error}. Not starting.')
            return
        self.setup_odometry()

        self.use_tcp = bool(self.tcp_host and self.tcp_port > 0)
        self.conn = None
        self.ser = None
        self.left_vel = 0
        self.right_vel = 0
        self.last_cmd_time = self.get_clock().now()
        self.needs_stop_on_reconnect = False

        self.read_buffer = b''

        odom_qos = QoSProfile(depth=10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', odom_qos)
        self.imu_pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.timer = self.create_timer(1.0 / self.command_rate, self.timer_callback)
        # Serial/TCP reads must not stop when use_sim_time is true and /clock is late (#85):
        # only this timer uses the steady clock; the others and all stamps stay on the node clock.
        self.read_timer = self.create_timer(
            0.02, self.read_callback, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.odom_timer = self.create_timer(1.0 / self.odom_rate_hz, self.odom_timer_callback)
        self.diagnostics_timer = self.create_timer(1.0, self.diagnostics_callback)
        self.last_time = self.get_clock().now()
        self.odom_stamp = self.last_time
        self.last_enc_time = None  # node-clock time of the last ENC line
        self.last_tf_ns = None  # stamp of the last TF sent
        self.last_pub_stamp = None  # stamp of the last /odom published (kept monotonic, #97)
        self.last_sim_reset_stamp_ns = None  # stamp of the last /sim/reset_done applied
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        if self.get_parameter('reset_odom_on_sim_reset').value:
            # QoS of the reset procedure: reliable / volatile / keep_last, depth 10
            self.sim_reset_sub = self.create_subscription(
                Header, '/sim/reset_done', self.sim_reset_done_callback, QoSProfile(depth=10))

        self.connect()

    def setup_odometry(self):
        param = lambda name: self.get_parameter(name).value  # noqa: E731
        self.odom_source = param('odom_source')
        yaw_source, warning = resolve_yaw_source(param('yaw_source'), self.use_imu_yaw)
        if warning:
            self.get_logger().warn(warning)
        self.odom_frame = param('odom_frame')
        self.base_frame = param('base_frame')
        self.imu_frame = param('imu_frame')
        self.publish_tf = param('publish_tf')
        self.odom_rate_hz = param('odom_rate_hz')
        self.pose_covariance = covariance(param('pose_covariance_diagonal'))
        self.twist_covariance = covariance(param('twist_covariance_diagonal'))
        imu = ImuState(zero_on_start=param('imu_yaw_zero_on_start'),
                       extrapolate_sec=param('imu_yaw_extrapolate_sec'))
        if self.odom_source == 'command':
            self.odom = CommandOdometry(
                self.wheel_separation, self.max_vel_value, self.max_linear_speed, yaw_source, imu)
        else:
            names = ('wheel_radius', 'wheel_radius_left', 'wheel_radius_right', 'encoder_slits',
                     'encoder_gear_ratio', 'encoder_edges_per_slit', 'firmware_encoder_slits',
                     'encoder_pulses_per_rev', 'encoder_signed', 'encoder_timeout_sec',
                     'encoder_period_sec')
            params = EncoderParams(wheel_separation=self.wheel_separation,
                                   **{n: param(n) for n in names})
            self.odom = EncoderOdometry(params, yaw_source, imu)
        self.get_logger().info(
            f'odom_source={self.odom_source} yaw_source={yaw_source} '
            f'odom_rate_hz={self.odom_rate_hz} frames={self.odom_frame}->{self.base_frame} '
            f'publish_tf={self.publish_tf}')

    def connect(self):
        if self.use_tcp:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(0.1)
                sock.connect((self.tcp_host, self.tcp_port))
                self.conn = sock
                self.read_buffer = b''
                self.get_logger().info(f'TCP connected: {self.tcp_host}:{self.tcp_port}')
            except OSError as e:
                self.get_logger().error(f'TCP connect failed: {e}')
                if sock is not None:
                    sock.close()
                self.conn = None
        else:
            try:
                self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=0.1)
                self.read_buffer = b''
                self.get_logger().info(f'Serial connected: {self.serial_port}')
            except serial.SerialException as e:
                self.get_logger().error(f'Serial open failed: {e}')
                self.ser = None

        if self.needs_stop_on_reconnect and (self.conn or self.ser):
            try:
                self._raw_send(b'VEL 0 0\n')
                self.get_logger().info('Sent stop command after reconnect')
            except (OSError, serial.SerialException):
                self.get_logger().warn('Failed to send stop after reconnect')
            self.needs_stop_on_reconnect = False

    def _raw_send(self, data: bytes):
        if self.use_tcp and self.conn:
            self.conn.sendall(data)
        elif not self.use_tcp and self.ser:
            self.ser.write(data)

    def _raw_recv(self) -> bytes:
        """Return only the bytes that have already arrived (never waits: one executor thread)."""
        if self.use_tcp and self.conn:
            chunks = []
            size = 0
            try:
                while size < MAX_READ_BUFFER and select.select([self.conn], [], [], 0.0)[0]:
                    data = self.conn.recv(MAX_READ_BUFFER - size)
                    if data == b'':
                        if chunks:
                            break  # keep the bytes before the close; next call sees it
                        raise OSError('connection closed')
                    chunks.append(data)
                    size += len(data)
                return b''.join(chunks)
            except socket.timeout:
                return b''.join(chunks)
            except (OSError, ValueError):
                self.get_logger().warn('TCP recv failed, reconnecting...')
                self.conn.close()
                self.conn = None
                self.needs_stop_on_reconnect = True
                return b''
        elif not self.use_tcp and self.ser:
            try:
                waiting = self.ser.in_waiting
                return self.ser.read(min(waiting, MAX_READ_BUFFER)) if waiting > 0 else b''
            except (serial.SerialException, OSError):
                self.get_logger().warn('Serial read failed, reconnecting...')
                self.ser.close()
                self.ser = None
                self.needs_stop_on_reconnect = True
                return b''
        return b''

    def send_command(self, data: bytes):
        if self.use_tcp:
            if self.conn is None:
                self.connect()
                return
            try:
                self._raw_send(data)
            except OSError:
                self.get_logger().warn('TCP send failed, reconnecting...')
                self.conn.close()
                self.conn = None
                self.needs_stop_on_reconnect = True
        else:
            if self.ser is None:
                self.connect()
                return
            try:
                self._raw_send(data)
            except serial.SerialException:
                self.get_logger().warn('Serial write failed, reconnecting...')
                self.ser.close()
                self.ser = None
                self.needs_stop_on_reconnect = True

    def read_callback(self):
        data = self._raw_recv()
        if not data:
            return
        self.read_buffer += data
        while b'\n' in self.read_buffer:
            line, self.read_buffer = self.read_buffer.split(b'\n', 1)
            self.parse_line(line.decode(errors='ignore').strip())
        if len(self.read_buffer) > MAX_READ_BUFFER:
            self.read_buffer = self.read_buffer[-MAX_READ_BUFFER:]

    def parse_line(self, line: str):
        if line.startswith('ENC '):
            enc = parse_enc(line, self.odom.p.encoder_signed) if self.odom_source == 'encoder' else None
            if enc is not None:
                now = self.get_clock().now()
                self.odom.update_enc(enc[0], enc[1], now.nanoseconds / 1e9)
                self.last_enc_time = now
                self.odom_stamp = now  # the pose and its node-clock time are kept together
            return
        if not line.startswith('IMU '):
            return
        parts = line.split()
        if len(parts) != 7:
            return
        try:
            yaw = float(parts[1])
            gyro_z = float(parts[6])
        except ValueError:
            return

        yaw_rad = math.radians(yaw)
        self.odom.update_imu(yaw, gyro_z, self.get_clock().now().nanoseconds / 1e9)
        self.publish_imu(yaw_rad, gyro_z)

    def sim_reset_done_callback(self, msg: Header):
        """The simulator is back at its initial state: restart odometry from the origin.

        A replayed response (the caller re-sent a finished seq) carries the
        same stamp as the original one, so only a newer stamp applies;
        otherwise a late replay would erase a pose that has moved since the
        reset. Published stamps are untouched: the #97 monotonic guard and
        the one-TF-per-stamp rule keep /odom and TF consistent across the jump.
        """
        stamp = msg.stamp  # the message is a std_msgs/Header itself
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (self.last_sim_reset_stamp_ns is not None
                and stamp_ns <= self.last_sim_reset_stamp_ns):
            return
        self.last_sim_reset_stamp_ns = stamp_ns
        self.odom.reset()
        self.last_enc_time = None  # silent until the first post-reset ENC line
        self.get_logger().info(
            f'Odometry reset on /sim/reset_done (seq={msg.frame_id})')

    def publish_imu(self, yaw_rad: float, gyro_z: float):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation.z = math.sin(yaw_rad / 2.0)
        msg.orientation.w = math.cos(yaw_rad / 2.0)
        msg.angular_velocity.z = math.radians(gyro_z)
        self.imu_pub.publish(msg)

    def cmd_vel_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z

        v_left = linear - angular * self.wheel_separation / 2.0
        v_right = linear + angular * self.wheel_separation / 2.0

        max_v = max(abs(v_left), abs(v_right), 0.001)
        scale = min(1.0, self.max_linear_speed / max_v)

        self.left_vel = int((v_left * scale / self.max_linear_speed) * self.max_vel_value)
        self.right_vel = int((v_right * scale / self.max_linear_speed) * self.max_vel_value)

        self.left_vel = max(-self.max_vel_value, min(self.max_vel_value, self.left_vel))
        self.right_vel = max(-self.max_vel_value, min(self.max_vel_value, self.right_vel))

        self.last_cmd_time = self.get_clock().now()

    def timer_callback(self):
        now = self.get_clock().now()

        if (now - self.last_cmd_time).nanoseconds / 1e9 > self.timeout_sec:
            self.left_vel = 0
            self.right_vel = 0

        self.send_command(f'VEL {self.left_vel} {self.right_vel}\n'.encode())
        self.odom.set_command(self.left_vel, self.right_vel)
        if self.odom_source == 'command':
            # Integrate here with the command just sent, so /odom does not depend on timer order
            dt = (now - self.last_time).nanoseconds / 1e9
            self.last_time = now
            if dt > 0:
                self.odom.update(dt, now.nanoseconds / 1e9)
                self.odom_stamp = now

    def odom_timer_callback(self):
        if self.odom_source == 'command':
            # Publish only: the pose integrated last, stamped with the node-clock time of that step
            stamp = self.odom_stamp
            v_linear, v_angular = self.odom.v, self.odom.w
        else:
            # FR-B-12 / AC-B-15: ENC time while running; now() before the first ENC and once silent
            # The choice itself assumes a forward clock; the stamp is kept monotonic below (#97).
            now = self.get_clock().now()
            timeout_ns = round(self.odom.p.encoder_timeout_sec * 1e9)  # one integer-ns decision
            silent = self.last_enc_time is None or now.nanoseconds - self.last_enc_time.nanoseconds >= timeout_ns
            if silent:
                # #364/#366: ENC may stop while IMU lines continue (gyro yaw
                # would keep the last integrated amount, and imu yaw the
                # stopping tail, unapplied forever). Each flush is a no-op
                # outside its own yaw mode.
                self.odom.flush_pending_gyro(now.nanoseconds / 1e9)
                self.odom.flush_imu_yaw(now.nanoseconds / 1e9)
            stamp = now if silent else self.odom_stamp
            v_linear, v_angular = (0.0, 0.0) if silent else self.odom.velocity(now.nanoseconds / 1e9)

        # #97: with use_sim_time, a /clock restart can move the node clock back. A stamp that
        # goes back (or reaches an older value again later) makes TF consumers raise
        # TF_REPEATED_DATA, so keep the published stamp monotonic: while the clock is behind
        # the last stamp, reuse that stamp (/odom keeps publishing; send_tf skips the repeated
        # stamp). Once the clock passes it again, stamps advance normally.
        if self.last_pub_stamp is not None and stamp.nanoseconds < self.last_pub_stamp.nanoseconds:
            stamp = self.last_pub_stamp
        else:
            self.last_pub_stamp = stamp

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.odom.x
        odom.pose.pose.position.y = self.odom.y
        odom.pose.pose.orientation.z = math.sin(self.odom.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.odom.theta / 2.0)
        odom.pose.covariance = self.pose_covariance
        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular
        odom.twist.covariance = self.twist_covariance
        self.odom_pub.publish(odom)
        self.send_tf(stamp, odom)

    def diagnostics_callback(self):
        """Publish the connection state (transport object exists) on /diagnostics."""
        connected = (self.conn if self.use_tcp else self.ser) is not None
        status = DiagnosticStatus()
        status.level = DiagnosticStatus.OK if connected else DiagnosticStatus.ERROR
        status.name = 'base_driver_node: connection'
        status.hardware_id = 'pico'
        status.message = 'connected' if connected else 'disconnected'
        status.values = [
            KeyValue(key='transport', value='tcp' if self.use_tcp else 'serial'),
            KeyValue(key='connected', value='true' if connected else 'false'),
        ]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.diagnostics_pub.publish(msg)

    def send_tf(self, stamp, odom):
        # AC-B-13: one TF per stamp (a repeated stamp would raise TF_REPEATED_DATA)
        if self.tf_broadcaster is None or stamp.nanoseconds == self.last_tf_ns:
            return
        self.last_tf_ns = stamp.nanoseconds
        tf = TransformStamped()
        tf.header.stamp = odom.header.stamp
        tf.header.frame_id, tf.child_frame_id = self.odom_frame, self.base_frame
        p, o = odom.pose.pose.position, odom.pose.pose.orientation
        t, r = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = p.x, p.y, 0.0
        r.x, r.y, r.z, r.w = 0.0, 0.0, o.z, o.w
        self.tf_broadcaster.sendTransform(tf)

    def destroy_node(self):
        for attempt in range(3):
            try:
                self._raw_send(b'VEL 0 0\n')
                break
            except (OSError, serial.SerialException, AttributeError):
                if attempt == 2:
                    self.get_logger().fatal('Failed to send stop command on shutdown')
        if self.conn:
            self.conn.close()
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BaseDriverNode()
    if node.startup_errors:
        Node.destroy_node(node)
        if rclpy.ok():
            rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
