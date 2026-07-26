import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

import socket
import serial
import math
import os


class BaseDriverNode(Node):
    def __init__(self):
        super().__init__('base_driver_node')

        self.declare_parameter('serial_port', os.environ.get('PICO_SERIAL_PORT', '/dev/ttyACM0'))
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('tcp_host', os.environ.get('PICO_TCP_HOST', ''))
        self.declare_parameter('tcp_port', int(os.environ.get('PICO_TCP_PORT', '0')))
        self.declare_parameter('wheel_separation', 0.14)
        self.declare_parameter('max_vel_value', 255)
        self.declare_parameter('max_linear_speed', 0.3)
        self.declare_parameter('command_rate_hz', 5.0)
        self.declare_parameter('timeout_sec', 0.3)

        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        self.tcp_host = self.get_parameter('tcp_host').value
        self.tcp_port = self.get_parameter('tcp_port').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.max_vel_value = self.get_parameter('max_vel_value').value
        self.max_linear_speed = self.get_parameter('max_linear_speed').value
        self.command_rate = self.get_parameter('command_rate_hz').value
        self.timeout_sec = self.get_parameter('timeout_sec').value

        self.use_tcp = bool(self.tcp_host and self.tcp_port > 0)
        self.conn = None
        self.ser = None
        self.left_vel = 0
        self.right_vel = 0
        self.last_cmd_time = self.get_clock().now()
        self.needs_stop_on_reconnect = False

        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile_sensor_data)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.timer = self.create_timer(1.0 / self.command_rate, self.timer_callback)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()

        self.connect()

    def connect(self):
        if self.use_tcp:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(0.1)
                sock.connect((self.tcp_host, self.tcp_port))
                self.conn = sock
                self.get_logger().info(f'TCP connected: {self.tcp_host}:{self.tcp_port}')
            except OSError as e:
                self.get_logger().error(f'TCP connect failed: {e}')
                if sock is not None:
                    sock.close()
                self.conn = None
        else:
            try:
                self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=0.1)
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

        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        self.publish_odometry(dt)

    def publish_odometry(self, dt):
        if dt <= 0:
            return

        v_left_m = self.left_vel / self.max_vel_value * self.max_linear_speed
        v_right_m = self.right_vel / self.max_vel_value * self.max_linear_speed

        v_linear = (v_left_m + v_right_m) / 2.0
        v_angular = (v_right_m - v_left_m) / self.wheel_separation

        self.theta += v_angular * dt
        self.x += v_linear * math.cos(self.theta) * dt
        self.y += v_linear * math.sin(self.theta) * dt

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular
        self.odom_pub.publish(odom)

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
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
