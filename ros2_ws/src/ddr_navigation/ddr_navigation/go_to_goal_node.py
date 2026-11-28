"""Lightweight go-to-goal node for the simulator (Sim Cam).

Drives the robot to one goal pose at a time without Nav2, using
the control logic in go_to_goal_core.py:

- pose: TF map -> base_link (RTAB-Map's corrected pose on top of
  the fused odometry, never the raw drifting odometry alone);
- map: the synthetic occupancy grid (/synthetic_grid), used only
  to stop when an occupied cell blocks the straight segment to
  the goal;
- obstacle guard: the ultrasonic range topics feed an always-on
  emergency stop, independent of the grid.

A goal arrives as geometry_msgs/PoseStamped on the goal topic
(map frame). The node publishes geometry_msgs/Twist on the
cmd_vel topic and its state (idle / align / drive / final_align /
done / blocked / estop / timeout) as std_msgs/String on the
status topic with transient-local durability, so a verification
harness can send goals one by one and read the outcome.
"""

import math
import sys

from .go_to_goal_core import GoToGoalController, GoToGoalParams, \
    GridView

DEFAULT_SONAR_TOPICS = ["/sonar/front", "/sonar/front_left",
                        "/sonar/front_right"]


def yaw_from_quaternion(x, y, z, w):
    """Planar yaw from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def min_finite_range(ranges):
    """Smallest finite range, or None.

    A range of +inf (no return) or NaN carries no obstacle
    information and must not trigger the emergency stop.
    """
    finite = [r for r in ranges
              if r is not None and math.isfinite(r)]
    return min(finite) if finite else None


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import OccupancyGrid
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, \
            ReliabilityPolicy
        from sensor_msgs.msg import Range
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformException, \
            TransformListener
    except ImportError as exc:
        print(f"error: go_to_goal_node needs a ROS 2 environment: "
              f"{exc}", file=sys.stderr)
        return 2

    class GoToGoalNode(Node):
        def __init__(self):
            super().__init__("go_to_goal")
            self._declare_parameters()
            params = GoToGoalParams(
                max_linear_speed=self.get_parameter(
                    "max_linear_speed").value,
                max_angular_speed=self.get_parameter(
                    "max_angular_speed").value,
                linear_gain=self.get_parameter("linear_gain").value,
                angular_gain=self.get_parameter(
                    "angular_gain").value,
                align_threshold_rad=self.get_parameter(
                    "align_threshold_rad").value,
                goal_xy_tolerance=self.get_parameter(
                    "goal_xy_tolerance").value,
                goal_yaw_tolerance=self.get_parameter(
                    "goal_yaw_tolerance").value,
                blocked_lookahead_m=self.get_parameter(
                    "blocked_lookahead_m").value,
                sonar_stop_distance_m=self.get_parameter(
                    "sonar_stop_distance_m").value,
                sonar_resume_distance_m=self.get_parameter(
                    "sonar_resume_distance_m").value,
                goal_timeout_sec=self.get_parameter(
                    "goal_timeout_sec").value,
            )
            self._controller = GoToGoalController(params)
            self._occupied_threshold = self.get_parameter(
                "occupied_threshold").value

            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer,
                                                  self)

            self._grid_view = None
            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(
                OccupancyGrid,
                self.get_parameter("grid_topic").value,
                self._on_grid, latched_qos)

            self._sonar_ranges = {}
            sensor_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT)
            for topic in self.get_parameter("sonar_topics").value:
                self.create_subscription(
                    Range, topic,
                    lambda msg, topic=topic:
                        self._on_sonar(msg, topic),
                    sensor_qos)

            self.create_subscription(
                PoseStamped,
                self.get_parameter("goal_topic").value,
                self._on_goal, 10)

            self._cmd_vel_publisher = self.create_publisher(
                Twist, self.get_parameter("cmd_vel_topic").value,
                10)
            self._status_publisher = self.create_publisher(
                String, self.get_parameter("status_topic").value,
                latched_qos)
            self._last_status = None

            self.create_timer(
                self.get_parameter("control_period_sec").value,
                self._on_control_timer)

        def _declare_parameters(self):
            self.declare_parameter("grid_topic", "/synthetic_grid")
            self.declare_parameter("goal_topic", "/go_to_goal/goal")
            self.declare_parameter("status_topic",
                                   "/go_to_goal/status")
            self.declare_parameter("cmd_vel_topic", "/cmd_vel")
            self.declare_parameter("sonar_topics",
                                   DEFAULT_SONAR_TOPICS)
            self.declare_parameter("control_period_sec", 0.1)
            self.declare_parameter("occupied_threshold", 50)
            # Controller parameters (go_to_goal_core.GoToGoalParams).
            defaults = GoToGoalParams()
            self.declare_parameter("max_linear_speed",
                                   defaults.max_linear_speed)
            self.declare_parameter("max_angular_speed",
                                   defaults.max_angular_speed)
            self.declare_parameter("linear_gain",
                                   defaults.linear_gain)
            self.declare_parameter("angular_gain",
                                   defaults.angular_gain)
            self.declare_parameter("align_threshold_rad",
                                   defaults.align_threshold_rad)
            self.declare_parameter("goal_xy_tolerance",
                                   defaults.goal_xy_tolerance)
            self.declare_parameter("goal_yaw_tolerance",
                                   defaults.goal_yaw_tolerance)
            self.declare_parameter("blocked_lookahead_m",
                                   defaults.blocked_lookahead_m)
            self.declare_parameter("sonar_stop_distance_m",
                                   defaults.sonar_stop_distance_m)
            self.declare_parameter("sonar_resume_distance_m",
                                   defaults.sonar_resume_distance_m)
            self.declare_parameter("goal_timeout_sec",
                                   defaults.goal_timeout_sec)

        # -- inputs -----------------------------------------------

        def _now_sec(self):
            return self.get_clock().now().nanoseconds / 1e9

        def _robot_pose(self):
            """Latest map -> base_link pose as (x, y, yaw), or None."""
            try:
                transform = self._tf_buffer.lookup_transform(
                    "map", "base_link", rclpy.time.Time())
            except TransformException:
                return None
            t = transform.transform.translation
            q = transform.transform.rotation
            return (t.x, t.y,
                    yaw_from_quaternion(q.x, q.y, q.z, q.w))

        def _on_grid(self, msg):
            info = msg.info
            try:
                self._grid_view = GridView(
                    info.resolution, info.width, info.height,
                    info.origin.position.x, info.origin.position.y,
                    list(msg.data), self._occupied_threshold)
            except ValueError as exc:
                self.get_logger().warning(
                    f"ignoring malformed grid: {exc}")

        def _on_sonar(self, msg, topic):
            self._sonar_ranges[topic] = msg.range

        def _on_goal(self, msg):
            frame = msg.header.frame_id
            if frame not in ("", "map"):
                self.get_logger().warning(
                    f"ignoring goal in frame '{frame}', "
                    "expected 'map'")
                return
            p = msg.pose.position
            q = msg.pose.orientation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            self._controller.set_goal(p.x, p.y, yaw, self._now_sec())
            self._last_status = None
            self.get_logger().info(
                f"goal set: x={p.x:.3f} y={p.y:.3f} yaw={yaw:.3f}")

        # -- control loop ------------------------------------------

        def _on_control_timer(self):
            linear, angular, state = self._controller.update(
                self._robot_pose(), self._grid_view,
                min_finite_range(self._sonar_ranges.values()),
                self._now_sec())
            twist = Twist()
            twist.linear.x = linear
            twist.angular.z = angular
            self._cmd_vel_publisher.publish(twist)
            if state != self._last_status:
                self._last_status = state
                status = String()
                status.data = state
                self._status_publisher.publish(status)
                self.get_logger().info(f"state: {state}")

        def publish_stop(self):
            twist = Twist()
            self._cmd_vel_publisher.publish(twist)

    rclpy.init(args=argv)
    node = GoToGoalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
