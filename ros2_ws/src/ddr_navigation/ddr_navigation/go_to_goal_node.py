"""Lightweight go-to-goal node for the simulator (Sim Cam).

Drives the robot to one goal pose at a time without Nav2, using
the control logic in go_to_goal_core.py:

- pose: TF map -> base_link (RTAB-Map's corrected pose on top of
  the fused odometry, never the raw drifting odometry alone);
- map: the synthetic occupancy grid (/synthetic_grid), used only
  to stop when an occupied cell blocks the straight segment to
  the goal;
- obstacle guard: the ultrasonic range topics feed an always-on
  emergency stop, independent of the grid. Missing or stale sonar
  data also engages the stop.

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


def _planar_pose(transform):
    """(x, y, yaw) of a geometry_msgs Transform."""
    t = transform.translation
    q = transform.rotation
    return (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))


def compose_planar_pose(outer, inner):
    """Compose two planar (x, y, yaw) poses: outer ∘ inner.

    The result is the inner pose expressed through the outer
    transform, with the yaw wrapped to [-pi, pi]. Used to combine
    the map -> odom correction with the odom -> base_link odometry
    from their own newest samples (see _robot_pose).
    """
    ox, oy, oyaw = outer
    ix, iy, iyaw = inner
    c = math.cos(oyaw)
    s = math.sin(oyaw)
    yaw = oyaw + iyaw
    return (ox + c * ix - s * iy,
            oy + s * ix + c * iy,
            math.atan2(math.sin(yaw), math.cos(yaw)))


def min_finite_range(ranges):
    """Smallest finite range, or None.

    A range of +inf (no return) or NaN carries no obstacle
    information and must not trigger the emergency stop.
    """
    finite = [r for r in ranges
              if r is not None and math.isfinite(r)]
    return min(finite) if finite else None


def fresh_sonar_input(samples, now, timeout_sec):
    """Return (minimum finite fresh range, whether all topics are fresh).

    Each topic maps to None or a (range, receipt_time) pair on the
    same clock as now. A sample is fresh when its age is at most
    timeout_sec. A fresh non-finite range counts as data and
    contributes no distance.
    With no topics configured there is no data, so data_ok is False.
    """
    if timeout_sec <= 0:
        raise ValueError("timeout_sec must be positive")

    fresh_ranges = [
        sample[0] for sample in samples.values()
        if sample is not None and now - sample[1] <= timeout_sec
    ]
    data_ok = bool(samples) and len(fresh_ranges) == len(samples)
    return min_finite_range(fresh_ranges), data_ok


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
                final_align_max_angular_speed=self.get_parameter(
                    "final_align_max_angular_speed").value,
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
            self._sonar_timeout_sec = self.get_parameter(
                "sonar_timeout_sec").value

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

            sonar_topics = self.get_parameter("sonar_topics").value
            self._sonar_ranges = dict.fromkeys(sonar_topics)
            sensor_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT)
            for topic in sonar_topics:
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
            self.declare_parameter("sonar_timeout_sec", 1.0)
            # Controller parameters (go_to_goal_core.GoToGoalParams).
            defaults = GoToGoalParams()
            self.declare_parameter("max_linear_speed",
                                   defaults.max_linear_speed)
            self.declare_parameter("max_angular_speed",
                                   defaults.max_angular_speed)
            self.declare_parameter("final_align_max_angular_speed",
                                   defaults.final_align_max_angular_speed)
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
            """Latest map -> base_link pose as (x, y, yaw), or None.

            The two legs are looked up independently, each at its
            own latest stamp, and composed. A single chained lookup
            is evaluated at the latest common time of both legs,
            which the map -> odom leg bounds: that correction is
            only republished at RTAB-Map's processing rate, so the
            composed pose lagged the odometry by up to about a
            second and final_align overshot the goal yaw when it
            had to rotate (issue #214). The correction changes
            slowly (it is the identity in appearance-only mode), so
            composing each leg's newest value keeps the odometry
            leg at full freshness without giving up the correction.
            """
            try:
                correction = self._tf_buffer.lookup_transform(
                    "map", "odom", rclpy.time.Time())
                odometry = self._tf_buffer.lookup_transform(
                    "odom", "base_link", rclpy.time.Time())
            except TransformException:
                return None
            return compose_planar_pose(
                _planar_pose(correction.transform),
                _planar_pose(odometry.transform))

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
            self._sonar_ranges[topic] = (msg.range, self._now_sec())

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
            now = self._now_sec()
            min_range, sonar_ok = fresh_sonar_input(
                self._sonar_ranges, now, self._sonar_timeout_sec)
            linear, angular, state = self._controller.update(
                self._robot_pose(), self._grid_view, min_range, now,
                sonar_data_ok=sonar_ok)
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
