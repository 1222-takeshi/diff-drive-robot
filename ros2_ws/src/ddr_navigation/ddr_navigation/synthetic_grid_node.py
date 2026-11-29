"""Synthetic occupancy grid node for the simulator (Sim Cam).

Composes the occupancy grid described in grid_core.py from live
simulator topics:

- RTAB-Map's assembled point cloud (/rtabmap/cloud_map, map frame)
  is projected through a height band as the cloud layer.
- The ultrasonic range topics are placed with the corrected robot
  pose (TF map -> base_link, i.e. RTAB-Map's optimized pose, never
  the raw drifting odometry) plus per-sensor mounting offsets.
  The pose is looked up at each reading's header stamp, so a
  reading is placed with the pose at its measurement time; using
  the newest pose instead lets transport timing decide the
  effective pose age, which smears endpoints along walls while
  the robot rotates (Issue #157). The stamped lookup waits up
  to tf_lookup_timeout_sec for the buffer to cover the stamp:
  the correction that completes the chain is published only
  after the mapping stack's processing, and a lookup without a
  wait lost that race structurally and fell back for every
  reading (Issue #201). When the stamp is still not covered
  after the wait, the newest pose is the fallback.
- The robot's map-frame trajectory is carved as free space.

The composed grid is published as nav_msgs/OccupancyGrid on
/synthetic_grid and periodically saved as map_server files
(PGM + YAML) so a mapping run's result can be reloaded and measured
afterwards (wall reproduction is measured by a later step).

The ultrasonic sensor frames are not part of the TF tree (the
simulator publishes the ranges with frame ids that robot_state_
publisher does not define), so the mounting offsets are parameters
here. Their defaults mirror the simulator's sonar placement
(front 0.10 m, up 0.10 m, tilted 7 degrees upward; the side
sonars offset 0.05 m laterally and angled 45 degrees outward).
The upward tilt is part of the mounting design against floor
reflections (see docs/sim-cam-sonar-mounting.md); a measured
range is the slant distance along the tilted beam, so it is
projected onto the ground plane before composition.
"""

import math
import sys
from pathlib import Path

from .grid_core import GridSpec, SyntheticGrid

# Default sonar mounting offsets, parallel to the default topic
# list: (topic, offset_x, offset_y, offset_yaw) in base_link.
DEFAULT_SONAR_TOPICS = ["/sonar/front", "/sonar/front_left",
                        "/sonar/front_right"]
DEFAULT_SONAR_OFFSET_X = [0.10, 0.10, 0.10]
DEFAULT_SONAR_OFFSET_Y = [0.0, 0.05, -0.05]
DEFAULT_SONAR_OFFSET_YAW = [0.0, 0.7853981633974483, -0.7853981633974483]
# Upward tilt of each beam [rad], parallel to the topic list.
# The simulator's designed placement tilts all three sonars
# 7 degrees upward; the node's own defaults stay level so the
# parameter only takes effect where a placement defines it.
DEFAULT_SONAR_OFFSET_TILT = [0.0, 0.0, 0.0]
SONAR_CSV_HEADER = "topic,stamp_sec,range_m,tf_fallback"


class SonarPlacementRecord:
    """Collect placed readings and their TF fallback counts."""

    def __init__(self):
        self.entries = []
        self.total_count = 0
        self.fallback_count = 0
        self._counts = {}

    def record(self, topic, stamp_sec, range_m, used_fallback):
        """Store one reading and return its CSV row."""
        if range_m is not None and math.isnan(range_m):
            range_m = None
        self.entries.append((topic, stamp_sec, range_m, used_fallback))
        fallback = int(used_fallback)
        self.total_count += 1
        self.fallback_count += fallback
        total, topic_fallback = self._counts.get(topic, (0, 0))
        self._counts[topic] = (total + 1, topic_fallback + fallback)
        range_text = "" if range_m is None else str(range_m)
        return f"{topic},{stamp_sec:.6f},{range_text},{fallback}"

    def counts(self):
        return self._counts.copy()


def yaw_from_quaternion(x, y, z, w):
    """Planar yaw from a quaternion (same formula as record_odom)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def pose_from_transform(transform):
    """(x, y, yaw) from a TransformStamped-like object's transform."""
    t = transform.transform.translation
    q = transform.transform.rotation
    return (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))


class StampedPoseLookup:
    """Pose lookup policy behind the node's TF access.

    ``lookup`` is a callable (stamp, timeout_sec) -> transform or
    None; a stamp of None asks for the latest transform. A stamped
    request is first tried with the configured wait so the TF
    buffer can catch up with the correction published after the
    mapping stack's processing; only when that still returns
    nothing does the lookup fall back to the latest transform,
    and the caller records the placement as a fallback. Requests
    without a stamp (trajectory carving has no measurement time)
    never wait and are never counted as fallbacks.
    """

    def __init__(self, lookup, stamped_timeout_sec):
        self._lookup = lookup
        self._stamped_timeout_sec = stamped_timeout_sec

    def pose(self, stamp):
        """Return (pose, used_fallback); pose None if unknown."""
        if stamp is not None:
            transform = self._lookup(stamp, self._stamped_timeout_sec)
            if transform is not None:
                return pose_from_transform(transform), False
            transform = self._lookup(None, 0.0)
            if transform is not None:
                return pose_from_transform(transform), True
            return None, True
        transform = self._lookup(None, 0.0)
        if transform is not None:
            return pose_from_transform(transform), False
        return None, False


def sensor_pose(robot_pose, offset_x, offset_y, offset_yaw):
    """Map-frame sensor pose from a map-frame robot pose + offset."""
    rx, ry, ryaw = robot_pose
    cos_yaw = math.cos(ryaw)
    sin_yaw = math.sin(ryaw)
    sx = rx + offset_x * cos_yaw - offset_y * sin_yaw
    sy = ry + offset_x * sin_yaw + offset_y * cos_yaw
    return (sx, sy, ryaw + offset_yaw)


def project_sonar_range(range_m, max_range_m, tilt_rad):
    """Project a slant range onto the ground plane.

    A range measured along a beam tilted upward by tilt_rad is the
    slant distance to the reflecting surface; the horizontal
    distance used by the 2D composition is range * cos(tilt). The
    max range is scaled by the same factor so the hit / no-return
    comparison in the composition stays consistent. None (no
    reading) passes through as None.
    """
    scale = math.cos(tilt_rad)
    projected_max = max_range_m * scale
    if range_m is None:
        return (None, projected_max)
    return (range_m * scale, projected_max)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        import rclpy
        from nav_msgs.msg import OccupancyGrid
        from rclpy.duration import Duration
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, \
            ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2, Range
        from sensor_msgs_py import point_cloud2
        from tf2_ros import Buffer, TransformException, \
            TransformListener
    except ImportError as exc:
        print(f"error: synthetic_grid_node needs a ROS 2 environment: "
              f"{exc}", file=sys.stderr)
        return 2

    class SyntheticGridNode(Node):
        def __init__(self):
            super().__init__("synthetic_grid")
            self._declare_parameters()
            spec = GridSpec(
                resolution=self.get_parameter("resolution").value,
                width=self.get_parameter("grid_width").value,
                height=self.get_parameter("grid_height").value,
                origin_x=self.get_parameter("origin_x").value,
                origin_y=self.get_parameter("origin_y").value,
            )
            self._grid = SyntheticGrid(
                spec,
                hit_weight=self.get_parameter("sonar_hit_weight").value,
                boundary_tolerance=self.get_parameter(
                    "sonar_boundary_tolerance").value)
            self._z_min = self.get_parameter("cloud_z_min").value
            self._z_max = self.get_parameter("cloud_z_max").value
            self._trajectory_radius = \
                self.get_parameter("trajectory_radius").value
            self._output_dir = self.get_parameter("output_dir").value
            self._map_name = self.get_parameter("map_name").value
            self._sonars = self._sonar_configs()
            self._sonar_record = None
            self._sonar_record_file = None
            if self.get_parameter("sonar_record_enabled").value:
                self._sonar_record = SonarPlacementRecord()
                path = self.get_parameter("sonar_record_path").value
                record_path = (Path(path) if path else
                               Path(self._output_dir) / f"{self._map_name}_sonar.csv")
                record_path.parent.mkdir(parents=True, exist_ok=True)
                self._sonar_record_file = record_path.open("w", encoding="utf-8")
                self._sonar_record_file.write(SONAR_CSV_HEADER + "\n")
                self._sonar_record_file.flush()

            self._tf_buffer = Buffer()
            # spin_thread=True: the stamped lookup below waits
            # inside subscription callbacks, and on the node's own
            # single-threaded executor that wait could never
            # observe new TF data (the waiting callback would
            # starve the /tf subscription), so the listener spins
            # the node on a dedicated thread.
            self._tf_listener = TransformListener(
                self._tf_buffer, self, spin_thread=True)
            self._pose_lookup = StampedPoseLookup(
                self._lookup_transform,
                self.get_parameter("tf_lookup_timeout_sec").value)

            sensor_qos = QoSProfile(depth=10,
                                    reliability=ReliabilityPolicy
                                    .BEST_EFFORT)
            self.create_subscription(
                PointCloud2,
                self.get_parameter("cloud_topic").value,
                self._on_cloud, sensor_qos)
            for topic, cfg in self._sonars:
                self.create_subscription(
                    Range, topic, self._sonar_callback(cfg, topic), sensor_qos)

            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._publisher = self.create_publisher(
                OccupancyGrid,
                self.get_parameter("grid_topic").value, latched_qos)

            self.create_timer(
                self.get_parameter("trajectory_period_sec").value,
                self._on_trajectory_timer)
            self.create_timer(
                self.get_parameter("publish_period_sec").value,
                self._on_publish_timer)
            self.create_timer(
                self.get_parameter("save_period_sec").value,
                self._on_save_timer)
            self._cloud_warned = False

        def _declare_parameters(self):
            self.declare_parameter("cloud_topic", "/rtabmap/cloud_map")
            self.declare_parameter("grid_topic", "/synthetic_grid")
            self.declare_parameter("resolution", 0.05)
            self.declare_parameter("grid_width", 100)
            self.declare_parameter("grid_height", 100)
            self.declare_parameter("origin_x", -2.5)
            self.declare_parameter("origin_y", -2.5)
            self.declare_parameter("cloud_z_min", 0.03)
            self.declare_parameter("cloud_z_max", 1.0)
            self.declare_parameter("trajectory_radius", 0.12)
            self.declare_parameter("trajectory_period_sec", 0.2)
            self.declare_parameter("publish_period_sec", 1.0)
            self.declare_parameter("save_period_sec", 5.0)
            self.declare_parameter("output_dir", "/tmp/synthetic_grid")
            self.declare_parameter("map_name", "synthetic_grid")
            # Wait budget [s] for the stamped TF lookup that
            # places sonar readings (see StampedPoseLookup). 0
            # disables the wait, which is the behaviour before
            # Issue #201: a stamped lookup the buffer does not
            # cover yet falls back to the newest pose at once.
            # Placements whose mapping stack publishes its
            # correction after a processing cycle set a budget
            # covering that publication lag in their parameters.
            self.declare_parameter("tf_lookup_timeout_sec", 0.0)
            self.declare_parameter("sonar_record_enabled", False)
            self.declare_parameter("sonar_record_path", "")
            self.declare_parameter("sonar_topics", DEFAULT_SONAR_TOPICS)
            self.declare_parameter("sonar_offset_x",
                                   DEFAULT_SONAR_OFFSET_X)
            self.declare_parameter("sonar_offset_y",
                                   DEFAULT_SONAR_OFFSET_Y)
            self.declare_parameter("sonar_offset_yaw",
                                   DEFAULT_SONAR_OFFSET_YAW)
            self.declare_parameter("sonar_offset_tilt",
                                   DEFAULT_SONAR_OFFSET_TILT)
            # Occupied-vote weight in the composition (see
            # grid_core.SyntheticGrid). The default keeps plain
            # majority voting; placements that want the standard
            # hit-over-miss asymmetry set it in their parameters.
            self.declare_parameter("sonar_hit_weight", 1.0)
            # Boundary-aware voting tolerance in the composition
            # (see grid_core.SyntheticGrid): a hit endpoint this
            # close to its cell's far edge along the beam also
            # votes for the cell beyond the edge. The default 0
            # disables it; placements set it in their parameters.
            self.declare_parameter("sonar_boundary_tolerance", 0.0)

        def _sonar_configs(self):
            topics = list(self.get_parameter("sonar_topics").value)
            xs = list(self.get_parameter("sonar_offset_x").value)
            ys = list(self.get_parameter("sonar_offset_y").value)
            yaws = list(self.get_parameter("sonar_offset_yaw").value)
            tilts = list(self.get_parameter("sonar_offset_tilt").value)
            if not (len(topics) == len(xs) == len(ys) == len(yaws)
                    == len(tilts)):
                raise ValueError(
                    "sonar_topics and sonar_offset_* must have the "
                    "same length")
            return [(topic, (xs[i], ys[i], yaws[i], tilts[i]))
                    for i, topic in enumerate(topics)]

        # -- inputs ---------------------------------------------------

        def _sonar_callback(self, cfg, topic):
            return lambda msg: self._on_sonar(msg, cfg, topic)

        def _robot_pose(self, stamp=None):
            """Map -> base_link pose as (x, y, yaw), or None."""
            return self._robot_pose_checked(stamp)[0]

        def _lookup_transform(self, stamp, timeout_sec):
            """TF map -> base_link at stamp, or None if unavailable.

            A stamp of None asks for the latest transform.
            timeout_sec is tf2's wait for the buffer to cover the
            stamp (wall-clock seconds, polled by tf2_ros); 0 does
            not wait.
            """
            when = rclpy.time.Time() if stamp is None else stamp
            try:
                return self._tf_buffer.lookup_transform(
                    "map", "base_link", when,
                    timeout=Duration(seconds=timeout_sec))
            except TransformException:
                return None

        def _robot_pose_checked(self, stamp):
            """Return the robot pose and whether stamped lookup fell back.

            With a stamp (a reading's header time), the transform
            is interpolated at that time so the reading is placed
            with the pose at its measurement time; the lookup
            waits up to tf_lookup_timeout_sec for the buffer to
            cover the stamp (StampedPoseLookup). When the stamp
            is still not covered, the latest transform is the
            fallback. Without a stamp, the latest transform is
            used (trajectory carving has no measurement time).
            """
            return self._pose_lookup.pose(stamp)

        def _on_cloud(self, msg):
            if msg.header.frame_id != "map" and not self._cloud_warned:
                self.get_logger().warning(
                    f"cloud frame is '{msg.header.frame_id}', "
                    "expected 'map'; points are used as map-frame "
                    "coordinates")
                self._cloud_warned = True
            points = point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True)
            count = self._grid.set_cloud_points(
                ((float(p[0]), float(p[1]), float(p[2]))
                 for p in points),
                self._z_min, self._z_max)
            self.get_logger().info(
                f"cloud layer updated: {count} occupied cells",
                throttle_duration_sec=10.0)

        def _on_sonar(self, msg, cfg, topic):
            header_stamp = msg.header.stamp
            stamp = rclpy.time.Time.from_msg(header_stamp)
            pose, used_fallback = self._robot_pose_checked(stamp)
            if pose is None:
                return
            offset_x, offset_y, offset_yaw, tilt = cfg
            sx, sy, syaw = sensor_pose(
                pose, offset_x, offset_y, offset_yaw)
            raw_range_m = msg.range
            if raw_range_m is not None and math.isnan(raw_range_m):
                raw_range_m = None
            range_m, max_range_m = project_sonar_range(
                raw_range_m, msg.max_range, tilt)
            self._grid.add_sonar_reading(
                sx, sy, syaw, range_m, max_range_m)
            if self._sonar_record is not None:
                stamp_sec = header_stamp.sec + header_stamp.nanosec * 1e-9
                row = self._sonar_record.record(
                    topic, stamp_sec, raw_range_m, used_fallback)
                self._sonar_record_file.write(row + "\n")
                self._sonar_record_file.flush()

        def _on_trajectory_timer(self):
            pose = self._robot_pose()
            if pose is not None:
                self._grid.carve_trajectory(
                    pose[0], pose[1], self._trajectory_radius)

        # -- outputs ----------------------------------------------------

        def _on_publish_timer(self):
            spec = self._grid.spec
            msg = OccupancyGrid()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.info.resolution = spec.resolution
            msg.info.width = spec.width
            msg.info.height = spec.height
            msg.info.origin.position.x = spec.origin_x
            msg.info.origin.position.y = spec.origin_y
            msg.info.origin.orientation.w = 1.0
            msg.data = self._grid.occupancy_data()
            self._publisher.publish(msg)
            occupied, free, unknown = self._grid.counts()
            self.get_logger().info(
                f"grid: occupied={occupied} free={free} "
                f"unknown={unknown}",
                throttle_duration_sec=10.0)
            if self._sonar_record is not None:
                self.get_logger().info(
                    f"sonar placement: readings={self._sonar_record.total_count} "
                    f"tf_fallback={self._sonar_record.fallback_count}",
                    throttle_duration_sec=10.0)

        def _on_save_timer(self):
            self.save_map()

        def destroy_node(self):
            if self._sonar_record_file is not None:
                self._sonar_record_file.close()
            return super().destroy_node()

        def save_map(self):
            path = self._grid.write_map_files(self._output_dir,
                                              self._map_name)
            self.get_logger().info(
                f"saved synthetic grid to {path}",
                throttle_duration_sec=10.0)

    rclpy.init(args=argv)
    node = SyntheticGridNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_map()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
