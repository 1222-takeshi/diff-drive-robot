"""ROS-independent core for the lightweight go-to-goal controller.

Design (docs/sim-cam-go-to-goal.md): the Sim Cam mainline navigates
without Nav2. The robot localizes with RTAB-Map on top of fused
odometry, the map is the synthetic occupancy grid, and this
controller is the whole navigation behavior:

- steer straight at the goal on the grid, treating unknown and free
  cells as traversable and occupied cells as blocked;
- if an occupied cell sits on the straight segment to the goal
  within the lookahead distance, stop (BLOCKED) and wait for the
  grid to change instead of planning a detour;
- the ultrasonic ranges act as an always-on emergency stop with
  hysteresis, independent of the grid. Missing or stale sonar data
  also stops forward motion until fresh data returns (Issue #177).
  The stop inhibits forward motion only: rotation in place cannot
  reduce clearance to an obstacle the front-facing sonars see,
  so it stays available
  while the stop is active, and a goal already reached still
  completes. A latched stop therefore cannot deadlock the
  controller at a goal pose inside the resume band (Issue #212).

The state machine is ALIGN (rotate in place to face the goal) ->
DRIVE (drive with proportional heading correction) -> FINAL_ALIGN
(rotate in place to the goal yaw) -> DONE. The controller's own
stop tolerances are deliberately tighter than the registered
arrival criteria (0.15 m / 0.20 rad, docs/roadmap.md) so a DONE
state means the judged pose band is met with margin; the criteria
themselves are not redefined here.

FINAL_ALIGN turns under its own, lower angular speed cap: the
overshoot past the goal yaw is the turning speed times the total
effective latency of the loop (stale pose, control period,
command forwarding), and at the general 1.0 rad/s cap that
product exceeded the judged band in scenario B (Issue #218).
"""

import math

# Occupancy values, same convention as grid_core.
FREE = 0
OCCUPIED = 100
UNKNOWN = -1

STATE_IDLE = "idle"
STATE_ALIGN = "align"
STATE_DRIVE = "drive"
STATE_FINAL_ALIGN = "final_align"
STATE_DONE = "done"
STATE_BLOCKED = "blocked"
STATE_ESTOP = "estop"
STATE_TIMEOUT = "timeout"

# States in which a goal is being pursued (emergency stop and the
# goal timeout apply, and losing the pose freezes the output).
_ACTIVE_STATES = (STATE_ALIGN, STATE_DRIVE, STATE_FINAL_ALIGN,
                  STATE_BLOCKED)


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value, limit):
    """Clamp a value to [-limit, limit]; limit must be positive."""
    return max(-limit, min(limit, value))


class GridView:
    """Read-only view over OccupancyGrid-order cell data.

    Row-major, row 0 first; row 0 is the lowest y (the origin
    side), matching nav_msgs/OccupancyGrid and grid_core. Cells
    outside the grid count as blocked: the grid is the whole known
    world for this controller.
    """

    def __init__(self, resolution, width, height, origin_x, origin_y,
                 data, occupied_threshold=50):
        if resolution <= 0:
            raise ValueError("resolution must be positive")
        if width <= 0 or height <= 0:
            raise ValueError("width and height must be positive")
        if len(data) != width * height:
            raise ValueError("data length does not match grid size")
        if not 0 <= occupied_threshold <= 100:
            raise ValueError("occupied_threshold must be in [0, 100]")
        self.resolution = float(resolution)
        self.width = int(width)
        self.height = int(height)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.data = data
        self.occupied_threshold = occupied_threshold

    def value_at(self, x, y):
        """Cell value at a map-frame point, or None outside."""
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        if 0 <= col < self.width and 0 <= row < self.height:
            return self.data[row * self.width + col]
        return None

    def is_blocked(self, x, y):
        """True for occupied cells and for points outside the grid.

        Unknown (-1) and free (0) cells are traversable: the
        controller drives on the premise that only cells the grid
        positively marks as occupied block the way.
        """
        value = self.value_at(x, y)
        if value is None:
            return True
        return value >= self.occupied_threshold

    def segment_blocked_distance(self, x0, y0, x1, y1):
        """Distance from (x0, y0) to the first blocked sample.

        Samples the segment every half cell. Returns None when no
        sample is blocked. The start point itself is not sampled
        (the robot's own cell may sit on a sonar hit endpoint).
        """
        length = math.hypot(x1 - x0, y1 - y0)
        if length == 0:
            return None
        step = self.resolution / 2.0
        distance = step
        while distance <= length:
            t = distance / length
            if self.is_blocked(x0 + (x1 - x0) * t,
                               y0 + (y1 - y0) * t):
                return distance
            distance += step
        return None


class GoToGoalParams:
    """Controller parameters (mirrored as ROS 2 parameters)."""

    def __init__(self,
                 max_linear_speed=0.20,
                 max_angular_speed=1.0,
                 final_align_max_angular_speed=0.25,
                 linear_gain=1.0,
                 angular_gain=2.0,
                 align_threshold_rad=0.20,
                 goal_xy_tolerance=0.10,
                 goal_yaw_tolerance=0.15,
                 blocked_lookahead_m=1.0,
                 sonar_stop_distance_m=0.20,
                 sonar_resume_distance_m=0.30,
                 goal_timeout_sec=120.0):
        for name, value in (
                ("max_linear_speed", max_linear_speed),
                ("max_angular_speed", max_angular_speed),
                ("final_align_max_angular_speed",
                 final_align_max_angular_speed),
                ("linear_gain", linear_gain),
                ("angular_gain", angular_gain),
                ("align_threshold_rad", align_threshold_rad),
                ("goal_xy_tolerance", goal_xy_tolerance),
                ("goal_yaw_tolerance", goal_yaw_tolerance),
                ("blocked_lookahead_m", blocked_lookahead_m),
                ("sonar_stop_distance_m", sonar_stop_distance_m),
                ("sonar_resume_distance_m", sonar_resume_distance_m),
                ("goal_timeout_sec", goal_timeout_sec)):
            if value <= 0:
                raise ValueError("{} must be positive".format(name))
        if sonar_resume_distance_m < sonar_stop_distance_m:
            raise ValueError(
                "sonar_resume_distance_m must not be below "
                "sonar_stop_distance_m (hysteresis would invert)")
        self.max_linear_speed = float(max_linear_speed)
        self.max_angular_speed = float(max_angular_speed)
        self.final_align_max_angular_speed = float(
            final_align_max_angular_speed)
        self.linear_gain = float(linear_gain)
        self.angular_gain = float(angular_gain)
        self.align_threshold_rad = float(align_threshold_rad)
        self.goal_xy_tolerance = float(goal_xy_tolerance)
        self.goal_yaw_tolerance = float(goal_yaw_tolerance)
        self.blocked_lookahead_m = float(blocked_lookahead_m)
        self.sonar_stop_distance_m = float(sonar_stop_distance_m)
        self.sonar_resume_distance_m = float(sonar_resume_distance_m)
        self.goal_timeout_sec = float(goal_timeout_sec)


class GoToGoalController:
    """Stateful go-to-goal controller (one goal at a time).

    update() takes the current map-frame pose (x, y, yaw) or None,
    a GridView or None, the smallest current ultrasonic range or
    None, and the current time in seconds (any monotonic clock;
    the node passes its ROS clock so the timeout runs on sim
    time). It returns (linear, angular, state).
    """

    def __init__(self, params=None):
        self.params = params if params is not None \
            else GoToGoalParams()
        self._goal = None
        self._goal_start = None
        self._state = STATE_IDLE
        self._estop = False

    @property
    def state(self):
        return self._state

    @property
    def goal(self):
        return self._goal

    def set_goal(self, x, y, yaw, now):
        self._goal = (float(x), float(y), float(yaw))
        self._goal_start = float(now)
        self._state = STATE_ALIGN
        self._estop = False

    def clear_goal(self):
        self._goal = None
        self._goal_start = None
        self._state = STATE_IDLE
        self._estop = False

    def update(self, pose, grid, min_sonar_range, now, *,
               sonar_data_ok=True):
        """Return (linear, angular, state) for the current inputs.

        Pass sonar_data_ok=False to inhibit forward motion while
        sonar data is missing or stale (Issue #177). The distance
        latch is preserved, rotation is allowed, and DONE is exempt.
        With fresh data, a None range represents no finite return.
        """
        params = self.params
        if self._goal is None:
            return (0.0, 0.0, STATE_IDLE)
        if self._state in (STATE_DONE, STATE_TIMEOUT):
            return (0.0, 0.0, self._state)
        if now - self._goal_start > params.goal_timeout_sec:
            self._state = STATE_TIMEOUT
            return (0.0, 0.0, STATE_TIMEOUT)

        # Emergency stop overlay: latches below the stop distance
        # and only releases above the resume distance. Missing or
        # stale data gates motion without changing the distance
        # latch (Issue #177).
        if sonar_data_ok and min_sonar_range is not None:
            if min_sonar_range < params.sonar_stop_distance_m:
                self._estop = True
            elif min_sonar_range > params.sonar_resume_distance_m:
                self._estop = False

        stop = self._estop or not sonar_data_ok
        if pose is None:
            return (0.0, 0.0, STATE_ESTOP if stop else self._state)

        linear, angular, state = self._step(pose, grid)
        if stop and state != STATE_DONE:
            # The stop inhibits forward motion only, and the
            # reported state stays ESTOP while the gate is active
            # (the internal state keeps advancing underneath, so
            # the machine is already aligned when the gate
            # releases). Rotation in place does not move the
            # robot's centre and cannot reduce the clearance to
            # an obstacle the front-facing sonars see, so the
            # state machine's rotation output stays available:
            # turning swings the sonar cones off the obstacle, the
            # measured range recovers past the resume distance,
            # and the latch releases through the hysteresis above.
            # Without this, a goal pose inside the resume band
            # (a registered tour waypoint 0.18 m from a wall)
            # latched the stop with no way out, because a
            # stationary robot's range never changes (Issue
            # #212). DONE is exempt from the gate: it outputs zero
            # velocity either way, so a goal already reached
            # completes instead of timing out.
            return (0.0, angular, STATE_ESTOP)
        return (linear, angular, state)

    def _step(self, pose, grid):
        """One state-machine step, without the emergency-stop
        gate. Mutates the internal state and returns
        (linear, angular, state); update() applies the gate to
        the result.
        """
        params = self.params
        x, y, yaw = pose
        goal_x, goal_y, goal_yaw = self._goal
        distance = math.hypot(goal_x - x, goal_y - y)
        heading_error = wrap_angle(
            math.atan2(goal_y - y, goal_x - x) - yaw)

        if self._state in (STATE_ALIGN, STATE_DRIVE, STATE_BLOCKED) \
                and distance <= params.goal_xy_tolerance:
            self._state = STATE_FINAL_ALIGN

        if self._state == STATE_FINAL_ALIGN:
            yaw_error = wrap_angle(goal_yaw - yaw)
            if abs(yaw_error) <= params.goal_yaw_tolerance:
                self._state = STATE_DONE
                return (0.0, 0.0, STATE_DONE)
            # FINAL_ALIGN turns under its own speed cap, well
            # below max_angular_speed: the stop overshoot is the
            # turning speed times the loop's total effective
            # latency (the pose is sampled, the command path
            # forwards at a lower rate), and at 1.0 rad/s that
            # product overshot the goal yaw by 0.21-0.37 rad in
            # scenario B (Issue #218). The cap keeps the product
            # inside the tolerance band without depending on how
            # the latency splits, so it stays safe on the real
            # robot where the latency differs (MN7).
            angular = clamp(
                params.angular_gain * yaw_error,
                min(params.max_angular_speed,
                    params.final_align_max_angular_speed))
            return (0.0, angular, STATE_FINAL_ALIGN)

        if self._state == STATE_BLOCKED:
            if not self._path_blocked(grid, x, y, distance):
                self._state = STATE_ALIGN
            else:
                return (0.0, 0.0, STATE_BLOCKED)

        if self._state == STATE_ALIGN:
            if abs(heading_error) <= params.align_threshold_rad:
                self._state = STATE_DRIVE
            else:
                angular = clamp(params.angular_gain * heading_error,
                                params.max_angular_speed)
                return (0.0, angular, STATE_ALIGN)

        # STATE_DRIVE.
        if abs(heading_error) > params.align_threshold_rad:
            self._state = STATE_ALIGN
            angular = clamp(params.angular_gain * heading_error,
                            params.max_angular_speed)
            return (0.0, angular, STATE_ALIGN)
        if self._path_blocked(grid, x, y, distance):
            self._state = STATE_BLOCKED
            return (0.0, 0.0, STATE_BLOCKED)
        linear = min(params.max_linear_speed,
                     params.linear_gain * distance)
        angular = clamp(params.angular_gain * heading_error,
                        params.max_angular_speed)
        return (linear, angular, STATE_DRIVE)

    def _path_blocked(self, grid, x, y, distance):
        """True when the straight segment to the goal is blocked
        within the lookahead distance. Without a grid nothing is
        blocked: the controller drives on the unknown-is-free
        premise and the sonar emergency stop stays as the guard.
        """
        if grid is None or distance == 0:
            return False
        goal_x, goal_y, _ = self._goal
        blocked_at = grid.segment_blocked_distance(
            x, y, goal_x, goal_y)
        if blocked_at is None:
            return False
        return blocked_at <= min(self.params.blocked_lookahead_m,
                                 distance)
