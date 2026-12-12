"""Encoder odometry for the Pico ENC line (pure Python, no ROS imports).

ENC values are rpm computed by the firmware with firmware_encoder_slits (F),
while the wheel really gives P pulses per revolution, so wheel rpm = R * F / P.
Each ENC line is the average over one firmware control period, so every line is
integrated over encoder_period_sec, independent of when it arrives (TCP/serial
can deliver several lines at once).
"""
import math
from dataclasses import dataclass


@dataclass
class EncoderParams:
    wheel_radius: float = 0.0335915
    wheel_radius_left: float = 0.0   # <= 0: use wheel_radius
    wheel_radius_right: float = 0.0  # <= 0: use wheel_radius
    wheel_separation: float = 0.12873
    encoder_slits: int = 20
    encoder_gear_ratio: float = 1.0
    encoder_edges_per_slit: int = 1
    firmware_encoder_slits: int = 24
    encoder_pulses_per_rev: float = 0.0  # > 0 overrides the product above
    encoder_signed: bool = False
    encoder_timeout_sec: float = 0.3
    encoder_period_sec: float = 0.1  # config.h PID_CONTROL_INTERVAL_US (100000 us)

    def pulses_per_rev(self):
        if self.encoder_pulses_per_rev > 0:
            return float(self.encoder_pulses_per_rev)
        return float(self.encoder_slits * self.encoder_gear_ratio * self.encoder_edges_per_slit)

    def radius(self, side):
        r = self.wheel_radius_left if side == 'left' else self.wheel_radius_right
        return r if r > 0 else self.wheel_radius


def parse_enc(line, signed=False):
    """Return (rpm_left, rpm_right) for a valid 'ENC l r' line, else None."""
    parts = line.split()
    if not line.startswith('ENC ') or len(parts) != 3:
        return None
    if any('_' in field or field.startswith('+') for field in parts[1:]):
        return None
    try:
        values = (float(parts[1]), float(parts[2]))
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    if not signed and min(values) < 0:
        return None
    return values


YAW_SOURCES = ('imu', 'gyro', 'encoder')
IMU_STALE_TIMEOUT_SEC = 1.0  # same as base_driver_node
# How far the last IMU yaw may be advanced by its gz when a consumer reads it
# later than the sample arrived (see ImuState.yaw_at). The ENC and IMU lines
# of one firmware cycle are processed in that order, so at the ENC line the
# yaw is one control period old; 0.25 s covers that gap with margin while
# keeping a held gz from being extrapolated across a long silence.
IMU_YAW_EXTRAPOLATE_SEC = 0.25


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def resolve_yaw_source(yaw_source, use_imu_yaw):
    """FR-B-6: return (source, warning). A non-empty yaw_source always wins."""
    if not yaw_source:
        return ('imu' if use_imu_yaw else 'encoder'), None
    if yaw_source not in YAW_SOURCES:
        raise ValueError(f'yaw_source must be one of {YAW_SOURCES} or empty, got {yaw_source!r}')
    implied = {'imu': True, 'encoder': False}.get(yaw_source)
    if implied is not None and implied != bool(use_imu_yaw):
        return yaw_source, f'yaw_source={yaw_source} overrides use_imu_yaw={use_imu_yaw}'
    return yaw_source, None


def covariance(diagonal):
    """FR-B-8: 6 diagonal values -> row-major 6x6 list (36 values)."""
    if len(diagonal) != 6:
        raise ValueError(f'covariance diagonal needs 6 values, got {len(diagonal)}')
    matrix = [0.0] * 36
    for i, value in enumerate(diagonal):
        matrix[i * 7] = float(value)
    return matrix


class ImuState:
    """Latest IMU line, its age, and gz integrated between IMU lines (gyro)."""

    def __init__(self, zero_on_start=False, stale_sec=IMU_STALE_TIMEOUT_SEC,
                 extrapolate_sec=IMU_YAW_EXTRAPOLATE_SEC):
        if extrapolate_sec < 0:
            raise ValueError(f'extrapolate_sec must be >= 0, got {extrapolate_sec}')
        self.zero_on_start = zero_on_start
        self.stale_sec = stale_sec
        self.extrapolate_sec = extrapolate_sec
        self.yaw = None
        self.gz = 0.0
        self.last_time = None
        self.first_yaw = None
        # gz * dt summed over consecutive fresh IMU lines (any yaw_source).
        # Cleared by take_gyro(), which update_enc and CommandOdometry.update
        # (once dt > 0) call every time. Applied to theta only in gyro mode
        # with a fresh IMU there, or by flush_pending_gyro() (gyro mode, a
        # previous ENC line and a fresh IMU). Not integrated across a stale
        # gap or the first line; reset() clears it.
        self.pending_gyro = 0.0

    def update(self, yaw_deg, gz_deg, now):
        """Store one IMU line. Returns True for the first one."""
        yaw = math.radians(yaw_deg)
        first = self.first_yaw is None
        if first:
            self.first_yaw = yaw
        if self.fresh(now):
            self.pending_gyro += math.radians(gz_deg) * (now - self.last_time)
        self.yaw = _wrap(yaw - self.first_yaw) if self.zero_on_start else yaw
        self.gz = math.radians(gz_deg)
        self.last_time = now
        return first

    def fresh(self, now):
        return self.last_time is not None and now - self.last_time < self.stale_sec

    def yaw_at(self, now):
        """The yaw for time `now`: the last IMU yaw advanced by its gz.

        The stored yaw is a sample from when its line was received, so a
        consumer that reads it later (the ENC line of the same firmware
        cycle is processed first, a timer tick comes later still) would
        otherwise use a yaw old by that gap: a steady lag of gz * gap
        while turning. Advancing the sample by gz over its age removes
        the lag while the turn rate is roughly constant, in either line
        order. The advance is capped at extrapolate_sec; whether the
        sample is fresh enough to use at all is the caller's decision
        (see fresh()). None before the first line.
        """
        if self.yaw is None or self.last_time is None:
            return None
        age = now - self.last_time
        if age <= 0.0:
            return self.yaw
        return _wrap(self.yaw + self.gz * min(age, self.extrapolate_sec))

    def take_gyro(self):
        delta, self.pending_gyro = self.pending_gyro, 0.0
        return delta

    def reset(self):
        """Forget the yaw reference and the gyro integrated so far.

        The next IMU line is a first line again: it re-captures first_yaw and
        does not integrate gyro across the gap.
        """
        self.yaw = None
        self.gz = 0.0
        self.last_time = None
        self.first_yaw = None
        self.pending_gyro = 0.0


class EncoderOdometry:
    def __init__(self, params=None, yaw_source='encoder', imu=None):
        self.p = params or EncoderParams()
        self.yaw_source = yaw_source
        self.imu = imu or ImuState()
        self.x = self.y = self.theta = 0.0
        self.v_left = self.v_right = 0.0
        self._sign = {'left': 1.0, 'right': 1.0}
        self._last_enc_time = None
        self._imu_after_last_enc = False  # an IMU line arrived after the last ENC line (#366)
        # Diagnostics. A segment is a run of ENC lines without a silence >= encoder_timeout_sec.
        self._closed = [0.0, 0, 0]  # span [s], intervals, missed lines of finished segments
        self._seg_start = None
        self._seg_lines = 0

    def set_command(self, left_vel, right_vel):
        """Remember the sign of the last non-zero VEL sent to each wheel."""
        for side, vel in (('left', left_vel), ('right', right_vel)):
            if vel != 0:
                self._sign[side] = 1.0 if vel > 0 else -1.0

    def reset(self):
        """Pose back to the origin, with the encoder/IMU baselines re-aligned.

        The next ENC line integrates from the origin exactly as on a fresh
        instance, and the next IMU line re-captures the yaw reference, so the
        first samples after a simulator reset cannot jump the pose. Finished
        segment diagnostics are history and are kept.
        """
        self.x = self.y = self.theta = 0.0
        self.v_left = self.v_right = 0.0
        self.imu.reset()
        self._last_enc_time = None
        self._imu_after_last_enc = False
        self._seg_start = None
        self._seg_lines = 0

    def wheel_speed(self, side, rpm):
        sign = 1.0 if self.p.encoder_signed else self._sign[side]
        scale = self.p.firmware_encoder_slits / self.p.pulses_per_rev()
        return sign * rpm * scale * 2.0 * math.pi / 60.0 * self.p.radius(side)

    def update_imu(self, yaw_deg, gz_deg, now):
        """FR-B-5: the first IMU yaw is the initial theta (as in the driver)."""
        if self.imu.update(yaw_deg, gz_deg, now):
            self.theta = self.imu.yaw
        if self._last_enc_time is not None:
            self._imu_after_last_enc = True

    def _yaw_delta(self, dtheta_enc, now):
        fresh = self.imu.fresh(now)
        gyro = self.imu.take_gyro()
        if self.yaw_source == 'imu' and fresh:
            return _wrap(self.imu.yaw_at(now) - self.theta)
        if self.yaw_source == 'gyro' and fresh:
            return gyro
        return dtheta_enc

    def update_enc(self, rpm_left, rpm_right, now):
        """Integrate one ENC sample over one firmware control period."""
        self._count_line(now)
        self._last_enc_time = now  # otherwise only used for the silence timeout
        dt = self.p.encoder_period_sec
        self.v_left = self.wheel_speed('left', rpm_left)
        self.v_right = self.wheel_speed('right', rpm_right)
        ds = (self.v_right + self.v_left) / 2.0 * dt
        dtheta = self._yaw_delta((self.v_right - self.v_left) / self.p.wheel_separation * dt, now)
        self.x += ds * math.cos(self.theta + dtheta / 2.0)
        self.y += ds * math.sin(self.theta + dtheta / 2.0)
        self.theta = _wrap(self.theta + dtheta)
        self._imu_after_last_enc = False

    def flush_pending_gyro(self, now):
        """Apply gyro integrated since the last ENC line to theta (#364).

        The caller decides that ENC has been silent long enough (the node's
        integer-nanosecond timeout decision); this only applies the pending
        amount. take_gyro() makes that amount count once, which is not an
        episode latch: IMU lines arriving during the silence integrate a new
        amount that a later call applies on its own. Gyro only, never before
        the first ENC line (or after reset), and a stale IMU leaves both
        theta and the pending amount untouched. No extrapolation past the
        last IMU line, and x/y, velocities and diagnostics do not move.
        """
        if self.yaw_source != 'gyro' or self._last_enc_time is None or not self.imu.fresh(now):
            return
        self.theta = _wrap(self.theta + self.imu.take_gyro())

    def flush_imu_yaw(self, now):
        """Apply the last raw IMU yaw when ENC has gone silent (#366).

        ENC lines are the only pose updates in imu mode, so yaw arriving after
        the last ENC line -- the stopping tail -- would stay unapplied, and
        theta would keep an extrapolated value set by arrival jitter. The
        caller decides the silence (the node's integer-nanosecond timeout);
        this only applies the stored yaw. Absolute assignment with no
        extrapolation past the last IMU line, and the order flag is not
        cleared, so repeated calls are idempotent and coasting or
        hand-pushing during the silence keeps being followed. The flag is an
        arrival order, not a time comparison (sim time can be equal), and it
        keeps an IMU that stopped before the last ENC line from rewinding
        that line's capped extrapolation. Freshness errs on the safe side:
        fresh() is < 1.0 s, so if the first silent tick only happens >= 1.0 s
        after the last IMU line (a timer stall, a clock jump, or a much
        larger encoder_timeout_sec), that tail is missed rather than a stale
        yaw applied; a later fresh IMU line during the silence is applied
        again, and an ENC resumption while stale falls back to encoder yaw
        as before. Imu mode only, never before the first ENC line (or after
        reset), and x/y, velocities, diagnostics and pending gyro do not move.
        """
        if (self.yaw_source != 'imu' or self._last_enc_time is None
                or not self._imu_after_last_enc or not self.imu.fresh(now)):
            return
        self.theta = _wrap(self.imu.yaw)

    def twist(self, now):
        """(linear, angular) velocity; zero once ENC has been silent too long (no state change)."""
        if self._last_enc_time is None or now - self._last_enc_time >= self.p.encoder_timeout_sec:
            return 0.0, 0.0
        return self.velocity(now)

    def velocity(self, now):
        v = (self.v_right + self.v_left) / 2.0
        if self.yaw_source in ('imu', 'gyro') and self.imu.fresh(now):
            return v, self.imu.gz
        return v, (self.v_right - self.v_left) / self.p.wheel_separation

    def _segment(self):
        if self._seg_start is None:
            return 0.0, 0, 0
        span, intervals = self._last_enc_time - self._seg_start, self._seg_lines - 1
        return span, intervals, max(0, round(span / self.p.encoder_period_sec) - intervals)

    def _count_line(self, now):
        last = self._last_enc_time
        if last is None or now - last >= self.p.encoder_timeout_sec:
            self._closed = [a + b for a, b in zip(self._closed, self._segment())]
            self._seg_start, self._seg_lines = now, 0
        self._seg_lines += 1

    def diagnostics(self):
        """missed_lines: ENC lines that should have arrived (span / encoder_period_sec) but did not.
        mean_period_sec: mean ENC interval while moving, to calibrate encoder_period_sec (None
        until two lines). Delayed lines that arrive together later are not counted as missed."""
        span, intervals, missed = (a + b for a, b in zip(self._closed, self._segment()))
        return {'missed_lines': missed,
                'mean_period_sec': span / intervals if intervals else None}


class CommandOdometry:
    """odom_source=command: base_driver_node.publish_odometry (ba94817), with
    one change: theta takes the IMU yaw through ImuState.yaw_at, i.e. advanced
    by gz over the sample's age, instead of the raw last sample."""

    def __init__(self, wheel_separation=0.14, max_vel_value=255, max_linear_speed=0.3,
                 yaw_source='imu', imu=None):
        self.wheel_separation = wheel_separation
        self.max_vel_value = max_vel_value
        self.max_linear_speed = max_linear_speed
        self.yaw_source = yaw_source
        self.imu = imu or ImuState()
        self.left_vel = self.right_vel = 0
        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0

    def set_command(self, left_vel, right_vel):
        self.left_vel, self.right_vel = left_vel, right_vel

    def update_imu(self, yaw_deg, gz_deg, now):
        if self.imu.update(yaw_deg, gz_deg, now):
            self.theta = self.imu.yaw

    def update(self, dt, now):
        if dt <= 0:
            return
        v_left = self.left_vel / self.max_vel_value * self.max_linear_speed
        v_right = self.right_vel / self.max_vel_value * self.max_linear_speed
        v_linear = (v_left + v_right) / 2.0
        v_angular = (v_right - v_left) / self.wheel_separation
        fresh = self.imu.fresh(now)
        gyro = self.imu.take_gyro()
        if self.yaw_source == 'imu' and self.imu.yaw is not None and fresh:
            self.theta = self.imu.yaw_at(now)
        elif self.yaw_source == 'gyro' and fresh:
            self.theta += gyro
        else:
            self.theta += v_angular * dt
        self.theta = _wrap(self.theta)
        self.x += v_linear * math.cos(self.theta) * dt
        self.y += v_linear * math.sin(self.theta) * dt
        self.v = v_linear
        self.w = self.imu.gz if (self.yaw_source in ('imu', 'gyro') and fresh) else v_angular

    def reset(self):
        """Pose back to the origin; the next IMU line re-captures the yaw reference."""
        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0
        self.imu.reset()
