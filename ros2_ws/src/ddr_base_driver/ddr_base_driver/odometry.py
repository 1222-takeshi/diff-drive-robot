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
    wheel_radius: float = 0.0336
    wheel_radius_left: float = 0.0   # <= 0: use wheel_radius
    wheel_radius_right: float = 0.0  # <= 0: use wheel_radius
    wheel_separation: float = 0.1287
    encoder_slits: int = 20
    encoder_gear_ratio: float = 1.0
    encoder_edges_per_slit: int = 1
    firmware_encoder_slits: int = 24
    encoder_pulses_per_rev: float = 0.0  # > 0 overrides the product above
    encoder_signed: bool = False
    encoder_timeout_sec: float = 0.3
    encoder_period_sec: float = 0.1  # firmware control period (config.h CONTROL_PERIOD_MS)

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
    try:
        values = (float(parts[1]), float(parts[2]))
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    if not signed and min(values) < 0:
        return None
    return values


class EncoderOdometry:
    def __init__(self, params=None):
        self.p = params or EncoderParams()
        self.x = self.y = self.theta = 0.0
        self.v_left = self.v_right = 0.0
        self._sign = {'left': 1.0, 'right': 1.0}
        self._last_enc_time = None

    def set_command(self, left_vel, right_vel):
        """Remember the sign of the last non-zero VEL sent to each wheel."""
        for side, vel in (('left', left_vel), ('right', right_vel)):
            if vel != 0:
                self._sign[side] = 1.0 if vel > 0 else -1.0

    def wheel_speed(self, side, rpm):
        sign = 1.0 if self.p.encoder_signed else self._sign[side]
        scale = self.p.firmware_encoder_slits / self.p.pulses_per_rev()
        return sign * rpm * scale * 2.0 * math.pi / 60.0 * self.p.radius(side)

    def update_enc(self, rpm_left, rpm_right, now):
        """Integrate one ENC sample over one firmware control period."""
        self._last_enc_time = now  # only used for the silence timeout
        dt = self.p.encoder_period_sec
        self.v_left = self.wheel_speed('left', rpm_left)
        self.v_right = self.wheel_speed('right', rpm_right)
        ds = (self.v_right + self.v_left) / 2.0 * dt
        dtheta = (self.v_right - self.v_left) / self.p.wheel_separation * dt
        self.x += ds * math.cos(self.theta + dtheta / 2.0)
        self.y += ds * math.sin(self.theta + dtheta / 2.0)
        self.theta = math.atan2(math.sin(self.theta + dtheta), math.cos(self.theta + dtheta))

    def twist(self, now):
        """(linear, angular) velocity; zero once ENC has been silent too long."""
        if self._last_enc_time is None or now - self._last_enc_time >= self.p.encoder_timeout_sec:
            self.v_left = self.v_right = 0.0
        v = (self.v_right + self.v_left) / 2.0
        return v, (self.v_right - self.v_left) / self.p.wheel_separation
