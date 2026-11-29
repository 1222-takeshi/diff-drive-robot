"""Body kinematics and the IMU line of the mock Pico (FR-M-11/12).

Ideal differential drive without slip, integrated with midpoint substeps of at
most 1 ms. The true radius and tread are separate from the driver parameters.
"""
import math


class Body:
    def __init__(self, wheel_radius=0.0335915, wheel_separation=0.12873,
                 imu_yaw_offset_deg=0.0, max_substep=0.001):
        self.r = wheel_radius        # r_true
        self.b = wheel_separation    # b_true
        self.imu_yaw_offset_deg = imu_yaw_offset_deg
        self.max_substep = max_substep
        self.x = self.y = 0.0
        self.yaw = 0.0               # unwrapped, CCW positive [rad]
        self.omega_l = self.omega_r = 0.0  # last omega given to advance(); gz comes from it

    def twist(self, omega_l, omega_r):
        """(v [m/s], w [rad/s]) from the true wheel angular velocities."""
        return self.r * (omega_r + omega_l) / 2.0, self.r * (omega_r - omega_l) / self.b

    def advance(self, omega_l, omega_r, dt):
        """Integrate dt seconds at the given omega; the omega is kept for imu_line()."""
        self.omega_l, self.omega_r = omega_l, omega_r
        if dt <= 0:
            return
        v, w = self.twist(omega_l, omega_r)
        n = max(1, math.ceil(dt / self.max_substep - 1e-9))
        h = dt / n
        for _ in range(n):
            mid = self.yaw + w * h / 2.0
            self.x += v * math.cos(mid) * h
            self.y += v * math.sin(mid) * h
            self.yaw += w * h

    def imu_line(self):
        """'IMU yaw pitch roll gx gy gz': yaw in [0, 360) deg, gz in deg/s."""
        yaw = round(math.degrees(self.yaw) + self.imu_yaw_offset_deg, 2) % 360.0
        gz = round(math.degrees(self.twist(self.omega_l, self.omega_r)[1]), 2) + 0.0  # no -0.00
        return 'IMU %.2f 0.00 0.00 0.00 0.00 %.2f\n' % (yaw, gz)
