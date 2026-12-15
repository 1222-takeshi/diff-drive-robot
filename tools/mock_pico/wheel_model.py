"""Wheel model of the Pico firmware control loop (pure Python, time injected).

References: firmware/pico/src/main.cpp (pid_control, watchdog) and config.h.
The firmware converts pulses to rpm with firmware_encoder_slits (F) while the
wheel really gives P_true pulses per revolution, so a ramp value of R rpm makes
the wheel turn at R * F / P_true rpm (DQ-9). PI control itself is not modelled.

fw_stop_dir (DQ-23, CLI option --fw-stop-dir, default off): the firmware picks the
direction from the target sign, `target >= 0 ? forward : reverse` (main.cpp L94-95),
so a wheel whose target is 0 is driven on the forward side while it ramps down.
With the option on, such a wheel turns forward at the ramp speed (the largest of
the possible effects; the real one is checked in calibration C0). Off keeps FR-M-9.
"""
import math


class WheelModel:
    def __init__(self, target_rpm_max_fw=50.0, ramp_rpm_per_step=5.0, ctrl_period=0.1,
                 watchdog_sec=0.3, true_encoder_slits=20, true_encoder_gear_ratio=1.0,
                 encoder_edges_per_slit=1, firmware_encoder_slits=24,
                 quantize=False, signed_enc=False, fw_stop_dir=False):
        self.target_rpm_max_fw = target_rpm_max_fw
        self.ramp_step = ramp_rpm_per_step
        self.ctrl_period = ctrl_period
        self.watchdog_sec = watchdog_sec
        self.p_true = true_encoder_slits * true_encoder_gear_ratio * encoder_edges_per_slit
        self.f = firmware_encoder_slits
        self.quantize = quantize
        self.signed_enc = signed_enc
        self.fw_stop_dir = fw_stop_dir
        self.target = [0, 0]      # last valid VEL (left, right)
        self.sign = [1.0, 1.0]    # sign of the last non-zero target
        self.ramp = [0.0, 0.0]    # rpm in firmware (F-slit) units
        self.omega = [0.0, 0.0]   # true wheel angular velocity [rad/s]
        self._carry = [0.0, 0.0]  # fractional pulses (quantize)
        self._last_cmd = None

    def describe(self):
        return f'P_true={self.p_true:g} F={self.f:g} F/P_true={self.f / self.p_true:.4f}'

    def set_target(self, left, right, now):
        """Apply a valid VEL line (FR-M-7): update targets and the watchdog time."""
        self.target = [left, right]
        for i, v in enumerate(self.target):
            if v != 0:
                self.sign[i] = 1.0 if v > 0 else -1.0
        self._last_cmd = now

    def check_watchdog(self, now):
        """FR-M-10: stop at once (no ramp) when no valid VEL for > watchdog_sec."""
        if self._last_cmd is not None and now - self._last_cmd > self.watchdog_sec + 1e-9:
            self.target = [0, 0]
            self.ramp = [0.0, 0.0]
            self.omega = [0.0, 0.0]
            # A stopped wheel produces no pulses: discard the fractional pulse
            # remainder so the first ENC after a restart equals that of a fresh start.
            self._carry = [0.0, 0.0]
            self._last_cmd = None
            return True
        return False

    def _measured_rpm(self, i):
        """FR-M-13/14: rpm the firmware reports for the previous period."""
        if self.quantize:
            pulses = abs(self.omega[i]) * self.ctrl_period / (2 * math.pi) * self.p_true + self._carry[i]
            n = math.floor(pulses + 1e-9)
            self._carry[i] = pulses - n
            rpm = n * 60.0 / (self.f * self.ctrl_period)
        else:
            rpm = abs(self.omega[i]) * 60.0 / (2 * math.pi) * self.p_true / self.f
        return math.copysign(rpm, self.omega[i]) if self.signed_enc else rpm

    def step(self):
        """One control period (FR-M-9). Returns the ENC line or None (not sent)."""
        measured = [self._measured_rpm(0), self._measured_rpm(1)]
        if self.target == [0, 0]:
            self.ramp = [max(r - self.ramp_step, 0.0) for r in self.ramp]
            if self.ramp == [0.0, 0.0]:
                self.omega = [0.0, 0.0]
                # A stopped wheel produces no pulses: discard the fractional pulse
                # remainder so the first ENC after a restart equals that of a fresh start.
                self._carry = [0.0, 0.0]
                return None
        else:
            for i in range(2):
                goal = abs(self.target[i]) / 255.0 * self.target_rpm_max_fw
                diff = goal - self.ramp[i]
                self.ramp[i] += max(-self.ramp_step, min(self.ramp_step, diff))
        for i in range(2):
            sign = 1.0 if self.fw_stop_dir and self.target[i] == 0 else self.sign[i]
            self.omega[i] = sign * self.ramp[i] * self.f / self.p_true * 2 * math.pi / 60.0
        return 'ENC %.2f %.2f\n' % (measured[0], measured[1])
