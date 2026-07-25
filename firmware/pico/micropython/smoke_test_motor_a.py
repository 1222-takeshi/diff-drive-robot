"""Motor A (left) smoke test for Raspberry Pi Pico + L9110S.

Run manually via Thonny or REPL:
    import smoke_test_motor_a
    smoke_test_motor_a.run()

DO NOT rename to main.py — Pico auto-executes main.py on every boot.
"""

from machine import Pin, PWM
import time

from motor_config import (
    MOTOR_A_PIN_FORWARD,
    MOTOR_A_PIN_REVERSE,
    MAX_PWM_DUTY,
    PWM_FREQUENCY,
    SEQUENCE_DEADLINE_MS,
    DIRECTION_STOP_MS,
)

FORWARD_DURATION_MS = 2000
REVERSE_DURATION_MS = 2000
STOP_DURATION_MS = 1000


def _coast_stop(pin_fwd, pin_rev):
    pin_fwd.value(0)
    pin_rev.value(0)


def _brake(pin_fwd, pin_rev):
    pin_fwd.value(1)
    pin_rev.value(1)


def _drive_forward(pwm_fwd, pin_rev):
    pin_rev.value(0)
    pwm_fwd.duty_u16(MAX_PWM_DUTY)


def _drive_reverse(pwm_rev, pin_fwd):
    pin_fwd.value(0)
    pwm_rev.duty_u16(MAX_PWM_DUTY)


def _stop_pwm(pwm_fwd, pwm_rev):
    pwm_fwd.duty_u16(0)
    pwm_rev.duty_u16(0)


def run():
    pin_fwd = Pin(MOTOR_A_PIN_FORWARD, Pin.OUT)
    pin_rev = Pin(MOTOR_A_PIN_REVERSE, Pin.OUT)

    _coast_stop(pin_fwd, pin_rev)
    print("[SAFETY] Entry coast-stop applied.")

    pwm_fwd = PWM(pin_fwd)
    pwm_rev = PWM(pin_rev)
    pwm_fwd.freq(PWM_FREQUENCY)
    pwm_rev.freq(PWM_FREQUENCY)
    pwm_fwd.duty_u16(0)
    pwm_rev.duty_u16(0)

    deadline = time.ticks_add(time.ticks_ms(), SEQUENCE_DEADLINE_MS)

    try:
        print(f"[TEST] Motor A forward ({FORWARD_DURATION_MS}ms, duty={MAX_PWM_DUTY})")
        _drive_forward(pwm_fwd, pin_rev)
        time.sleep_ms(FORWARD_DURATION_MS)

        if time.ticks_diff(deadline, time.ticks_ms()) < 0:
            raise TimeoutError("Sequence deadline exceeded")

        _stop_pwm(pwm_fwd, pwm_rev)
        _coast_stop(pin_fwd, pin_rev)
        print(f"[TEST] Stop ({STOP_DURATION_MS}ms)")
        time.sleep_ms(STOP_DURATION_MS)

        print(f"[TEST] Motor A reverse ({REVERSE_DURATION_MS}ms, duty={MAX_PWM_DUTY})")
        _drive_reverse(pwm_rev, pin_fwd)
        time.sleep_ms(REVERSE_DURATION_MS)

        if time.ticks_diff(deadline, time.ticks_ms()) < 0:
            raise TimeoutError("Sequence deadline exceeded")

        _stop_pwm(pwm_fwd, pwm_rev)
        _coast_stop(pin_fwd, pin_rev)
        print(f"[TEST] Stop ({DIRECTION_STOP_MS}ms)")
        time.sleep_ms(DIRECTION_STOP_MS)

        print("[DONE] Motor A smoke test complete.")
        print("[ACTION] Confirm rotation direction and update hardware/pinmap.yaml if needed.")

    except KeyboardInterrupt:
        print("[ABORT] KeyboardInterrupt received.")
    except TimeoutError as e:
        print(f"[ABORT] {e}")
    finally:
        _stop_pwm(pwm_fwd, pwm_rev)
        pwm_fwd.deinit()
        pwm_rev.deinit()
        _coast_stop(pin_fwd, pin_rev)
        print("[SAFETY] PWM deinit + coast-stop applied.")


if __name__ == "__main__":
    run()
