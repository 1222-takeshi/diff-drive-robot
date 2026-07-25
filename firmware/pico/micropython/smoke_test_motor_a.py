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
    FORWARD_DURATION_MS,
    REVERSE_DURATION_MS,
    STOP_DURATION_MS,
)


def _all_stop(pwm_fwd, pwm_rev):
    pwm_fwd.duty_u16(0)
    pwm_rev.duty_u16(0)


def _brake(pwm_fwd, pwm_rev):
    pwm_fwd.duty_u16(65535)
    pwm_rev.duty_u16(65535)


def _drive_forward(pwm_fwd, pwm_rev):
    pwm_rev.duty_u16(0)
    pwm_fwd.duty_u16(MAX_PWM_DUTY)


def _drive_reverse(pwm_fwd, pwm_rev):
    pwm_fwd.duty_u16(0)
    pwm_rev.duty_u16(MAX_PWM_DUTY)


def _check_deadline(deadline):
    if time.ticks_diff(deadline, time.ticks_ms()) < 0:
        raise TimeoutError("Sequence deadline exceeded")


def run():
    pin_fwd = Pin(MOTOR_A_PIN_FORWARD, Pin.OUT)
    pin_rev = Pin(MOTOR_A_PIN_REVERSE, Pin.OUT)
    pin_fwd.value(0)
    pin_rev.value(0)
    print("[SAFETY] Entry GPIO LOW applied.")

    pwm_fwd = None
    pwm_rev = None

    try:
        pwm_fwd = PWM(pin_fwd)
        pwm_rev = PWM(pin_rev)
        pwm_fwd.freq(PWM_FREQUENCY)
        pwm_rev.freq(PWM_FREQUENCY)
        _all_stop(pwm_fwd, pwm_rev)

        deadline = time.ticks_add(time.ticks_ms(), SEQUENCE_DEADLINE_MS)

        print(f"[TEST] Motor A forward ({FORWARD_DURATION_MS}ms, duty={MAX_PWM_DUTY})")
        _drive_forward(pwm_fwd, pwm_rev)
        time.sleep_ms(FORWARD_DURATION_MS)
        _check_deadline(deadline)

        _all_stop(pwm_fwd, pwm_rev)
        print(f"[TEST] Stop ({STOP_DURATION_MS}ms)")
        time.sleep_ms(STOP_DURATION_MS)
        _check_deadline(deadline)

        print(f"[TEST] Motor A reverse ({REVERSE_DURATION_MS}ms, duty={MAX_PWM_DUTY})")
        _drive_reverse(pwm_fwd, pwm_rev)
        time.sleep_ms(REVERSE_DURATION_MS)
        _check_deadline(deadline)

        _all_stop(pwm_fwd, pwm_rev)
        print(f"[TEST] Stop ({DIRECTION_STOP_MS}ms)")
        time.sleep_ms(DIRECTION_STOP_MS)

        print("[DONE] Motor A smoke test complete.")
        print("[ACTION] Confirm rotation direction and update hardware/pinmap.yaml if needed.")

    except KeyboardInterrupt:
        print("[ABORT] KeyboardInterrupt received.")
    except TimeoutError as e:
        print(f"[ABORT] {e}")
    finally:
        if pwm_fwd is not None and pwm_rev is not None:
            _brake(pwm_fwd, pwm_rev)
            _all_stop(pwm_fwd, pwm_rev)
            pwm_fwd.deinit()
            pwm_rev.deinit()
        pin_fwd.value(0)
        pin_rev.value(0)
        print("[SAFETY] Brake + PWM deinit + GPIO LOW applied.")


if __name__ == "__main__":
    run()
