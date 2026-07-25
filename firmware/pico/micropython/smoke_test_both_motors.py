"""Both motors low-speed test for Raspberry Pi Pico + L9110S.

Run manually via Thonny or REPL:
    import smoke_test_both_motors
    smoke_test_both_motors.run()

DO NOT rename to main.py — Pico auto-executes main.py on every boot.
"""

from machine import Pin, PWM
import time

from motor_config import (
    MOTOR_A_PIN_FORWARD,
    MOTOR_A_PIN_REVERSE,
    MOTOR_B_PIN_FORWARD,
    MOTOR_B_PIN_REVERSE,
    MAX_PWM_DUTY,
    PWM_FREQUENCY,
    BOTH_MOTORS_DEADLINE_MS,
    DIRECTION_STOP_MS,
)

PHASE_DURATION_MS = 2000
STOP_DURATION_MS = 1000


def _all_stop(pwms):
    for pwm in pwms:
        pwm.duty_u16(0)


def _check_deadline(deadline):
    if time.ticks_diff(deadline, time.ticks_ms()) < 0:
        raise TimeoutError("Sequence deadline exceeded")


def run():
    pins = [
        Pin(MOTOR_A_PIN_FORWARD, Pin.OUT),
        Pin(MOTOR_A_PIN_REVERSE, Pin.OUT),
        Pin(MOTOR_B_PIN_FORWARD, Pin.OUT),
        Pin(MOTOR_B_PIN_REVERSE, Pin.OUT),
    ]
    for p in pins:
        p.value(0)
    print("[SAFETY] Entry GPIO LOW applied.")

    pwms = [None, None, None, None]

    try:
        for i, p in enumerate(pins):
            pwms[i] = PWM(p)
            pwms[i].freq(PWM_FREQUENCY)
            pwms[i].duty_u16(0)

        pwm_a_fwd, pwm_a_rev, pwm_b_fwd, pwm_b_rev = pwms
        deadline = time.ticks_add(time.ticks_ms(), BOTH_MOTORS_DEADLINE_MS)

        print(f"[TEST] Forward ({PHASE_DURATION_MS}ms)")
        pwm_a_fwd.duty_u16(MAX_PWM_DUTY)
        pwm_b_fwd.duty_u16(MAX_PWM_DUTY)
        time.sleep_ms(PHASE_DURATION_MS)
        _check_deadline(deadline)
        _all_stop(pwms)
        time.sleep_ms(STOP_DURATION_MS)
        _check_deadline(deadline)

        print(f"[TEST] Reverse ({PHASE_DURATION_MS}ms)")
        pwm_a_rev.duty_u16(MAX_PWM_DUTY)
        pwm_b_rev.duty_u16(MAX_PWM_DUTY)
        time.sleep_ms(PHASE_DURATION_MS)
        _check_deadline(deadline)
        _all_stop(pwms)
        time.sleep_ms(STOP_DURATION_MS)
        _check_deadline(deadline)

        print(f"[TEST] Left turn ({PHASE_DURATION_MS}ms)")
        pwm_a_rev.duty_u16(MAX_PWM_DUTY)
        pwm_b_fwd.duty_u16(MAX_PWM_DUTY)
        time.sleep_ms(PHASE_DURATION_MS)
        _check_deadline(deadline)
        _all_stop(pwms)
        time.sleep_ms(STOP_DURATION_MS)
        _check_deadline(deadline)

        print(f"[TEST] Right turn ({PHASE_DURATION_MS}ms)")
        pwm_a_fwd.duty_u16(MAX_PWM_DUTY)
        pwm_b_rev.duty_u16(MAX_PWM_DUTY)
        time.sleep_ms(PHASE_DURATION_MS)
        _check_deadline(deadline)
        _all_stop(pwms)
        time.sleep_ms(DIRECTION_STOP_MS)

        print("[DONE] Both motors test complete.")
        print("[ACTION] Confirm: forward/reverse/left/right movements are correct.")

    except KeyboardInterrupt:
        print("[ABORT] KeyboardInterrupt received.")
    except TimeoutError as e:
        print(f"[ABORT] {e}")
    finally:
        for pwm in pwms:
            if pwm is not None:
                pwm.duty_u16(0)
                pwm.deinit()
        Pin(MOTOR_A_PIN_FORWARD, Pin.OUT, value=0)
        Pin(MOTOR_A_PIN_REVERSE, Pin.OUT, value=0)
        Pin(MOTOR_B_PIN_FORWARD, Pin.OUT, value=0)
        Pin(MOTOR_B_PIN_REVERSE, Pin.OUT, value=0)
        print("[SAFETY] PWM deinit + GPIO LOW applied.")


if __name__ == "__main__":
    run()
