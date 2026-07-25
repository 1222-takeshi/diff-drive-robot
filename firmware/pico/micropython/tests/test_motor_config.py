import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from motor_config import (
    MOTOR_A_PIN_FORWARD,
    MOTOR_A_PIN_REVERSE,
    MAX_PWM_DUTY,
    COMMAND_TIMEOUT_MS,
    SEQUENCE_DEADLINE_MS,
    PWM_FREQUENCY,
    DIRECTION_STOP_MS,
)


class TestPinAssignment:
    def test_motor_a_forward_pin(self):
        assert MOTOR_A_PIN_FORWARD == 2

    def test_motor_a_reverse_pin(self):
        assert MOTOR_A_PIN_REVERSE == 3


class TestPwmLimits:
    def test_max_pwm_duty_is_25_percent(self):
        assert MAX_PWM_DUTY == int(65535 * 0.25)

    def test_max_pwm_duty_does_not_exceed_25_percent(self):
        assert MAX_PWM_DUTY <= int(65535 * 0.25)

    def test_pwm_frequency(self):
        assert PWM_FREQUENCY == 1000


class TestTimeouts:
    def test_command_timeout(self):
        assert COMMAND_TIMEOUT_MS == 300

    def test_sequence_deadline(self):
        assert SEQUENCE_DEADLINE_MS == 5000

    def test_direction_reversal_stop(self):
        assert DIRECTION_STOP_MS == 100
