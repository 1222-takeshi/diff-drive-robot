import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import yaml

from motor_config import (
    MOTOR_A_PIN_FORWARD,
    MOTOR_A_PIN_REVERSE,
    MOTOR_B_PIN_FORWARD,
    MOTOR_B_PIN_REVERSE,
    MAX_PWM_DUTY,
    SEQUENCE_DEADLINE_MS,
    DIRECTION_STOP_MS,
    PWM_FREQUENCY,
    FORWARD_DURATION_MS,
    REVERSE_DURATION_MS,
    STOP_DURATION_MS,
)

PINMAP_PATH = Path(__file__).resolve().parent.parent.parent.parent.parent / "hardware" / "pinmap.yaml"


def _load_pinmap():
    with open(PINMAP_PATH) as f:
        return yaml.safe_load(f)


class TestPinConsistencyWithPinmap:
    def test_motor_a_forward_pin_matches_pinmap(self):
        pinmap = _load_pinmap()
        expected = pinmap["pinmap"]["motor_left"]["forward"]["gpio"]
        assert MOTOR_A_PIN_FORWARD == expected

    def test_motor_a_reverse_pin_matches_pinmap(self):
        pinmap = _load_pinmap()
        expected = pinmap["pinmap"]["motor_left"]["reverse"]["gpio"]
        assert MOTOR_A_PIN_REVERSE == expected

    def test_motor_b_forward_pin_matches_pinmap(self):
        pinmap = _load_pinmap()
        expected = pinmap["pinmap"]["motor_right"]["forward"]["gpio"]
        assert MOTOR_B_PIN_FORWARD == expected

    def test_motor_b_reverse_pin_matches_pinmap(self):
        pinmap = _load_pinmap()
        expected = pinmap["pinmap"]["motor_right"]["reverse"]["gpio"]
        assert MOTOR_B_PIN_REVERSE == expected


class TestPwmSafety:
    def test_max_duty_does_not_exceed_75_percent(self):
        assert MAX_PWM_DUTY <= 49151

    def test_max_duty_is_positive(self):
        assert MAX_PWM_DUTY > 0

    def test_pwm_frequency_in_valid_range(self):
        assert 100 <= PWM_FREQUENCY <= 20000


class TestDeadlineCoversSequence:
    def test_deadline_exceeds_total_sleep(self):
        total_sleep = FORWARD_DURATION_MS + STOP_DURATION_MS + REVERSE_DURATION_MS + DIRECTION_STOP_MS
        assert SEQUENCE_DEADLINE_MS > total_sleep

    def test_deadline_has_margin(self):
        total_sleep = FORWARD_DURATION_MS + STOP_DURATION_MS + REVERSE_DURATION_MS + DIRECTION_STOP_MS
        margin = SEQUENCE_DEADLINE_MS - total_sleep
        assert margin >= 2000


class TestDirectionStop:
    def test_direction_stop_is_positive(self):
        assert DIRECTION_STOP_MS > 0
