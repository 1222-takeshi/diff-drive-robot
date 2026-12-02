#ifndef DDR_CONFIG_H
#define DDR_CONFIG_H

#define MOTOR_A_PIN_FORWARD 3
#define MOTOR_A_PIN_REVERSE 2
#define MOTOR_B_PIN_FORWARD 5
#define MOTOR_B_PIN_REVERSE 4

#define PWM_FREQUENCY 1000
#define MAX_PWM_DUTY 49151
#define PWM_RANGE 65535

#define COMMAND_TIMEOUT_MS 300
#define DIRECTION_STOP_MS 100

#define USB_BAUD_RATE 115200

#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9
#define I2C_BAUD 400000

#define ENCODER_LEFT_PIN 6
#define ENCODER_RIGHT_PIN 7
// ENCODER_SLITS is provisional: the actual slit count is not confirmed yet
// (a photo suggests 20, but that is tentative). Do not change it by
// guesswork; update it only after the encoder diagnostic measurement
// (motor power off, count rising edges over one hand-turned revolution,
// at least 3 times per side).
#define ENCODER_SLITS 24
// Representative wheel diameter from the 2026-11-29 caliper measurements
// (left 67.37 mm, right 67.00 mm; see docs/measurement-record-20261129.md).
#define WHEEL_DIAMETER_MM 67.183f

#define PID_KP 0.3f
#define PID_KI 0.1f
#define PID_KD 0.0f
#define PID_CONTROL_INTERVAL_US 100000
#define TARGET_RPM_MAX 50.0f
#define RAMP_RPM_PER_STEP 5.0f
#define PWM_TRIM_LEFT 1.2f
#define PWM_TRIM_RIGHT 1.0f

#endif
