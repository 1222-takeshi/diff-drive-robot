#include <cmath>
#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"
#include "pico/time.h"

#include "config.h"
#include "motor.h"
#include "direction_gate.h"
#include "protocol.h"
#include "imu.h"
#include "encoder.h"
#include "encoder_diag.h"
#include "pid.h"

static DriveSystem drive;
static IMU imu;
static EncoderPair encoders;
static EncoderDiag encoder_diag;
static PidController pid_left;
static PidController pid_right;
static DirectionGate gate_left(DIRECTION_STOP_MS);
static DirectionGate gate_right(DIRECTION_STOP_MS);

static absolute_time_t last_command_time;
static absolute_time_t last_imu_report;
static absolute_time_t last_imu_reconnect;
static absolute_time_t last_pid_control;
static bool timeout_triggered = false;

static int16_t target_left = 0;
static int16_t target_right = 0;
static float ramped_rpm_l = 0.0f;
static float ramped_rpm_r = 0.0f;

static constexpr int64_t IMU_REPORT_INTERVAL_US = 100000;
static constexpr int64_t IMU_RECONNECT_INTERVAL_US = 5000000;

static float encoder_to_rpm(int32_t pulses, float dt_sec) {
    if (dt_sec <= 0.0f) return 0.0f;
    float revolutions = static_cast<float>(pulses) / ENCODER_SLITS;
    return revolutions / dt_sec * 60.0f;
}

static float vel_to_target_rpm(int16_t vel) {
    return static_cast<float>(vel) / 255.0f * TARGET_RPM_MAX;
}

static void handle_diag_command(DiagCommand diag) {
    switch (diag) {
        case DiagCommand::kOn:
            encoder_diag.enter();
            target_left = 0;
            target_right = 0;
            ramped_rpm_l = 0.0f;
            ramped_rpm_r = 0.0f;
            drive.stop();
            // Same bookkeeping as the watchdog stop: the gates keep
            // their last direction, so a reversal after the
            // diagnostic still waits out the remaining dwell.
            gate_left.notify_stopped(to_ms_since_boot(get_absolute_time()));
            gate_right.notify_stopped(to_ms_since_boot(get_absolute_time()));
            pid_left.reset();
            pid_right.reset();
            printf("DIAG ON\n");
            break;
        case DiagCommand::kOff:
            if (!encoder_diag.active()) return;
            encoder_diag.exit();
            printf("DIAG OFF\n");
            break;
        case DiagCommand::kZero:
            if (!encoder_diag.active()) return;
            encoder_diag.zero();
            printf("DIAG ZERO\n");
            break;
        case DiagCommand::kRead:
            if (!encoder_diag.active()) return;
            printf("DIAG COUNT %ld %ld\n",
                   static_cast<long>(encoder_diag.left_total()),
                   static_cast<long>(encoder_diag.right_total()));
            break;
        case DiagCommand::kNone:
            break;
    }
}

static void handle_command(const char *line) {
    DiagCommand diag = parse_diag_command(line);
    if (diag != DiagCommand::kNone) {
        handle_diag_command(diag);
        return;
    }

    // While the diagnostic is active the drive stays disabled: VEL
    // lines are ignored and do not refresh the command watchdog, so
    // after DIAG OFF a fresh VEL command is required to move again.
    if (encoder_diag.active()) return;

    VelocityCommand cmd = parse_velocity_command(line);
    if (!cmd.valid) return;

    target_left = cmd.left;
    target_right = cmd.right;
    last_command_time = get_absolute_time();
    timeout_triggered = false;
}

static void report_imu() {
    ImuData data = imu.read();
    if (!data.valid) return;
    printf("IMU %.2f %.2f %.2f %.2f %.2f %.2f\n",
           data.yaw, data.pitch, data.roll,
           data.gyro_x, data.gyro_y, data.gyro_z);
}

static void report_encoders(float rpm_left, float rpm_right) {
    printf("ENC %.2f %.2f\n", rpm_left, rpm_right);
}

static float ramp_toward(float current, float target, float max_step) {
    float diff = target - current;
    if (diff > max_step) return current + max_step;
    if (diff < -max_step) return current - max_step;
    return target;
}

static void pid_control(float dt_sec, uint32_t now_ms) {
    int32_t pulses_l = encoders.read_left_and_reset();
    int32_t pulses_r = encoders.read_right_and_reset();

    if (encoder_diag.active()) {
        // Encoder diagnostic (issue #225): the motor output stays
        // disabled and the pulses go to the cumulative counters
        // instead of the RPM calculation, so a wheel turned by hand
        // with the motor power off can be counted. No ENC line is
        // emitted in this mode.
        encoder_diag.add(pulses_l, pulses_r);
        drive.set_velocity(gate_left.apply(0, now_ms),
                           gate_right.apply(0, now_ms));
        pid_left.reset();
        pid_right.reset();
        return;
    }

    float measured_rpm_l = encoder_to_rpm(pulses_l, dt_sec);
    float measured_rpm_r = encoder_to_rpm(pulses_r, dt_sec);

    if (target_left == 0 && target_right == 0) {
        ramped_rpm_l = ramp_toward(ramped_rpm_l, 0.0f, RAMP_RPM_PER_STEP);
        ramped_rpm_r = ramp_toward(ramped_rpm_r, 0.0f, RAMP_RPM_PER_STEP);
        if (ramped_rpm_l == 0.0f && ramped_rpm_r == 0.0f) {
            drive.set_velocity(gate_left.apply(0, now_ms),
                               gate_right.apply(0, now_ms));
            pid_left.reset();
            pid_right.reset();
            return;
        }
    }

    float abs_target_l = fabsf(vel_to_target_rpm(target_left));
    float abs_target_r = fabsf(vel_to_target_rpm(target_right));
    float dir_l = (target_left >= 0) ? -1.0f : 1.0f;
    float dir_r = (target_right >= 0) ? -1.0f : 1.0f;

    if (target_left != 0 || target_right != 0) {
        ramped_rpm_l = ramp_toward(ramped_rpm_l, abs_target_l, RAMP_RPM_PER_STEP);
        ramped_rpm_r = ramp_toward(ramped_rpm_r, abs_target_r, RAMP_RPM_PER_STEP);
    }

    float out_l = (ramped_rpm_l == 0.0f) ? 0.0f : pid_left.compute(ramped_rpm_l, measured_rpm_l, dt_sec);
    float out_r = (ramped_rpm_r == 0.0f) ? 0.0f : pid_right.compute(ramped_rpm_r, measured_rpm_r, dt_sec);

    if (ramped_rpm_l == 0.0f) pid_left.reset();
    if (ramped_rpm_r == 0.0f) pid_right.reset();

    int16_t pwm_l = static_cast<int16_t>(dir_l * out_l * 255.0f * PWM_TRIM_LEFT);
    int16_t pwm_r = static_cast<int16_t>(dir_r * out_r * 255.0f * PWM_TRIM_RIGHT);

    if (pwm_l > 255) pwm_l = 255;
    if (pwm_l < -255) pwm_l = -255;
    if (pwm_r > 255) pwm_r = 255;
    if (pwm_r < -255) pwm_r = -255;

    // Route the final output through the direction gates so a wheel is
    // never driven in the opposite direction without a DIRECTION_STOP_MS
    // stop in between.
    drive.set_velocity(gate_left.apply(pwm_l, now_ms),
                       gate_right.apply(pwm_r, now_ms));

    report_encoders(measured_rpm_l, measured_rpm_r);
}

int main() {
    stdio_init_all();
    drive.init();
    imu.init();
    encoders.init();

    PidConfig pid_cfg = {PID_KP, PID_KI, PID_KD, -1.0f, 1.0f, 2.0f};
    pid_left.configure(pid_cfg);
    pid_right.configure(pid_cfg);

    last_command_time = get_absolute_time();
    last_imu_report = get_absolute_time();
    last_imu_reconnect = get_absolute_time();
    last_pid_control = get_absolute_time();

    char line_buf[64];
    int line_pos = 0;

    while (true) {
        int c = getchar_timeout_us(1000);
        absolute_time_t now = get_absolute_time();

        int64_t since_command = absolute_time_diff_us(last_command_time, now) / 1000;
        if (!timeout_triggered && since_command > COMMAND_TIMEOUT_MS) {
            target_left = 0;
            target_right = 0;
            ramped_rpm_l = 0.0f;
            ramped_rpm_r = 0.0f;
            drive.stop();
            // The watchdog stopped the drive outside the gates; tell
            // them when, so a later reversal dwell is measured from
            // this stop. The gates keep their last direction, so a
            // reversal still waits out the remaining dwell.
            gate_left.notify_stopped(to_ms_since_boot(now));
            gate_right.notify_stopped(to_ms_since_boot(now));
            pid_left.reset();
            pid_right.reset();
            timeout_triggered = true;
        }

        int64_t since_pid = absolute_time_diff_us(last_pid_control, now);
        if (since_pid > PID_CONTROL_INTERVAL_US) {
            float dt_sec = static_cast<float>(since_pid) / 1000000.0f;
            pid_control(dt_sec, to_ms_since_boot(now));
            last_pid_control = now;
        }

        if (imu.is_connected()) {
            int64_t since_report = absolute_time_diff_us(last_imu_report, now);
            if (since_report > IMU_REPORT_INTERVAL_US) {
                report_imu();
                last_imu_report = now;
            }
        } else {
            int64_t since_reconnect = absolute_time_diff_us(last_imu_reconnect, now);
            if (since_reconnect > IMU_RECONNECT_INTERVAL_US) {
                imu.try_connect();
                last_imu_reconnect = now;
            }
        }

        if (c == PICO_ERROR_TIMEOUT) {
            continue;
        }

        if (c == '\n' || c == '\r') {
            if (line_pos > 0) {
                line_buf[line_pos] = '\0';
                handle_command(line_buf);
                line_pos = 0;
            }
        } else if (line_pos < static_cast<int>(sizeof(line_buf) - 1)) {
            line_buf[line_pos++] = static_cast<char>(c);
        }
    }
}
