#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"
#include "pico/time.h"

#include "config.h"
#include "motor.h"
#include "protocol.h"
#include "bno055.h"

static DriveSystem drive;
static BNO055 imu;
static absolute_time_t last_command_time;
static absolute_time_t last_imu_report;
static bool timeout_triggered = false;

static constexpr int64_t IMU_REPORT_INTERVAL_US = 100000;

static void handle_command(const char *line) {
    VelocityCommand cmd = parse_velocity_command(line);
    if (!cmd.valid) return;

    drive.set_velocity(cmd.left, cmd.right);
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

int main() {
    stdio_init_all();
    drive.init();
    imu.init();
    last_command_time = get_absolute_time();
    last_imu_report = get_absolute_time();

    char line_buf[64];
    int line_pos = 0;

    while (true) {
        int c = getchar_timeout_us(1000);

        if (c == PICO_ERROR_TIMEOUT) {
            absolute_time_t now = get_absolute_time();

            if (!timeout_triggered &&
                absolute_time_diff_us(now, last_command_time) < 0) {
                int64_t elapsed = absolute_time_diff_us(last_command_time, now) / 1000;
                if (elapsed > COMMAND_TIMEOUT_MS) {
                    drive.stop();
                    timeout_triggered = true;
                }
            }

            if (imu.is_connected() &&
                absolute_time_diff_us(now, last_imu_report) > IMU_REPORT_INTERVAL_US) {
                report_imu();
                last_imu_report = now;
            }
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
