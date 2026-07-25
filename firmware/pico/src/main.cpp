#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"
#include "pico/time.h"

#include "config.h"
#include "motor.h"
#include "protocol.h"

static DriveSystem drive;
static absolute_time_t last_command_time;
static bool timeout_triggered = false;

static void handle_command(const char *line) {
    VelocityCommand cmd = parse_velocity_command(line);
    if (!cmd.valid) return;

    drive.set_velocity(cmd.left, cmd.right);
    last_command_time = get_absolute_time();
    timeout_triggered = false;
}

int main() {
    stdio_init_all();
    drive.init();
    last_command_time = get_absolute_time();

    char line_buf[64];
    int line_pos = 0;

    while (true) {
        int c = getchar_timeout_us(1000);

        if (c == PICO_ERROR_TIMEOUT) {
            if (!timeout_triggered &&
                absolute_time_diff_us(get_absolute_time(), last_command_time) < 0) {
                int64_t elapsed = absolute_time_diff_us(last_command_time, get_absolute_time()) / 1000;
                if (elapsed > COMMAND_TIMEOUT_MS) {
                    drive.stop();
                    timeout_triggered = true;
                }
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

    drive.deinit();
    return 0;
}
