#include "protocol.h"
#include <cstdlib>
#include <cstring>

static constexpr int16_t VEL_MIN = -255;
static constexpr int16_t VEL_MAX = 255;

VelocityCommand parse_velocity_command(const char *line) {
    VelocityCommand cmd = {0, 0, false};

    if (line == nullptr) return cmd;

    if (strncmp(line, "VEL ", 4) != 0) return cmd;

    const char *args = line + 4;
    char *end = nullptr;

    long left = strtol(args, &end, 10);
    if (end == args) return cmd;

    args = end;
    long right = strtol(args, &end, 10);
    if (end == args) return cmd;

    if (left < VEL_MIN || left > VEL_MAX) return cmd;
    if (right < VEL_MIN || right > VEL_MAX) return cmd;

    cmd.left = static_cast<int16_t>(left);
    cmd.right = static_cast<int16_t>(right);
    cmd.valid = true;
    return cmd;
}
