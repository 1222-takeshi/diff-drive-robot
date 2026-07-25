#ifndef DDR_PROTOCOL_H
#define DDR_PROTOCOL_H

#include <cstdint>

struct VelocityCommand {
    int16_t left;
    int16_t right;
    bool valid;
};

VelocityCommand parse_velocity_command(const char *line);

#endif
