#ifndef DDR_PROTOCOL_H
#define DDR_PROTOCOL_H

#include <cstdint>

struct VelocityCommand {
    int16_t left;
    int16_t right;
    bool valid;
};

VelocityCommand parse_velocity_command(const char *line);

// Encoder diagnostic commands (issue #225). While the diagnostic is
// active the motor output stays disabled and the encoders accumulate
// pulses for readout, so the pulses per revolution can be measured
// with the motor power off.
enum class DiagCommand {
    kNone,
    kOn,
    kOff,
    kZero,
    kRead,
};

// Parse a diagnostic command line ("DIAG ON", "DIAG OFF",
// "DIAG ZERO", "DIAG READ"). Returns DiagCommand::kNone for any
// other line, including VEL lines and malformed DIAG lines.
DiagCommand parse_diag_command(const char *line);

#endif
