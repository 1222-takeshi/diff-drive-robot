#ifndef DDR_DIRECTION_GATE_H
#define DDR_DIRECTION_GATE_H

#include <cstdint>

// Direction-reversal dwell (direction_reversal_stop_ms).
//
// Feed the requested signed output of one wheel through apply() once per
// control step. The returned value is what may be applied to the motor.
// When the requested direction reverses relative to the direction the
// wheel was last driven in, the gate returns 0 until the applied output
// has been zero for at least dwell_ms, so a spinning wheel is never
// driven in the opposite direction without a stop in between
// (no plug braking). Requests in the same direction, and requests to
// stop, pass through without added delay.
//
// Time is supplied by the caller in milliseconds; differences are
// computed on uint32_t so wraparound is harmless for intervals far
// below 2^31 ms.
class DirectionGate {
public:
    explicit DirectionGate(uint32_t dwell_ms);

    int16_t apply(int16_t requested, uint32_t now_ms);

    // Tell the gate the output was forced to zero outside apply()
    // (e.g. the command watchdog stopped the drive). The dwell for a
    // later reversal is then measured from that stop, not from the
    // next apply() call.
    void notify_stopped(uint32_t now_ms);

    void reset();

private:
    static int sign_of(int16_t value) {
        return (value > 0) ? 1 : ((value < 0) ? -1 : 0);
    }

    uint32_t dwell_ms_;
    int last_dir_;            // Sign of the most recent non-zero applied output (0 = none).
    bool driving_;            // The previously applied output was non-zero.
    bool zero_since_valid_;   // zero_since_ms_ holds a valid timestamp.
    uint32_t zero_since_ms_;  // When the applied output last became zero.
};

#endif
