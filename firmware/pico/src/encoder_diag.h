#ifndef DDR_ENCODER_DIAG_H
#define DDR_ENCODER_DIAG_H

#include <cstdint>

// Cumulative pulse counter for the encoder diagnostic (issue #225).
//
// While the diagnostic is active the motor output stays disabled and
// the per-cycle pulse deltas that the control loop reads from the
// encoders are fed into add() instead of the RPM calculation, so a
// wheel turned by hand with the motor power off accumulates its
// rising-edge count here. The totals are cleared by enter() and
// zero() and stay readable after exit(). add() is a no-op while the
// diagnostic is inactive, so normal control can never accumulate
// counts by accident.
class EncoderDiag {
public:
    EncoderDiag();

    // Enter the diagnostic and start counting from zero.
    void enter();
    // Leave the diagnostic. The totals stay readable afterwards.
    void exit();
    bool active() const;

    // Clear both totals (used to re-zero between hand turns).
    void zero();

    // Accumulate one control cycle's worth of pulses.
    void add(int32_t left_pulses, int32_t right_pulses);

    int32_t left_total() const;
    int32_t right_total() const;

private:
    bool active_;
    int32_t left_total_;
    int32_t right_total_;
};

#endif
