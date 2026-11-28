#include "direction_gate.h"

DirectionGate::DirectionGate(uint32_t dwell_ms)
    : dwell_ms_(dwell_ms), last_dir_(0), driving_(false),
      zero_since_valid_(false), zero_since_ms_(0) {}

int16_t DirectionGate::apply(int16_t requested, uint32_t now_ms) {
    int req_dir = sign_of(requested);

    if (req_dir == 0) {
        if (driving_) {
            zero_since_ms_ = now_ms;
            zero_since_valid_ = true;
            driving_ = false;
        }
        return 0;
    }

    if (last_dir_ != 0 && req_dir != last_dir_) {
        // Direction reversal: the output must stay zero for dwell_ms
        // before the wheel may be driven the other way.
        if (!zero_since_valid_) {
            zero_since_ms_ = now_ms;
            zero_since_valid_ = true;
            driving_ = false;
        }
        if (now_ms - zero_since_ms_ < dwell_ms_) {
            return 0;
        }
    }

    last_dir_ = req_dir;
    driving_ = true;
    zero_since_valid_ = false;
    return requested;
}

void DirectionGate::notify_stopped(uint32_t now_ms) {
    if (driving_) {
        zero_since_ms_ = now_ms;
        zero_since_valid_ = true;
        driving_ = false;
    }
}

void DirectionGate::reset() {
    last_dir_ = 0;
    driving_ = false;
    zero_since_valid_ = false;
    zero_since_ms_ = 0;
}
