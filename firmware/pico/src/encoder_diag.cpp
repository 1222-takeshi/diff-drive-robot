#include "encoder_diag.h"

EncoderDiag::EncoderDiag()
    : active_(false), left_total_(0), right_total_(0) {}

void EncoderDiag::enter() {
    active_ = true;
    left_total_ = 0;
    right_total_ = 0;
}

void EncoderDiag::exit() {
    active_ = false;
}

bool EncoderDiag::active() const {
    return active_;
}

void EncoderDiag::zero() {
    left_total_ = 0;
    right_total_ = 0;
}

void EncoderDiag::add(int32_t left_pulses, int32_t right_pulses) {
    if (!active_) return;
    left_total_ += left_pulses;
    right_total_ += right_pulses;
}

int32_t EncoderDiag::left_total() const {
    return left_total_;
}

int32_t EncoderDiag::right_total() const {
    return right_total_;
}
