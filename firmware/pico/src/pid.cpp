#include "pid.h"

PidController::PidController()
    : config_{1.0f, 0.5f, 0.0f, -1.0f, 1.0f, 2.0f},
      integral_(0.0f), prev_measurement_(0.0f), first_run_(true) {}

void PidController::configure(const PidConfig &config) {
    config_ = config;
    reset();
}

float PidController::compute(float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) return 0.0f;

    float error = setpoint - measurement;

    integral_ += error * dt;
    if (integral_ > config_.integral_max) integral_ = config_.integral_max;
    if (integral_ < -config_.integral_max) integral_ = -config_.integral_max;

    float derivative = 0.0f;
    if (!first_run_) {
        derivative = -(measurement - prev_measurement_) / dt;
    }
    first_run_ = false;
    prev_measurement_ = measurement;

    float output = config_.kp * error + config_.ki * integral_ + config_.kd * derivative;

    if (output > config_.output_max) output = config_.output_max;
    if (output < config_.output_min) output = config_.output_min;

    return output;
}

void PidController::reset() {
    integral_ = 0.0f;
    prev_measurement_ = 0.0f;
    first_run_ = true;
}
