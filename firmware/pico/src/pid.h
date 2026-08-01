#ifndef DDR_PID_H
#define DDR_PID_H

#include <cstdint>

struct PidConfig {
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integral_max;
};

class PidController {
public:
    PidController();
    void configure(const PidConfig &config);
    float compute(float setpoint, float measurement, float dt);
    void reset();

private:
    PidConfig config_;
    float integral_;
    float prev_error_;
    bool first_run_;
};

#endif
