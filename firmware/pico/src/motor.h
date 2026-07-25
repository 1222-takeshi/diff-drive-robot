#ifndef DDR_MOTOR_H
#define DDR_MOTOR_H

#include <cstdint>

class Motor {
public:
    Motor(uint8_t pin_forward, uint8_t pin_reverse);
    void init();
    void set_velocity(int16_t velocity);
    void stop();
    void deinit();

private:
    uint8_t pin_fwd_;
    uint8_t pin_rev_;
    uint8_t pwm_fwd_;
    uint8_t pwm_rev_;
    bool initialized_;
};

class DriveSystem {
public:
    DriveSystem();
    void init();
    void set_velocity(int16_t left, int16_t right);
    void stop();
    void deinit();

private:
    Motor left_;
    Motor right_;
};

#endif
