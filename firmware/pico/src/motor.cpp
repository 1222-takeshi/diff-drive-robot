#include "motor.h"
#include "config.h"

#include <cstdlib>

#include "hardware/pwm.h"
#include "hardware/gpio.h"

Motor::Motor(uint8_t pin_forward, uint8_t pin_reverse)
    : pin_fwd_(pin_forward), pin_rev_(pin_reverse),
      pwm_fwd_(0), pwm_rev_(0), initialized_(false) {}

void Motor::init() {
    gpio_set_function(pin_fwd_, GPIO_FUNC_PWM);
    gpio_set_function(pin_rev_, GPIO_FUNC_PWM);

    pwm_fwd_ = pwm_gpio_to_slice_num(pin_fwd_);
    pwm_rev_ = pwm_gpio_to_slice_num(pin_rev_);

    pwm_set_wrap(pwm_fwd_, PWM_RANGE);
    pwm_set_wrap(pwm_rev_, PWM_RANGE);
    pwm_set_chan_level(pwm_fwd_, pwm_gpio_to_channel(pin_fwd_), 0);
    pwm_set_chan_level(pwm_rev_, pwm_gpio_to_channel(pin_rev_), 0);
    pwm_set_clkdiv_int_frac(pwm_fwd_, 125000000 / (PWM_FREQUENCY * (PWM_RANGE + 1)), 0);
    pwm_set_clkdiv_int_frac(pwm_rev_, 125000000 / (PWM_FREQUENCY * (PWM_RANGE + 1)), 0);
    pwm_set_enabled(pwm_fwd_, true);
    pwm_set_enabled(pwm_rev_, true);

    initialized_ = true;
}

void Motor::set_velocity(int16_t velocity) {
    if (!initialized_) return;

    uint16_t duty = static_cast<uint16_t>(
        (static_cast<int32_t>(abs(velocity)) * MAX_PWM_DUTY) / 255);

    if (velocity > 0) {
        pwm_set_chan_level(pwm_rev_, pwm_gpio_to_channel(pin_rev_), 0);
        pwm_set_chan_level(pwm_fwd_, pwm_gpio_to_channel(pin_fwd_), duty);
    } else if (velocity < 0) {
        pwm_set_chan_level(pwm_fwd_, pwm_gpio_to_channel(pin_fwd_), 0);
        pwm_set_chan_level(pwm_rev_, pwm_gpio_to_channel(pin_rev_), duty);
    } else {
        pwm_set_chan_level(pwm_fwd_, pwm_gpio_to_channel(pin_fwd_), 0);
        pwm_set_chan_level(pwm_rev_, pwm_gpio_to_channel(pin_rev_), 0);
    }
}

void Motor::stop() {
    if (!initialized_) return;
    pwm_set_chan_level(pwm_fwd_, pwm_gpio_to_channel(pin_fwd_), 0);
    pwm_set_chan_level(pwm_rev_, pwm_gpio_to_channel(pin_rev_), 0);
}

void Motor::deinit() {
    if (!initialized_) return;
    stop();
    pwm_set_enabled(pwm_fwd_, false);
    pwm_set_enabled(pwm_rev_, false);
    gpio_set_dir(pin_fwd_, GPIO_OUT);
    gpio_put(pin_fwd_, 0);
    gpio_set_dir(pin_rev_, GPIO_OUT);
    gpio_put(pin_rev_, 0);
    initialized_ = false;
}

DriveSystem::DriveSystem()
    : left_(MOTOR_A_PIN_FORWARD, MOTOR_A_PIN_REVERSE),
      right_(MOTOR_B_PIN_FORWARD, MOTOR_B_PIN_REVERSE) {}

void DriveSystem::init() {
    left_.init();
    right_.init();
}

void DriveSystem::set_velocity(int16_t left, int16_t right) {
    left_.set_velocity(left);
    right_.set_velocity(right);
}

void DriveSystem::stop() {
    left_.stop();
    right_.stop();
}

void DriveSystem::deinit() {
    left_.deinit();
    right_.deinit();
}
