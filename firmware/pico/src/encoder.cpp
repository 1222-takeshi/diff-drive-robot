#include "encoder.h"
#include "config.h"

#include "hardware/gpio.h"
#include "hardware/sync.h"

EncoderPair *EncoderPair::instance_ = nullptr;

EncoderPair::EncoderPair() : left_count_(0), right_count_(0) {
    instance_ = this;
}

void EncoderPair::init() {
    gpio_init(ENCODER_LEFT_PIN);
    gpio_set_dir(ENCODER_LEFT_PIN, GPIO_IN);
    gpio_pull_up(ENCODER_LEFT_PIN);

    gpio_init(ENCODER_RIGHT_PIN);
    gpio_set_dir(ENCODER_RIGHT_PIN, GPIO_IN);
    gpio_pull_up(ENCODER_RIGHT_PIN);

    gpio_set_irq_enabled_with_callback(
        ENCODER_LEFT_PIN, GPIO_IRQ_EDGE_RISE, true, &EncoderPair::gpio_isr);
    gpio_set_irq_enabled_with_callback(
        ENCODER_RIGHT_PIN, GPIO_IRQ_EDGE_RISE, true, &EncoderPair::gpio_isr);
}

int32_t EncoderPair::read_left_and_reset() {
    uint32_t irq = save_and_disable_interrupts();
    int32_t val = left_count_;
    left_count_ = 0;
    restore_interrupts(irq);
    return val;
}

int32_t EncoderPair::read_right_and_reset() {
    uint32_t irq = save_and_disable_interrupts();
    int32_t val = right_count_;
    right_count_ = 0;
    restore_interrupts(irq);
    return val;
}

void EncoderPair::gpio_isr(uint gpio, uint32_t events) {
    if (!instance_) return;
    if (gpio == ENCODER_LEFT_PIN) {
        instance_->left_count_++;
    } else if (gpio == ENCODER_RIGHT_PIN) {
        instance_->right_count_++;
    }
}
