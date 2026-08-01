#ifndef DDR_ENCODER_H
#define DDR_ENCODER_H

#include <cstdint>

typedef unsigned int uint;

class EncoderPair {
public:
    EncoderPair();
    void init();
    int32_t read_left_and_reset();
    int32_t read_right_and_reset();

private:
    volatile int32_t left_count_;
    volatile int32_t right_count_;
    static EncoderPair *instance_;
    static void gpio_isr(uint gpio, uint32_t events);
};

#endif
