#ifndef DDR_BNO055_H
#define DDR_BNO055_H

#include <cstdint>

struct ImuData {
    float yaw;
    float pitch;
    float roll;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    bool valid;
};

class BNO055 {
public:
    void init();
    void try_connect();
    ImuData read();
    bool is_connected() const { return connected_; }

private:
    bool connected_ = false;
    bool write_reg(uint8_t reg, uint8_t value);
    uint8_t read_reg(uint8_t reg);
    bool read_bytes(uint8_t reg, uint8_t *buf, uint8_t len);
};

#endif
