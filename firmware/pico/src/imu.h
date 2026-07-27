#ifndef DDR_IMU_H
#define DDR_IMU_H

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

class IMU {
public:
    void init();
    void try_connect();
    ImuData read();
    bool is_connected() const { return connected_; }

private:
    bool connected_ = false;
    float yaw_ = 0.0f;
    float last_time_us_ = 0.0f;

    bool init_lsm6ds33();
    bool init_lis3mdl();
    bool read_gyro(float *gx, float *gy, float *gz);
    bool read_mag(float *mx, float *my, float *mz);
    float compute_yaw_from_mag(float mx, float my, float mz);

    bool write_reg(uint8_t addr, uint8_t reg, uint8_t value);
    uint8_t read_reg(uint8_t addr, uint8_t reg);
    bool read_bytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len);
};

#endif
