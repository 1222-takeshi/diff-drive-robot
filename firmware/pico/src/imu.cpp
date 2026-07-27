#include "imu.h"
#include "config.h"

#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include <cmath>

static constexpr uint8_t LSM6DS33_ADDR = 0x6B;
static constexpr uint8_t LIS3MDL_ADDR = 0x1E;

static constexpr uint8_t LSM6DS33_WHO_AM_I = 0x0F;
static constexpr uint8_t LSM6DS33_CTRL1_XL = 0x10;
static constexpr uint8_t LSM6DS33_CTRL2_G = 0x11;
static constexpr uint8_t LSM6DS33_OUTX_L_G = 0x22;
static constexpr uint8_t LSM6DS33_ID = 0x69;

static constexpr uint8_t LIS3MDL_WHO_AM_I = 0x0F;
static constexpr uint8_t LIS3MDL_CTRL_REG1 = 0x20;
static constexpr uint8_t LIS3MDL_CTRL_REG2 = 0x21;
static constexpr uint8_t LIS3MDL_CTRL_REG3 = 0x22;
static constexpr uint8_t LIS3MDL_OUT_X_L = 0x28;
static constexpr uint8_t LIS3MDL_ID = 0x3D;

static constexpr uint32_t I2C_TIMEOUT_US = 5000;
static constexpr float GYRO_SCALE = 0.00875f;
static constexpr float ALPHA = 0.98f;

void IMU::init() {
    i2c_init(i2c0, I2C_BAUD);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    sleep_ms(100);
    try_connect();
}

void IMU::try_connect() {
    if (init_lsm6ds33() && init_lis3mdl()) {
        connected_ = true;
        last_time_us_ = static_cast<float>(time_us_32());
    } else {
        connected_ = false;
    }
}

bool IMU::init_lsm6ds33() {
    if (read_reg(LSM6DS33_ADDR, LSM6DS33_WHO_AM_I) != LSM6DS33_ID) return false;
    if (!write_reg(LSM6DS33_ADDR, LSM6DS33_CTRL1_XL, 0x60)) return false;
    if (!write_reg(LSM6DS33_ADDR, LSM6DS33_CTRL2_G, 0x60)) return false;
    return true;
}

bool IMU::init_lis3mdl() {
    if (read_reg(LIS3MDL_ADDR, LIS3MDL_WHO_AM_I) != LIS3MDL_ID) return false;
    if (!write_reg(LIS3MDL_ADDR, LIS3MDL_CTRL_REG1, 0x70)) return false;
    if (!write_reg(LIS3MDL_ADDR, LIS3MDL_CTRL_REG2, 0x00)) return false;
    if (!write_reg(LIS3MDL_ADDR, LIS3MDL_CTRL_REG3, 0x00)) return false;
    return true;
}

ImuData IMU::read() {
    ImuData data = {};
    if (!connected_) return data;

    float gx, gy, gz;
    if (!read_gyro(&gx, &gy, &gz)) {
        connected_ = false;
        return data;
    }

    float mx, my, mz;
    if (!read_mag(&mx, &my, &mz)) {
        connected_ = false;
        return data;
    }

    float now_us = static_cast<float>(time_us_32());
    float dt = (now_us - last_time_us_) / 1000000.0f;
    last_time_us_ = now_us;

    if (dt > 0.0f && dt < 1.0f) {
        float gyro_yaw = yaw_ + gz * dt;
        float mag_yaw = compute_yaw_from_mag(mx, my, mz);

        float diff = mag_yaw - gyro_yaw;
        while (diff > 180.0f) diff -= 360.0f;
        while (diff < -180.0f) diff += 360.0f;

        yaw_ = gyro_yaw + ALPHA * diff * 0.02f;
        while (yaw_ > 360.0f) yaw_ -= 360.0f;
        while (yaw_ < 0.0f) yaw_ += 360.0f;
    }

    data.yaw = yaw_;
    data.gyro_x = gx;
    data.gyro_y = gy;
    data.gyro_z = gz;
    data.pitch = 0.0f;
    data.roll = 0.0f;
    data.valid = true;
    return data;
}

bool IMU::read_gyro(float *gx, float *gy, float *gz) {
    uint8_t buf[6];
    if (!read_bytes(LSM6DS33_ADDR, LSM6DS33_OUTX_L_G, buf, 6)) return false;
    int16_t rx = static_cast<int16_t>(buf[0] | (buf[1] << 8));
    int16_t ry = static_cast<int16_t>(buf[2] | (buf[3] << 8));
    int16_t rz = static_cast<int16_t>(buf[4] | (buf[5] << 8));
    *gx = rx * GYRO_SCALE;
    *gy = ry * GYRO_SCALE;
    *gz = rz * GYRO_SCALE;
    return true;
}

bool IMU::read_mag(float *mx, float *my, float *mz) {
    uint8_t buf[6];
    if (!read_bytes(LIS3MDL_ADDR, LIS3MDL_OUT_X_L | 0x80, buf, 6)) return false;
    int16_t rx = static_cast<int16_t>(buf[0] | (buf[1] << 8));
    int16_t ry = static_cast<int16_t>(buf[2] | (buf[3] << 8));
    int16_t rz = static_cast<int16_t>(buf[4] | (buf[5] << 8));
    *mx = static_cast<float>(rx);
    *my = static_cast<float>(ry);
    *mz = static_cast<float>(rz);
    return true;
}

float IMU::compute_yaw_from_mag(float mx, float my, float mz) {
    (void)mz;
    float yaw = atan2f(-my, mx) * 180.0f / M_PI;
    if (yaw < 0.0f) yaw += 360.0f;
    return yaw;
}

bool IMU::write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return i2c_write_timeout_us(i2c0, addr, buf, 2, false, I2C_TIMEOUT_US) == 2;
}

uint8_t IMU::read_reg(uint8_t addr, uint8_t reg) {
    uint8_t value = 0;
    if (i2c_write_timeout_us(i2c0, addr, &reg, 1, true, I2C_TIMEOUT_US) != 1) return 0;
    if (i2c_read_timeout_us(i2c0, addr, &value, 1, false, I2C_TIMEOUT_US) != 1) return 0;
    return value;
}

bool IMU::read_bytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
    if (i2c_write_timeout_us(i2c0, addr, &reg, 1, true, I2C_TIMEOUT_US) != 1) return false;
    return i2c_read_timeout_us(i2c0, addr, buf, len, false, I2C_TIMEOUT_US) == len;
}
