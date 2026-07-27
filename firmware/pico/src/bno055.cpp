#include "bno055.h"
#include "config.h"

#include "hardware/i2c.h"
#include "pico/stdlib.h"

static constexpr uint8_t REG_CHIP_ID = 0x00;
static constexpr uint8_t REG_OPR_MODE = 0x3D;
static constexpr uint8_t REG_EULER_H = 0x1A;
static constexpr uint8_t REG_GYRO_X = 0x14;
static constexpr uint8_t MODE_NDOF = 0x0C;
static constexpr uint8_t CHIP_ID_EXPECTED = 0xA0;

void BNO055::init() {
    i2c_init(i2c0, I2C_BAUD);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    sleep_ms(100);

    uint8_t chip_id = read_reg(REG_CHIP_ID);
    if (chip_id != CHIP_ID_EXPECTED) {
        connected_ = false;
        return;
    }

    write_reg(REG_OPR_MODE, 0x00);
    sleep_ms(20);
    write_reg(REG_OPR_MODE, MODE_NDOF);
    sleep_ms(20);

    connected_ = true;
}

ImuData BNO055::read() {
    ImuData data = {};
    if (!connected_) return data;

    uint8_t euler_buf[6];
    if (read_bytes(REG_EULER_H, euler_buf, 6)) {
        int16_t heading = static_cast<int16_t>(euler_buf[0] | (euler_buf[1] << 8));
        int16_t roll = static_cast<int16_t>(euler_buf[2] | (euler_buf[3] << 8));
        int16_t pitch = static_cast<int16_t>(euler_buf[4] | (euler_buf[5] << 8));
        data.yaw = heading / 16.0f;
        data.roll = roll / 16.0f;
        data.pitch = pitch / 16.0f;
    } else {
        return data;
    }

    uint8_t gyro_buf[6];
    if (read_bytes(REG_GYRO_X, gyro_buf, 6)) {
        int16_t gx = static_cast<int16_t>(gyro_buf[0] | (gyro_buf[1] << 8));
        int16_t gy = static_cast<int16_t>(gyro_buf[2] | (gyro_buf[3] << 8));
        int16_t gz = static_cast<int16_t>(gyro_buf[4] | (gyro_buf[5] << 8));
        data.gyro_x = gx / 16.0f;
        data.gyro_y = gy / 16.0f;
        data.gyro_z = gz / 16.0f;
    } else {
        return data;
    }

    data.valid = true;
    return data;
}

bool BNO055::write_reg(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return i2c_write_blocking(i2c0, BNO055_ADDR, buf, 2, false) == 2;
}

uint8_t BNO055::read_reg(uint8_t reg) {
    uint8_t value = 0;
    i2c_write_blocking(i2c0, BNO055_ADDR, &reg, 1, true);
    i2c_read_blocking(i2c0, BNO055_ADDR, &value, 1, false);
    return value;
}

bool BNO055::read_bytes(uint8_t reg, uint8_t *buf, uint8_t len) {
    if (i2c_write_blocking(i2c0, BNO055_ADDR, &reg, 1, true) != 1) return false;
    return i2c_read_blocking(i2c0, BNO055_ADDR, buf, len, false) == len;
}
