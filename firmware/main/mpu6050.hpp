#pragma once

#include <cstdint>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_err.h>

class Mpu6050 {
public:
    struct ImuSample {
        float pitch_rad;
        float pitch_rate_rads;
        float yaw_rate_rads;
    };

    Mpu6050(gpio_num_t sda, gpio_num_t scl, uint32_t freq_hz, uint8_t i2c_addr = 0x68);
    ~Mpu6050();

    esp_err_t init();
    esp_err_t calibrate(int samples = 400);
    esp_err_t update(float dt_sec, ImuSample& out);

private:
    esp_err_t write_reg(uint8_t reg, uint8_t val);
    esp_err_t read_regs(uint8_t start_reg, uint8_t* buf, size_t len);

    gpio_num_t sda_;
    gpio_num_t scl_;
    uint32_t freq_hz_;
    uint8_t addr_;

    i2c_master_bus_handle_t bus_handle_{nullptr};
    i2c_master_dev_handle_t dev_handle_{nullptr};

    float gyro_y_bias_{0.0f};
    float gyro_z_bias_{0.0f};
    float pitch_est_{0.0f};
    bool initialized_{false};
};
