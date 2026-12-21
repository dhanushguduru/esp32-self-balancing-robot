#include "mpu6050.hpp"

#include <cmath>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr const char* TAG = "MPU6050";
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

constexpr float ACCEL_LSB_PER_G   = 16384.0f;  // +-2g
constexpr float GYRO_LSB_PER_DPS  = 65.5f;     // +-500 deg/s
constexpr float DEG_TO_RAD        = 0.017453292519943295f;
constexpr float COMP_ALPHA        = 0.992f;    // Complementary filter weight
}  // namespace

Mpu6050::Mpu6050(gpio_num_t sda, gpio_num_t scl, uint32_t freq_hz, uint8_t i2c_addr)
    : sda_(sda), scl_(scl), freq_hz_(freq_hz), addr_(i2c_addr) {}

Mpu6050::~Mpu6050() {
    if (dev_handle_) i2c_master_bus_rm_device(dev_handle_);
    if (bus_handle_) i2c_del_master_bus(bus_handle_);
}

esp_err_t Mpu6050::write_reg(uint8_t reg, uint8_t val) {
    uint8_t payload[2] = {reg, val};
    return i2c_master_transmit(dev_handle_, payload, sizeof(payload), 20);
}

esp_err_t Mpu6050::read_regs(uint8_t start_reg, uint8_t* buf, size_t len) {
    return i2c_master_transmit_receive(dev_handle_, &start_reg, 1, buf, len, 20);
}

esp_err_t Mpu6050::init() {
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = sda_;
    bus_cfg.scl_io_num = scl_;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;

    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle_));

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr_;
    dev_cfg.scl_speed_hz = freq_hz_;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle_, &dev_cfg, &dev_handle_));

    // Wake up MPU6050 (PLL with X-axis gyro ref), 1kHz sample rate, DLPF ~42 Hz
    ESP_ERROR_CHECK(write_reg(REG_PWR_MGMT_1, 0x01));
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_ERROR_CHECK(write_reg(REG_SMPLRT_DIV, 0x01));    // 500 Hz
    ESP_ERROR_CHECK(write_reg(REG_CONFIG, 0x03));        // DLPF 44Hz/42Hz
    ESP_ERROR_CHECK(write_reg(REG_GYRO_CONFIG, 0x08));   // +-500 dps
    ESP_ERROR_CHECK(write_reg(REG_ACCEL_CONFIG, 0x00));  // +-2g

    initialized_ = true;
    ESP_LOGI(TAG, "MPU6050 initialized at 0x%02X (%lu Hz)", addr_, static_cast<unsigned long>(freq_hz_));
    return ESP_OK;
}

esp_err_t Mpu6050::calibrate(int samples) {
    if (!initialized_) return ESP_ERR_INVALID_STATE;
    double sum_gy = 0.0;
    double sum_gz = 0.0;
    double sum_pitch = 0.0;

    uint8_t raw[14] = {};
    for (int i = 0; i < samples; ++i) {
        if (read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw)) == ESP_OK) {
            int16_t ax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
            int16_t az = static_cast<int16_t>((raw[4] << 8) | raw[5]);
            int16_t gy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
            int16_t gz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

            float ax_g = static_cast<float>(ax) / ACCEL_LSB_PER_G;
            float az_g = static_cast<float>(az) / ACCEL_LSB_PER_G;
            sum_pitch += std::atan2(ax_g, az_g);
            sum_gy += (static_cast<float>(gy) / GYRO_LSB_PER_DPS) * DEG_TO_RAD;
            sum_gz += (static_cast<float>(gz) / GYRO_LSB_PER_DPS) * DEG_TO_RAD;
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }

    gyro_y_bias_ = static_cast<float>(sum_gy / samples);
    gyro_z_bias_ = static_cast<float>(sum_gz / samples);
    pitch_est_   = static_cast<float>(sum_pitch / samples);
    ESP_LOGI(TAG, "Calibrated: gy_bias=%.4f, gz_bias=%.4f, init_pitch=%.2f deg",
             gyro_y_bias_, gyro_z_bias_, pitch_est_ / DEG_TO_RAD);
    return ESP_OK;
}

esp_err_t Mpu6050::update(float dt_sec, ImuSample& out) {
    uint8_t raw[14] = {};
    esp_err_t err = read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    int16_t ax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    int16_t az = static_cast<int16_t>((raw[4] << 8) | raw[5]);
    int16_t gy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
    int16_t gz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

    float ax_g = static_cast<float>(ax) / ACCEL_LSB_PER_G;
    float az_g = static_cast<float>(az) / ACCEL_LSB_PER_G;
    float acc_pitch = std::atan2(ax_g, az_g);

    float gy_rads = (static_cast<float>(gy) / GYRO_LSB_PER_DPS) * DEG_TO_RAD - gyro_y_bias_;
    float gz_rads = (static_cast<float>(gz) / GYRO_LSB_PER_DPS) * DEG_TO_RAD - gyro_z_bias_;

    // Complementary filter: high-pass gyro integration + low-pass accelerometer gravity
    pitch_est_ = COMP_ALPHA * (pitch_est_ + gy_rads * dt_sec) + (1.0f - COMP_ALPHA) * acc_pitch;

    out.pitch_rad = pitch_est_;
    out.pitch_rate_rads = gy_rads;
    out.yaw_rate_rads = gz_rads;
    return ESP_OK;
}
