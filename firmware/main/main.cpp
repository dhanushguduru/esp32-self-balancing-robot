#include <cmath>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "balance_controller.hpp"
#include "bts7960_motor.hpp"
#include "mpu6050.hpp"
#include "pin_config.hpp"
#include "quad_encoder.hpp"

namespace {
constexpr const char* TAG = "BALANCER_MAIN";
constexpr float CONTROL_DT_SEC = 0.002f;  // 500 Hz
constexpr float RAD_TO_DEG     = 57.2957795f;

struct TelemetryState {
    float pitch_deg{0.0f};
    float vel_ms{0.0f};
    float left_cmd{0.0f};
    float right_cmd{0.0f};
    bool fallen{false};
};

TelemetryState g_telem{};
}  // namespace

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "=== ESP32 Self-Balancing Robot (ESP-IDF C++20) ===");

    gpio_config_t led_cfg = {};
    led_cfg.pin_bit_mask = (1ULL << pinout::STATUS_LED);
    led_cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&led_cfg);

    Mpu6050 imu(pinout::I2C_SDA, pinout::I2C_SCL, pinout::I2C_FREQ_HZ, pinout::MPU6050_ADDR);
    ESP_ERROR_CHECK(imu.init());
    ESP_LOGI(TAG, "Keep robot upright & still for MPU6050 calibration...");
    ESP_ERROR_CHECK(imu.calibrate(400));

    Bts7960Motor left_motor(
        pinout::LEFT_RPWM, pinout::LEFT_LPWM, pinout::LEFT_EN,
        LEDC_CHANNEL_0, LEDC_CHANNEL_1, pinout::PWM_FREQ_HZ);
    Bts7960Motor right_motor(
        pinout::RIGHT_RPWM, pinout::RIGHT_LPWM, pinout::RIGHT_EN,
        LEDC_CHANNEL_2, LEDC_CHANNEL_3, pinout::PWM_FREQ_HZ);
    ESP_ERROR_CHECK(left_motor.init());
    ESP_ERROR_CHECK(right_motor.init());

    QuadEncoder left_enc(pinout::LEFT_ENC_A, pinout::LEFT_ENC_B, pinout::ENCODER_CPR, pinout::WHEEL_RADIUS_M, false);
    QuadEncoder right_enc(pinout::RIGHT_ENC_A, pinout::RIGHT_ENC_B, pinout::ENCODER_CPR, pinout::WHEEL_RADIUS_M, true);
    ESP_ERROR_CHECK(left_enc.init());
    ESP_ERROR_CHECK(right_enc.init());

    BalanceController controller;
    controller.reset();
    left_motor.set_enabled(true);
    right_motor.set_enabled(true);

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(2);  // 500 Hz
    int log_div = 0;

    while (true) {
        vTaskDelayUntil(&last_wake, period_ticks);

        Mpu6050::ImuSample imu_data{};
        if (imu.update(CONTROL_DT_SEC, imu_data) != ESP_OK) {
            left_motor.set_duty(0.0f);
            right_motor.set_duty(0.0f);
            continue;
        }

        left_enc.update(CONTROL_DT_SEC);
        right_enc.update(CONTROL_DT_SEC);

        float avg_pos = 0.5f * (left_enc.position_m() + right_enc.position_m());
        float avg_vel = 0.5f * (left_enc.velocity_ms() + right_enc.velocity_ms());

        ControlOutput cmd = controller.step(
            CONTROL_DT_SEC,
            imu_data.pitch_rad,
            imu_data.pitch_rate_rads,
            imu_data.yaw_rate_rads,
            avg_pos,
            avg_vel
        );

        if (cmd.fallen) {
            left_motor.set_enabled(false);
            right_motor.set_enabled(false);
            gpio_set_level(pinout::STATUS_LED, 1);
        } else {
            left_motor.set_enabled(true);
            right_motor.set_enabled(true);
            left_motor.set_duty(cmd.left_cmd);
            right_motor.set_duty(cmd.right_cmd);
            gpio_set_level(pinout::STATUS_LED, 0);
        }

        g_telem.pitch_deg = imu_data.pitch_rad * RAD_TO_DEG;
        g_telem.vel_ms    = avg_vel;
        g_telem.left_cmd  = cmd.left_cmd;
        g_telem.right_cmd = cmd.right_cmd;
        g_telem.fallen    = cmd.fallen;

        if (++log_div >= 100) {  // 5 Hz telemetry log
            log_div = 0;
            ESP_LOGI(TAG, "pitch=%.2f deg | vel=%.3f m/s | pwm=(%.2f, %.2f) | fallen=%d",
                     g_telem.pitch_deg, g_telem.vel_ms, g_telem.left_cmd, g_telem.right_cmd, g_telem.fallen);
        }
    }
}
