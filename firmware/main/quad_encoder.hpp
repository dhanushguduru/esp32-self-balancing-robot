#pragma once

#include <cstdint>
#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_err.h>

class QuadEncoder {
public:
    QuadEncoder(gpio_num_t pin_a, gpio_num_t pin_b, float counts_per_rev, float wheel_radius_m, bool invert = false);
    ~QuadEncoder();

    esp_err_t init();
    void update(float dt_sec);

    float position_m() const { return pos_m_; }
    float velocity_ms() const { return vel_ms_; }
    int64_t total_counts() const { return total_counts_; }
    void reset();

private:
    gpio_num_t pin_a_;
    gpio_num_t pin_b_;
    float cpr_;
    float wheel_radius_m_;
    bool invert_;

    pcnt_unit_handle_t pcnt_unit_{nullptr};
    int64_t total_counts_{0};
    int last_raw_{0};
    float pos_m_{0.0f};
    float vel_ms_{0.0f};
};
