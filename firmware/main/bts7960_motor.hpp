#pragma once

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_err.h>

class Bts7960Motor {
public:
    Bts7960Motor(
        gpio_num_t rpwm_gpio,
        gpio_num_t lpwm_gpio,
        gpio_num_t en_gpio,
        ledc_channel_t rpwm_ch,
        ledc_channel_t lpwm_ch,
        uint32_t pwm_freq_hz = 20000
    );

    esp_err_t init();
    void set_enabled(bool enable);
    void set_duty(float norm_cmd);  // [-1.0, +1.0]

private:
    gpio_num_t rpwm_gpio_;
    gpio_num_t lpwm_gpio_;
    gpio_num_t en_gpio_;
    ledc_channel_t rpwm_ch_;
    ledc_channel_t lpwm_ch_;
    uint32_t pwm_freq_hz_;
};
