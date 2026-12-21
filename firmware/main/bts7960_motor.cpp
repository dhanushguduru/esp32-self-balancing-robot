#include "bts7960_motor.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr ledc_timer_t PWM_TIMER    = LEDC_TIMER_0;
constexpr ledc_mode_t  PWM_MODE     = LEDC_HIGH_SPEED_MODE;
constexpr ledc_timer_bit_t PWM_RES  = LEDC_TIMER_10_BIT;
constexpr uint32_t MAX_DUTY         = (1U << 10) - 1U;  // 1023
constexpr float DEADZONE_COMP       = 0.04f;            // Stiction compensation
}  // namespace

Bts7960Motor::Bts7960Motor(
    gpio_num_t rpwm_gpio,
    gpio_num_t lpwm_gpio,
    gpio_num_t en_gpio,
    ledc_channel_t rpwm_ch,
    ledc_channel_t lpwm_ch,
    uint32_t pwm_freq_hz)
    : rpwm_gpio_(rpwm_gpio),
      lpwm_gpio_(lpwm_gpio),
      en_gpio_(en_gpio),
      rpwm_ch_(rpwm_ch),
      lpwm_ch_(lpwm_ch),
      pwm_freq_hz_(pwm_freq_hz) {}

esp_err_t Bts7960Motor::init() {
    static bool timer_configured = false;
    if (!timer_configured) {
        ledc_timer_config_t timer_cfg = {};
        timer_cfg.speed_mode = PWM_MODE;
        timer_cfg.duty_resolution = PWM_RES;
        timer_cfg.timer_num = PWM_TIMER;
        timer_cfg.freq_hz = pwm_freq_hz_;
        timer_cfg.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));
        timer_configured = true;
    }

    auto cfg_ch = [&](gpio_num_t gpio, ledc_channel_t ch) -> esp_err_t {
        ledc_channel_config_t c = {};
        c.gpio_num = gpio;
        c.speed_mode = PWM_MODE;
        c.channel = ch;
        c.intr_type = LEDC_INTR_DISABLE;
        c.timer_sel = PWM_TIMER;
        c.duty = 0;
        c.hpoint = 0;
        return ledc_channel_config(&c);
    };

    ESP_ERROR_CHECK(cfg_ch(rpwm_gpio_, rpwm_ch_));
    ESP_ERROR_CHECK(cfg_ch(lpwm_gpio_, lpwm_ch_));

    gpio_config_t en_cfg = {};
    en_cfg.pin_bit_mask = (1ULL << en_gpio_);
    en_cfg.mode = GPIO_MODE_OUTPUT;
    en_cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&en_cfg));
    set_enabled(false);
    return ESP_OK;
}

void Bts7960Motor::set_enabled(bool enable) {
    gpio_set_level(en_gpio_, enable ? 1 : 0);
    if (!enable) set_duty(0.0f);
}

void Bts7960Motor::set_duty(float norm_cmd) {
    float cmd = std::clamp(norm_cmd, -1.0f, 1.0f);
    float mag = std::abs(cmd);
    if (mag < 0.005f) {
        ledc_set_duty(PWM_MODE, rpwm_ch_, 0);
        ledc_set_duty(PWM_MODE, lpwm_ch_, 0);
    } else {
        float scaled = std::min(1.0f, DEADZONE_COMP + (1.0f - DEADZONE_COMP) * mag);
        uint32_t duty = static_cast<uint32_t>(scaled * MAX_DUTY);
        if (cmd > 0.0f) {
            ledc_set_duty(PWM_MODE, rpwm_ch_, duty);
            ledc_set_duty(PWM_MODE, lpwm_ch_, 0);
        } else {
            ledc_set_duty(PWM_MODE, rpwm_ch_, 0);
            ledc_set_duty(PWM_MODE, lpwm_ch_, duty);
        }
    }
    ledc_update_duty(PWM_MODE, rpwm_ch_);
    ledc_update_duty(PWM_MODE, lpwm_ch_);
}
