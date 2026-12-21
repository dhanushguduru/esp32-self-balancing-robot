#include "quad_encoder.hpp"

#include <cmath>
#include <esp_log.h>

namespace {
constexpr const char* TAG = "QuadEncoder";
constexpr int PCNT_HIGH_LIMIT = 30000;
constexpr int PCNT_LOW_LIMIT  = -30000;
constexpr float TWO_PI        = 6.28318530718f;
}  // namespace

QuadEncoder::QuadEncoder(gpio_num_t pin_a, gpio_num_t pin_b, float counts_per_rev, float wheel_radius_m, bool invert)
    : pin_a_(pin_a), pin_b_(pin_b), cpr_(counts_per_rev), wheel_radius_m_(wheel_radius_m), invert_(invert) {}

QuadEncoder::~QuadEncoder() {
    if (pcnt_unit_) {
        pcnt_unit_stop(pcnt_unit_);
        pcnt_del_unit(pcnt_unit_);
    }
}

esp_err_t QuadEncoder::init() {
    pcnt_unit_config_t unit_cfg = {};
    unit_cfg.high_limit = PCNT_HIGH_LIMIT;
    unit_cfg.low_limit  = PCNT_LOW_LIMIT;
    unit_cfg.flags.accum_count = true;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &pcnt_unit_));

    pcnt_glitch_filter_config_t filter_cfg = {};
    filter_cfg.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit_, &filter_cfg));

    pcnt_chan_config_t ch_a_cfg = {};
    ch_a_cfg.edge_gpio_num = pin_a_;
    ch_a_cfg.level_gpio_num = pin_b_;
    pcnt_channel_handle_t ch_a = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit_, &ch_a_cfg, &ch_a));

    pcnt_chan_config_t ch_b_cfg = {};
    ch_b_cfg.edge_gpio_num = pin_b_;
    ch_b_cfg.level_gpio_num = pin_a_;
    pcnt_channel_handle_t ch_b = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit_, &ch_b_cfg, &ch_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit_));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit_));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit_));

    ESP_LOGI(TAG, "PCNT quadrature encoder initialized on GPIO %d/%d", pin_a_, pin_b_);
    return ESP_OK;
}

void QuadEncoder::reset() {
    if (pcnt_unit_) pcnt_unit_clear_count(pcnt_unit_);
    total_counts_ = 0;
    last_raw_ = 0;
    pos_m_ = 0.0f;
    vel_ms_ = 0.0f;
}

void QuadEncoder::update(float dt_sec) {
    int raw = 0;
    pcnt_unit_get_count(pcnt_unit_, &raw);
    int delta = raw - last_raw_;
    last_raw_ = raw;
    if (invert_) delta = -delta;

    total_counts_ += delta;
    const float meters_per_count = (TWO_PI * wheel_radius_m_) / cpr_;
    pos_m_ = static_cast<float>(total_counts_) * meters_per_count;
    float inst_vel = (static_cast<float>(delta) * meters_per_count) / dt_sec;
    vel_ms_ = 0.75f * vel_ms_ + 0.25f * inst_vel;
}
