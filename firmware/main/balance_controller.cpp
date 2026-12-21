#include "balance_controller.hpp"

#include <algorithm>
#include <cmath>

void BalanceController::reset() {
    pitch_setpoint_rad_ = 0.0f;
    pitch_integral_ = 0.0f;
    vel_integral_ = 0.0f;
    yaw_offset_ = 0.0f;
    target_pos_m_ = 0.0f;
    tick_count_ = 0;
}

void BalanceController::set_targets(float target_vel_ms, float target_yaw_rads) {
    target_vel_ms_ = target_vel_ms;
    target_yaw_rads_ = target_yaw_rads;
}

ControlOutput BalanceController::step(
    float dt_sec,
    float pitch_rad,
    float pitch_rate_rads,
    float yaw_rate_rads,
    float pos_m,
    float vel_ms) {

    ControlOutput out{};
    if (std::abs(pitch_rad) > gains_.fall_cutoff_rad) {
        out.fallen = true;
        out.left_cmd = 0.0f;
        out.right_cmd = 0.0f;
        pitch_integral_ = 0.0f;
        vel_integral_ = 0.0f;
        return out;
    }

    ++tick_count_;

    // --- Loop 2 (Middle, 100 Hz = every 5 ticks at 500 Hz): Velocity & Position -> Pitch Setpoint ---
    if (tick_count_ % 5 == 0) {
        const float dt_mid = dt_sec * 5.0f;
        target_pos_m_ += target_vel_ms_ * dt_mid;
        float vel_err = target_vel_ms_ - vel_ms;
        float pos_err = (std::abs(target_vel_ms_) < 0.01f) ? (target_pos_m_ - pos_m) : 0.0f;

        vel_integral_ = std::clamp(vel_integral_ + vel_err * dt_mid, -1.5f, 1.5f);
        float raw_sp = gains_.kp_vel * vel_err + gains_.ki_vel * vel_integral_ + gains_.kp_pos * pos_err;
        pitch_setpoint_rad_ = std::clamp(raw_sp, -gains_.max_tilt_setpoint_rad, gains_.max_tilt_setpoint_rad);
    }

    // --- Loop 3 (Outer, 50 Hz = every 10 ticks at 500 Hz): Yaw Rate -> Differential Offset ---
    if (tick_count_ % 10 == 0) {
        float yaw_err = target_yaw_rads_ - yaw_rate_rads;
        yaw_offset_ = std::clamp(gains_.kp_yaw * yaw_err, -0.35f, 0.35f);
    }

    // --- Loop 1 (Inner, 500 Hz): Attitude Pitch PD+I ---
    float pitch_err = pitch_rad - pitch_setpoint_rad_;
    pitch_integral_ = std::clamp(pitch_integral_ + pitch_err * dt_sec, -0.25f, 0.25f);
    float u_balance = gains_.kp_pitch * pitch_err
                    + gains_.ki_pitch * pitch_integral_
                    + gains_.kd_pitch * pitch_rate_rads;

    out.left_cmd  = std::clamp(u_balance - yaw_offset_, -1.0f, 1.0f);
    out.right_cmd = std::clamp(u_balance + yaw_offset_, -1.0f, 1.0f);
    out.pitch_setpoint_rad = pitch_setpoint_rad_;
    out.fallen = false;
    return out;
}
