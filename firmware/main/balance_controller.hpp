#pragma once

struct ControlOutput {
    float left_cmd;   // [-1.0, +1.0] normalized PWM duty
    float right_cmd;  // [-1.0, +1.0] normalized PWM duty
    float pitch_setpoint_rad;
    bool fallen;
};

/**
 * Cascaded Three-Control-Loop Architecture (Build Mode style):
 *  1. Inner Loop  (500 Hz): Attitude Pitch PD+I -> forward drive command
 *  2. Middle Loop (100 Hz): Velocity / Position PI -> pitch setpoint angle
 *  3. Outer Loop  ( 50 Hz): Yaw Rate P/D -> differential wheel offset
 */
class BalanceController {
public:
    struct Gains {
        // Inner attitude loop (500 Hz)
        float kp_pitch = 6.20f;
        float ki_pitch = 0.80f;
        float kd_pitch = 0.42f;

        // Middle velocity / position loop (100 Hz)
        float kp_vel   = 0.14f;
        float ki_vel   = 0.08f;
        float kp_pos   = 0.18f;
        float max_tilt_setpoint_rad = 0.14f;  // ~8 deg

        // Outer yaw rate loop (50 Hz)
        float kp_yaw   = 0.12f;

        // Fall safety limit
        float fall_cutoff_rad = 0.610865f;    // 35 deg
    };

    BalanceController() = default;
    void reset();
    void set_targets(float target_vel_ms, float target_yaw_rads);

    ControlOutput step(
        float dt_sec,
        float pitch_rad,
        float pitch_rate_rads,
        float yaw_rate_rads,
        float pos_m,
        float vel_ms
    );

    const Gains& gains() const { return gains_; }
    Gains& mutable_gains() { return gains_; }

private:
    Gains gains_{};
    float target_vel_ms_{0.0f};
    float target_pos_m_{0.0f};
    float target_yaw_rads_{0.0f};

    float pitch_setpoint_rad_{0.0f};
    float pitch_integral_{0.0f};
    float vel_integral_{0.0f};
    float yaw_offset_{0.0f};

    int tick_count_{0};
};
