#pragma once

#include <driver/gpio.h>

namespace pinout {

// --- I2C IMU (MPU6050) ---
constexpr gpio_num_t I2C_SDA = GPIO_NUM_21;
constexpr gpio_num_t I2C_SCL = GPIO_NUM_22;
constexpr uint32_t I2C_FREQ_HZ = 400000;
constexpr uint8_t MPU6050_ADDR = 0x68;

// --- Left Motor Driver (BTS7960 #1) ---
constexpr gpio_num_t LEFT_RPWM = GPIO_NUM_25;
constexpr gpio_num_t LEFT_LPWM = GPIO_NUM_26;
constexpr gpio_num_t LEFT_EN   = GPIO_NUM_27;  // Tied to R_EN + L_EN

// --- Right Motor Driver (BTS7960 #2) ---
constexpr gpio_num_t RIGHT_RPWM = GPIO_NUM_32;
constexpr gpio_num_t RIGHT_LPWM = GPIO_NUM_33;
constexpr gpio_num_t RIGHT_EN   = GPIO_NUM_14;  // Tied to R_EN + L_EN

// --- Left Quadrature Encoder (JGB37-520 Motor #1) ---
constexpr gpio_num_t LEFT_ENC_A = GPIO_NUM_34;
constexpr gpio_num_t LEFT_ENC_B = GPIO_NUM_35;

// --- Right Quadrature Encoder (JGB37-520 Motor #2) ---
constexpr gpio_num_t RIGHT_ENC_A = GPIO_NUM_18;
constexpr gpio_num_t RIGHT_ENC_B = GPIO_NUM_19;

// --- Status LED ---
constexpr gpio_num_t STATUS_LED = GPIO_NUM_2;

// --- Mechanical Constants (matching CAD & MuJoCo robot.xml) ---
constexpr float WHEEL_RADIUS_M    = 0.0325f;
constexpr float TRACK_WIDTH_M     = 0.17812f;
constexpr float ENCODER_CPR       = 1320.0f;  // 11 PPR * 4x * 30:1 JGB37-520 gearbox
constexpr uint32_t PWM_FREQ_HZ    = 20000;    // 20 kHz silent ultrasonic PWM

}  // namespace pinout
