# ESP32 Self-Balancing Robot — ESP-IDF C++20 Firmware

Embedded firmware for the **ESP32 Self-Balancing Robot** written in **C++20** on **ESP-IDF v5.x**, implementing the cascaded **Three Control Loops** architecture inspired by [Build Mode](https://build-mode-ak.com/esp32-self-balancing-robot/).

---

## Live Simulation

<iframe
  src="https://velxio.dev/embed/922ad2ed-e7dd-4067-901d-7539e79b8c3e"
  title="balancer2 - live simulation on Velxio"
  style="width:100%;max-width:960px;aspect-ratio:4/3;border:0;border-radius:8px"
  loading="lazy"
  allowfullscreen
></iframe>

[Open the live simulation on Velxio](https://velxio.dev/embed/922ad2ed-e7dd-4067-901d-7539e79b8c3e).

---

## Hardware Wiring Diagram

<p align="center">
  <img src="../assets/wiring_diagram.png" alt="ESP32 Self-Balancing Robot Wiring Diagram" width="100%"/>
</p>

### GPIO Pinout & Power Connections

| Subsystem | Signal / Rail | ESP32 GPIO | Connected Module | Notes |
| :--- | :--- | :---: | :--- | :--- |
| **IMU (I²C)** | `SDA` / `SCL` | `GPIO21` / `GPIO22` | **MPU6050** | `400 kHz` I²C (`0x68`), `3.3V` logic |
| **Left Driver** | `RPWM` / `LPWM` / `EN` | `GPIO25` / `GPIO26` / `GPIO27` | **BTS7960 #1** | `20 kHz` silent LEDC PWM (`EN` tied to `R_EN + L_EN`) |
| **Right Driver** | `RPWM` / `LPWM` / `EN` | `GPIO32` / `GPIO33` / `GPIO14` | **BTS7960 #2** | `20 kHz` silent LEDC PWM (`EN` tied to `R_EN + L_EN`) |
| **Left Encoder** | `ENC_A` / `ENC_B` | `GPIO34` / `GPIO35` | **JGB37-520 #1** | Hardware `PCNT` 4× quadrature (`1320 CPR`), `3.3V` |
| **Right Encoder** | `ENC_A` / `ENC_B` | `GPIO18` / `GPIO19` | **JGB37-520 #2** | Hardware `PCNT` 4× quadrature (`1320 CPR`), `3.3V` |
| **Power High** | `11.1–12.6V` (`B+`/`B-`) | — | **3S 18650 Pack** → **BTS7960 #1/#2** & **LM2596S `IN`** | Common ground across battery, drivers, regulator, ESP32 |
| **Power Logic** | `5.0V` Regulated | `VIN / 5V` | **LM2596S `OUT+`** → **ESP32** | ESP32 onboard regulator provides `3.3V` for encoders & logic |

---

## Three Control Loops Architecture

| Loop | Frequency | Controller | Inputs | Output |
| :--- | :---: | :--- | :--- | :--- |
| **1. Inner Loop (Attitude)** | `500 Hz` (`2 ms`) | `PD + I` (`BalanceController`) | MPU6050 pitch `θ`, pitch rate `θ̇` | Base wheel drive `u_balance` |
| **2. Middle Loop (Velocity / Pos)** | `100 Hz` (`10 ms`) | `PI + P` | PCNT encoder velocity `v` & position `x` | Dynamic pitch setpoint `θ_sp` (`±8°` max) |
| **3. Outer Loop (Yaw / Heading)** | `50 Hz` (`20 ms`) | `P` | MPU6050 yaw rate `ψ̇` | Differential offset `±Δu` |
| **Safety Cutout** | `500 Hz` | Threshold | `|θ| > 35°` | Disables both `BTS7960` `EN` pins immediately |

---

## Firmware Files

| File | Description |
| :--- | :--- |
| [`main/pin_config.hpp`](main/pin_config.hpp) | All GPIO mappings, wheel radius (`0.0325 m`), encoder CPR (`1320`), and PWM frequency (`20 kHz`) |
| [`main/mpu6050.hpp`](main/mpu6050.hpp) / [`.cpp`](main/mpu6050.cpp) | ESP-IDF `i2c_master` driver, startup gyro bias calibration, complementary pitch filter |
| [`main/bts7960_motor.hpp`](main/bts7960_motor.hpp) / [`.cpp`](main/bts7960_motor.cpp) | `20 kHz` 10-bit LEDC dual-PWM driver with deadzone stiction compensation & enable control |
| [`main/quad_encoder.hpp`](main/quad_encoder.hpp) / [`.cpp`](main/quad_encoder.cpp) | ESP-IDF `pulse_cnt` 4× quadrature decoder with glitch filtering and velocity smoothing |
| [`main/balance_controller.hpp`](main/balance_controller.hpp) / [`.cpp`](main/balance_controller.cpp) | Cascaded 3-loop (`500 Hz / 100 Hz / 50 Hz`) C++20 controller |
| [`main/main.cpp`](main/main.cpp) | Real-time `500 Hz` FreeRTOS `vTaskDelayUntil` control loop & `5 Hz` telemetry logging |

---

## Build, Flash & Monitor (ESP-IDF v5.x)

```bash
git checkout firmware
cd firmware

# Load your ESP-IDF v5.x environment (e.g., . $HOME/esp/esp-idf/export.sh)
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor   # Replace COMx with your ESP32 serial port (e.g., /dev/ttyUSB0)
```
