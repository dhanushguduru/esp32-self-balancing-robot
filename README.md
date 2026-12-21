<p align="center">
  <img src="assets/banner.png" alt="ESP32 Self-Balancing Robot Banner" width="100%"/>
</p>

<p align="center">
  <a href="https://dhanushguduru.github.io/esp32-self-balancing-robot/"><img src="https://img.shields.io/badge/%E2%96%B6%20Launch%20Live%20Simulation-MuJoCo%20in%20Browser-brightgreen?style=for-the-badge" alt="Launch Live MuJoCo Simulation in Browser"/></a>
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-green.svg" alt="License: MIT"/></a>
  <img src="https://img.shields.io/badge/CAD-Autodesk%20Fusion%20360-orange.svg" alt="Fusion 360"/>
  <img src="https://img.shields.io/badge/Physics-MuJoCo%204.2-blueviolet.svg" alt="MuJoCo 4.2"/>
  <img src="https://img.shields.io/badge/Material-PLA%20(1.24%20g%2Fcm%C2%B3)-blue.svg" alt="PLA"/>
  <img src="https://img.shields.io/badge/Fasteners-M3%20SHCS%20%2B%20Hex%20Nuts-informational.svg" alt="M3 Hardware"/>
</p>

# ESP32 Self-Balancing Robot

An open-source, 3D-printable two-wheeled **ESP32 Self-Balancing Robot** featuring a stacked 3-tier modular chassis, **support-free FDM DFM geometry**, **captive M3 hex-nut & socket-head fastener pockets**, native parametric **Autodesk Fusion 360 CAD** (`.f3d`, `.step`, `.stl`, `.3mf`), and a full **MuJoCo 4.2 LQR physics simulation**.

---

## MuJoCo Simulation Showcase

<p align="center">
  <img src="assets/sim_balance.gif" alt="MuJoCo LQR Self-Balancing & Disturbance Recovery" width="85%"/>
</p>

> **Closed-loop LQR demo:** Recovers from a **6° initial pitch tilt**, executes a **`+0.28 m` forward position step**, and rejects a **`1.6 N` impulse push** at `t = 4.20 s` without falling (`final pitch = 0.48°`).

<p align="center">
  <img src="assets/sim_telemetry.png" alt="MuJoCo LQR Telemetry Plot" width="88%"/>
</p>

---

## CAD Assemblies & Mechanical Design

| Full Assembly (with Bench Stand) | Stand-Alone Robot Assembly |
| :---: | :---: |
| <img src="assets/cad_assembly.png" alt="Full Assembly with Bench Stand" width="420"/> | <img src="assets/cad_robot.png" alt="Robot Assembly without Stand" width="420"/> |
| [`cad/f3d/full_assembly_with_stand.f3d`](cad/f3d/full_assembly_with_stand.f3d) (`12` joints: `10` Rigid, `2` Revolute) | [`cad/f3d/robot_assembly.f3d`](cad/f3d/robot_assembly.f3d) (`11` joints: `9` Rigid, `2` Revolute) |

### Structural Parts & PLA Physical Properties

All structural parts are modeled in **millimeters** with **`PLA Plastic`** properties (`1.24 g/cm³`, Young's modulus `3.50 GPa`, Poisson's ratio `0.36`, yield strength `50.0 MPa`):

| CAD Part | Dimensions (`X × Y × Z`) | Solid Mass (100% infill) | Key DFM & Mounting Features |
| :--- | :--- | :---: | :--- |
| **`bench_stand`** | `108.0 × 136.0 × 95.0 mm` | `458.89 g` | Tapered base, `4× D=10.5 mm` foot recesses with `45°` bridge chamfers, `2 mm` retaining lips, `0.8 mm` base chamfer |
| **`floor_1_motor_drivers`** | `60.0 × 128.0 × 61.0 mm` | `122.16 g` | Houses `2× BTS7960` drivers on `8` tapered standoffs (`Z=6..30 mm`), `8× D=5 mm` motor bracket holes, `4×` captive M3 nut bosses |
| **`floor_2_controller_imu`** | `60.0 × 128.0 × 56.0 mm` | `109.54 g` | Houses `Controller_IMU_PCB_50x70` on `6` filleted standoffs (`D=6 mm`), `4× M3 SHCS` floor counterbores, `4×` captive M3 nut bosses |
| **`floor_3_battery_regulator`** | `60.0 × 128.0 × 46.0 mm` | `106.89 g` | `38 × 82 mm` battery tray with `6` strap holes, `41.41°` tilted `LM2596` boost mountings (`29 × 15.8 mm`), `4× M3 SHCS` counterbores |
| **`battery_3s_18650_pack`** | `36.0 × 66.0 × 33.6 mm` | — | Equilateral triangular `3S` pack (`3× 18650` cells, `D=18.0 × 65.0 mm`) seated cleanly inside Floor 3's tray |

---

## Bill of Materials (Hardware & Electronics)

| Qty | Component | Placement | Notes |
| :---: | :--- | :--- | :--- |
| **2** | **JGB37-520 12V Geared Motor + L-Bracket + 6mm Hex Coupling** | Under Floor 1 | `±89.06 mm` wheel track, `65 mm` diameter tires |
| **2** | **BTS7960 43A H-Bridge Motor Driver** | Floor 1 (`Z=120 mm`) | Rotated `+90°` Z (`2×4` header facing front `+X`, terminals/cap at `-X`) |
| **1** | **ESP32 Controller + MPU6050 IMU PCB (`50 × 70 mm`)** | Floor 2 (`Z=164.6 mm`) | Mounted on `6 mm` standoffs |
| **1** | **LM2596S DC-DC Regulator / Boost Module** | Floor 3 (`-Y` tilted pad) | Mounted at `41.41°` on `4× D=3.0 mm` bosses |
| **1** | **3S 18650 Li-Ion Triangular Battery Pack** | Floor 3 Battery Tray | `36 × 66 × 33.6 mm`, strapped through tray side holes |
| **8** | **M3 × 10 mm / 12 mm Hex Socket Head Cap Screws (SHCS)** | Floor 2→1 & Floor 3→2 | Seats in `D=6.2 × 3.2 mm` counterbores (`D=3.4 mm` clearance) |
| **8** | **M3 Hex Nuts (`5.5 mm` across flats)** | Floor 1 & 2 Top Bosses | Slides into side-entry `5.8 × 3.0 mm` captive V-stop slots |

---

## 3D Printing Guide (FDM)

Every structural CAD part is engineered to print **upright (`Z = 0` on build plate) with ZERO support material**:
- **Overhangs**: All top mounting boss undersides use **`5.8 mm` `45°` chamfers** instead of horizontal overhangs.
- **Elephant's Foot Relief**: `0.6–0.8 mm` bottom perimeter chamfers on all parts so Floor 1 seats cleanly into the bench stand and floors stack flush.
- **Strength & Corners**: `R = 1.5 mm` outer vertical fillets, `R = 1.5–3.0 mm` floor-to-wall root fillets, and `R = 1.0–1.5 mm` standoff base fillets.
- **Recommended Slicer Settings**: `0.20 mm` layer height, `4–5` perimeters (`0.4 mm` nozzle), `25–35%` gyroid infill, **PETG / ASA / PLA+**.

---

## Repository Structure

```text
esp32-self-balancing-robot/
├── README.md
├── LICENSE                                  # MIT License
├── assets/                                  # Banner, CAD renders, MuJoCo GIF & telemetry plots
│   ├── banner.png
│   ├── cad_assembly.png
│   ├── cad_robot.png
│   ├── sim_balance.gif
│   ├── sim_hero.png
│   └── sim_telemetry.png
├── cad/
│   ├── f3d/                                 # Native Fusion 360 archives (parts + assemblies)
│   │   ├── bench_stand.f3d
│   │   ├── floor_1_motor_drivers.f3d
│   │   ├── floor_2_controller_imu.f3d
│   │   ├── floor_3_battery_regulator.f3d
│   │   ├── battery_3s_18650_pack.f3d
│   │   ├── full_assembly_with_stand.f3d
│   │   └── robot_assembly.f3d
│   ├── step/                                # STEP engineering exchange files
│   ├── stl/                                 # Binary STL meshes
│   └── 3mf/                                 # Slicer-ready 3MF files for the 4 printable parts
├── simulation/
│   ├── README.md                            # Physics & LQR controller documentation
│   ├── requirements.txt
│   ├── meshes/                              # Robot visual meshes (.stl)
│   ├── robot.xml                            # MuJoCo MJCF robot definition
│   ├── scene.xml                            # MuJoCo world, lighting, cameras & keyframe
│   ├── controller.py                        # Continuous-time LQR + yaw PD controller
│   ├── run_sim.py                           # Interactive 3D viewer & headless demo renderer
│   └── test_balance.py                      # Automated stability & impulse-recovery test
├── web/                                     # Browser MuJoCo WASM + Three.js interactive simulator
│   ├── index.html
│   └── app.js
├── firmware/                                # ESP-IDF v5 C++20 3-loop balance firmware
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults
│   ├── README.md
│   └── main/
│       ├── pin_config.hpp
│       ├── mpu6050.{hpp,cpp}
│       ├── bts7960_motor.{hpp,cpp}
│       ├── quad_encoder.{hpp,cpp}
│       ├── balance_controller.{hpp,cpp}
│       └── main.cpp
└── .github/workflows/                       # GitHub Actions CI & GitHub Pages browser deploy
    ├── ci-simulation.yml
    └── deploy-pages.yml
```

---

## Running the MuJoCo Simulation

```bash
git clone https://github.com/dhanushguduru/esp32-self-balancing-robot.git
cd esp32-self-balancing-robot

# Create Python 3.12 virtual environment and install dependencies
uv venv .venv --python 3.12
.venv\Scripts\activate            # Windows (or `source .venv/bin/activate` on Linux/macOS)
pip install -r simulation/requirements.txt

# Verify closed-loop balance & impulse rejection
python simulation/test_balance.py

# Launch interactive 3D MuJoCo viewer
python simulation/run_sim.py --mode viewer

# Run headless demo & regenerate GIF + telemetry plot
python simulation/run_sim.py --mode demo
```

---

## Hardware Wiring & ESP-IDF C++ Firmware

<p align="center">
  <img src="assets/wiring_diagram.png" alt="ESP32 Self-Balancing Robot Wiring Diagram" width="95%"/>
</p>

See [`firmware/README.md`](firmware/README.md) for the complete GPIO pinout, **3-control-loop (`500 Hz / 100 Hz / 50 Hz`) C++20 ESP-IDF v5** implementation, and `idf.py` build instructions.

---

## Credits & Acknowledgments

- Mechanical architecture, 3-tier chassis concept, and original robot design inspired by **[Self-Balancing Robot on an ESP32: Three Control Loops — Build Mode](https://build-mode-ak.com/esp32-self-balancing-robot/)**.

---

## License

This project is released under the [MIT License](LICENSE).
