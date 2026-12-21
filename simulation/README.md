# MuJoCo Self-Balancing Robot Simulation

Physics-accurate 3D simulation of the **Bala-CR** two-wheeled self-balancing robot built in **MuJoCo 4.x** using exported CAD visual meshes (`simulation/meshes/`) and a continuous-time **LQR** state-space balance controller.

## Architecture

| File | Description |
| :--- | :--- |
| [`robot.xml`](robot.xml) | Robot MJCF model (`chassis` + `left_wheel` + `right_wheel`, `0.680 kg` chassis, `0.0325 m` wheels, IMU & wheel sensors, `±0.60 N·m` motor actuators) |
| [`scene.xml`](scene.xml) | World lighting, ground plane (`condim="4"`), tracking cameras (`hero_track`, `side_track`), and upright keyframe |
| [`controller.py`](controller.py) | `BalanceLQRController` solved via continuous-time Algebraic Riccati Equation (`scipy.linalg.solve_continuous_are`) over `[x, x_dot, pitch, pitch_dot]` + yaw rate damping |
| [`run_sim.py`](run_sim.py) | Closed-loop simulation runner (`--mode demo` renders GIF + telemetry plots; `--mode viewer` opens interactive MuJoCo 3D viewer) |
| [`test_balance.py`](test_balance.py) | Automated verification: upright stability from `5°` initial tilt + `1.5 N` impulse disturbance recovery |

## Quick Start

```bash
# 1. Create virtual environment & install dependencies
uv venv .venv --python 3.12
.venv\Scripts\activate          # Windows (or `source .venv/bin/activate` on Linux/macOS)
pip install -r simulation/requirements.txt

# 2. Run automated balance & disturbance test
python simulation/test_balance.py

# 3. Launch interactive 3D MuJoCo viewer
python simulation/run_sim.py --mode viewer

# 4. Run headless demo & regenerate GIF + telemetry charts
python simulation/run_sim.py --mode demo
```
