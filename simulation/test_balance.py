"""Automated physics and balance verification tests for the MuJoCo model."""

import pathlib
import sys
import numpy as np
import mujoco

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from controller import BalanceLQRController, quat_to_pitch_yaw


SCENE_PATH = pathlib.Path(__file__).resolve().parent / "scene.xml"


def test_model_compiles_and_upright() -> None:
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    assert model.nu == 2, f"Expected 2 actuators, got {model.nu}"
    assert model.njnt >= 3, f"Expected freejoint + 2 wheel hinges, got {model.njnt}"


def test_balance_and_disturbance_recovery() -> None:
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)

    # Start with 5 deg tilt
    pitch0 = np.deg2rad(5.0)
    data.joint("root_free").qpos[3:7] = [np.cos(pitch0 / 2), 0.0, np.sin(pitch0 / 2), 0.0]
    mujoco.mj_forward(model, data)

    ctrl = BalanceLQRController()
    dt = model.opt.timestep
    for i in range(int(4.5 / dt)):
        t = data.time
        data.xfrc_applied[:] = 0.0
        if 2.0 <= t <= 2.1:
            data.body("chassis").xfrc_applied[0] = 1.5  # impulse push

        tau_l, tau_r, pitch, _ = ctrl.step(
            data.sensor("imu_quat").data,
            data.sensor("imu_gyro").data,
            float(data.sensor("left_wheel_pos").data[0]),
            float(data.sensor("right_wheel_pos").data[0]),
            float(data.sensor("left_wheel_vel").data[0]),
            float(data.sensor("right_wheel_vel").data[0]),
            dt,
        )
        data.actuator("left_motor").ctrl[0] = tau_l
        data.actuator("right_motor").ctrl[0] = tau_r
        mujoco.mj_step(model, data)
        assert abs(np.rad2deg(pitch)) < 25.0, f"Robot fell at t={t:.2f}s (pitch={np.rad2deg(pitch):.2f} deg)"

    final_pitch, _ = quat_to_pitch_yaw(data.sensor("imu_quat").data)
    assert abs(np.rad2deg(final_pitch)) < 1.5, f"Did not settle upright: {np.rad2deg(final_pitch):.2f} deg"
    print(f"PASS: settled upright at {np.rad2deg(final_pitch):.3f} deg after 5 deg tilt + 1.5 N push")


if __name__ == "__main__":
    test_model_compiles_and_upright()
    test_balance_and_disturbance_recovery()
