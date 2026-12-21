"""Run the MuJoCo self-balancing robot simulation (interactive viewer or demo render)."""

from __future__ import annotations

import argparse
import pathlib
import numpy as np
import mujoco
import imageio.v2 as imageio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from controller import BalanceLQRController, quat_to_pitch_yaw


ROOT_DIR = pathlib.Path(__file__).resolve().parent.parent
SCENE_PATH = pathlib.Path(__file__).resolve().parent / "scene.xml"
ASSETS_DIR = ROOT_DIR / "assets"


def run_demo(render_media: bool = True) -> dict[str, float]:
    """Run a 6.5 s closed-loop balancing + disturbance-rejection + drive scenario."""
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    # Start with a 6 deg initial pitch tilt to demonstrate active recovery
    pitch0 = np.deg2rad(6.0)
    data.joint("root_free").qpos[3:7] = [np.cos(pitch0 / 2), 0.0, np.sin(pitch0 / 2), 0.0]
    mujoco.mj_forward(model, data)

    ctrl = BalanceLQRController()
    dt = model.opt.timestep
    duration = 6.5
    steps = int(duration / dt)

    times, pitches, x_pos, torques = [], [], [], []
    frames = []
    render_every = 16  # ~31.25 fps at dt=0.002 -> ~200 frames

    renderer = mujoco.Renderer(model, height=540, width=960) if render_media else None
    try:
        for i in range(steps):
            t = data.time
            # Schedule:
            # 0.0 - 2.0s: recover from 6 deg initial tilt & hold at x=0
            # 2.0 - 3.8s: drive forward to +0.28 m
            # 4.2 - 4.35s: impulse push disturbance (+1.4 N forward on chassis)
            # 4.35 - 6.5s: recover and stabilize
            if t < 2.0:
                target_pos = 0.0
                target_vel = 0.0
            elif t < 3.5:
                target_pos = min(0.28, 0.20 * (t - 2.0))
                target_vel = 0.20 if t < 3.4 else 0.0
            else:
                target_pos = 0.28
                target_vel = 0.0

            data.xfrc_applied[:] = 0.0
            if 4.20 <= t <= 4.32:
                data.body("chassis").xfrc_applied[0] = 1.6  # 1.6 N forward push

            quat = data.sensor("imu_quat").data
            gyro = data.sensor("imu_gyro").data
            wl_p = float(data.sensor("left_wheel_pos").data[0])
            wr_p = float(data.sensor("right_wheel_pos").data[0])
            wl_v = float(data.sensor("left_wheel_vel").data[0])
            wr_v = float(data.sensor("right_wheel_vel").data[0])

            tau_l, tau_r, pitch, _ = ctrl.step(
                quat, gyro, wl_p, wr_p, wl_v, wr_v, dt,
                target_pos=target_pos, target_vel=target_vel,
            )
            data.actuator("left_motor").ctrl[0] = tau_l
            data.actuator("right_motor").ctrl[0] = tau_r

            mujoco.mj_step(model, data)

            times.append(t)
            pitches.append(np.rad2deg(pitch))
            x_pos.append(float(data.body("chassis").xpos[0]))
            torques.append(0.5 * (tau_l + tau_r))

            if renderer is not None and i % render_every == 0:
                renderer.update_scene(data, camera="hero_track")
                frames.append(renderer.render().copy())
    finally:
        if renderer is not None:
            renderer.close()

    if render_media:
        ASSETS_DIR.mkdir(parents=True, exist_ok=True)
        # Save animated GIF (30 fps)
        gif_path = ASSETS_DIR / "sim_balance.gif"
        imageio.mimsave(str(gif_path), frames, fps=30, loop=0)

        # Save high-res still from settled upright frame
        if frames:
            imageio.imwrite(str(ASSETS_DIR / "sim_hero.png"), frames[-1])

        # Save telemetry plot
        fig, axes = plt.subplots(3, 1, figsize=(9, 6.2), sharex=True, facecolor="#0d1117")
        for ax in axes:
            ax.set_facecolor("#161b22")
            ax.tick_params(colors="#c9d1d9")
            ax.grid(True, color="#30363d", linestyle="--", linewidth=0.6)
            for spine in ax.spines.values():
                spine.set_color("#30363d")

        axes[0].plot(times, pitches, color="#58a6ff", linewidth=1.8)
        axes[0].axvspan(4.20, 4.32, color="#f85149", alpha=0.22, label="1.6 N Impulse Push")
        axes[0].set_ylabel("Pitch (deg)", color="#e6edf3", fontweight="bold")
        axes[0].set_title("Self-Balancing Robot — MuJoCo LQR Closed-Loop Telemetry", color="#f0f6fc", fontsize=12, fontweight="bold")
        axes[0].legend(facecolor="#161b22", edgecolor="#30363d", labelcolor="#c9d1d9", loc="upper right")

        axes[1].plot(times, x_pos, color="#3fb950", linewidth=1.8)
        axes[1].set_ylabel("Position X (m)", color="#e6edf3", fontweight="bold")

        axes[2].plot(times, torques, color="#d29922", linewidth=1.5)
        axes[2].set_ylabel("Torque / Wheel (N·m)", color="#e6edf3", fontweight="bold")
        axes[2].set_xlabel("Time (s)", color="#e6edf3", fontweight="bold")

        plt.tight_layout()
        plt.savefig(str(ASSETS_DIR / "sim_telemetry.png"), dpi=160)
        plt.close(fig)

    final_pitch = abs(pitches[-1])
    max_pitch = max(abs(p) for p in pitches)
    return {
        "final_pitch_deg": float(final_pitch),
        "max_pitch_deg": float(max_pitch),
        "final_x_m": float(x_pos[-1]),
    }


def run_viewer() -> None:
    """Launch MuJoCo's interactive 3D passive viewer with live LQR control."""
    import mujoco.viewer

    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    ctrl = BalanceLQRController()
    dt = model.opt.timestep

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            quat = data.sensor("imu_quat").data
            gyro = data.sensor("imu_gyro").data
            wl_p = float(data.sensor("left_wheel_pos").data[0])
            wr_p = float(data.sensor("right_wheel_pos").data[0])
            wl_v = float(data.sensor("left_wheel_vel").data[0])
            wr_v = float(data.sensor("right_wheel_vel").data[0])
            tau_l, tau_r, _, _ = ctrl.step(quat, gyro, wl_p, wr_p, wl_v, wr_v, dt)
            data.actuator("left_motor").ctrl[0] = tau_l
            data.actuator("right_motor").ctrl[0] = tau_r
            mujoco.mj_step(model, data)
            viewer.sync()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["demo", "viewer"], default="demo")
    parser.add_argument("--no-media", action="store_true")
    args = parser.parse_args()
    if args.mode == "viewer":
        run_viewer()
    else:
        stats = run_demo(render_media=not args.no_media)
        print("Simulation stats:", stats)
