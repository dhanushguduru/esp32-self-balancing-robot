"""State-space LQR + Yaw PD controller for the 2-wheeled self-balancing robot."""

from __future__ import annotations

import math
import numpy as np
from scipy.linalg import solve_continuous_are


def quat_to_pitch_yaw(quat: np.ndarray) -> tuple[float, float]:
    """Extract body pitch (about +Y) and yaw (about +Z) in radians from (w, x, y, z)."""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    # Pitch (rotation around Y): positive = leaning forward (+X)
    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    # Yaw (rotation around Z)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return pitch, yaw


class BalanceLQRController:
    """Continuous-time LQR balancing controller for a two-wheeled inverted pendulum.

    State vector: [x, x_dot, pitch, pitch_dot]
    Control input: total forward torque u = tau_L + tau_R applied at the wheel axles.
    """

    def __init__(
        self,
        m_body: float = 0.680,
        m_wheel: float = 0.045,
        r_wheel: float = 0.0325,
        l_com: float = 0.0975,
        i_body_y: float = 0.0028,
        i_wheel_y: float = 0.000048,
        g: float = 9.81,
        max_torque_per_wheel: float = 0.60,
    ) -> None:
        self.r_wheel = r_wheel
        self.max_torque = max_torque_per_wheel

        # Linearized 2-wheeled inverted pendulum dynamics:
        # M_eff = m_body + 2*m_wheel + 2*i_wheel_y / r^2
        # I_eff = i_body_y + m_body * l_com^2
        m_eff = m_body + 2.0 * m_wheel + 2.0 * i_wheel_y / (r_wheel ** 2)
        i_eff = i_body_y + m_body * (l_com ** 2)
        ml = m_body * l_com
        denom = m_eff * i_eff - ml ** 2

        # State-space A, B for state = [x, x_dot, theta, theta_dot] and u = tau_total:
        # Note: positive wheel torque (+Y axis) pushes wheel forward (+X) and reacts (-Y) on chassis.
        a23 = -(ml ** 2 * g) / denom
        a43 = (m_eff * ml * g) / denom
        b2 = (i_eff / r_wheel + ml) / denom
        b4 = -(ml / r_wheel + m_eff) / denom

        A = np.array([
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, a23, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, 0.0, a43, 0.0],
        ])
        B = np.array([[0.0], [b2], [0.0], [b4]])

        Q = np.diag([4.0, 2.5, 45.0, 3.0])
        R = np.array([[1.2]])

        P = solve_continuous_are(A, B, Q, R)
        self.K = (np.linalg.inv(R) @ B.T @ P).ravel()  # shape (4,)

        self.x_est = 0.0
        self.last_wheel_avg = None

    def reset(self) -> None:
        self.x_est = 0.0
        self.last_wheel_avg = None

    def step(
        self,
        quat: np.ndarray,
        gyro: np.ndarray,
        wheel_pos_l: float,
        wheel_pos_r: float,
        wheel_vel_l: float,
        wheel_vel_r: float,
        dt: float,
        target_pos: float = 0.0,
        target_vel: float = 0.0,
        target_yaw_rate: float = 0.0,
    ) -> tuple[float, float, float, float]:
        """Compute (tau_left, tau_right, pitch_rad, v_linear)."""
        pitch, _ = quat_to_pitch_yaw(quat)
        pitch_rate = float(gyro[1])  # Y-axis body angular velocity
        yaw_rate = float(gyro[2])    # Z-axis body angular velocity

        # Wheel angular state relative to body (approximate forward linear travel)
        wheel_avg = 0.5 * (wheel_pos_l + wheel_pos_r)
        wheel_vel_avg = 0.5 * (wheel_vel_l + wheel_vel_r)
        v_lin = (wheel_vel_avg + pitch_rate) * self.r_wheel

        if self.last_wheel_avg is None:
            self.last_wheel_avg = wheel_avg
        self.x_est = (wheel_avg + pitch) * self.r_wheel

        state_err = np.array([
            self.x_est - target_pos,
            v_lin - target_vel,
            pitch,
            pitch_rate,
        ])
        u_total = -float(self.K @ state_err)

        # Differential yaw damping / steering
        u_yaw = 0.06 * (target_yaw_rate - yaw_rate)

        tau_l = np.clip(0.5 * u_total - u_yaw, -self.max_torque, self.max_torque)
        tau_r = np.clip(0.5 * u_total + u_yaw, -self.max_torque, self.max_torque)
        return float(tau_l), float(tau_r), pitch, v_lin
