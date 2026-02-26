import math
from typing import Optional

import numpy as np


def normalize_angle(angle: float) -> float:
    """Wrap angle into (-pi, pi]."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion to yaw."""
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)


def yaw_to_quaternion(yaw: float):
    """Return quaternion tuple from yaw."""
    half = yaw / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def extract_pose_2d(position, orientation) -> np.ndarray:
    """Return numpy pose [x, y, yaw] from ROS fields."""
    return np.array([position.x, position.y,
                     quaternion_to_yaw(orientation.x, orientation.y, orientation.z, orientation.w)])


class DynamicFusionEKF:
    """Minimal 4 state EKF (x, y, yaw, yaw_bias)."""

    def __init__(self, initial_pose: np.ndarray):
        self.x = np.array([initial_pose[0], initial_pose[1], initial_pose[2], 0.0], dtype=float)
        self.prev_odom_raw: Optional[np.ndarray] = None
        self.P = np.diag([0.1, 0.1, 0.05, 0.5])
        self.Q = np.diag([1e-3, 1e-3, 5e-3, 1e-2])

    def predict(self, odom_pose: np.ndarray) -> bool:
        """EKF prediction with odometry incremental motion."""
        if self.prev_odom_raw is None:
            self.prev_odom_raw = odom_pose
            return False

        dx_local = odom_pose[0] - self.prev_odom_raw[0]
        dy_local = odom_pose[1] - self.prev_odom_raw[1]
        dyaw = normalize_angle(odom_pose[2] - self.prev_odom_raw[2])

        cos_prev = math.cos(self.prev_odom_raw[2])
        sin_prev = math.sin(self.prev_odom_raw[2])
        d_fwd = dx_local * cos_prev + dy_local * sin_prev
        d_lat = -dx_local * sin_prev + dy_local * cos_prev

        yaw = self.x[2]
        bias = self.x[3]
        cos_curr = math.cos(yaw)
        sin_curr = math.sin(yaw)

        self.x[0] += d_fwd * cos_curr - d_lat * sin_curr
        self.x[1] += d_fwd * sin_curr + d_lat * cos_curr
        self.x[2] = normalize_angle(yaw + dyaw + bias)

        F = np.eye(4)
        F[0, 2] = -d_fwd * sin_curr - d_lat * cos_curr
        F[1, 2] = d_fwd * cos_curr - d_lat * sin_curr
        F[2, 3] = 1.0

        self.P = F @ self.P @ F.T + self.Q
        self.prev_odom_raw = odom_pose
        return True

    def update(self, amcl_pose: np.ndarray, amcl_cov: np.ndarray,
               distance: float, alpha_scale: float, max_yaw_var: float) -> bool:
        """EKF measurement update using AMCL pose."""
        H = np.array([[1.0, 0.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0, 0.0],
                      [0.0, 0.0, 1.0, 0.0]])

        R_base = np.diag([
            amcl_cov[0],
            amcl_cov[7],
            amcl_cov[35]
        ])

        dynamic_variance = alpha_scale * (distance ** 2)

        R_scaled = R_base.copy()
        R_scaled[0, 0] += dynamic_variance
        R_scaled[1, 1] += dynamic_variance
        R_scaled[2, 2] = min(R_scaled[2, 2], max_yaw_var)

        z = amcl_pose
        z_pred = H @ self.x
        y = z - z_pred
        y[2] = normalize_angle(y[2])

        S = H @ self.P @ H.T + R_scaled

        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return False

        K = self.P @ H.T @ S_inv
        self.x = self.x + K @ y
        self.x[2] = normalize_angle(self.x[2])

        I = np.eye(4)
        self.P = (I - K @ H) @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        return True




