"""
M.I.N.E.R.S. Simulated 6-Axis Inertial Measurement Unit (MPU-6050 Specification)
Simulates body-frame linear acceleration and angular velocity with realistic sensor noise and drift.
Specifications:
  - Rate: 100.0 Hz
  - Linear Acceleration: 3-axis (±2g, ±4g, ±8g, ±16g selectable)
  - Angular Velocity: 3-axis (±250°/s to ±2000°/s)
  - Realistic Gaussian Noise Density:
      * Accelerometer: sigma = 0.05 m/s²
      * Gyroscope: sigma = 0.005 rad/s (~0.28°/s)
  - Slow Random-Walk Bias Drift
"""

import math
from typing import Dict, Any, Optional
import numpy as np

class SimulatedIMU:
    """
    Simulates an MPU-6050 6-Axis IMU mounted on the rover chassis center.
    Calculates body-frame specific force (including gravity) and angular rate.
    """
    def __init__(
        self,
        rate_hz: float = 100.0,
        accel_noise_sigma: float = 0.05,
        gyro_noise_sigma: float = 0.005,
        accel_bias_drift: float = 0.001,
        gyro_bias_drift: float = 0.0001,
        gravity: np.ndarray = np.array([0.0, 0.0, -9.81])
    ):
        self.rate_hz = rate_hz
        self.period = 1.0 / self.rate_hz
        self.accel_noise_sigma = accel_noise_sigma
        self.gyro_noise_sigma = gyro_noise_sigma
        self.accel_bias_drift = accel_bias_drift
        self.gyro_bias_drift = gyro_bias_drift
        self.gravity = gravity
        
        # State tracking for numerical differentiation
        self.last_update_time = -1.0
        self.prev_time = None
        self.prev_pos = None
        self.prev_vel = None
        self.prev_quat = None
        
        # Random walk biases
        self.accel_bias = np.random.normal(0.0, 0.02, size=3)
        self.gyro_bias = np.random.normal(0.0, 0.001, size=3)
        
    def should_update(self, current_time: float) -> bool:
        """Determines if a new IMU sample is due based on rate_hz."""
        if self.last_update_time < 0:
            return True
        return (current_time - self.last_update_time) >= (self.period - 1e-5)
        
    def update(
        self,
        current_time: float,
        pos: np.ndarray,
        quat: np.ndarray,
        linear_vel: Optional[np.ndarray] = None,
        angular_vel: Optional[np.ndarray] = None
    ) -> Dict[str, Any]:
        """
        Updates the IMU state and generates an inertial measurement.
        
        Args:
            current_time: Simulation time in seconds.
            pos: (3,) array [X, Y, Z] world position.
            quat: (4,) array [qx, qy, qz, qw] world orientation.
            linear_vel: Optional (3,) world linear velocity. If None, numerically differentiated.
            angular_vel: Optional (3,) world angular velocity. If None, derived from quat delta.
        """
        self.last_update_time = current_time
        
        # 1. Rotation Matrix from World to Body: R_wb
        qx, qy, qz, qw = quat
        # Normalization
        q_norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
        if q_norm > 1e-6:
            qx, qy, qz, qw = qx/q_norm, qy/q_norm, qz/q_norm, qw/q_norm
            
        R_wb = np.array([
            [1.0 - 2.0*(qy*qy + qz*qz), 2.0*(qx*qy - qz*qw),       2.0*(qx*qz + qy*qw)],
            [2.0*(qx*qy + qz*qw),       1.0 - 2.0*(qx*qx + qz*qz), 2.0*(qy*qz - qx*qw)],
            [2.0*(qx*qz - qy*qw),       2.0*(qy*qz + qx*qw),       1.0 - 2.0*(qx*qx + qy*qy)]
        ])
        R_bw = R_wb.T  # World to Body rotation
        
        # 2. Derive Linear Acceleration in World frame
        dt = (current_time - self.prev_time) if self.prev_time is not None else self.period
        if dt < 1e-5:
            dt = self.period
            
        if linear_vel is not None:
            curr_vel = linear_vel
        else:
            curr_vel = (pos - self.prev_pos) / dt if self.prev_pos is not None else np.zeros(3)
            
        if self.prev_vel is not None:
            world_accel = (curr_vel - self.prev_vel) / dt
        else:
            world_accel = np.zeros(3)
            
        # Specific Force measured by accelerometer: a_measured = R_bw * (a_world - g_world)
        # Note: on flat ground at rest, a_world = 0, so measured = -R_bw * (-9.81 z) = +9.81 z_body
        specific_force_world = world_accel - self.gravity
        accel_body = R_bw @ specific_force_world
        
        # 3. Derive Angular Velocity in Body frame
        if angular_vel is not None:
            omega_body = R_bw @ angular_vel
        else:
            if self.prev_quat is not None:
                # Quat error: dq = q_curr * q_prev^-1
                pqx, pqy, pqz, pqw = self.prev_quat
                dq_w = qw * pqw + qx * pqx + qy * pqy + qz * pqz
                dq_x = qw * (-pqx) + qx * pqw + qy * (-pqz) - qz * (-pqy)
                dq_y = qw * (-pqy) - qx * (-pqz) + qy * pqw + qz * (-pqx)
                dq_z = qw * (-pqz) + qx * (-pqy) - qy * (-pqx) + qz * pqw
                omega_body = 2.0 * np.array([dq_x, dq_y, dq_z]) / dt
            else:
                omega_body = np.zeros(3)
                
        # 4. Apply Random-Walk Bias Drift and Gaussian Noise
        self.accel_bias += np.random.normal(0.0, self.accel_bias_drift * math.sqrt(dt), size=3)
        self.gyro_bias += np.random.normal(0.0, self.gyro_bias_drift * math.sqrt(dt), size=3)
        
        noise_a = np.random.normal(0.0, self.accel_noise_sigma, size=3)
        noise_g = np.random.normal(0.0, self.gyro_noise_sigma, size=3)
        
        meas_accel = accel_body + self.accel_bias + noise_a
        meas_gyro = omega_body + self.gyro_bias + noise_g
        
        # Update history
        self.prev_time = current_time
        self.prev_pos = pos.copy()
        self.prev_vel = curr_vel.copy()
        self.prev_quat = np.array([qx, qy, qz, qw])
        
        # Pitch and Roll from quaternion
        roll = math.atan2(2.0*(qw*qx + qy*qz), 1.0 - 2.0*(qx*qx + qy*qy))
        pitch = math.asin(np.clip(2.0*(qw*qy - qz*qx), -1.0, 1.0))
        yaw = math.atan2(2.0*(qw*qz + qx*qy), 1.0 - 2.0*(qy*qy + qz*qz))
        
        return {
            "timestamp": current_time,
            "header": {
                "seq": int(current_time * self.rate_hz),
                "stamp": current_time,
                "frame_id": "imu_link"
            },
            "orientation": {
                "x": float(qx), "y": float(qy), "z": float(qz), "w": float(qw)
            },
            "euler_angles_deg": {
                "roll": float(math.degrees(roll)),
                "pitch": float(math.degrees(pitch)),
                "yaw": float(math.degrees(yaw))
            },
            "linear_acceleration": {
                "x": float(meas_accel[0]), "y": float(meas_accel[1]), "z": float(meas_accel[2])
            },
            "angular_velocity": {
                "x": float(meas_gyro[0]), "y": float(meas_gyro[1]), "z": float(meas_gyro[2])
            },
            "orientation_covariance": [0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001],
            "angular_velocity_covariance": [self.gyro_noise_sigma**2, 0, 0, 0, self.gyro_noise_sigma**2, 0, 0, 0, self.gyro_noise_sigma**2],
            "linear_acceleration_covariance": [self.accel_noise_sigma**2, 0, 0, 0, self.accel_noise_sigma**2, 0, 0, 0, self.accel_noise_sigma**2]
        }
