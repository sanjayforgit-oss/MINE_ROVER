"""
M.I.N.E.R.S. Simulated HC-SR04 Ultrasonic Distance Sensor Suite
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

from typing import Dict, Any, List, Optional
import numpy as np
import math

class SimulatedUltrasonicSuite:
    """
    Simulates three HC-SR04 ultrasonic rangefinders mounted on the chassis:
      - Center forward: pointing 0° (straight ahead)
      - Left forward: pointing +25° (front-left blindspot)
      - Right forward: pointing -25° (front-right blindspot)
    Specifications:
      - Range: 0.02m to 4.0m
      - Acoustic Cone FOV: 15°
      - Update rate: 20 Hz
      - Noise: Gaussian sigma = 0.005m (5mm accuracy)
    """
    def __init__(self, rate_hz: float = 20.0, max_range: float = 4.0, min_range: float = 0.02):
        self.rate_hz = rate_hz
        self.period = 1.0 / rate_hz
        self.max_range = max_range
        self.min_range = min_range
        self.last_update_time = -1.0

        # Sensor offsets in chassis frame: (x, y, z, yaw_offset_rad, pitch_down_rad)
        self.sensors = {
            "front_center": {"pos": np.array([0.22, 0.0, 0.02]), "yaw": 0.0, "pitch_down": 0.0},
            "front_left":   {"pos": np.array([0.20, 0.12, 0.02]), "yaw": np.radians(25.0), "pitch_down": 0.0},
            "front_right":  {"pos": np.array([0.20, -0.12, 0.02]), "yaw": np.radians(-25.0), "pitch_down": 0.0},
            # 4x 45-deg downward ground-preview & rear-confirmation ultrasonics (near centerline y = +/-0.10m)
            "front_left_ground_45":  {"pos": np.array([0.24,  0.10, 0.10]), "yaw": 0.0, "pitch_down": np.radians(45.0)},
            "front_right_ground_45": {"pos": np.array([0.24, -0.10, 0.10]), "yaw": 0.0, "pitch_down": np.radians(45.0)},
            "rear_left_ground_45":   {"pos": np.array([-0.24,  0.10, 0.10]), "yaw": math.pi, "pitch_down": np.radians(45.0)},
            "rear_right_ground_45":  {"pos": np.array([-0.24, -0.10, 0.10]), "yaw": math.pi, "pitch_down": np.radians(45.0)},
        }
        self.latest_distances = {k: max_range for k in self.sensors}

    def should_update(self, current_time: float) -> bool:
        if self.last_update_time < 0:
            return True
        return (current_time - self.last_update_time) >= (self.period - 1e-5)

    def update(
        self,
        current_time: float,
        chassis_pos: np.ndarray,
        chassis_quat: np.ndarray,
        obstacles: Optional[List[Dict[str, Any]]] = None,
    ) -> Dict[str, float]:
        self.last_update_time = current_time

        # Extract full 3D rotation matrix from chassis quaternion [qx, qy, qz, qw]
        qx, qy, qz, qw = float(chassis_quat[0]), float(chassis_quat[1]), float(chassis_quat[2]), float(chassis_quat[3])
        rot = np.array([
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ], dtype=np.float32)

        readings = {}
        for name, cfg in self.sensors.items():
            rel_p = cfg["pos"].astype(np.float32)
            origin_w = chassis_pos.astype(np.float32) + rot @ rel_p

            cy_l = math.cos(cfg["yaw"])
            sy_l = math.sin(cfg["yaw"])
            cp_l = math.cos(cfg["pitch_down"])
            sp_l = math.sin(cfg["pitch_down"])
            dir_local = np.array([cp_l * cy_l, cp_l * sy_l, -sp_l], dtype=np.float32)
            ray_w = rot @ dir_local

            min_dist = self.max_range

            # Ground plane intersection (z = 0) for downward-tilted sensors
            if cfg["pitch_down"] > 0.05 and ray_w[2] < -1e-4:
                t_g = -float(origin_w[2]) / float(ray_w[2])
                if self.min_range <= t_g < min_dist:
                    min_dist = t_g

            # 3D Ray-AABB intersection against obstacles / steps
            if obstacles:
                rx = float(ray_w[0]) if abs(ray_w[0]) > 1e-6 else 1e-6
                ry = float(ray_w[1]) if abs(ray_w[1]) > 1e-6 else 1e-6
                rz = float(ray_w[2]) if abs(ray_w[2]) > 1e-6 else 1e-6

                for obs in obstacles:
                    pos = obs.get("pos", [0, 0, 0])
                    hx = float(obs.get("hx", 0.5))
                    hy = float(obs.get("hy", 0.5))
                    hz = float(obs.get("hz", pos[2] if len(pos) > 2 else 0.35))
                    cz = float(pos[2]) if len(pos) > 2 else hz

                    xmin, xmax = pos[0] - hx, pos[0] + hx
                    ymin, ymax = pos[1] - hy, pos[1] + hy
                    zmin, zmax = max(0.0, cz - hz), cz + hz

                    tx1, tx2 = (xmin - origin_w[0]) / rx, (xmax - origin_w[0]) / rx
                    ty1, ty2 = (ymin - origin_w[1]) / ry, (ymax - origin_w[1]) / ry
                    tz1, tz2 = (zmin - origin_w[2]) / rz, (zmax - origin_w[2]) / rz

                    tmin = max(min(tx1, tx2), min(ty1, ty2), min(tz1, tz2))
                    tmax = min(max(tx1, tx2), max(ty1, ty2), max(tz1, tz2))

                    if tmax >= max(0.0, tmin) and self.min_range <= tmin < min_dist:
                        min_dist = float(tmin)

            # Add small acoustic noise
            noise = float(np.random.normal(0.0, 0.005))
            dist_val = float(np.clip(min_dist + noise, self.min_range, self.max_range))
            readings[name] = round(dist_val, 3)

        self.latest_distances = readings
        return readings
