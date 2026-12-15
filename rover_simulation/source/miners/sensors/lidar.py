"""
M.I.N.E.R.S. Simulated 360° 2D LiDAR (YDLIDAR X2L Specification)
Fast GPU-accelerated or vectorized 2D LiDAR raycaster.
Specifications:
  - Range: 0.12m to 8.0m
  - Field of View: 360° (0 to 2*pi)
  - Sample Count: 360 samples (1.0° angular resolution)
  - Scan Rate: 5.0 Hz to 8.0 Hz (default 5.0 Hz)
  - Realistic Range Noise: Gaussian sigma = 0.015m (15mm accuracy)
"""

import math
from typing import Dict, Any, List, Optional
import numpy as np
import warp as wp
import newton

class SimulatedLiDAR:
    """
    Simulates a 360° 2D LiDAR scanner mounted on top of the rover chassis.
    Provides range measurements, Cartesian point clouds, and ROS 2 LaserScan compatible dicts.
    """
    def __init__(
        self,
        num_samples: int = 360,
        min_range: float = 0.12,
        max_range: float = 8.0,
        scan_rate_hz: float = 20.0,
        noise_sigma: float = 0.015,
        mount_offset: np.ndarray = np.array([0.0, 0.0, 0.088])
    ):
        self.num_samples = num_samples
        self.min_range = min_range
        self.max_range = max_range
        self.scan_rate_hz = scan_rate_hz
        self.noise_sigma = noise_sigma
        self.mount_offset = mount_offset
        
        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.angle_increment = (self.angle_max - self.angle_min) / float(self.num_samples)
        self.scan_period = 1.0 / self.scan_rate_hz
        
        # Ray angles relative to rover heading
        self.angles = np.linspace(self.angle_min, self.angle_max, self.num_samples, endpoint=False)
        self.cos_angles = np.cos(self.angles)
        self.sin_angles = np.sin(self.angles)
        
        self.last_scan_time = -1.0
        self.latest_ranges = np.full(self.num_samples, self.max_range, dtype=np.float32)
        
    def should_scan(self, current_time: float) -> bool:
        """Determines if a new scan frame is due based on scan_rate_hz."""
        if self.last_scan_time < 0:
            return True
        return (current_time - self.last_scan_time) >= (self.scan_period - 1e-5)
        
    def scan(
        self,
        current_time: float,
        chassis_pos: np.ndarray,
        chassis_quat: np.ndarray,
        obstacles: Optional[List[Dict[str, Any]]] = None,
        wall_segments: Optional[np.ndarray] = None,
    ) -> Dict[str, Any]:
        """
        Executes a 360° raycast against world boundaries, obstacles, and tunnel walls.
        
        Args:
            current_time: Simulation timestamp in seconds.
            chassis_pos: (3,) array [X, Y, Z] world position of chassis.
            chassis_quat: (4,) array [qx, qy, qz, qw] world orientation.
            obstacles: List of active obstacle dicts (e.g. {'type': 'cylinder'/'box', 'pos': [x,y,z], 'size': [...]})
            wall_segments: Optional (N, 2, 2) array of line segments defining the multi-chamber mine.
        """
        self.last_scan_time = current_time
        
        # Compute LiDAR sensor origin in world frame
        # Quat rotation: v' = v + 2 * r x (r x v + w * v)
        qx, qy, qz, qw = chassis_quat
        r = np.array([qx, qy, qz])
        v = self.mount_offset
        t = 2.0 * np.cross(r, v)
        rotated_offset = v + qw * t + np.cross(r, t)
        sensor_world_pos = chassis_pos + rotated_offset
        
        # Heading yaw angle in world frame
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        
        # Absolute ray directions in world horizontal plane (XY)
        world_angles = self.angles + yaw
        ray_dx = np.cos(world_angles)
        ray_dy = np.sin(world_angles)
        
        # Default all rays to max_range
        ranges = np.full(self.num_samples, self.max_range, dtype=np.float32)
        ox, oy = sensor_world_pos[0], sensor_world_pos[1]

        # 1. Continuous Subterranean Multi-Chamber Wall Segments
        if wall_segments is None:
            wall_segments = np.array([
                [[-2.0, 1.60], [24.0, 1.60]],                       # North Wall (Chamber A & C Left Wall)
                [[-2.0, -1.60], [10.5, -1.60]],                     # South Wall West (Chamber A Right Wall)
                [[13.5, -1.60], [24.0, -1.60]],                     # South Wall East (Chamber C Right Wall)
                [[10.5, -1.60], [10.5, -10.0]],                     # Chamber B West Wall
                [[13.5, -1.60], [13.5, -10.0]],                     # Chamber B East Wall
                [[10.5, -10.0], [13.5, -10.0]],                     # Chamber B End Face
                [[24.0, -1.60], [24.0, 1.60]],                      # Chamber C End Face (Main Drift Face)
                [[-2.0, -1.60], [-2.0, 1.60]],                      # Entry Portal Behind Spawn
            ], dtype=np.float32)

        p1 = wall_segments[:, 0, :]
        p2 = wall_segments[:, 1, :]
        dp = p2 - p1

        for i in range(len(wall_segments)):
            p1_i = p1[i]
            dp_i = dp[i]
            denom = ray_dx * dp_i[1] - ray_dy * dp_i[0]
            non_zero = np.abs(denom) > 1e-6
            if not np.any(non_zero):
                continue
            
            idx = np.where(non_zero)[0]
            dx = ray_dx[idx]
            dy = ray_dy[idx]
            den = denom[idx]
            
            p1_ox = p1_i[0] - ox
            p1_oy = p1_i[1] - oy
            
            s = (p1_ox * dy - p1_oy * dx) / den
            t = (p1_ox * dp_i[1] - p1_oy * dp_i[0]) / den
            
            valid = (s >= 0.0) & (s <= 1.0) & (t >= self.min_range) & (t < ranges[idx])
            if np.any(valid):
                ranges[idx[valid]] = t[valid]

        # 2. Ray-obstacle intersection checks (boulders, crates, targets)
        if obstacles:
            for obs in obstacles:
                obs_type = obs.get("type", "cylinder")
                obs_pos = obs.get("pos", [0.0, 0.0, 0.0])
                
                if obs_type == "cylinder":
                    radius = obs.get("radius", 0.3)
                    # Ray-circle intersection in 2D
                    cx, cy = obs_pos[0] - ox, obs_pos[1] - oy
                    # Projection of ray to center
                    proj = ray_dx * cx + ray_dy * cy
                    # Distance squared to ray line
                    d2 = (cx * cx + cy * cy) - proj * proj
                    valid = (proj > 0) & (d2 >= 0) & (d2 <= radius * radius)
                    if np.any(valid):
                        dist = proj[valid] - np.sqrt(np.maximum(0.0, radius * radius - d2[valid]))
                        in_range = (dist >= self.min_range) & (dist < ranges[valid])
                        indices = np.where(valid)[0][in_range]
                        ranges[indices] = dist[in_range]
                        
                elif obs_type == "box":
                    # Axis-aligned box bounds
                    hx, hy = obs.get("hx", 0.5), obs.get("hy", 0.5)
                    xmin, xmax = obs_pos[0] - hx, obs_pos[0] + hx
                    ymin, ymax = obs_pos[1] - hy, obs_pos[1] + hy
                    
                    # Slab method in 2D
                    safe_dx = np.where(np.abs(ray_dx) > 1e-6, ray_dx, 1e-6)
                    inv_dx = 1.0 / safe_dx
                    safe_dy = np.where(np.abs(ray_dy) > 1e-6, ray_dy, 1e-6)
                    inv_dy = 1.0 / safe_dy
                    
                    tx1 = (xmin - ox) * inv_dx
                    tx2 = (xmax - ox) * inv_dx
                    tmin_x = np.minimum(tx1, tx2)
                    tmax_x = np.maximum(tx1, tx2)
                    
                    ty1 = (ymin - oy) * inv_dy
                    ty2 = (ymax - oy) * inv_dy
                    tmin_y = np.minimum(ty1, ty2)
                    tmax_y = np.maximum(ty1, ty2)
                    
                    t_enter = np.maximum(tmin_x, tmin_y)
                    t_exit = np.minimum(tmax_x, tmax_y)
                    
                    hit = (t_exit >= t_enter) & (t_exit > 0) & (t_enter >= self.min_range)
                    if np.any(hit):
                        dist = t_enter[hit]
                        in_range = dist < ranges[hit]
                        indices = np.where(hit)[0][in_range]
                        ranges[indices] = dist[in_range]
                        
                elif obs_type == "wall":
                    # Flat wall plane: p0 + normal
                    p0 = obs.get("p0", [0.0, 0.0])
                    nx, ny = obs.get("normal", [1.0, 0.0])
                    denom = ray_dx * nx + ray_dy * ny
                    valid_denom = np.abs(denom) > 1e-5
                    t_wall = ((p0[0] - ox) * nx + (p0[1] - oy) * ny) / np.where(valid_denom, denom, 1.0)
                    hit = valid_denom & (t_wall >= self.min_range) & (t_wall < ranges)
                    ranges[hit] = t_wall[hit]

        # Add Gaussian sensor measurement noise
        if self.noise_sigma > 0:
            noise = np.random.normal(0.0, self.noise_sigma, size=self.num_samples).astype(np.float32)
            ranges = np.clip(ranges + noise, self.min_range, self.max_range)
            
        self.latest_ranges = ranges
        
        return {
            "timestamp": current_time,
            "header": {
                "seq": int(current_time * self.scan_rate_hz),
                "stamp": current_time,
                "frame_id": "lidar_link"
            },
            "angle_min": float(self.angle_min),
            "angle_max": float(self.angle_max),
            "angle_increment": float(self.angle_increment),
            "time_increment": float(self.scan_period / self.num_samples),
            "scan_time": float(self.scan_period),
            "range_min": float(self.min_range),
            "range_max": float(self.max_range),
            "ranges": ranges.tolist(),
            "intensities": [100.0 if r < self.max_range else 0.0 for r in ranges],
            "sensor_world_pos": sensor_world_pos.tolist(),
            "sensor_yaw_rad": float(yaw)
        }
        
    def get_point_cloud_2d(self) -> np.ndarray:
        """Returns (N, 2) Cartesian (X, Y) points in sensor local coordinate frame."""
        valid = (self.latest_ranges >= self.min_range) & (self.latest_ranges < self.max_range)
        r = self.latest_ranges[valid]
        angles = self.angles[valid]
        xs = r * np.cos(angles)
        ys = r * np.sin(angles)
        return np.column_stack([xs, ys])
