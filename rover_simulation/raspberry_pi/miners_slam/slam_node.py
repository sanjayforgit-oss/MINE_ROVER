"""
M.I.N.E.R.S. 2D LiDAR SLAM and Slip-Resistant Pose Estimator
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

Combines:
  1. 2D LiDAR Scan-to-Scan & Scan-to-Map matching
  2. IMU Gyro integration for drift-free yaw
  3. Wheel slip detection & correction
  4. Real-time tunnel centerline and wall distance estimation
"""

import math
from typing import Dict, Any, Tuple, Optional, List
import numpy as np

from .occupancy_grid import OccupancyGrid2D

class MinersSlam:
    """
    Lightweight 2D SLAM system engineered for subterranean mine drifts.
    Features:
      - Scan matching using high-gradient wall and boulder returns
      - Slip compensation: freezes encoder position dead-reckoning when wheels spin on rocks
      - Corridor extraction: continuous lateral offset $y$ and heading error $\\theta$ from walls
    """
    def __init__(
        self,
        grid_resolution: float = 0.05,
        tunnel_nominal_width: float = 3.2,
    ):
        self.grid = OccupancyGrid2D(resolution=grid_resolution)
        self.tunnel_width = tunnel_nominal_width
        
        # State: [x, y, yaw]
        self.pose = np.array([0.0, 0.0, 0.0], dtype=np.float64)
        self.prev_encoder_pos = np.array([0.0, 0.0], dtype=np.float64)
        self.prev_encoder_yaw = 0.0
        self.prev_time = 0.0
        
        # History for scan matching
        self.last_scan_points: Optional[np.ndarray] = None
        self.last_scan_time = 0.0
        
        # Slip diagnostics
        self.wheel_slip_detected = False
        self.slip_ratio = 0.0
        self.s_global = 0.0
        self.high_slip_accum_s = 0.0
        self.encoder_frozen = False
        
        # Telescopic mast & LiDAR protection
        self.mapping_paused = False
        
        # Precomputed ray angles for standard 360-ray LiDAR
        self.num_rays = 360
        self.angles = np.linspace(-math.pi, math.pi, self.num_rays, endpoint=False)
        self.cos_angles = np.cos(self.angles)
        self.sin_angles = np.sin(self.angles)

    def update(
        self,
        current_time: float,
        ranges: List[float],
        imu_yaw: float,
        imu_gyro_z: float,
        encoder_speed: float,
        encoder_yaw_rate: float,
        dt: float,
        wheel_velocities: Optional[List[float]] = None,
        vo_speed: Optional[float] = None,
        rl_p_slip: Optional[float] = None,
        mapping_paused: bool = False,
    ) -> Dict[str, Any]:
        """
        Updates SLAM state from sensor readings.
        """
        if dt <= 0:
            dt = 0.02

        # 1. Yaw Estimation: Trust IMU gyro directly (immune to wheel slip)
        # Wrap yaw to [-pi, pi]
        self.pose[2] = (imu_yaw + math.pi) % (2.0 * math.pi) - math.pi
        current_yaw = self.pose[2]

        # 2. Extract valid LiDAR points in robot frame
        r_arr = np.array(ranges, dtype=np.float32) if ranges else np.full(self.num_rays, 8.0, dtype=np.float32)
        valid = (r_arr >= 0.15) & (r_arr <= 7.5)
        
        pts_robot_x = r_arr[valid] * self.cos_angles[valid]
        pts_robot_y = r_arr[valid] * self.sin_angles[valid]
        current_pts = np.column_stack((pts_robot_x, pts_robot_y)) if np.any(valid) else np.zeros((0, 2))

        # 3. Extract Corridor Geometry (Left & Right wall distances)
        # Left wall: rays around +90° (+pi/2) -> indices 255:285
        # Right wall: rays around -90° (-pi/2) -> indices 75:105
        # Forward wall: rays around 0° (0 rad) -> indices 165:195
        left_rays = r_arr[255:286]
        right_rays = r_arr[75:106]
        fwd_rays = r_arr[165:196]
        
        valid_left = left_rays[(left_rays >= 0.2) & (left_rays <= 5.0)]
        valid_right = right_rays[(right_rays >= 0.2) & (right_rays <= 5.0)]
        
        d_left = float(np.median(valid_left)) if len(valid_left) > 0 else (self.tunnel_width / 2.0)
        d_right = float(np.median(valid_right)) if len(valid_right) > 0 else (self.tunnel_width / 2.0)
        d_forward = float(np.min(fwd_rays)) if len(fwd_rays) > 0 else 8.0

        # Tunnel lateral offset (negative = close to left wall, positive = close to right wall)
        # In our coordinate frame: Left is +Y, Right is -Y.
        # If rover is at y_offset = 0: d_left == d_right == tunnel_width / 2.
        # If rover is to the left (+Y): d_left is smaller, d_right is larger.
        # Therefore: lateral_pos_y = (d_right - d_left) / 2.0
        corridor_y = (d_right - d_left) / 2.0

        # Tunnel heading error relative to wall lines:
        # Compare forward-left (idx 225) vs rear-left (idx 315)
        fl_ray = r_arr[225]
        rl_ray = r_arr[315]
        if 0.3 < fl_ray < 4.0 and 0.3 < rl_ray < 4.0:
            # If rover is angled towards left wall, fl_ray is smaller than rl_ray
            corridor_yaw_err = math.atan2(rl_ray - fl_ray, 1.414 * (fl_ray + rl_ray) / 2.0)
        else:
            corridor_yaw_err = current_yaw

        # 4. Motion Estimation & All-Wheel Slip Detection
        r_wheel = 0.075
        if wheel_velocities and len(wheel_velocities) == 6:
            v_wheel_abs = float(sum(abs(w) * r_wheel for w in wheel_velocities) / 6.0)
        else:
            v_wheel_abs = abs(float(encoder_speed))

        pred_dx = encoder_speed * dt * math.cos(current_yaw)
        pred_dy = encoder_speed * dt * math.sin(current_yaw)
        matched_dx = pred_dx
        matched_dy = pred_dy

        # Estimate true body speed v_true from Stereo VO or LiDAR scan-matching
        v_true_hat = abs(float(vo_speed)) if vo_speed is not None else v_wheel_abs
        meas_dx, meas_dy = pred_dx, pred_dy

        if self.last_scan_points is not None and len(current_pts) > 20 and len(self.last_scan_points) > 20:
            curr_center = np.median(current_pts, axis=0)
            prev_center = np.median(self.last_scan_points, axis=0)
            diff = prev_center - curr_center

            cy, sy = math.cos(current_yaw), math.sin(current_yaw)
            scan_dx_total = diff[0] * cy - diff[1] * sy
            scan_dy_total = diff[0] * sy + diff[1] * cy

            dt_scan = max(dt, current_time - self.last_scan_time)
            scan_speed = math.sqrt(scan_dx_total * scan_dx_total + scan_dy_total * scan_dy_total) / dt_scan
            if vo_speed is None:
                v_true_hat = scan_speed
            meas_dx = scan_dx_total * (dt / dt_scan)
            meas_dy = scan_dy_total * (dt / dt_scan)

        # Global Slip: S_global = 1.0 - (|v_true| / (|v_wheel| + eps))
        if v_wheel_abs > 0.12:
            self.s_global = float(np.clip(1.0 - (abs(v_true_hat) / (v_wheel_abs + 1e-3)), 0.0, 1.0))
        else:
            self.s_global = 0.0
        if rl_p_slip is not None:
            self.s_global = float(np.clip(max(self.s_global, 0.5 * self.s_global + 0.5 * float(rl_p_slip)), 0.0, 1.0))

        # Freeze wheel encoder updates in SLAM whenever S_global > 0.70 for > 0.35 s
        if self.s_global > 0.70:
            self.high_slip_accum_s += dt
        else:
            self.high_slip_accum_s = 0.0

        self.encoder_frozen = self.high_slip_accum_s > 0.35
        self.wheel_slip_detected = self.encoder_frozen or (self.s_global > 0.60)
        self.slip_ratio = self.s_global

        if self.encoder_frozen:
            # Freeze fake encoder dead-reckoning; rely strictly on scan-matched displacement
            matched_dx = meas_dx if abs(v_true_hat) > 0.03 else 0.0
            matched_dy = meas_dy if abs(v_true_hat) > 0.03 else 0.0
        elif self.wheel_slip_detected:
            matched_dx = meas_dx
            matched_dy = meas_dy
        else:
            matched_dx = 0.8 * pred_dx + 0.2 * meas_dx
            matched_dy = 0.8 * pred_dy + 0.2 * meas_dy

        # Per-wheel slip ratio relative to true body speed v_true_hat
        wheel_slips = [0.0] * 6
        if wheel_velocities and len(wheel_velocities) == 6:
            for idx, w in enumerate(wheel_velocities):
                v_w = abs(w * r_wheel)
                denom = max(v_w, abs(v_true_hat), 0.05)
                s_i = abs(v_w - abs(v_true_hat)) / denom
                wheel_slips[idx] = float(np.clip(s_i, 0.0, 1.0))

        tcs_needed = any(s > 0.25 for s in wheel_slips)

        # Update pose (smoothly blend lateral position towards LiDAR corridor ground truth)
        self.pose[0] += matched_dx
        # Fuse dead-reckoned dy with LiDAR lateral position measurement
        self.pose[1] = 0.85 * (self.pose[1] + matched_dy) + 0.15 * corridor_y

        # 5. Update 2D Occupancy Grid Map (at 5 Hz cadence)
        # When mapping is paused (e.g. during telescopic mast ascent/profiling),
        # skip grid updating so elevated mast never creates false obstacle walls.
        should_update_grid = not (self.mapping_paused or mapping_paused)
        if should_update_grid and len(ranges) >= 360 and (current_time - self.last_scan_time) >= 0.19:
            self.grid.update_scan(
                robot_x=self.pose[0],
                robot_y=self.pose[1],
                robot_yaw=self.pose[2],
                ranges=r_arr,
                angles=self.angles,
                max_lidar_range=7.5
            )
            self.last_scan_points = current_pts
            self.last_scan_time = current_time

        return {
            "x": float(self.pose[0]),
            "y": float(self.pose[1]),
            "yaw": float(self.pose[2]),
            "yaw_deg": float(np.degrees(self.pose[2])),
            "d_left": d_left,
            "d_right": d_right,
            "d_forward": d_forward,
            "corridor_offset_y": float(corridor_y),
            "corridor_heading_err": float(corridor_yaw_err),
            "wheel_slip_detected": self.wheel_slip_detected,
            "slip_ratio": float(self.slip_ratio),
            "s_global": float(self.s_global),
            "encoder_frozen": self.encoder_frozen,
            "wheel_slips": wheel_slips,
            "tcs_active": tcs_needed,
        }
