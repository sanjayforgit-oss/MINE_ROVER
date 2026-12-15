"""
M.I.N.E.R.S. Simulated Mast Stereo Camera (B = 0.12m, 640x480 @ 30 FPS)
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

Generates physically calibrated Left/Right RGB images, 32FC1 depth map,
disparity map, and 3D point clouds in rover frame for the 2.5D Elevation
Traversability Costmap.
"""

import math
from typing import Dict, Any, List, Optional
import numpy as np


def _quat_to_rot_matrix(q: np.ndarray) -> np.ndarray:
    """Converts [qx, qy, qz, qw] quaternion to 3x3 rotation matrix."""
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float32)


class SimulatedStereoCamera:
    """
    Simulated Waveshare IMX219-83 Binocular Stereo Camera mounted on the rover mast.
    Hardware Specs:
      - Baseline: B = 0.06 m (60 mm)
      - Resolution: 640 x 480 @ 30 FPS
      - FOV: 83° Diagonal | 73° Horizontal | 50° Vertical
      - Usable Stereo Depth Range: 0.32 m to 2.80 m (with B=60mm disparity noise)
      - Mast mount: (+0.22m X, 0.0m Y, +0.28m Z above chassis) tilted 20° downward
    """

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        fps: float = 30.0,
        baseline_m: float = 0.06,
        hfov_deg: float = 73.0,
        vfov_deg: float = 50.0,
        tilt_down_deg: float = 20.0,
        mount_offset: Optional[np.ndarray] = None,
        min_depth: float = 0.32,
        max_depth: float = 2.80,
    ):
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.period = 1.0 / self.fps
        self.baseline = float(baseline_m)
        self.hfov_rad = math.radians(hfov_deg)
        self.vfov_rad = math.radians(vfov_deg)
        self.tilt_rad = math.radians(tilt_down_deg)
        self.mount_offset = (
            np.array(mount_offset, dtype=np.float32)
            if mount_offset is not None
            else np.array([0.22, 0.0, 0.28], dtype=np.float32)
        )
        self.min_depth = float(min_depth)
        self.max_depth = float(max_depth)

        # Intrinsics at full 640x480 matching 73° H x 50° V FOV
        self.fx = (self.width / 2.0) / math.tan(self.hfov_rad / 2.0)
        self.fy = (self.height / 2.0) / math.tan(self.vfov_rad / 2.0)
        self.cx = self.width / 2.0
        self.cy = self.height / 2.0

        # Native raycast grid (160x120 -> 4x upsample to 640x480 for 30 FPS speed)
        self.rc_w = 160
        self.rc_h = 120
        u = (np.arange(self.rc_w, dtype=np.float32) + 0.5) * (self.width / self.rc_w)
        v = (np.arange(self.rc_h, dtype=np.float32) + 0.5) * (self.height / self.rc_h)
        uu, vv = np.meshgrid(u, v)

        # Camera-frame rays (X forward, Y left, Z up in rover frame; pitched down by tilt_rad)
        cam_x = np.ones_like(uu)
        cam_y = -(uu - self.cx) / self.fx
        cam_z = -(vv - self.cy) / self.fy

        c_t = math.cos(self.tilt_rad)
        s_t = math.sin(self.tilt_rad)
        # Pitch down around Y-axis: x' = x*cos(t) + z*sin(t), z' = -x*sin(t) + z*cos(t)
        rx = cam_x * c_t + cam_z * s_t
        ry = cam_y
        rz = -cam_x * s_t + cam_z * c_t

        norms = np.sqrt(rx * rx + ry * ry + rz * rz)
        self.dirs_body = np.stack([rx / norms, ry / norms, rz / norms], axis=-1).reshape(-1, 3)  # (N, 3)
        self.cos_fwd = (cam_x / norms).reshape(-1)  # Z_cam / ||ray|| for planar depth conversion

        self.last_update_time = -1.0
        self.latest_packet: Optional[Dict[str, Any]] = None

    def should_update(self, current_time: float) -> bool:
        if self.last_update_time < 0.0:
            return True
        return (current_time - self.last_update_time) >= (self.period - 1e-5)

    def _raycast_boxes(
        self,
        origin: np.ndarray,
        dirs_w: np.ndarray,
        t_min: np.ndarray,
        mat_id: np.ndarray,
        obstacles: Optional[List[Dict[str, Any]]],
    ) -> None:
        """Vectorized slab ray-AABB intersection in world coordinates."""
        if not obstacles:
            return
        inv_d = np.where(np.abs(dirs_w) > 1e-6, 1.0 / dirs_w, 1e6)

        for obs in obstacles:
            pos = obs["pos"]
            if "hx" in obs and "hy" in obs:
                hx = float(obs["hx"])
                hy = float(obs["hy"])
                hz = float(obs.get("hz", pos[2]))
                cz = float(pos[2]) if len(pos) > 2 else hz
                bmin = np.array([pos[0] - hx, pos[1] - hy, max(0.0, cz - hz)], dtype=np.float32)
                bmax = np.array([pos[0] + hx, pos[1] + hy, cz + hz], dtype=np.float32)
            else:
                r = float(obs.get("radius", 0.3))
                h = float(obs.get("height", 0.4))
                bmin = np.array([pos[0] - r, pos[1] - r, 0.0], dtype=np.float32)
                bmax = np.array([pos[0] + r, pos[1] + r, h], dtype=np.float32)

            t1 = (bmin[None, :] - origin[None, :]) * inv_d
            t2 = (bmax[None, :] - origin[None, :]) * inv_d
            tmin_box = np.max(np.minimum(t1, t2), axis=1)
            tmax_box = np.min(np.maximum(t1, t2), axis=1)

            hit = (tmax_box >= np.maximum(tmin_box, self.min_depth)) & (tmin_box < t_min)
            t_min[hit] = tmin_box[hit]
            mat_id[hit] = 2  # Obstacle / rock

    def capture(
        self,
        current_time: float,
        chassis_pos: np.ndarray,
        chassis_quat: np.ndarray,
        obstacles: Optional[List[Dict[str, Any]]] = None,
        tunnel_half_width: float = 3.15,
        zero_lux: bool = True,
        dust_extinction: float = 0.15,
    ) -> Dict[str, Any]:
        """
        Captures synchronized stereo depth, disparity, 3D point cloud, and synthetic L/R images.
        """
        self.last_update_time = current_time

        rot = _quat_to_rot_matrix(chassis_quat)
        origin_w = chassis_pos.astype(np.float32) + rot @ self.mount_offset
        dirs_w = self.dirs_body @ rot.T  # (N, 3)

        n_rays = dirs_w.shape[0]
        t_min = np.full(n_rays, self.max_depth, dtype=np.float32)
        mat_id = np.zeros(n_rays, dtype=np.int8)  # 0=far, 1=ground, 2=rock/obstacle, 3=wall

        # 1. Ground plane intersection (z = 0)
        down_mask = dirs_w[:, 2] < -1e-4
        t_ground = np.where(down_mask, -origin_w[2] / np.where(down_mask, dirs_w[:, 2], -1.0), self.max_depth)
        g_hit = down_mask & (t_ground >= self.min_depth) & (t_ground < t_min)
        t_min[g_hit] = t_ground[g_hit]
        mat_id[g_hit] = 1

        # 2. Tunnel side walls (y = +/- tunnel_half_width)
        for wall_y in (-tunnel_half_width, tunnel_half_width):
            w_mask = np.abs(dirs_w[:, 1]) > 1e-4
            t_wall = np.where(w_mask, (wall_y - origin_w[1]) / np.where(w_mask, dirs_w[:, 1], 1.0), self.max_depth)
            w_hit = w_mask & (t_wall >= self.min_depth) & (t_wall < t_min)
            t_min[w_hit] = t_wall[w_hit]
            mat_id[w_hit] = 3

        # 3. 3D Obstacle / Rock AABBs
        self._raycast_boxes(origin_w, dirs_w, t_min, mat_id, obstacles)

        # Convert ray distance to planar Z-depth + realistic IMX219-83 quadratic stereo noise
        # dz = (z^2 * sigma_disp) / (fx * B) with sigma_disp ~ 0.15 px
        depth_raw = (t_min * self.cos_fwd).reshape(self.rc_h, self.rc_w)
        sigma_z = (depth_raw ** 2) * 0.15 / max(1.0, self.fx * self.baseline)
        noise = np.random.normal(0.0, 1.0, size=depth_raw.shape).astype(np.float32) * sigma_z
        valid_mask = (depth_raw >= self.min_depth) & (depth_raw <= self.max_depth)
        depth_rc = np.where(valid_mask, np.clip(depth_raw + noise, self.min_depth, self.max_depth), np.nan)

        # 3D point cloud in rover body frame (ONLY within valid IMX219-83 range 0.32m - 2.80m)
        pts_body = self.dirs_body * t_min[:, None] + self.mount_offset[None, :]
        valid_pts = (t_min >= self.min_depth) & (t_min <= self.max_depth)
        points_robot = pts_body[valid_pts]

        # Upsample 160x120 -> 640x480 via fast 4x4 nearest/repeat
        depth_full = np.repeat(np.repeat(depth_rc, 4, axis=0), 4, axis=1)
        depth_vis = np.nan_to_num(depth_full, nan=self.max_depth)
        disparity_full = np.where(np.isnan(depth_full), 0.0, (self.fx * self.baseline) / np.maximum(depth_vis, 0.1))

        # Render Zero-Lux mast spotlight + Beer-Lambert volumetric dust scattering
        mat_full = np.repeat(np.repeat(mat_id.reshape(self.rc_h, self.rc_w), 4, axis=0), 4, axis=1)
        if zero_lux:
            # Dual 60-deg cone spotlight falloff from center + inverse-square distance
            uu_n = (np.arange(self.width, dtype=np.float32) - self.cx) / self.cx
            vv_n = (np.arange(self.height, dtype=np.float32) - self.cy) / self.cy
            r2 = (uu_n[None, :] ** 2) + (vv_n[:, None] ** 2)
            cone = np.exp(-1.8 * r2)
            direct_light = (230.0 * cone) / (1.0 + 0.45 * (depth_vis ** 2))
            transmittance = np.exp(-dust_extinction * depth_vis)
            backscatter = 42.0 * (1.0 - transmittance) * cone
            intensity = np.clip(direct_light * transmittance + backscatter, 2.0, 240.0)
        else:
            intensity = np.clip(220.0 / (1.0 + 0.35 * (depth_vis ** 2)), 12.0, 235.0)
        # Tint by surface type: ground=slate, rock=amber-brown, wall=dark rock
        left_rgb = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        left_rgb[..., 0] = np.clip(intensity * np.where(mat_full == 2, 1.15, 0.75), 0, 255).astype(np.uint8)
        left_rgb[..., 1] = np.clip(intensity * np.where(mat_full == 2, 0.80, 0.78), 0, 255).astype(np.uint8)
        left_rgb[..., 2] = np.clip(intensity * np.where(mat_full == 2, 0.55, 0.85), 0, 255).astype(np.uint8)

        # Right eye stereo horizontal shift approximation
        shift = int(round((self.fx * self.baseline) / 2.5))
        right_rgb = np.roll(left_rgb, -shift, axis=1)

        pkt = {
            "timestamp": float(current_time),
            "width": self.width,
            "height": self.height,
            "baseline_m": self.baseline,
            "fx": float(self.fx),
            "fy": float(self.fy),
            "cx": float(self.cx),
            "cy": float(self.cy),
            "depth_m": depth_full,
            "disparity_px": disparity_full,
            "left_image": left_rgb,
            "right_image": right_rgb,
            "points_robot": points_robot,
        }
        self.latest_packet = pkt
        return pkt
