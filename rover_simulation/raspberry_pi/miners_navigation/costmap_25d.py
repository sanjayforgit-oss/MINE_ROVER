"""
M.I.N.E.R.S. 2.5D Elevation Traversability Costmap (5 cm x 5 cm cells)
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

Rule-based traversability planner (no RL) calibrated to the NASA JPL OSR
dimensions (150mm diameter wheels, 105mm ground clearance):
  - Flat bypass gap (dh < 0.05 m): always detour onto flat path (lowest cost)
  - Climbable rock (0.05 m <= dh <= 0.12 m, slope <= 25 deg): align & climb only if no flat gap exists
  - Impassable obstacle (dh > 0.15 m or slope > 25 deg): Cost = inf, stop at 1.05m standoff & 4WS point-turn detour
"""

import math
from typing import Dict, Any, Optional, Tuple
import numpy as np


class Costmap25D:
    """
    Local 2.5D elevation & slope traversability grid in rover body frame.
    X: forward [0.25 m, 4.00 m], Y: lateral [-2.50 m, +2.50 m], 5 cm resolution.
    """

    def __init__(
        self,
        x_min: float = 0.65,
        x_max: float = 2.80,
        y_min: float = -2.20,
        y_max: float = 2.20,
        resolution: float = 0.05,
        ground_z_body: float = -0.22,
        flat_dh_max: float = 0.05,
        climb_dh_max: float = 0.12,
        impassable_dh: float = 0.15,
        max_slope_deg: float = 25.0,
        rover_half_width: float = 0.31,
    ):
        self.x_min = float(x_min)
        self.x_max = float(x_max)
        self.y_min = float(y_min)
        self.y_max = float(y_max)
        self.res = float(resolution)
        self.ground_z_body = float(ground_z_body)

        self.flat_dh_max = float(flat_dh_max)
        self.climb_dh_max = float(climb_dh_max)
        self.impassable_dh = float(impassable_dh)
        self.max_slope_deg = float(max_slope_deg)
        self.rover_half_width = float(rover_half_width)

        self.nx = int(round((self.x_max - self.x_min) / self.res))
        self.ny = int(round((self.y_max - self.y_min) / self.res))

        self.elevation = np.full((self.nx, self.ny), np.nan, dtype=np.float32)
        self.slope_deg = np.zeros((self.nx, self.ny), dtype=np.float32)
        self.cost = np.ones((self.nx, self.ny), dtype=np.float32)

    def update(self, points_robot: np.ndarray) -> None:
        """
        Projects 3D stereo point cloud (N, 3) in rover body frame into 5 cm x 5 cm
        elevation, slope, and traversability cost layers.
        """
        self.elevation.fill(np.nan)
        self.slope_deg.fill(0.0)
        self.cost.fill(1.0)

        if points_robot is None or len(points_robot) == 0:
            return

        pts = np.asarray(points_robot, dtype=np.float32)
        in_roi = (
            (pts[:, 0] >= self.x_min) & (pts[:, 0] < self.x_max)
            & (pts[:, 1] >= self.y_min) & (pts[:, 1] < self.y_max)
            & (pts[:, 2] < 1.2)
        )
        pts = pts[in_roi]
        if len(pts) == 0:
            return

        # Estimate floor reference from lowest 15% of points (robust to slight pitch)
        z_floor = float(np.percentile(pts[:, 2], 15))
        if abs(z_floor - self.ground_z_body) > 0.08:
            z_floor = self.ground_z_body

        dh = np.maximum(0.0, pts[:, 2] - z_floor)
        ix = np.clip(((pts[:, 0] - self.x_min) / self.res).astype(np.int32), 0, self.nx - 1)
        iy = np.clip(((pts[:, 1] - self.y_min) / self.res).astype(np.int32), 0, self.ny - 1)

        # Max elevation per cell
        elev = np.full((self.nx, self.ny), -1.0, dtype=np.float32)
        np.maximum.at(elev, (ix, iy), dh)
        valid = elev >= 0.0
        self.elevation[valid] = elev[valid]

        # Bogie-scale local slope (smoothed over 5x5 = 25cm bogie wheelbase footprint)
        filled = np.where(valid, elev, 0.0)
        pad = np.pad(filled, 2, mode="edge")
        smoothed = np.zeros_like(filled)
        for dx in range(5):
            for dy in range(5):
                smoothed += pad[dx : dx + self.nx, dy : dy + self.ny]
        smoothed /= 25.0
        gx = np.abs(np.gradient(smoothed, self.res, axis=0))
        gy = np.abs(np.gradient(smoothed, self.res, axis=1))
        grad = np.hypot(gx, gy)
        slope = np.degrees(np.arctan(grad))
        self.slope_deg = np.where(valid, slope, 0.0)

        # Assign traversability costs
        dh_map = np.where(valid, elev, 0.0)
        c = np.ones((self.nx, self.ny), dtype=np.float32)

        flat_mask = valid & (dh_map < self.flat_dh_max) & (self.slope_deg <= self.max_slope_deg)
        climb_mask = valid & (dh_map >= self.flat_dh_max) & (dh_map <= self.climb_dh_max) & (self.slope_deg <= self.max_slope_deg)
        risk_mask = valid & (dh_map > self.climb_dh_max) & (dh_map <= self.impassable_dh) & (self.slope_deg <= self.max_slope_deg)
        impass_mask = valid & ((dh_map > self.impassable_dh) | (self.slope_deg > self.max_slope_deg))

        c[flat_mask] = 1.0 + 2.0 * dh_map[flat_mask]
        c[climb_mask] = 10.0 + 40.0 * dh_map[climb_mask]
        c[risk_mask] = 80.0
        c[impass_mask] = np.inf
        self.cost = c

    def evaluate_corridor(
        self,
        lookahead_m: float = 2.60,
        corridor_half_width: float = 2.20,
    ) -> Dict[str, Any]:
        """
        Evaluates forward corridor and returns deterministic traversability decision:
          - FLAT_CLEAR: straight path has dh < 0.05m
          - DETOUR_FLAT: center blocked, but a flat bypass gap (dh < 0.05m) exists
          - CLIMB_ALIGN: no flat gap, rock is climbable (<= 0.12m, slope <= 25 deg)
          - IMPASSABLE_STOP_DETOUR: dh > 0.15m or slope > 25 deg (Cost = inf)
        """
        ix_end = min(self.nx, int((lookahead_m - self.x_min) / self.res))
        if ix_end <= 1:
            return {
                "action": "FLAT_CLEAR",
                "nearest_obstacle_dist": 99.0,
                "center_max_dh": 0.0,
                "center_max_slope_deg": 0.0,
                "flat_detour_y": None,
                "impassable": False,
            }

        hw_cells = max(1, int(math.ceil(self.rover_half_width / self.res)))
        cy = self.ny // 2

        elev_clean = np.where(np.isnan(self.elevation[:ix_end, :]), 0.0, self.elevation[:ix_end, :])
        slope_roi = self.slope_deg[:ix_end, :]
        cost_roi = self.cost[:ix_end, :]

        # Center corridor slice [cy - hw_cells : cy + hw_cells + 1]
        c_y0 = max(0, cy - hw_cells)
        c_y1 = min(self.ny, cy + hw_cells + 1)
        center_elev = elev_clean[:, c_y0:c_y1]
        center_slope = slope_roi[:, c_y0:c_y1]
        center_cost = cost_roi[:, c_y0:c_y1]

        center_max_dh = float(np.max(center_elev))
        center_max_slope = float(np.max(center_slope))
        center_impassable = bool(np.any(np.isinf(center_cost)))

        # Distance to first non-flat cell in center lane
        non_flat_rows = np.where(np.max(center_elev, axis=1) >= self.flat_dh_max)[0]
        if len(non_flat_rows) > 0:
            nearest_dist = float(self.x_min + non_flat_rows[0] * self.res)
        else:
            nearest_dist = 99.0

        if center_max_dh < self.flat_dh_max and not center_impassable:
            return {
                "action": "FLAT_CLEAR",
                "nearest_obstacle_dist": nearest_dist,
                "center_max_dh": center_max_dh,
                "center_max_slope_deg": center_max_slope,
                "flat_detour_y": None,
                "impassable": False,
            }

        # Search for a full rover-width flat bypass gap (dh < 0.05 m) within corridor_half_width
        max_iy_offset = int((corridor_half_width - self.rover_half_width) / self.res)
        best_detour_y = None
        best_abs_y = 1e9

        for iy in range(max(hw_cells, cy - max_iy_offset), min(self.ny - hw_cells, cy + max_iy_offset + 1)):
            lane_elev = elev_clean[:, iy - hw_cells : iy + hw_cells + 1]
            lane_cost = cost_roi[:, iy - hw_cells : iy + hw_cells + 1]
            if float(np.max(lane_elev)) < self.flat_dh_max and not np.any(np.isinf(lane_cost)):
                cand_y = self.y_min + (iy + 0.5) * self.res
                if abs(cand_y) < best_abs_y:
                    best_abs_y = abs(cand_y)
                    best_detour_y = float(cand_y)

        if best_detour_y is not None:
            return {
                "action": "DETOUR_FLAT",
                "nearest_obstacle_dist": nearest_dist,
                "center_max_dh": center_max_dh,
                "center_max_slope_deg": center_max_slope,
                "flat_detour_y": best_detour_y,
                "impassable": center_impassable,
            }

        # No flat gap exists: check for staircase / multi-step rise (each step <= 0.12 m)
        profile_x = np.max(center_elev, axis=1)
        step_jumps = np.diff(profile_x)
        max_step_jump = float(np.max(step_jumps)) if len(step_jumps) > 0 else center_max_dh
        if 0.04 <= max_step_jump <= self.climb_dh_max and center_max_dh >= 0.04:
            return {
                "action": "STAIR_DIAGONAL_CLIMB",
                "nearest_obstacle_dist": nearest_dist,
                "center_max_dh": center_max_dh,
                "center_max_slope_deg": center_max_slope,
                "flat_detour_y": None,
                "impassable": False,
            }

        # Single climbable rock (dh <= 0.12m and slope <= 25 deg)
        if not center_impassable and center_max_dh <= self.climb_dh_max and center_max_slope <= self.max_slope_deg:
            return {
                "action": "CLIMB_ALIGN",
                "nearest_obstacle_dist": nearest_dist,
                "center_max_dh": center_max_dh,
                "center_max_slope_deg": center_max_slope,
                "flat_detour_y": None,
                "impassable": False,
            }

        return {
            "action": "IMPASSABLE_STOP_DETOUR",
            "nearest_obstacle_dist": nearest_dist,
            "center_max_dh": center_max_dh,
            "center_max_slope_deg": center_max_slope,
            "flat_detour_y": None,
            "impassable": True,
        }
