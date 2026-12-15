"""
M.I.N.E.R.S. 2D Occupancy Grid Mapping
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

Lightweight 2D log-odds occupancy grid for subterranean tunnel mapping on Raspberry Pi 5.
"""

import math
from typing import Tuple, List, Optional
import numpy as np

class OccupancyGrid2D:
    """
    2D Log-Odds Occupancy Grid Map.
    Default covers -5.0m to +30.0m in X and -4.0m to +4.0m in Y at 0.05m resolution.
    Memory footprint: 700 x 160 = 112,000 cells (~112 KB float32), ideal for Raspberry Pi 5.
    """
    def __init__(
        self,
        min_x: float = -5.0,
        max_x: float = 30.0,
        min_y: float = -4.0,
        max_y: float = 4.0,
        resolution: float = 0.05,
        p_prior: float = 0.5,
        p_occ: float = 0.85,
        p_free: float = 0.35,
    ):
        self.min_x = min_x
        self.max_x = max_x
        self.min_y = min_y
        self.max_y = max_y
        self.res = resolution
        
        self.width_cells = int(math.ceil((max_x - min_x) / self.res))
        self.height_cells = int(math.ceil((max_y - min_y) / self.res))
        
        # Log-odds update values
        self.l_prior = math.log(p_prior / (1.0 - p_prior))
        self.l_occ = math.log(p_occ / (1.0 - p_occ))
        self.l_free = math.log(p_free / (1.0 - p_free))
        
        # Max/min bounds to prevent saturation
        self.l_max = 5.0
        self.l_min = -5.0
        
        # Grid storage in float32
        self.grid = np.full((self.width_cells, self.height_cells), self.l_prior, dtype=np.float32)

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        gx = int((x - self.min_x) / self.res)
        gy = int((y - self.min_y) / self.res)
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        x = self.min_x + (gx + 0.5) * self.res
        y = self.min_y + (gy + 0.5) * self.res
        return x, y

    def is_in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width_cells and 0 <= gy < self.height_cells

    def update_scan(
        self,
        robot_x: float,
        robot_y: float,
        robot_yaw: float,
        ranges: np.ndarray,
        angles: np.ndarray,
        max_lidar_range: float = 8.0
    ):
        """
        Updates the occupancy grid using a 2D LiDAR scan via Bresenham ray-tracing.
        """
        rgx, rgy = self.world_to_grid(robot_x, robot_y)
        if not self.is_in_bounds(rgx, rgy):
            return

        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)

        # Subsample rays for fast CPU execution on Raspberry Pi (step of 2 rays -> 180 rays)
        for i in range(0, len(ranges), 2):
            r = ranges[i]
            if r <= 0.12 or np.isnan(r):
                continue
            
            is_hit = r < (max_lidar_range - 0.05)
            r_clamped = min(r, max_lidar_range)
            
            # Ray angle in robot frame
            theta = angles[i]
            # World coordinates of beam endpoint
            beam_world_angle = robot_yaw + theta
            hit_x = robot_x + r_clamped * math.cos(beam_world_angle)
            hit_y = robot_y + r_clamped * math.sin(beam_world_angle)
            
            hgx, hgy = self.world_to_grid(hit_x, hit_y)
            
            # Trace ray
            line_cells = self._bresenham_line(rgx, rgy, hgx, hgy)
            
            # Update free cells along ray
            for gx, gy in line_cells[:-1]:
                if self.is_in_bounds(gx, gy):
                    self.grid[gx, gy] = max(self.l_min, self.grid[gx, gy] + self.l_free)
                    
            # Update obstacle endpoint cell if within range
            if is_hit and line_cells:
                egx, egy = line_cells[-1]
                if self.is_in_bounds(egx, egy):
                    self.grid[egx, egy] = min(self.l_max, self.grid[egx, egy] + self.l_occ)

    def _bresenham_line(self, x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
        """Fast Bresenham ray tracing algorithm."""
        cells = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        cx, cy = x0, y0
        while True:
            cells.append((cx, cy))
            if cx == x1 and cy == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                cx += sx
            if e2 < dx:
                err += dx
                cy += sy
        return cells

    def get_probability_grid(self) -> np.ndarray:
        """Returns 2D occupancy probability values in [0.0, 1.0]."""
        return 1.0 - (1.0 / (1.0 + np.exp(self.grid)))
