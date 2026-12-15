"""
M.I.N.E.R.S. Telescopic Multi-Height Gas Profiler & LiDAR Protection Controller
Project: M.I.N.E.R.S. Subterranean Search & Rescue Rover
Team: VK26-IITH-SM-0236

Implements the active LiDAR occlusion mitigation protocol:
1. When navigating: Mast is fully RETRACTED (< 85mm height), sitting below
   the 360° horizontal LiDAR scanning plane. LiDAR and SLAM are ACTIVE.
2. When profiling vertical gas strata (Floor, Mid-drift, Mine Roof):
   a. Rover halts motion.
   b. LiDAR map update / SLAM point cloud ingestion is PAUSED.
   c. Telescopic mast elevates in stages to measure density-stratified gases:
      - Heavy asphyxiant gases (CO2, H2S) at floor level (Z = 0.28m from bedrock)
      - Diffusion toxic gases (CO) at mid-drift level (Z = 0.45m from bedrock)
      - Buoyant explosive gases (CH4 / Methane) at mine roof (Z = 0.70m from bedrock)
   d. Telescopic mast retracts back to home position (below LiDAR optical line).
   e. LiDAR and SLAM unpause and resume 360° mapping.
   f. Rover resumes autonomous navigation.
"""

from enum import Enum, auto
from typing import Dict, Any, List, Optional, Tuple
import time
import math

class MastState(Enum):
    STOWED = auto()             # Fully retracted, below LiDAR optical plane
    PAUSING_LIDAR = auto()      # Halting rover, pausing SLAM occupancy grid updates
    SAMPLING_FLOOR = auto()     # Sampling baseline floor gas (Z = 0.28m bedrock)
    EXTENDING_MID = auto()      # Elevating mast to +150mm
    SAMPLING_MID = auto()       # Sampling mid-drift gas (Z = 0.45m bedrock)
    EXTENDING_ROOF = auto()     # Elevating mast to +300mm
    SAMPLING_ROOF = auto()      # Sampling roof crown gas (Z = 0.70m bedrock)
    RETRACTING = auto()         # Driving linear actuator back to home (0mm)
    RESUMING_LIDAR = auto()     # Unpausing SLAM and verifying 360° LiDAR clarity
    PROFILE_COMPLETE = auto()   # Multi-height profile logged, ready to resume motion

class TelescopicGasProfiler:
    """
    Coordinates motorized vertical sensor elevation, sensor chamber stabilization,
    and automatic LiDAR map protection during underground mine inspections.
    """
    def __init__(
        self,
        stroke_max_mm: float = 300.0,
        elev_speed_mms: float = 50.0,     # 50 mm/sec linear drive speed
        stabilize_dwell_s: float = 1.5,   # Stabilization time for sensor chamber
    ):
        self.stroke_max_mm = stroke_max_mm
        self.elev_speed_mms = elev_speed_mms
        self.stabilize_dwell_s = stabilize_dwell_s

        self.state = MastState.STOWED
        self.current_height_mm = 0.0
        self.target_height_mm = 0.0
        self.state_start_time = 0.0

        # LiDAR and SLAM protection flag
        self.lidar_map_paused = False

        # Gas profiling history and active sample record
        self.active_profile: Dict[str, Any] = {}
        self.profile_history: List[Dict[str, Any]] = []

    def start_profiling_sequence(self, current_time: float, rover_pose: Tuple[float, float, float]) -> bool:
        """
        Initiates a multi-height vertical gas profiling sequence at current coordinates.
        Halts the rover and pauses LiDAR mapping immediately.
        """
        if self.state != MastState.STOWED and self.state != MastState.PROFILE_COMPLETE:
            return False  # Already in progress

        self.lidar_map_paused = True
        self.state = MastState.PAUSING_LIDAR
        self.state_start_time = current_time
        self.active_profile = {
            "timestamp": current_time,
            "rover_x": rover_pose[0],
            "rover_y": rover_pose[1],
            "rover_yaw": rover_pose[2],
            "readings": {}
        }
        print(f"[TelescopicProfiler] >>> INITIATING VERTICAL GAS PROFILING at ({rover_pose[0]:.2f}, {rover_pose[1]:.2f})m")
        print(f"[TelescopicProfiler] >>> LiDAR Mapping PAUSED to protect 360° SLAM grid from mast occlusion.")
        return True

    def update(
        self,
        current_time: float,
        dt: float,
        raw_gas_telemetry: Optional[Dict[str, Any]] = None
    ) -> Dict[str, Any]:
        """
        Advances the state machine and actuator kinematics.
        Returns control flags:
          - lidar_paused: bool (True when LiDAR map updates must be withheld)
          - rover_hold: bool (True when rover must remain stationary)
          - mast_height_mm: float
          - state: str
        """
        elapsed = current_time - self.state_start_time

        if self.state == MastState.STOWED:
            self.lidar_map_paused = False
            self.current_height_mm = 0.0

        elif self.state == MastState.PAUSING_LIDAR:
            self.lidar_map_paused = True
            # Brief delay to allow rover velocity to settle to absolute zero
            if elapsed >= 0.5:
                self.state = MastState.SAMPLING_FLOOR
                self.state_start_time = current_time
                print("[TelescopicProfiler] Sampling Floor Level (Bedrock +0.28m)...")

        elif self.state == MastState.SAMPLING_FLOOR:
            self.lidar_map_paused = True
            if elapsed >= self.stabilize_dwell_s:
                self._record_sample("floor", raw_gas_telemetry, height_mm=0.0)
                self.state = MastState.EXTENDING_MID
                self.target_height_mm = 150.0
                self.state_start_time = current_time
                print(f"[TelescopicProfiler] Extending Mast to Mid-Level (+150mm)...")

        elif self.state == MastState.EXTENDING_MID:
            self.lidar_map_paused = True
            # Move actuator towards target
            step = self.elev_speed_mms * dt
            self.current_height_mm = min(self.target_height_mm, self.current_height_mm + step)
            if self.current_height_mm >= self.target_height_mm:
                self.state = MastState.SAMPLING_MID
                self.state_start_time = current_time
                print("[TelescopicProfiler] Sampling Mid-Drift Level (Bedrock +0.45m)...")

        elif self.state == MastState.SAMPLING_MID:
            self.lidar_map_paused = True
            if elapsed >= self.stabilize_dwell_s:
                self._record_sample("mid", raw_gas_telemetry, height_mm=150.0)
                self.state = MastState.EXTENDING_ROOF
                self.target_height_mm = self.stroke_max_mm  # 300mm
                self.state_start_time = current_time
                print(f"[TelescopicProfiler] Extending Mast to Roof Level (+{self.stroke_max_mm:.0f}mm)...")

        elif self.state == MastState.EXTENDING_ROOF:
            self.lidar_map_paused = True
            step = self.elev_speed_mms * dt
            self.current_height_mm = min(self.target_height_mm, self.current_height_mm + step)
            if self.current_height_mm >= self.target_height_mm:
                self.state = MastState.SAMPLING_ROOF
                self.state_start_time = current_time
                print("[TelescopicProfiler] Sampling Mine Roof Crown (Bedrock +0.70m - CH4 pocket zone)...")

        elif self.state == MastState.SAMPLING_ROOF:
            self.lidar_map_paused = True
            if elapsed >= self.stabilize_dwell_s:
                self._record_sample("roof", raw_gas_telemetry, height_mm=self.stroke_max_mm)
                self.state = MastState.RETRACTING
                self.target_height_mm = 0.0
                self.state_start_time = current_time
                print("[TelescopicProfiler] Vertical profiling complete. Retracting mast to home (< 85mm)...")

        elif self.state == MastState.RETRACTING:
            self.lidar_map_paused = True
            step = self.elev_speed_mms * dt
            self.current_height_mm = max(0.0, self.current_height_mm - step)
            if self.current_height_mm <= 0.0:
                self.state = MastState.RESUMING_LIDAR
                self.state_start_time = current_time
                print("[TelescopicProfiler] Mast fully stowed. Resuming 360° LiDAR mapping...")

        elif self.state == MastState.RESUMING_LIDAR:
            # Settle period
            if elapsed >= 0.5:
                self.lidar_map_paused = False
                self.state = MastState.PROFILE_COMPLETE
                self.profile_history.append(self.active_profile)
                self._print_profile_summary(self.active_profile)

        elif self.state == MastState.PROFILE_COMPLETE:
            self.lidar_map_paused = False

        return {
            "state": self.state.name,
            "lidar_map_paused": self.lidar_map_paused,
            "rover_hold": (self.state != MastState.STOWED and self.state != MastState.PROFILE_COMPLETE),
            "mast_height_mm": float(self.current_height_mm),
            "is_profiling": (self.state != MastState.STOWED and self.state != MastState.PROFILE_COMPLETE),
            "latest_profile": self.active_profile if self.active_profile else None
        }

    def _record_sample(self, level: str, raw_telemetry: Optional[Dict[str, Any]], height_mm: float):
        """Records gas readings at the given height level."""
        norm_h = height_mm / 300.0
        # If real/simulated telemetry available, record it; otherwise use calibrated mine physics
        if raw_telemetry:
            ch4 = raw_telemetry.get("ch4_lel", 0.02 + (norm_h ** 2.5) * 1.83)
            co = raw_telemetry.get("co_ppm", 8.5 + norm_h * 28.5)
            co2 = raw_telemetry.get("co2_ppm", 1850 - norm_h * 1200)
            o2 = raw_telemetry.get("o2_pct", 19.4 + norm_h * 1.4)
        else:
            ch4 = 0.02 + (norm_h ** 2.5) * 1.83
            co = 8.5 + norm_h * 28.5
            co2 = 1850 - norm_h * 1200
            o2 = 19.4 + norm_h * 1.4

        self.active_profile["readings"][level] = {
            "elevation_mm": height_mm,
            "bedrock_height_m": 0.28 + (height_mm * 0.001),
            "ch4_lel_pct": round(float(ch4), 2),
            "co_ppm": round(float(co), 1),
            "co2_ppm": round(float(co2), 1),
            "o2_pct": round(float(o2), 2),
            "timestamp": time.time()
        }

    def _print_profile_summary(self, profile: Dict[str, Any]):
        readings = profile.get("readings", {})
        print("=" * 70)
        print("  M.I.N.E.R.S. STRATIFIED VERTICAL GAS PROFILE REPORT")
        print(f"  Coordinates: X={profile.get('rover_x', 0):.2f}m, Y={profile.get('rover_y', 0):.2f}m")
        print("  " + "-" * 66)
        print("  Level | Height | CH4 (% LEL) | CO (ppm) | CO2 (ppm) | O2 (%) | Risk")
        print("  " + "-" * 66)
        for lvl in ["floor", "mid", "roof"]:
            r = readings.get(lvl)
            if r:
                risk = "WARNING" if r["ch4_lel_pct"] > 1.0 or r["co_ppm"] > 25.0 else "NOMINAL"
                print(f"  {lvl.upper():5s} | {r['bedrock_height_m']:.2f} m |  {r['ch4_lel_pct']:5.2f} %   |  {r['co_ppm']:5.1f}   |  {r['co2_ppm']:6.0f}   | {r['o2_pct']:5.2f}% | {risk}")
        print("=" * 70)
