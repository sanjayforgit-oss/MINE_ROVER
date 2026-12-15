"""
M.I.N.E.R.S. Subterranean Search & Rescue Mission Manager
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

from enum import Enum, auto
from typing import Dict, Any, Tuple, Optional
import time
from .telescopic_gas_profiler import TelescopicGasProfiler

class MissionState(Enum):
    STANDBY = auto()
    EXPLORATION = auto()
    AVOIDING_OBSTACLE = auto()
    SURVIVOR_DETECTED = auto()
    HAZARD_RETREAT = auto()
    ATEX_RETREAT = auto()
    TELESCOPIC_GAS_PROFILING = auto()
    MISSION_HALTED = auto()

class MissionManager:
    """
    Coordinates mission autonomy state transitions for subterranean rescue.
    Includes ATEX / MSHA automated retreat protocols for explosive atmospheres.
    """
    def __init__(self, gas_policy: str = "mark_and_continue"):
        self.state = MissionState.STANDBY
        self.state_enter_time = time.time()
        self.survivors_found = 0
        self.last_detection_info = ""
        self.gas_policy = gas_policy  # "mark_and_continue" (default) or "atex_retreat"
        self.gas_hazard_markers = []  # List of dicts: {"time", "x", "y", "status"}
        self.telescopic_profiler = TelescopicGasProfiler()
        self.last_profile_time = 0.0

    def set_state(self, new_state: MissionState, reason: str = "") -> None:
        if new_state != self.state:
            print(f"[MissionManager] Transition: {self.state.name} -> {new_state.name} ({reason})")
            self.state = new_state
            self.state_enter_time = time.time()

    def update(
        self,
        is_safe: bool,
        safety_status: str,
        obstacle_decision: Tuple[float, float, str],
        ai_detections: list,
        rover_pose: Optional[Tuple[float, float]] = None,
    ) -> Tuple[float, float, bool]:
        """
        Updates mission state and returns:
          (commanded_v: float, commanded_w: float, e_stop: bool)
        """
        now = time.time()
        target_v, target_w, obs_reason = obstacle_decision

        # Priority 1: Environmental Safety Alarm or Gas Hazard Policy
        if not is_safe:
            is_gas_alarm = ("METHANE" in safety_status) or ("O2" in safety_status)
            if is_gas_alarm and self.gas_policy == "mark_and_continue":
                rx, ry = rover_pose if rover_pose is not None else (0.0, 0.0)
                if not self.gas_hazard_markers or (
                    abs(rx - self.gas_hazard_markers[-1]["x"]) > 0.75
                    or abs(ry - self.gas_hazard_markers[-1]["y"]) > 0.75
                ):
                    self.gas_hazard_markers.append({"time": now, "x": rx, "y": ry, "status": safety_status})
                    print(f"[MissionManager] GAS HAZARD MARKED at ({rx:.2f}, {ry:.2f})m: {safety_status} — Continuing exploration.")
            elif "METHANE" in safety_status:
                self.set_state(MissionState.ATEX_RETREAT, safety_status)
                # ATEX Autonomous Reverse Retreat along entry heading
                return -0.32, 0.0, False
            else:
                self.set_state(MissionState.HAZARD_RETREAT, safety_status)
                return 0.0, 0.0, True

        # Recovery from ATEX Retreat once safe
        if self.state == MissionState.ATEX_RETREAT:
            if is_safe:
                self.set_state(MissionState.MISSION_HALTED, "Safe retreat boundary achieved. Standing by.")
                return 0.0, 0.0, False
            else:
                return -0.32, 0.0, False

        # Priority 2: AI Survivor Detection
        for det in ai_detections:
            if det.label in ("trapped_survivor", "miner_survivor") and det.confidence >= 0.70:
                self.survivors_found += 1
                self.last_detection_info = f"Survivor detected with {det.confidence*100:.1f}% confidence"
                self.set_state(MissionState.SURVIVOR_DETECTED, self.last_detection_info)
                # Halt rover at safe distance and lock coordinates
                return 0.0, 0.0, False

        # State Handling
        if self.state == MissionState.STANDBY:
            # Transition to exploration after initial startup
            if (now - self.state_enter_time) > 1.0:
                self.set_state(MissionState.EXPLORATION, "Initial startup checks complete")
            return 0.0, 0.0, False

        elif self.state == MissionState.EXPLORATION:
            if "OBSTACLE" in obs_reason or "SLOWDOWN" in obs_reason or "AVOID" in obs_reason:
                self.set_state(MissionState.AVOIDING_OBSTACLE, obs_reason)
            return target_v, target_w, False

        elif self.state == MissionState.AVOIDING_OBSTACLE:
            if "CLEAR" in obs_reason:
                self.set_state(MissionState.EXPLORATION, "Path clear")
            return target_v, target_w, False

        elif self.state == MissionState.TELESCOPIC_GAS_PROFILING:
            profiler_res = self.telescopic_profiler.update(current_time=now, dt=0.05)
            if not profiler_res["is_profiling"]:
                self.set_state(MissionState.EXPLORATION, "Vertical gas profiling sequence complete. Resumed mapping.")
            return 0.0, 0.0, False

        elif self.state == MissionState.SURVIVOR_DETECTED:
            # Stay locked on survivor location
            return 0.0, 0.0, False

        elif self.state == MissionState.HAZARD_RETREAT:
            return 0.0, 0.0, True

        return 0.0, 0.0, False

    def trigger_vertical_gas_profile(self, current_time: float, rover_pose: Tuple[float, float, float]) -> bool:
        """
        Manually or autonomously triggers a multi-height gas profiling sequence.
        """
        started = self.telescopic_profiler.start_profiling_sequence(current_time, rover_pose)
        if started:
            self.set_state(MissionState.TELESCOPIC_GAS_PROFILING, "Sampling stratified multi-height gases")
        return started

