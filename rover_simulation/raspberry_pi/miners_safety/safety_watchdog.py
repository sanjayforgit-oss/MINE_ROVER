"""
M.I.N.E.R.S. Onboard Safety Watchdog & Alarm Monitor
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

from typing import Dict, Any, Tuple
import numpy as np

class SafetyWatchdog:
    """
    Onboard safety supervisor running on the Raspberry Pi.
    Continuously validates:
      1. Environmental gas hazards:
         - Oxygen deficient atmosphere (< 19.5% volume)
         - Explosive methane concentration (> 20% LEL)
         - High coal dust particulate concentration (> 3.0 mg/m³)
         - Water flooding ingress detected
      2. Mechanical stability:
         - Excessive chassis roll/pitch tilt (> 35°) indicating rollover danger
      3. Power reserve:
         - LiFePO4 Battery SoC (< 15%)
    Enforces safe halt or retreat protocols.
    """
    def __init__(
        self,
        min_o2_pct: float = 19.5,
        max_methane_lel: float = 20.0,
        max_dust_mg_m3: float = 3.0,
        max_tilt_deg: float = 35.0,
        min_battery_soc: float = 15.0,
        max_cpu_temp_c: float = 85.0,
        min_buck_voltage_v: float = 4.75,
    ):
        self.min_o2 = min_o2_pct
        self.max_methane = max_methane_lel
        self.max_dust = max_dust_mg_m3
        self.max_tilt_rad = np.radians(max_tilt_deg)
        self.min_soc = min_battery_soc
        self.max_cpu_temp = max_cpu_temp_c
        self.min_buck_v = min_buck_voltage_v

        self.last_alarm_code = "SAFE"
        self.e_stop_active = False

    def evaluate(self, telemetry: Dict[str, Any]) -> Tuple[bool, str]:
        """
        Evaluates telemetry dictionary.
        Returns: (is_safe: bool, status_message: str)
        """
        # 1. Environmental checks
        env = telemetry.get("environmental", {})
        if env:
            o2 = env.get("o2_pct", 20.9)
            if o2 < self.min_o2:
                self.e_stop_active = True
                self.last_alarm_code = f"ALARM_O2_CRITICAL ({o2:.1f}%)"
                return False, self.last_alarm_code

            methane = env.get("methane_lel_pct", 0.0)
            if methane > self.max_methane:
                self.e_stop_active = True
                self.last_alarm_code = f"ALARM_METHANE_EXPLOSIVE ({methane:.1f}% LEL)"
                return False, self.last_alarm_code

            dust = env.get("coal_dust_mg_m3", 0.0)
            if dust > self.max_dust:
                self.last_alarm_code = f"WARNING_COAL_DUST ({dust:.2f} mg/m3)"

            if env.get("water_detected", False):
                self.e_stop_active = True
                self.last_alarm_code = "ALARM_WATER_FLOOD_INGRESS"
                return False, self.last_alarm_code

            soc = env.get("battery_soc_pct", 100.0)
            if soc < self.min_soc:
                self.last_alarm_code = f"WARNING_BATTERY_LOW ({soc:.1f}%)"

        # 2. IMU Tilt check (rollover protection)
        imu = telemetry.get("imu", {})
        if imu:
            roll = abs(imu.get("roll", 0.0))
            pitch = abs(imu.get("pitch", 0.0))
            if roll > self.max_tilt_rad or pitch > self.max_tilt_rad:
                self.e_stop_active = True
                self.last_alarm_code = f"ALARM_TIPOVER_RISK (r={np.degrees(roll):.1f}°, p={np.degrees(pitch):.1f}°)"
                return False, self.last_alarm_code

        # 3. Compute & Power health (Pi 5 thermal & buck converter voltage sag watchdog)
        sys_health = telemetry.get("system_health", {})
        if sys_health:
            cpu_temp = sys_health.get("cpu_temp_c", 45.0)
            if cpu_temp > self.max_cpu_temp:
                self.e_stop_active = True
                self.last_alarm_code = f"ALARM_PI5_OVERHEAT ({cpu_temp:.1f}°C > {self.max_cpu_temp}°C)"
                return False, self.last_alarm_code
            elif cpu_temp > 75.0:
                self.last_alarm_code = f"WARNING_PI5_THERMAL_THROTTLE ({cpu_temp:.1f}°C)"
                return True, self.last_alarm_code

            buck_v = sys_health.get("buck_voltage_v", 5.10)
            if buck_v < self.min_buck_v:
                self.e_stop_active = True
                self.last_alarm_code = f"ALARM_VOLTAGE_SAG_BROWNOUT ({buck_v:.2f}V < {self.min_buck_v}V)"
                return False, self.last_alarm_code

        self.e_stop_active = False
        return True, "SYSTEM_NOMINAL"
