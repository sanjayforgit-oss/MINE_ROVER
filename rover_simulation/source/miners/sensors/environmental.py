"""
M.I.N.E.R.S. Subterranean Mine Environmental & Hazard Telemetry Module
Simulates atmospheric gas sensors, particulate dust, water flooding, and battery power.
Sensors:
  - ASAIR AO-03 Oxygen Sensor (0–25% O2 vol, threshold alert < 19.5%)
  - GP2Y1010AU0F Optical Dust Sensor (0–0.5 mg/m³ particulate matter)
  - Carbon Monoxide (CO ppm) & Methane (CH4 % LEL) Mine Gas Monitors
  - Conductive Sump Water Level Detector (Boolean)
  - 12.8V 30Ah LiFePO4 Battery State-of-Charge (SoC) & Power Monitor
"""

import math
from typing import Dict, Any, Optional
import numpy as np

class SimulatedMineEnvironment:
    """
    Simulates subterranean atmospheric conditions, gas pockets, and power telemetry.
    """
    def __init__(
        self,
        base_o2_pct: float = 20.9,
        base_dust_mg_m3: float = 0.05,
        base_co_ppm: float = 5.0,
        base_ch4_pct_lel: float = 0.0,
        battery_capacity_ah: float = 30.0,
        battery_nominal_voltage: float = 12.8
    ):
        self.base_o2 = base_o2_pct
        self.base_dust = base_dust_mg_m3
        self.base_co = base_co_ppm
        self.base_ch4 = base_ch4_pct_lel
        
        self.battery_capacity_ah = battery_capacity_ah
        self.battery_voltage = battery_nominal_voltage
        self.battery_soc_pct = 98.5
        self.consumed_energy_wh = 0.0
        
        # Hazard triggers
        self.o2_hazard_zones = []       # List of dicts: {'pos': [x,y], 'radius': r, 'target_o2': 16.5}
        self.gas_hazard_zones = []      # List of dicts: {'pos': [x,y], 'radius': r, 'ch4_lel': 18.0}
        self.dust_zones = []            # List of dicts: {'pos': [x,y], 'radius': r, 'dust': 0.42}
        self.water_puddles = []         # List of dicts: {'pos': [x,y], 'radius': r}
        
    def add_hazard_zone(self, hazard_type: str, pos: tuple, radius: float, value: float):
        """Adds a local environmental hazard zone in the mine."""
        zone = {"pos": np.array(pos[:2]), "radius": radius, "value": value}
        if hazard_type == "o2_depletion":
            self.o2_hazard_zones.append(zone)
        elif hazard_type == "methane":
            self.gas_hazard_zones.append(zone)
        elif hazard_type == "dust":
            self.dust_zones.append(zone)
        elif hazard_type == "water":
            self.water_puddles.append(zone)
            
    def get_telemetry(
        self,
        current_time: float,
        rover_pos: np.ndarray,
        motor_current_draw_amps: float = 2.5
    ) -> Dict[str, Any]:
        """
        Calculates local environmental sensor readings at the rover's position.
        """
        r_xy = rover_pos[:2]
        
        # 1. Oxygen Level (AO-03 electrochemical sensor)
        o2_level = self.base_o2 + np.random.normal(0.0, 0.05)
        for zone in self.o2_hazard_zones:
            dist = np.linalg.norm(r_xy - zone["pos"])
            if dist < zone["radius"]:
                factor = 1.0 - (dist / zone["radius"])
                o2_level = min(o2_level, self.base_o2 - factor * (self.base_o2 - zone["value"]))
        o2_level = float(np.clip(o2_level, 0.0, 25.0))
        o2_alarm = o2_level < 19.5
        
        # 2. Particulate Dust Density (GP2Y1010AU0F optical sensor)
        dust_density = self.base_dust + np.random.normal(0.0, 0.01)
        for zone in self.dust_zones:
            dist = np.linalg.norm(r_xy - zone["pos"])
            if dist < zone["radius"]:
                factor = 1.0 - (dist / zone["radius"])
                dust_density = max(dust_density, self.base_dust + factor * zone["value"])
        dust_density = float(np.clip(dust_density, 0.0, 1.0))
        dust_alarm = dust_density > 0.35
        
        # 3. Methane Gas (% LEL)
        ch4_lel = self.base_ch4 + max(0.0, np.random.normal(0.0, 0.2))
        for zone in self.gas_hazard_zones:
            dist = np.linalg.norm(r_xy - zone["pos"])
            if dist < zone["radius"]:
                factor = 1.0 - (dist / zone["radius"])
                ch4_lel = max(ch4_lel, factor * zone["value"])
        ch4_alarm = ch4_lel > 10.0
        
        # 4. Flood Water Sensor
        water_detected = False
        for puddle in self.water_puddles:
            if np.linalg.norm(r_xy - puddle["pos"]) < puddle["radius"]:
                water_detected = True
                break
                
        # 5. Battery Power Discharge
        # P = V * I
        power_w = self.battery_voltage * motor_current_draw_amps
        # 1 step consumption approx
        self.consumed_energy_wh += power_w * (1.0 / 3600.0) * 0.05  # assuming ~0.05s update
        soc = max(5.0, 98.5 - (self.consumed_energy_wh / (self.battery_capacity_ah * self.battery_voltage)) * 100.0)
        self.battery_soc_pct = float(soc)
        
        return {
            "timestamp": current_time,
            "atmospheric": {
                "oxygen_pct": round(o2_level, 2),
                "oxygen_alarm": bool(o2_alarm),
                "dust_density_mg_m3": round(dust_density, 3),
                "dust_alarm": bool(dust_alarm),
                "methane_pct_lel": round(ch4_lel, 1),
                "methane_alarm": bool(ch4_alarm),
                "carbon_monoxide_ppm": round(self.base_co + np.random.normal(0.0, 0.5), 1),
                "ambient_temp_c": round(21.4 + np.random.normal(0.0, 0.1), 1),
                "relative_humidity_pct": round(68.0 + np.random.normal(0.0, 0.3), 1),
                "flood_water_detected": bool(water_detected)
            },
            "power": {
                "voltage": round(self.battery_voltage - (100.0 - soc) * 0.015, 2),
                "current_amps": round(motor_current_draw_amps, 2),
                "soc_pct": round(self.battery_soc_pct, 1),
                "consumed_wh": round(self.consumed_energy_wh, 2)
            }
        }
