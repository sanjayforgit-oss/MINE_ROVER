"""
M.I.N.E.R.S. Advanced Traction Control, ATEX Retreat & Safety Watchdog Verification Test
Team: VK26-IITH-SM-0236

Verifies:
  1. Wheel Slip Ratio Observer & Electronic Traction Control (TCS)
  2. 3D Buoyant Gas Stratification & ATEX Autonomous Retreat Protocol
  3. Raspberry Pi 5 Thermal Throttling & Buck Converter Voltage Sag Watchdog
"""

import sys
import os
import math
import numpy as np

# Add project root to sys.path
PROJECT_ROOT = r"E:\miners\rover_simulation"
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from source.miners.environment.mine_environment import SubterraneanMineEnvironment
from raspberry_pi.miners_slam.slam_node import MinersSlam
from raspberry_pi.miners_control.skid_controller import SkidSteerController
from raspberry_pi.miners_mission.mission_manager import MissionManager, MissionState
from raspberry_pi.miners_safety.safety_watchdog import SafetyWatchdog

def test_wheel_slip_and_tcs():
    print("\n" + "=" * 65)
    print("TEST 1: WHEEL SLIP OBSERVER & ELECTRONIC TRACTION CONTROL (TCS)")
    print("=" * 65)

    slam = MinersSlam()
    controller = SkidSteerController()

    # Scenario: Rover driving at 0.30 m/s chassis velocity.
    # Left wheels have solid traction (omega = 4.0 rad/s -> v = 0.30 m/s).
    # Right wheels are spinning in wet mud/loose coal (omega = 12.0 rad/s -> v = 0.90 m/s).
    wheel_speeds = [4.0, 4.0, 4.0, 12.0, 12.0, 12.0]
    dt = 0.02

    slam_info = slam.update(
        current_time=1.0,
        ranges=[2.0]*360,
        imu_yaw=0.0,
        imu_gyro_z=0.0,
        encoder_speed=0.30,
        encoder_yaw_rate=0.0,
        dt=dt,
        wheel_velocities=wheel_speeds,
    )

    slips = slam_info["wheel_slips"]
    print(f"Per-wheel slip ratios: {[round(s, 2) for s in slips]}")
    print(f"TCS Active Flag: {slam_info['tcs_active']}")

    # Left wheels should have low slip (< 0.10)
    for i in range(3):
        assert slips[i] < 0.15, f"Left wheel {i} slip unexpectedly high: {slips[i]}"

    # Right wheels should have high slip (> 0.50)
    for i in range(3, 6):
        assert slips[i] > 0.50, f"Right wheel {i} slip unexpectedly low: {slips[i]}"

    assert slam_info["tcs_active"] is True, "TCS should be flagged as active!"

    # Apply Electronic Traction Control
    tcs_speeds = controller.apply_traction_control(wheel_speeds, slips)
    print(f"Original wheel speeds: {wheel_speeds}")
    print(f"TCS-adjusted speeds:   {[round(w, 2) for w in tcs_speeds]}")

    # Left wheels should be preserved
    for i in range(3):
        assert abs(tcs_speeds[i] - wheel_speeds[i]) < 1e-4

    # Right slipping wheels should be throttled back
    for i in range(3, 6):
        assert tcs_speeds[i] < wheel_speeds[i], f"Wheel {i} was not throttled by TCS!"

    print("-> Wheel Slip Observer & Electronic Traction Control PASSED!\n")

def test_3d_gas_stratification_and_atex_retreat():
    print("=" * 65)
    print("TEST 2: 3D GAS STRATIFICATION & ATEX AUTONOMOUS RETREAT")
    print("=" * 65)

    env = SubterraneanMineEnvironment()

    # Deep in Chamber C (x = 22.0m)
    # Check 3D vertical stratification
    gas_floor = env.sample_environmental_hazards(rover_x=22.0, rover_y=0.0, rover_z=0.25)
    gas_mast = env.sample_environmental_hazards(rover_x=22.0, rover_y=0.0, rover_z=0.55)
    gas_roof = env.sample_environmental_hazards(rover_x=22.0, rover_y=0.0, rover_z=2.20)

    print(f"CH4 at Floor (z=0.25m): {gas_floor['methane_lel_pct']:.1f}% LEL")
    print(f"CH4 at Mast  (z=0.55m): {gas_mast['methane_lel_pct']:.1f}% LEL")
    print(f"CH4 at Roof  (z=2.20m): {gas_roof['methane_lel_pct']:.1f}% LEL")

    # Methane must increase with height due to buoyancy (density 0.55)
    assert gas_roof["methane_lel_pct"] > gas_mast["methane_lel_pct"] > gas_floor["methane_lel_pct"]

    # Test Mission Manager ATEX Auto-Retreat Trigger
    mission = MissionManager()
    mission.set_state(MissionState.EXPLORATION, "Underway")

    watchdog = SafetyWatchdog(max_methane_lel=20.0)

    # Telemetry with explosive methane (> 20% LEL)
    bad_telemetry = {
        "environmental": {
            "o2_pct": 19.8,
            "methane_lel_pct": 28.5,
            "coal_dust_mg_m3": 0.05,
            "water_detected": False,
        }
    }
    is_safe, safety_msg = watchdog.evaluate(bad_telemetry)
    assert is_safe is False, "Safety watchdog failed to trigger on explosive methane!"
    print(f"Watchdog Alarm: {safety_msg}")

    v_cmd, w_cmd, e_stop = mission.update(
        is_safe=is_safe,
        safety_status=safety_msg,
        obstacle_decision=(0.40, 0.0, "PATH_CLEAR"),
        ai_detections=[],
    )

    print(f"Mission State: {mission.state.name} | Command: v={v_cmd:.2f} m/s, w={w_cmd:.2f} rad/s")
    assert mission.state == MissionState.ATEX_RETREAT, "Mission did not enter ATEX_RETREAT state!"
    assert v_cmd < 0.0, f"ATEX Retreat must command reverse velocity! (got v={v_cmd})"
    assert e_stop is False, "ATEX Retreat must allow active reverse driving, not hard freeze!"

    # Simulate reversing back to safe zone (< 10% LEL)
    safe_telemetry = {
        "environmental": {
            "o2_pct": 20.8,
            "methane_lel_pct": 6.2,
            "coal_dust_mg_m3": 0.05,
            "water_detected": False,
        }
    }
    is_safe_now, safety_msg_now = watchdog.evaluate(safe_telemetry)
    assert is_safe_now is True

    v_cmd_safe, w_cmd_safe, e_stop_safe = mission.update(
        is_safe=is_safe_now,
        safety_status=safety_msg_now,
        obstacle_decision=(0.40, 0.0, "PATH_CLEAR"),
        ai_detections=[],
    )
    print(f"Mission State after retreat: {mission.state.name}")
    assert mission.state == MissionState.MISSION_HALTED, "Mission should halt safely once out of gas hazard zone!"
    print("-> 3D Gas Stratification & ATEX Retreat Protocol PASSED!\n")

def test_pi5_thermal_and_voltage_watchdog():
    print("=" * 65)
    print("TEST 3: RASPBERRY PI 5 THERMAL & VOLTAGE SAG WATCHDOG")
    print("=" * 65)

    watchdog = SafetyWatchdog()

    # Case 1: Normal system health
    nominal = {
        "system_health": {
            "cpu_temp_c": 52.0,
            "buck_voltage_v": 5.10,
        }
    }
    safe, msg = watchdog.evaluate(nominal)
    assert safe is True and msg == "SYSTEM_NOMINAL"

    # Case 2: Thermal throttle warning (78°C > 75°C)
    warm = {
        "system_health": {
            "cpu_temp_c": 78.5,
            "buck_voltage_v": 5.05,
        }
    }
    safe, msg = watchdog.evaluate(warm)
    assert safe is True and "WARNING_PI5_THERMAL_THROTTLE" in msg
    print(f"Thermal Warning: {msg}")

    # Case 3: Overheat shutdown (> 85°C)
    hot = {
        "system_health": {
            "cpu_temp_c": 87.2,
            "buck_voltage_v": 5.05,
        }
    }
    safe, msg = watchdog.evaluate(hot)
    assert safe is False and "ALARM_PI5_OVERHEAT" in msg
    print(f"Overheat Alarm: {msg}")

    # Case 4: Voltage sag brownout (< 4.75V)
    sag = {
        "system_health": {
            "cpu_temp_c": 55.0,
            "buck_voltage_v": 4.62,
        }
    }
    safe, msg = watchdog.evaluate(sag)
    assert safe is False and "ALARM_VOLTAGE_SAG_BROWNOUT" in msg
    print(f"Voltage Sag Alarm: {msg}")

    print("-> Pi 5 Thermal & Voltage Watchdog PASSED!\n")

if __name__ == "__main__":
    test_wheel_slip_and_tcs()
    test_3d_gas_stratification_and_atex_retreat()
    test_pi5_thermal_and_voltage_watchdog()
    print("ALL TRACTION & SAFETY TESTS PASSED SUCCESSFULLY!")
