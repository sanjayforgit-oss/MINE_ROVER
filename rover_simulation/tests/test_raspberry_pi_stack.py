"""
Comprehensive Unit Tests for Raspberry Pi Software Stack
"""

import sys
from pathlib import Path

# Add project root to path
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

import numpy as np

from raspberry_pi.miners_hardware.sim_adapter import SimHardwareAdapter
from raspberry_pi.miners_hardware.real_adapter import RealHardwareAdapter
from raspberry_pi.miners_control.skid_controller import SkidSteerController
from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance
from raspberry_pi.miners_safety.safety_watchdog import SafetyWatchdog
from raspberry_pi.miners_mission.mission_manager import MissionManager, MissionState
from raspberry_pi.miners_ai.hailo_inference import HailoAIInference, Detection

def test_raspberry_pi_stack():
    print("=" * 65)
    print("TESTING RASPBERRY PI AUTONOMY & HARDWARE PACKAGE")
    print("=" * 65)

    # 1. Test Hardware Adapters (Sim & Real)
    print("\n[1] Testing Hardware Abstraction Layer (HAL)...")
    sim_hal = SimHardwareAdapter()
    assert sim_hal.initialize(), "Sim HAL should initialize"
    assert not sim_hal.is_connected(), "Sim HAL not connected yet"

    real_hal = RealHardwareAdapter()
    assert real_hal.initialize(), "Real HAL should initialize without error"
    assert real_hal.is_connected(), "Real HAL should be ready"
    real_sensors = real_hal.read_sensors()
    assert "imu" in real_sensors and "environmental" in real_sensors
    print("  -> HAL initialization & interface consistency PASS!")

    # 2. Test Skid Steer Kinematic Controller
    print("\n[2] Testing Skid-Steer Controller...")
    controller = SkidSteerController(max_linear_v=1.0, max_angular_w=2.0, max_accel_v=2.0)
    # Forward acceleration test
    v, w, wheels = controller.compute(target_v=1.0, target_w=0.0, dt=0.05)
    assert 0.0 < v <= 1.0, f"Expected ramped v, got {v}"
    assert len(wheels) == 6, "Must compute exactly 6 wheel velocities"
    # Left and right wheel velocities must match for pure straight travel
    assert abs(wheels[0] - wheels[3]) < 1e-5, "Left and Right wheels must match for straight line"

    # Turn in place test
    v, w, wheels = controller.compute(target_v=0.0, target_w=1.0, dt=0.5)
    assert wheels[0] < 0.0, "Left wheels should rotate backward"
    assert wheels[3] > 0.0, "Right wheels should rotate forward"
    print(f"  -> Skid controller kinematics PASS (v={v:.2f} m/s, w={w:.2f} rad/s)!")

    # 3. Test Obstacle Avoidance with 360° LiDAR Scans
    print("\n[3] Testing 360° LiDAR Obstacle Avoidance...")
    avoider = ObstacleAvoidance()

    # Scenario A: Clear path (all 8m)
    ranges_clear = [8.0] * 360
    v, w, reason = avoider.evaluate(ranges_clear)
    assert "CORRIDOR_CENTERING" in reason or "CLEAR" in reason or "REALIGN" in reason
    assert v > 0.4 and abs(w) < 0.1

    # Scenario B: Obstacle right in front at 0.35m (< stop_dist 0.55m)
    ranges_blocked = [8.0] * 360
    ranges_blocked[170:190] = [0.35] * 20
    v, w, reason = avoider.evaluate(ranges_blocked)
    assert "STOP" in reason or "OBSTACLE" in reason or "RECOVERY" in reason
    assert v <= 0.0, "Must stop or reverse when obstacle is within stop distance"

    # Scenario C: Left wall obstacle at 0.7m (should steer right, w < 0)
    avoider.in_recovery = False
    ranges_left_obs = [8.0] * 360
    ranges_left_obs[180:240] = [0.7] * 60
    v, w, reason = avoider.evaluate(ranges_left_obs)
    assert "AVOID" in reason or "REPULSION" in reason or "STEER" in reason
    assert w < 0.0, f"Must steer right (negative w) to avoid left obstacle, got w={w}"
    print("  -> Obstacle avoidance logic PASS!")

    # 4. Test Safety Watchdog
    print("\n[4] Testing Onboard Safety Watchdog...")
    watchdog = SafetyWatchdog()
    # Safe telemetry
    safe_tel = {"environmental": {"o2_pct": 20.9, "methane_lel_pct": 0.0, "coal_dust_mg_m3": 0.05, "water_detected": False}}
    is_safe, msg = watchdog.evaluate(safe_tel)
    assert is_safe, f"Should be safe, got {msg}"

    # Dangerous O2 drop (<19.5%)
    low_o2_tel = {"environmental": {"o2_pct": 18.2, "methane_lel_pct": 0.0}}
    is_safe, msg = watchdog.evaluate(low_o2_tel)
    assert not is_safe and "O2_CRITICAL" in msg
    print(f"  -> Low O2 alarm triggered correctly: {msg}")

    # Explosive Methane spike (>20% LEL)
    methane_tel = {"environmental": {"o2_pct": 20.5, "methane_lel_pct": 28.5}}
    is_safe, msg = watchdog.evaluate(methane_tel)
    assert not is_safe and "METHANE_EXPLOSIVE" in msg
    print(f"  -> Methane alarm triggered correctly: {msg}")

    # Water flood ingress
    water_tel = {"environmental": {"water_detected": True}}
    is_safe, msg = watchdog.evaluate(water_tel)
    assert not is_safe and "WATER_FLOOD" in msg
    print(f"  -> Water flood alarm triggered correctly: {msg}")

    # Rollover risk (pitch > 35 deg)
    tilt_tel = {"imu": {"roll": 0.0, "pitch": np.radians(40.0)}}
    is_safe, msg = watchdog.evaluate(tilt_tel)
    assert not is_safe and "TIPOVER_RISK" in msg
    print(f"  -> Tipover alarm triggered correctly: {msg}")

    # 5. Test AI HAT+ NPU Inference Wrapper
    print("\n[5] Testing AI HAT+ Hailo NPU Wrapper...")
    ai = HailoAIInference()
    assert ai.initialize(), "AI engine should initialize gracefully"
    # Synthetic beacon detection
    bright_frame = np.ones((640, 640, 3), dtype=np.uint8) * 220
    dets = ai.infer(bright_frame)
    assert len(dets) > 0 and dets[0].label == "miner_survivor"
    print(f"  -> AI inference test PASS: Detected {dets[0].label} ({dets[0].confidence*100:.1f}%)")
    ai.close()

    # 6. Test Mission Manager Transitions
    print("\n[6] Testing Mission Manager State Machine...")
    mm = MissionManager()
    assert mm.state == MissionState.STANDBY
    # Transition to exploration
    mm.set_state(MissionState.EXPLORATION)
    # Simulate survivor detection
    survivor_det = [Detection(class_id=0, label="miner_survivor", confidence=0.88, bbox=(0.1, 0.2, 0.8, 0.7))]
    v, w, estop = mm.update(
        is_safe=True,
        safety_status="OK",
        obstacle_decision=(0.6, 0.0, "CLEAR_PATH"),
        ai_detections=survivor_det,
    )
    assert mm.state == MissionState.SURVIVOR_DETECTED
    assert v == 0.0 and w == 0.0, "Must halt upon survivor detection"
    print(f"  -> Mission manager PASS: Transitioned to {mm.state.name}")

    print("\n" + "=" * 65)
    print("ALL RASPBERRY PI SOFTWARE STACK TESTS PASSED!")
    print("=" * 65)

if __name__ == "__main__":
    test_raspberry_pi_stack()
