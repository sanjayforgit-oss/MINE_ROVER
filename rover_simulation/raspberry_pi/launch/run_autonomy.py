"""
M.I.N.E.R.S. Unified Autonomy Stack Entrypoint
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

import argparse
import time
import sys
from pathlib import Path

# Add project root to path
ROOT_DIR = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT_DIR))

from raspberry_pi.miners_hardware.sim_adapter import SimHardwareAdapter
from raspberry_pi.miners_hardware.real_adapter import RealHardwareAdapter
from raspberry_pi.miners_control.skid_controller import SkidSteerController
from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance
from raspberry_pi.miners_slam.slam_node import MinersSlam
from raspberry_pi.miners_safety.safety_watchdog import SafetyWatchdog
from raspberry_pi.miners_mission.mission_manager import MissionManager
from raspberry_pi.miners_ai.hailo_inference import HailoAIInference

def run_rover_autonomy(mode: str = "sim", duration_s: float = 30.0, sim_ip: str = "127.0.0.1", branch_goal: str = "chamber_c"):
    print("=" * 65)
    print(f"M.I.N.E.R.S. AUTONOMY STACK - RUNNING IN [{mode.upper()} MODE]")
    print(f"Target Isaac Lab IP: {sim_ip} | Goal: {branch_goal.upper()}")
    print("=" * 65)

    # 1. Initialize Hardware Abstraction Layer (HAL)
    if mode == "sim":
        adapter = SimHardwareAdapter(sim_ip=sim_ip, telemetry_port=9870, command_port=9871)
    else:
        adapter = RealHardwareAdapter()

    if not adapter.initialize():
        print("[Error] Failed to initialize hardware adapter. Exiting.")
        return

    # 2. Instantiate Subsystems
    skid_controller = SkidSteerController()
    obstacle_avoidance = ObstacleAvoidance(branch_goal=branch_goal)
    slam_node = MinersSlam()
    safety_watchdog = SafetyWatchdog()
    mission_manager = MissionManager()
    ai_engine = HailoAIInference()
    ai_engine.initialize()

    rate_hz = 50.0  # 50 Hz control loop
    dt = 1.0 / rate_hz
    start_time = time.time()
    last_print_time = start_time
    loop_count = 0

    print("[Autonomy] Entering 50 Hz control, SLAM, and safety loop...")
    latest_lidar_ranges = []

    try:
        while (time.time() - start_time) < duration_s:
            t_loop_start = time.perf_counter()
            current_time = time.time() - start_time

            # Step 1: Read Telemetry from HAL
            telemetry = adapter.read_sensors()

            # Step 2: Evaluate Environmental & Physical Safety
            is_safe, safety_msg = safety_watchdog.evaluate(telemetry)

            # Step 3: Cache latest LiDAR scan
            if telemetry and "lidar" in telemetry and telemetry["lidar"]:
                new_ranges = telemetry["lidar"].get("ranges", [])
                if new_ranges:
                    latest_lidar_ranges = new_ranges

            # Step 4: Run 2D LiDAR SLAM Pose Estimation & Slip Detection
            imu_data = telemetry.get("imu", {}) if telemetry else {}
            odom_data = telemetry.get("odometry", {}) if telemetry else {}
            imu_yaw = imu_data.get("yaw", 0.0)
            imu_gyro_z = imu_data.get("gyro_z", 0.0)
            enc_vx = odom_data.get("vx", 0.0)
            enc_wz = odom_data.get("omega_z", 0.0)

            slam_info = slam_node.update(
                current_time=current_time,
                ranges=latest_lidar_ranges,
                imu_yaw=imu_yaw,
                imu_gyro_z=imu_gyro_z,
                encoder_speed=enc_vx,
                encoder_yaw_rate=enc_wz,
                dt=dt,
                wheel_velocities=odom_data.get("wheel_velocities", []),
            )

            # Step 5: Corridor Centering & Reactive Obstacle Avoidance
            obs_v, obs_w, obs_reason = obstacle_avoidance.evaluate(
                ranges=latest_lidar_ranges,
                slam_info=slam_info,
                current_time=current_time,
            )

            # Step 6: AI Hazard & Survivor Scan (at 5 Hz cadence)
            detections = []
            if loop_count % 10 == 0:
                detections = ai_engine.infer(np_empty := None)

            # Step 7: Mission State Machine Decision
            target_v, target_w, e_stop = mission_manager.update(
                is_safe=is_safe,
                safety_status=safety_msg,
                obstacle_decision=(obs_v, obs_w, obs_reason),
                ai_detections=detections,
            )

            # Step 8: Kinematic 4WS / Point-Turn Filtering with Traction Control (TCS)
            if e_stop:
                cmd_v, cmd_w, wheel_speeds = skid_controller.emergency_stop()
                steer_angles = [0.0, 0.0, 0.0, 0.0]
            else:
                cmd_v, cmd_w, wheel_speeds, steer_angles = skid_controller.compute_4ws(target_v, target_w, dt=dt)
                # Electronic Traction Control: throttle slipping wheels if active
                if slam_info.get("tcs_active", False):
                    wheel_speeds = skid_controller.apply_traction_control(
                        wheel_speeds, slam_info.get("wheel_slips", [])
                    )

            # Step 9: Transmit Motor & Steering Commands via HAL
            adapter.send_motor_command(cmd_v, cmd_w, e_stop=e_stop, individual_wheels=wheel_speeds, steer_angles=steer_angles)

            # Periodic Status Log (1 Hz)
            now = time.time()
            if (now - last_print_time) >= 1.0:
                last_print_time = now
                sx = slam_info.get("x", 0.0)
                sy = slam_info.get("y", 0.0)
                syaw_deg = slam_info.get("yaw_deg", 0.0)
                slip = slam_info.get("wheel_slip_detected", False)
                slip_str = " [SLIP]" if slip else ""
                print(f"[T={current_time:.1f}s | {mission_manager.state.name}] "
                      f"SLAM=({sx:.2f}, {sy:.2f})m @ {syaw_deg:.1f}°{slip_str} | "
                      f"Cmd=(v={cmd_v:.2f}m/s, w={cmd_w:.2f}rad/s) | "
                      f"Obs={obs_reason}")

            loop_count += 1

            # Precision pacing at 50 Hz
            elapsed = time.perf_counter() - t_loop_start
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\n[Autonomy] User interrupted (Ctrl+C). Triggering safe emergency stop...")
    finally:
        adapter.shutdown()
        ai_engine.close()
        print("[Autonomy] Autonomy stack stopped. All wheels stopped safely.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. Autonomy Stack Entrypoint")
    parser.add_argument("--mode", choices=["sim", "real"], default="sim", help="Operating mode: 'sim' or 'real'")
    parser.add_argument("--duration", type=float, default=30.0, help="Run duration in seconds")
    parser.add_argument("--sim-ip", type=str, default="127.0.0.1", help="Isaac Lab Sim IP address")
    parser.add_argument("--branch", choices=["chamber_c", "chamber_b"], default="chamber_c", help="Target branch: chamber_c (straight) or chamber_b (90 deg crosscut)")
    args = parser.parse_args()

    run_rover_autonomy(mode=args.mode, duration_s=args.duration, sim_ip=args.sim_ip, branch_goal=args.branch)
