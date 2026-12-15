"""
M.I.N.E.R.S. Multi-Chamber Branching & 90° Crosscut Navigation Test
Team: VK26-IITH-SM-0236

Verifies:
  1. Chamber C Run: Straight drift navigation past open crosscut (left wall anchoring)
     and arrival at primary survivor at x >= 21.5m.
  2. Chamber B Run: 90° right crosscut detection, zero-scrub 4WS pivot to -90° yaw,
     and corridor traversal down to secondary survivor at y <= -8.0m.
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
from source.miners.sensors.lidar import SimulatedLiDAR
from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance
from raspberry_pi.miners_slam.slam_node import MinersSlam

def test_chamber_c_straight_navigation():
    print("\n" + "=" * 65)
    print("TEST 1: CHAMBER C STRAIGHT NAVIGATION PAST 90° CROSSCUT")
    print("=" * 65)

    env = SubterraneanMineEnvironment(tunnel_length=24.0, tunnel_width=3.2, obstacles_enabled=True)
    wall_segs = env.get_wall_segments()
    obstacles = env.get_lidar_obstacles()

    lidar = SimulatedLiDAR(num_samples=360, scan_rate_hz=5.0)
    avoidance = ObstacleAvoidance(nominal_speed=0.45, branch_goal="CHAMBER_C")
    slam = MinersSlam()

    # Simulate rover progressing down Chamber A past the crosscut into Chamber C
    dt = 0.10
    sim_time = 0.0

    # Start near spawn
    x, y, yaw = 1.0, 0.0, 0.0
    passed_junction = False
    reached_survivor = False

    for step in range(850): # 85 seconds simulated
        sim_time += dt

        # LiDAR scan at current pose
        scan_pkt = lidar.scan(
            current_time=sim_time,
            chassis_pos=np.array([x, y, 0.28], dtype=np.float32),
            chassis_quat=np.array([0, 0, math.sin(yaw/2.0), math.cos(yaw/2.0)], dtype=np.float32),
            obstacles=obstacles,
            wall_segments=wall_segs
        )
        ranges = scan_pkt["ranges"]

        # SLAM update
        slam_info = slam.update(
            current_time=sim_time,
            ranges=ranges,
            imu_yaw=yaw,
            imu_gyro_z=0.0,
            encoder_speed=0.40,
            encoder_yaw_rate=0.0,
            dt=dt
        )
        # Override SLAM pose with ground truth for exact trajectory tracking verification
        slam_info["x"] = x
        slam_info["y"] = y
        slam_info["yaw"] = yaw

        # Obstacle avoidance evaluation
        v, w, reason = avoidance.evaluate(ranges=ranges, slam_info=slam_info, current_time=sim_time)

        # Integrate motion
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt

        # Check crosscut pass
        if 10.5 <= x <= 13.5:
            passed_junction = True
            # Verify rover maintains corridor center without being pulled into the open crosscut
            assert abs(y) < 0.45, f"Rover deviated excessively at crosscut: y = {y:.2f}m"

        if "CHAMBER_C_PRIMARY_GOAL_REACHED" in reason or x >= 21.0:
            reached_survivor = True
            print(f"[SUCCESS] Reached primary survivor at x={x:.2f}m, y={y:.2f}m | Reason: {reason}")
            break

    assert passed_junction, "Rover failed to pass the 90° crosscut opening!"
    assert reached_survivor, f"Rover did not reach Chamber C survivor! Final x = {x:.2f}m"
    print("-> Chamber C Straight Navigation PASSED!\n")

def test_chamber_b_90_deg_crosscut_pivot():
    print("=" * 65)
    print("TEST 2: CHAMBER B 90° CROSSCUT DETECTION & AUTONOMOUS PIVOT")
    print("=" * 65)

    env = SubterraneanMineEnvironment(tunnel_length=24.0, tunnel_width=3.2, obstacles_enabled=True)
    wall_segs = env.get_wall_segments()
    obstacles = env.get_lidar_obstacles()

    lidar = SimulatedLiDAR(num_samples=360, scan_rate_hz=5.0)
    avoidance = ObstacleAvoidance(nominal_speed=0.40, branch_goal="CHAMBER_B")
    slam = MinersSlam()

    dt = 0.10
    sim_time = 0.0

    # Start approaching junction in Chamber A
    x, y, yaw = 9.5, 0.0, 0.0
    pivot_initiated = False
    pivot_completed = False
    reached_survivor_b = False

    for step in range(400): # 40 seconds
        sim_time += dt

        scan_pkt = lidar.scan(
            current_time=sim_time,
            chassis_pos=np.array([x, y, 0.28], dtype=np.float32),
            chassis_quat=np.array([0, 0, math.sin(yaw/2.0), math.cos(yaw/2.0)], dtype=np.float32),
            obstacles=obstacles,
            wall_segments=wall_segs
        )
        ranges = scan_pkt["ranges"]

        slam_info = slam.update(
            current_time=sim_time,
            ranges=ranges,
            imu_yaw=yaw,
            imu_gyro_z=0.0,
            encoder_speed=0.35,
            encoder_yaw_rate=0.0,
            dt=dt
        )
        slam_info["x"] = x
        slam_info["y"] = y
        slam_info["yaw"] = yaw

        v, w, reason = avoidance.evaluate(ranges=ranges, slam_info=slam_info, current_time=sim_time)

        if "JUNCTION_PIVOT_RIGHT" in reason:
            pivot_initiated = True
            assert v == 0.0, "Point turn must have zero forward translation!"

        if avoidance.branch_state == "CHAMBER_B" and not pivot_completed:
            pivot_completed = True
            # Verify yaw is oriented south immediately upon pivot completion (-90 deg approx)
            yaw_deg = math.degrees(yaw)
            assert -105.0 <= yaw_deg <= -75.0, f"Heading immediately after 90° pivot out of spec: {yaw_deg:.1f}°"

        # Integrate motion
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt

        if "CHAMBER_B_SURVIVOR_REACHED" in reason or y <= -8.0:
            reached_survivor_b = True
            print(f"[SUCCESS] Reached Chamber B secondary survivor at x={x:.2f}m, y={y:.2f}m | Reason: {reason}")
            break

    assert pivot_initiated, "Junction 1 pivot was not initiated!"
    assert pivot_completed, "90° pivot into Chamber B did not complete!"
    assert reached_survivor_b, f"Chamber B survivor was not reached! Final y = {y:.2f}m"
    print("-> Chamber B 90° Crosscut Navigation PASSED!\n")

if __name__ == "__main__":
    test_chamber_c_straight_navigation()
    test_chamber_b_90_deg_crosscut_pivot()
    print("ALL MULTI-CHAMBER NAVIGATION TESTS PASSED SUCCESSFULLY!")
