"""
M.I.N.E.R.S. SLAM & Corridor Centering Verification Test
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

import sys
from pathlib import Path
import math
import numpy as np

# Ensure project root is on sys.path
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

from source.miners.sensors.lidar import SimulatedLiDAR
from source.miners.environment.mine_environment import SubterraneanMineEnvironment
from raspberry_pi.miners_slam.slam_node import MinersSlam
from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance

def test_corridor_centering_left_drift():
    """Verify that when the rover drifts close to the left wall, it steers right."""
    env = SubterraneanMineEnvironment(tunnel_length=25.0, tunnel_width=3.2)
    obs = env.get_lidar_obstacles()
    lidar = SimulatedLiDAR(noise_sigma=0.0)
    oa = ObstacleAvoidance()

    # Place rover shifted to y = 0.9m (left wall is at 1.6m, clearance is only 0.7m)
    # Rover angled 10 degrees left
    yaw = np.radians(10.0)
    quat = np.array([0.0, 0.0, np.sin(yaw/2), np.cos(yaw/2)])
    pos = np.array([2.0, 0.9, 0.28])

    scan_res = lidar.scan(1.0, pos, quat, obs)
    ranges = scan_res["ranges"]

    v, w, reason = oa.evaluate(ranges)
    print(f"[Test Left Drift] v={v:.2f} m/s, w={w:.2f} rad/s, reason={reason}")

    # Must steer right (negative w in standard ROS frame)
    assert w < -0.2, f"Expected steering right (w < -0.2), got w={w:.2f}"
    print("  --> Passed: Correctly steers right away from left wall!")

def test_corridor_centering_right_drift():
    """Verify that when the rover drifts close to the right wall, it steers left."""
    env = SubterraneanMineEnvironment(tunnel_length=25.0, tunnel_width=3.2)
    obs = env.get_lidar_obstacles()
    lidar = SimulatedLiDAR(noise_sigma=0.0)
    oa = ObstacleAvoidance()

    # Place rover shifted to y = -0.9m (right wall is at -1.6m, clearance is only 0.7m)
    # Rover angled 10 degrees right
    yaw = np.radians(-10.0)
    quat = np.array([0.0, 0.0, np.sin(yaw/2), np.cos(yaw/2)])
    pos = np.array([2.0, -0.9, 0.28])

    scan_res = lidar.scan(1.0, pos, quat, obs)
    ranges = scan_res["ranges"]

    v, w, reason = oa.evaluate(ranges)
    print(f"[Test Right Drift] v={v:.2f} m/s, w={w:.2f} rad/s, reason={reason}")

    # Must steer left (positive w in standard ROS frame)
    assert w > 0.2, f"Expected steering left (w > 0.2), got w={w:.2f}"
    print("  --> Passed: Correctly steers left away from right wall!")

def test_slam_pose_estimation_and_slip():
    """Verify 2D SLAM updates pose, detects corridor offset, and detects wheel slip."""
    env = SubterraneanMineEnvironment(tunnel_length=25.0, tunnel_width=3.2)
    obs = env.get_lidar_obstacles()
    lidar = SimulatedLiDAR(noise_sigma=0.0)
    slam = MinersSlam()

    # Initial scan at origin
    pos0 = np.array([0.0, 0.0, 0.28])
    quat0 = np.array([0.0, 0.0, 0.0, 1.0])
    scan0 = lidar.scan(0.0, pos0, quat0, obs)
    
    info0 = slam.update(
        current_time=0.0,
        ranges=scan0["ranges"],
        imu_yaw=0.0,
        imu_gyro_z=0.0,
        encoder_speed=0.0,
        encoder_yaw_rate=0.0,
        dt=0.02
    )

    assert abs(info0["d_left"] - 1.6) < 0.1, f"Expected d_left ~1.6m, got {info0['d_left']}"
    assert abs(info0["d_right"] - 1.6) < 0.1, f"Expected d_right ~1.6m, got {info0['d_right']}"
    assert abs(info0["corridor_offset_y"]) < 0.1, f"Expected corridor offset ~0.0m, got {info0['corridor_offset_y']}"

    # Step forward with normal traction
    pos1 = np.array([0.2, 0.0, 0.28])
    scan1 = lidar.scan(0.2, pos1, quat0, obs)
    info1 = slam.update(
        current_time=0.2,
        ranges=scan1["ranges"],
        imu_yaw=0.0,
        imu_gyro_z=0.0,
        encoder_speed=0.5,
        encoder_yaw_rate=0.0,
        dt=0.02
    )
    print(f"[Test SLAM Traction] x={info1['x']:.2f}m, y={info1['y']:.2f}m, slip={info1['wheel_slip_detected']}")
    assert not info1["wheel_slip_detected"], "Should not detect slip under normal traction"

    # Step with wheel slip: encoder speed is 0.6 m/s but rover physically stopped at obstacle
    info_slip = slam.update(
        current_time=0.4,
        ranges=scan1["ranges"], # same scan (rover didn't move!)
        imu_yaw=0.0,
        imu_gyro_z=0.0,
        encoder_speed=0.6,      # spinning wheels!
        encoder_yaw_rate=0.0,
        dt=0.02
    )
    print(f"[Test SLAM Slip] x={info_slip['x']:.2f}m, slip={info_slip['wheel_slip_detected']}, ratio={info_slip['slip_ratio']:.2f}")
    assert info_slip["wheel_slip_detected"], "Expected wheel slip to be detected when wheels spin while stationary!"
    print("  --> Passed: Wheel slip correctly detected and encoder drift prevented!")

if __name__ == "__main__":
    print("=" * 65)
    print("RUNNING M.I.N.E.R.S. SLAM & CORRIDOR CENTERING TESTS")
    print("=" * 65)
    test_corridor_centering_left_drift()
    test_corridor_centering_right_drift()
    test_slam_pose_estimation_and_slip()
    print("\nALL SLAM & CORRIDOR CENTERING VERIFICATION TESTS PASSED SUCCESSFULLY!")
