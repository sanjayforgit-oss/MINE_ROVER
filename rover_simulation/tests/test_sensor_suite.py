import os, sys
import numpy as np

project_root = r"E:\miners\rover_simulation"
source_dir = os.path.join(project_root, "source")
for p in [project_root, source_dir]:
    if p not in sys.path:
        sys.path.insert(0, p)

from miners.sensors import RoverSensorSuite

def test_sensor_suite():
    print("=" * 60)
    print("TESTING M.I.N.E.R.S. SENSOR SUITE PIPELINE")
    print("=" * 60)
    
    suite = RoverSensorSuite(lidar_samples=360, lidar_rate_hz=5.0, imu_rate_hz=100.0, encoder_rate_hz=50.0)
    
    # Add a mock tunnel hazard zone
    suite.environment.add_hazard_zone("o2_depletion", pos=(5.0, 0.0), radius=3.0, value=17.2)
    suite.environment.add_hazard_zone("methane", pos=(5.0, 0.0), radius=2.5, value=14.5)
    
    # Define sample obstacle for LiDAR
    obstacles = [
        {"type": "cylinder", "pos": [3.0, 0.0, 0.0], "radius": 0.4},
        {"type": "box", "pos": [0.0, 2.0, 0.0], "hx": 0.3, "hy": 0.5}
    ]
    
    # Simulate 1.0 second of sensor updates at 200 Hz
    sim_dt = 0.005
    lidar_count = 0
    imu_count = 0
    odom_count = 0
    
    pos = np.array([0.0, 0.0, 0.207])
    quat = np.array([0.0, 0.0, 0.0, 1.0])
    lin_vel = np.array([1.5, 0.0, 0.0])
    ang_vel = np.array([0.0, 0.0, 0.0])
    
    wheel_angles = {f"wheel_{w}": 0.0 for w in ["lf", "lm", "lr", "rf", "rm", "rr"]}
    wheel_vels = {f"wheel_{w}": 25.0 for w in ["lf", "lm", "lr", "rf", "rm", "rr"]}  # 25 rad/s * 0.06m = 1.5 m/s
    
    for step in range(200):
        t = step * sim_dt
        pos[0] += lin_vel[0] * sim_dt
        for w in wheel_angles:
            wheel_angles[w] += wheel_vels[w] * sim_dt
            
        packets = suite.step(
            sim_time=t,
            chassis_pos=pos,
            chassis_quat=quat,
            chassis_lin_vel=lin_vel,
            chassis_ang_vel=ang_vel,
            wheel_angles=wheel_angles,
            wheel_velocities=wheel_vels,
            obstacles=obstacles,
            motor_current_draw=3.2
        )
        
        if "lidar" in packets:
            lidar_count += 1
        if "imu" in packets:
            imu_count += 1
        if "odometry" in packets:
            odom_count += 1
            
    print(f"[Results] Simulated 1.0s (200 physics steps):")
    print(f"  - IMU updates (target 100 Hz):      {imu_count} packets")
    print(f"  - Odometry updates (target 50 Hz): {odom_count} packets")
    print(f"  - LiDAR scans (target 5 Hz):       {lidar_count} packets")
    
    latest_imu = suite.latest_telemetry["imu"]
    latest_odom = suite.latest_telemetry["odometry"]
    latest_lidar = suite.latest_telemetry["lidar"]
    latest_env = suite.latest_telemetry["environment"]
    
    print("\n--- Telemetry Sample ---")
    print(f"IMU Accel Z (gravity ~+9.81m/s²): {latest_imu['linear_acceleration']['z']:.3f} m/s²")
    print(f"Odometry Estimated Pos X:         {latest_odom['pose']['position']['x']:.3f} m (Ground Truth: {pos[0]:.3f} m)")
    print(f"Odometry Linear Speed:            {latest_odom['twist']['linear']['x']:.3f} m/s")
    print(f"LiDAR Forward Ray (index 180):    {latest_lidar['ranges'][180]:.3f} m")
    print(f"Environmental O2 Level:           {latest_env['atmospheric']['oxygen_pct']}% (Alarm: {latest_env['atmospheric']['oxygen_alarm']})")
    print(f"Battery SoC:                      {latest_env['power']['soc_pct']}%")
    
    assert imu_count == 100, f"Expected 100 IMU packets, got {imu_count}"
    assert odom_count == 50, f"Expected 50 Odometry packets, got {odom_count}"
    assert lidar_count == 5, f"Expected 5 LiDAR packets, got {lidar_count}"
    assert abs(latest_odom['pose']['position']['x'] - pos[0]) < 0.05, "Odometry tracking mismatch"
    assert abs(latest_imu['linear_acceleration']['z'] - 9.81) < 0.5, "IMU gravity vector mismatch"
    
    print("\nAll sensor assertions PASSED successfully!")

if __name__ == "__main__":
    test_sensor_suite()
