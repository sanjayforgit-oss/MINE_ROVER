"""
M.I.N.E.R.S. Unified Sensor Suite Manager
Coordinates LiDAR, IMU, Wheel Encoders, and Environmental Sensors
at their respective physical sampling rates.
"""

from typing import Dict, Any, List, Optional
import numpy as np
import warp as wp
import newton

from .lidar import SimulatedLiDAR
from .imu import SimulatedIMU
from .encoders import SimulatedWheelEncoders
from .environmental import SimulatedMineEnvironment
from .ultrasonic import SimulatedUltrasonicSuite
from .stereo_camera import SimulatedStereoCamera

class RoverSensorSuite:
    """
    Unified manager for all simulated sensors aboard the M.I.N.E.R.S. rover.
    Handles rate limiting, noise injection, and structured telemetry export.
    """
    def __init__(
        self,
        lidar_samples: int = 360,
        lidar_rate_hz: float = 20.0,
        imu_rate_hz: float = 100.0,
        encoder_rate_hz: float = 50.0,
        stereo_fps: float = 30.0,
    ):
        self.lidar = SimulatedLiDAR(num_samples=lidar_samples, scan_rate_hz=lidar_rate_hz)
        self.imu = SimulatedIMU(rate_hz=imu_rate_hz)
        self.encoders = SimulatedWheelEncoders(rate_hz=encoder_rate_hz)
        self.environment = SimulatedMineEnvironment()
        self.ultrasonic = SimulatedUltrasonicSuite(rate_hz=20.0)
        self.stereo = SimulatedStereoCamera(width=640, height=480, fps=stereo_fps, baseline_m=0.06)
        
        # Latest cached measurements
        self.latest_telemetry: Dict[str, Any] = {
            "timestamp": 0.0,
            "lidar": None,
            "imu": None,
            "odometry": None,
            "environment": None,
            "ultrasonic": None,
            "stereo": None,
        }
        
    def step(
        self,
        sim_time: float,
        chassis_pos: np.ndarray,
        chassis_quat: np.ndarray,
        chassis_lin_vel: Optional[np.ndarray],
        chassis_ang_vel: Optional[np.ndarray],
        wheel_angles: Dict[str, float],
        wheel_velocities: Dict[str, float],
        obstacles: Optional[List[Dict[str, Any]]] = None,
        motor_current_draw: float = 2.5,
        wall_segments: Optional[np.ndarray] = None,
        stereo_obstacles: Optional[List[Dict[str, Any]]] = None,
    ) -> Dict[str, Any]:
        """
        Steps all sensors according to their independent sampling frequencies.
        Returns a dictionary containing updated sensor packets.
        """
        packets = {"timestamp": sim_time}
        
        # 1. IMU (100 Hz)
        if self.imu.should_update(sim_time):
            imu_pkt = self.imu.update(
                current_time=sim_time,
                pos=chassis_pos,
                quat=chassis_quat,
                linear_vel=chassis_lin_vel,
                angular_vel=chassis_ang_vel
            )
            self.latest_telemetry["imu"] = imu_pkt
            packets["imu"] = imu_pkt
            
        # 2. Wheel Encoders & Odometry (50 Hz)
        if self.encoders.should_update(sim_time):
            odom_pkt = self.encoders.update(
                current_time=sim_time,
                wheel_angles=wheel_angles,
                wheel_velocities=wheel_velocities
            )
            self.latest_telemetry["odometry"] = odom_pkt
            packets["odometry"] = odom_pkt
            
        # 3. 2D LiDAR Scanner (5 Hz)
        if self.lidar.should_scan(sim_time):
            lidar_pkt = self.lidar.scan(
                current_time=sim_time,
                chassis_pos=chassis_pos,
                chassis_quat=chassis_quat,
                obstacles=obstacles,
                wall_segments=wall_segments
            )
            self.latest_telemetry["lidar"] = lidar_pkt
            packets["lidar"] = lidar_pkt
            
        # 4. Environmental Hazards & Power (10 Hz)
        env_pkt = self.environment.get_telemetry(
            current_time=sim_time,
            rover_pos=chassis_pos,
            motor_current_draw_amps=motor_current_draw
        )
        self.latest_telemetry["environment"] = env_pkt
        packets["environment"] = env_pkt

        # 5. Ultrasonic Distance Sensors (20 Hz, including 4x 45-deg ground-preview sensors)
        if self.ultrasonic.should_update(sim_time):
            us_pkt = self.ultrasonic.update(
                current_time=sim_time,
                chassis_pos=chassis_pos,
                chassis_quat=chassis_quat,
                obstacles=stereo_obstacles if stereo_obstacles is not None else obstacles
            )
            self.latest_telemetry["ultrasonic"] = us_pkt
            packets["ultrasonic"] = us_pkt

        # 6. Mast Stereo Camera (Waveshare IMX219-83: B=0.06m, 640x480 @ 30 FPS)
        if self.stereo.should_update(sim_time):
            stereo_pkt = self.stereo.capture(
                current_time=sim_time,
                chassis_pos=chassis_pos,
                chassis_quat=chassis_quat,
                obstacles=stereo_obstacles if stereo_obstacles is not None else obstacles,
            )
            self.latest_telemetry["stereo"] = stereo_pkt
            packets["stereo"] = stereo_pkt
        
        self.latest_telemetry["timestamp"] = sim_time
        return packets
