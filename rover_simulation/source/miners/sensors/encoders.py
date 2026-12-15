"""
M.I.N.E.R.S. Wheel Encoder & Skid-Steer Odometry Module
Simulates LM393 optical encoders (20 ticks/revolution) on all 6 wheels.
Calculates wheel joint states and dead-reckoning odometry.
"""

import math
from typing import Dict, Any, List
import numpy as np

class SimulatedWheelEncoders:
    """
    Simulates optical wheel encoders and computes dead-reckoning odometry
    for the 6-wheel Rocker-Bogie rover.
    """
    WHEEL_NAMES = ["wheel_lf", "wheel_lm", "wheel_lr", "wheel_rf", "wheel_rm", "wheel_rr"]
    
    def __init__(
        self,
        wheel_radius: float = 0.060,
        track_width: float = 0.500,     # Effective track width between left and right wheels
        ticks_per_rev: int = 20,
        rate_hz: float = 50.0
    ):
        self.wheel_radius = wheel_radius
        self.track_width = track_width
        self.ticks_per_rev = ticks_per_rev
        self.rate_hz = rate_hz
        self.period = 1.0 / self.rate_hz
        
        self.last_update_time = -1.0
        self.prev_angles = {name: 0.0 for name in self.WHEEL_NAMES}
        self.accumulated_ticks = {name: 0 for name in self.WHEEL_NAMES}
        
        # Dead-reckoning odometry pose (local frame starting at 0,0,0)
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        
    def should_update(self, current_time: float) -> bool:
        if self.last_update_time < 0:
            return True
        return (current_time - self.last_update_time) >= (self.period - 1e-5)
        
    def update(
        self,
        current_time: float,
        wheel_angles: Dict[str, float],
        wheel_velocities: Dict[str, float]
    ) -> Dict[str, Any]:
        """
        Updates encoder tick counts and dead-reckoning odometry.
        
        Args:
            current_time: Simulation timestamp in seconds.
            wheel_angles: Dict mapping wheel name to joint position (rad).
            wheel_velocities: Dict mapping wheel name to joint velocity (rad/s).
        """
        dt = (current_time - self.last_update_time) if self.last_update_time >= 0 else self.period
        if dt < 1e-5:
            dt = self.period
        self.last_update_time = current_time
        
        tick_resolution = 2.0 * math.pi / float(self.ticks_per_rev)
        
        # 1. Update ticks for all 6 wheels
        delta_angles = {}
        for name in self.WHEEL_NAMES:
            curr_q = wheel_angles.get(name, 0.0)
            prev_q = self.prev_angles[name]
            dq = curr_q - prev_q
            delta_angles[name] = dq
            self.prev_angles[name] = curr_q
            
            # Ticks increment
            num_ticks = int(round(dq / tick_resolution))
            self.accumulated_ticks[name] += num_ticks
            
        # 2. Average Left and Right wheel displacements & velocities
        left_wheels = ["wheel_lf", "wheel_lm", "wheel_lr"]
        right_wheels = ["wheel_rf", "wheel_rm", "wheel_rr"]
        
        dL = np.mean([delta_angles[w] * self.wheel_radius for w in left_wheels])
        dR = np.mean([delta_angles[w] * self.wheel_radius for w in right_wheels])
        
        vL = np.mean([wheel_velocities.get(w, 0.0) * self.wheel_radius for w in left_wheels])
        vR = np.mean([wheel_velocities.get(w, 0.0) * self.wheel_radius for w in right_wheels])
        
        # 3. Skid-Steer Forward Kinematics
        ds = (dR + dL) / 2.0
        dtheta = (dR - dL) / self.track_width
        
        self.linear_speed = (vR + vL) / 2.0
        self.angular_speed = (vR - vL) / self.track_width
        
        # 4. Integrate 2D Pose
        self.odom_theta += dtheta
        self.odom_x += ds * math.cos(self.odom_theta)
        self.odom_y += ds * math.sin(self.odom_theta)
        
        # Quaternion from yaw
        qz = math.sin(self.odom_theta / 2.0)
        qw = math.cos(self.odom_theta / 2.0)
        
        return {
            "timestamp": current_time,
            "header": {
                "seq": int(current_time * self.rate_hz),
                "stamp": current_time,
                "frame_id": "odom"
            },
            "child_frame_id": "base_footprint",
            "pose": {
                "position": {"x": float(self.odom_x), "y": float(self.odom_y), "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": float(qz), "w": float(qw)}
            },
            "twist": {
                "linear": {"x": float(self.linear_speed), "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": float(self.angular_speed)}
            },
            "accumulated_ticks": {k: int(v) for k, v in self.accumulated_ticks.items()},
            "wheel_speeds_rad_s": {k: float(wheel_velocities.get(k, 0.0)) for k in self.WHEEL_NAMES},
            "wheel_angles_rad": {k: float(wheel_angles.get(k, 0.0)) for k in self.WHEEL_NAMES}
        }
