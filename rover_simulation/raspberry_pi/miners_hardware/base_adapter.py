"""
M.I.N.E.R.S. Hardware Abstraction Layer (HAL) Base Class
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

from abc import ABC, abstractmethod
from typing import Dict, Any, Optional, List
import time

class BaseHardwareAdapter(ABC):
    """
    Abstract Hardware Abstraction Layer (HAL).
    Both Simulation Mode (Isaac Lab over UDP/Ethernet) and Real Hardware Mode
    (Raspberry Pi GPIO, I2C, UART, BTS7960 motor drivers) implement this interface.
    The autonomy stack interacts ONLY with this interface.
    """
    
    @abstractmethod
    def initialize(self) -> bool:
        """Initialize communication ports, hardware pins, or network sockets."""
        pass

    @abstractmethod
    def read_sensors(self) -> Dict[str, Any]:
        """
        Polls latest telemetry/sensors.
        Returns dictionary containing:
          - 'imu': {'accel': [ax, ay, az], 'gyro': [gx, gy, gz], 'rpy': [r, p, y]}
          - 'odometry': {'x': x, 'y': y, 'yaw': yaw, 'v': v, 'w': w, 'wheel_w': [6 floats]}
          - 'lidar': {'ranges': [360 floats], 'angle_min': min, 'angle_max': max, ...}
          - 'environmental': {'o2': float, 'methane': float, 'dust': float, 'water': bool, 'soc': float}
        """
        pass

    @abstractmethod
    def send_motor_command(
        self,
        linear_v: float,
        angular_w: float,
        e_stop: bool = False,
        individual_wheels: Optional[List[float]] = None,
        steer_angles: Optional[List[float]] = None,
    ) -> bool:
        """
        Sends motion command to the 6 drive wheels and 4 corner steering servos.
        - linear_v: forward speed in m/s
        - angular_w: turn rate in rad/s
        - e_stop: emergency brake flag
        - individual_wheels: optional direct 6-wheel speed overrides [LF, LM, LR, RF, RM, RR] in rad/s
        - steer_angles: optional 4 corner steering servo angles [LF, LR, RF, RR] in rad
        """
        pass

    @abstractmethod
    def is_connected(self) -> bool:
        """Returns True if the hardware/simulation link is healthy and responsive."""
        pass

    @abstractmethod
    def shutdown(self) -> None:
        """Safe shutdown, bringing all motor outputs to 0."""
        pass
