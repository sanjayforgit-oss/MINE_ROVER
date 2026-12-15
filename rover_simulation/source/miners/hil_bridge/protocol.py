"""
M.I.N.E.R.S. Hardware-in-the-Loop (HIL) Protocol Definitions
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

from dataclasses import dataclass, field, asdict
from typing import List, Optional, Dict
import json

@dataclass
class LidarPacket:
    timestamp: float
    angle_min: float = -3.141592653589793
    angle_max: float = 3.141592653589793
    angle_increment: float = 0.017453292519943295  # 1 degree in rad
    range_min: float = 0.12
    range_max: float = 8.0
    ranges: List[float] = field(default_factory=list)

@dataclass
class ImuPacket:
    timestamp: float
    accel_x: float = 0.0
    accel_y: float = 0.0
    accel_z: float = 9.81
    gyro_x: float = 0.0
    gyro_y: float = 0.0
    gyro_z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

@dataclass
class OdometryPacket:
    timestamp: float
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
    wheel_velocities: List[float] = field(default_factory=lambda: [0.0]*6)
    wheel_ticks: List[int] = field(default_factory=lambda: [0]*6)

@dataclass
class EnvironmentalPacket:
    timestamp: float
    o2_pct: float = 20.9
    methane_lel_pct: float = 0.0
    coal_dust_mg_m3: float = 0.05
    water_detected: bool = False
    battery_v: float = 12.8
    battery_soc_pct: float = 100.0
    alarm_o2: bool = False
    alarm_methane: bool = False
    alarm_dust: bool = False

@dataclass
class TelemetryPacket:
    sequence: int
    sim_time: float
    wall_time: float
    imu: ImuPacket
    odometry: OdometryPacket
    environmental: EnvironmentalPacket
    lidar: Optional[LidarPacket] = None
    ultrasonic: Dict[str, float] = field(default_factory=dict)

    def to_json(self) -> str:
        return json.dumps(asdict(self))

    @classmethod
    def from_json(cls, json_str: str) -> "TelemetryPacket":
        data = json.loads(json_str)
        imu = ImuPacket(**data["imu"])
        odom = OdometryPacket(**data["odometry"])
        env = EnvironmentalPacket(**data["environmental"])
        lidar = LidarPacket(**data["lidar"]) if data.get("lidar") else None
        ultrasonic = data.get("ultrasonic", {})
        return cls(
            sequence=data["sequence"],
            sim_time=data["sim_time"],
            wall_time=data["wall_time"],
            imu=imu,
            odometry=odom,
            environmental=env,
            lidar=lidar,
            ultrasonic=ultrasonic,
        )

@dataclass
class MotorCommandPacket:
    sequence: int
    timestamp: float
    mode: str = "skid"  # "skid", "4ws", or "individual"
    linear_v: float = 0.0   # Forward velocity in m/s [-1.5 to +1.5]
    angular_w: float = 0.0  # Turn rate in rad/s [-2.5 to +2.5]
    individual_wheels: List[float] = field(default_factory=lambda: [0.0]*6)  # [LF, LM, LR, RF, RM, RR] rad/s
    steer_angles: List[float] = field(default_factory=lambda: [0.0]*4)  # [steer_lf, steer_rf, steer_lr, steer_rr] rad
    e_stop: bool = False

    def to_json(self) -> str:
        return json.dumps(asdict(self))

    @classmethod
    def from_json(cls, json_str: str) -> "MotorCommandPacket":
        data = json.loads(json_str)
        return cls(
            sequence=data.get("sequence", 0),
            timestamp=data.get("timestamp", 0.0),
            mode=data.get("mode", "skid"),
            linear_v=data.get("linear_v", 0.0),
            angular_w=data.get("angular_w", 0.0),
            individual_wheels=data.get("individual_wheels", [0.0]*6),
            steer_angles=data.get("steer_angles", [0.0]*4),
            e_stop=data.get("e_stop", False),
        )
