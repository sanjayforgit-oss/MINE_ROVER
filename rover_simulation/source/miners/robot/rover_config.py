"""
M.I.N.E.R.S. Rover Mechanical & Kinematic Configuration
Configurable physical dimensions, mass properties, and joint limits for 6-wheel Rocker-Bogie rover.
"""

from dataclasses import dataclass, field
from typing import Tuple

@dataclass
class RoverConfig:
    # 1. Overall NASA JPL Open Source Rover Dimensions (SI units: meters, kg)
    target_mass: float = 27.0           # Target overall mass (kg)
    chassis_length: float = 0.425       # 425 mm
    chassis_width: float = 0.285        # 285 mm
    chassis_height: float = 0.093       # 93 mm
    ground_clearance: float = 0.105     # 105 mm clearance under chassis belly
    
    # 2. Wheel Dimensions (150 mm diameter NASA OSR outdoor tire spec)
    wheel_radius: float = 0.075         # 75 mm (150 mm diameter)
    wheel_width: float = 0.100          # 100 mm width
    wheel_mass: float = 1.0             # 1.0 kg per wheel (6.0 kg total for 6 wheels)
    
    # 3. Mass Distribution (Total ~27.0 kg)
    chassis_mass: float = 13.0          # Central spaceframe, electronics and battery enclosure
    rocker_mass: float = 2.0            # 2.0 kg each (4.0 kg total)
    bogie_mass: float = 1.5             # 1.5 kg each (3.0 kg total)
    corner_mass: float = 0.25           # 0.25 kg each for 4 corner steering knuckles (1.0 kg total)
    
    # 4. Exact NASA JPL OSR Kinematic Offsets (from curio.urdf.xacro)
    # Rocker pivot on chassis base
    rocker_pivot_x: float = 0.071
    rocker_pivot_y: float = 0.155       # +/- 0.155 m
    rocker_pivot_z: float = 0.0118
    
    # Front Corner Upright on Rocker
    front_corner_x: float = 0.2116
    front_corner_y: float = 0.075       # +/- 0.075 m
    front_corner_z: float = -0.0279
    
    # Wheel drop from Corner Upright
    corner_wheel_drop_z: float = -0.132
    
    # Bogie Pivot on Rocker
    bogie_pivot_x: float = -0.181
    bogie_pivot_y: float = 0.025        # +/- 0.025 m
    bogie_pivot_z: float = -0.062
    
    # Mid Wheel on Bogie
    mid_wheel_x: float = 0.1063
    mid_wheel_y: float = 0.0929         # +/- 0.0929 m
    mid_wheel_z: float = -0.0959
    
    # Back Corner Upright on Bogie
    back_corner_x: float = -0.149
    back_corner_y: float = 0.050        # +/- 0.050 m
    back_corner_z: float = 0.0338
    
    # Differential & Lidar on chassis
    diff_pivot_z: float = 0.0681
    lidar_pos_x: float = 0.0
    lidar_pos_y: float = 0.0
    lidar_pos_z: float = 0.088
    
    # 5. Joint Dynamics & Limits (Low-friction ball bearings for passive obstacle articulation)
    rocker_pivot_damping: float = 0.05  # Bearing damping on rocker pivot (N*m*s/rad)
    bogie_pivot_damping: float = 0.05   # Bearing damping on bogie pivot
    wheel_axle_damping: float = 0.05    # Free-rolling bearing damping for wheels
    steer_joint_damping: float = 0.10   # Damping on corner steering servo shafts
    
    rocker_limit_lower: float = -0.78   # ~ -45 degrees pitch limit for full rock articulation
    rocker_limit_upper: float = 0.78    # ~ +45 degrees pitch limit
    bogie_limit_lower: float = -0.78    # ~ -45 degrees pitch limit
    bogie_limit_upper: float = 0.78     # ~ +45 degrees pitch limit
    steer_limit_lower: float = -0.733   # -42 degrees hard mechanical stop (< 45 deg safe bound)
    steer_limit_upper: float = 0.733    # +42 degrees hard mechanical stop (< 45 deg safe bound)
    
    # 6. Contact & Friction Properties (High-traction knobby rubber cleats on subterranean rock)
    wheel_friction: float = 2.20        # High-traction cleated tread friction (NVIDIA Isaac Sim contact spec)
    wheel_restitution: float = 0.02     # Low bounce
    ground_friction: float = 1.40       # Rough bedrock floor friction
