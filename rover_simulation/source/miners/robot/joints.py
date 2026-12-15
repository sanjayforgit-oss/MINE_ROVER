"""
M.I.N.E.R.S. Rover Kinematic Joints
Revolute joints connecting chassis, rockers, bogies, corner steering knuckles, and wheels.
Authentic 4-Wheel Steering (4WS) + 6WD Rocker-Bogie Architecture.
"""

import warp as wp
import newton
from .rover_config import RoverConfig

def add_rocker_joint(
    builder: newton.ModelBuilder,
    chassis_id: int,
    rocker_id: int,
    side: str,
    config: RoverConfig
) -> int:
    """
    Adds revolute pivot joint connecting chassis to rocker arm.
    Rotation axis: Y (pitch articulation).
    """
    sign = 1.0 if side == "left" else -1.0
    parent_pos = wp.vec3(config.rocker_pivot_x, sign * config.rocker_pivot_y, config.rocker_pivot_z)
    child_pos = wp.vec3(0.0, 0.0, 0.0)
    
    joint_id = builder.add_joint_revolute(
        parent=chassis_id,
        child=rocker_id,
        parent_xform=wp.transform(parent_pos, wp.quat_identity()),
        child_xform=wp.transform(child_pos, wp.quat_identity()),
        axis=newton.Axis.Y,
        damping=config.rocker_pivot_damping,
        limit_lower=config.rocker_limit_lower,
        limit_upper=config.rocker_limit_upper,
        label=f"rocker_{side}_pivot"
    )
    return joint_id

def add_bogie_joint(
    builder: newton.ModelBuilder,
    rocker_id: int,
    bogie_id: int,
    side: str,
    config: RoverConfig
) -> int:
    """
    Adds revolute pivot joint connecting rocker arm to bogie arm.
    Rotation axis: Y (pitch articulation).
    """
    sign = 1.0 if side == "left" else -1.0
    parent_pos = wp.vec3(config.bogie_pivot_x, sign * config.bogie_pivot_y, config.bogie_pivot_z)
    child_pos = wp.vec3(0.0, 0.0, 0.0)
    
    joint_id = builder.add_joint_revolute(
        parent=rocker_id,
        child=bogie_id,
        parent_xform=wp.transform(parent_pos, wp.quat_identity()),
        child_xform=wp.transform(child_pos, wp.quat_identity()),
        axis=newton.Axis.Y,
        damping=config.bogie_pivot_damping,
        limit_lower=config.bogie_limit_lower,
        limit_upper=config.bogie_limit_upper,
        label=f"bogie_{side}_pivot"
    )
    return joint_id

def add_corner_joint(
    builder: newton.ModelBuilder,
    parent_id: int,
    corner_id: int,
    rel_pos: wp.vec3,
    label: str,
    config: RoverConfig
) -> int:
    """
    Adds revolute steering joint connecting suspension arm (rocker/bogie) to corner steering knuckle.
    Rotation axis: Z (vertical yaw steering axis).
    Enables independent active 4-wheel steering and zero-scrub point turns.
    """
    joint_id = builder.add_joint_revolute(
        parent=parent_id,
        child=corner_id,
        parent_xform=wp.transform(rel_pos, wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        axis=newton.Axis.Z,
        damping=config.steer_joint_damping,
        limit_lower=config.steer_limit_lower,
        limit_upper=config.steer_limit_upper,
        label=label
    )
    return joint_id

def add_wheel_joint(
    builder: newton.ModelBuilder,
    parent_id: int,
    wheel_id: int,
    rel_pos: wp.vec3,
    label: str,
    config: RoverConfig
) -> int:
    """
    Adds continuous revolute joint connecting arm/knuckle to wheel axle.
    Rotation axis: Y (drive rotation).
    """
    joint_id = builder.add_joint_revolute(
        parent=parent_id,
        child=wheel_id,
        parent_xform=wp.transform(rel_pos, wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        axis=newton.Axis.Y,
        damping=config.wheel_axle_damping,
        label=label
    )
    return joint_id

