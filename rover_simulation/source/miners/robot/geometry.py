"""
M.I.N.E.R.S. Rover NASA JPL OSR CAD Geometry Loader & Mesh Attachments
Loads authentic NASA JPL Open Source Rover (OSR) STL meshes into Newton ModelBuilder.
Provides high-fidelity visual geometry and stable analytical contact dynamics.
"""

import os
import math
from typing import Dict
import numpy as np
import trimesh
import warp as wp
import newton
from .rover_config import RoverConfig

# Mesh Base Directory (NASA JPL OSR Curio CAD meshes)
MESH_BASE = r"E:\miners\rover_simulation\assets\rover\nasa_osr_curio\curio_description\meshes"

# In-memory mesh cache
_MESH_CACHE: Dict[str, newton.Mesh] = {}

def get_newton_mesh(rel_path: str, double_sided: bool = True) -> newton.Mesh:
    """Loads and caches a Newton Mesh from an STL file with smooth normals and two-sided visibility."""
    cache_key = f"{rel_path}_{double_sided}"
    if cache_key not in _MESH_CACHE:
        full_path = os.path.join(MESH_BASE, rel_path)
        if not os.path.exists(full_path):
            raise FileNotFoundError(f"CAD mesh not found: {full_path}")
        tm = trimesh.load(full_path)
        
        # For open/sheet-metal CAD meshes (e.g., chassis frame), duplicate reversed faces
        # to ensure 100% two-sided visibility in OpenGL without missing walls or backface culling artifacts.
        if double_sided and not tm.is_watertight:
            faces_rev = tm.faces[:, ::-1]
            all_faces = np.vstack([tm.faces, faces_rev])
            tm = trimesh.Trimesh(vertices=tm.vertices, faces=all_faces)
            
        _MESH_CACHE[cache_key] = newton.Mesh(
            tm.vertices, tm.faces,
            normals=tm.vertex_normals,
            is_solid=True,
            compute_inertia=False
        )
    return _MESH_CACHE[cache_key]


def _register_visual_mesh(builder: newton.ModelBuilder, body_id: int, mesh: newton.Mesh, 
                         color: wp.vec3, label: str, xform: wp.transform = None) -> int:
    """Registers a purely visual CAD mesh (collision group 0, non-colliding, solid for shading)."""
    sid = builder.add_shape_mesh(
        body_id,
        xform=xform or wp.transform_identity(),
        mesh=mesh,
        color=color,
        label=label
    )
    builder.shape_is_solid[sid] = True
    builder.shape_flags[sid] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[sid] = 0
    return sid


def attach_nasa_chassis_mesh(builder: newton.ModelBuilder, body_id: int, config: RoverConfig):
    """
    Attaches the authentic NASA JPL OSR chassis space-frame, differential,
    turnbuckles, and LiDAR sensor onto the chassis body.
    """
    # 1. Main Space-Frame Box (Crisp bright white / silver aerospace frame)
    _register_visual_mesh(
        builder, body_id, get_newton_mesh("bases/body_box.stl", double_sided=True),
        color=wp.vec3(0.96, 0.96, 0.98), label="nasa_chassis_frame"
    )
    
    # 2. Top Differential Beam (Vibrant gold anodized beam)
    xform_diff = wp.transform(wp.vec3(0.0, 0.0, config.diff_pivot_z), wp.quat_identity())
    _register_visual_mesh(
        builder, body_id, get_newton_mesh("bases/differential.stl"),
        color=wp.vec3(1.0, 0.72, 0.12), label="nasa_differential_beam", xform=xform_diff
    )
    
    # 3. Differential Turnbuckles (Vivid NASA Blue)
    nm_tb = get_newton_mesh("bases/turnbuckle.stl")
    xform_tb_l = wp.transform(wp.vec3(0.035, 0.170, 0.070), wp.quat_rpy(0.0, 0.2, 0.3))
    _register_visual_mesh(
        builder, body_id, nm_tb,
        color=wp.vec3(0.20, 0.60, 1.0), label="nasa_turnbuckle_left", xform=xform_tb_l
    )
    
    xform_tb_r = wp.transform(wp.vec3(0.035, -0.170, 0.070), wp.quat_rpy(0.0, 0.2, -0.3))
    _register_visual_mesh(
        builder, body_id, nm_tb,
        color=wp.vec3(0.20, 0.60, 1.0), label="nasa_turnbuckle_right", xform=xform_tb_r
    )
    
    # 4. RPLiDAR A1 Sensor Scanner on top (Centered optic scanner)
    xform_lidar = wp.transform(wp.vec3(config.lidar_pos_x, config.lidar_pos_y, config.lidar_pos_z), wp.quat_identity())
    _register_visual_mesh(
        builder, body_id, get_newton_mesh("sensors/rplidar_a1_assembly_low.stl"),
        color=wp.vec3(0.20, 0.22, 0.25), label="nasa_rplidar", xform=xform_lidar
    )

    # 5. Raspberry Pi 5 + AI HAT+ Compute Enclosure (Mounted in central electronics bay)
    # Raspberry Pi 5 Mainboard (Classic Raspberry Pi Green PCB)
    rpi_sid = builder.add_shape_box(
        body_id,
        xform=wp.transform(wp.vec3(-0.02, 0.0, 0.015), wp.quat_identity()),
        hx=0.0425, hy=0.028, hz=0.0016,
        color=wp.vec3(0.08, 0.52, 0.18),
        label="raspberry_pi_5_pcb"
    )
    builder.shape_is_solid[rpi_sid] = True
    builder.shape_flags[rpi_sid] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[rpi_sid] = 0

    # AI HAT+ Board (Dark Emerald Green HAT mounted on 40-pin GPIO header)
    hat_sid = builder.add_shape_box(
        body_id,
        xform=wp.transform(wp.vec3(-0.02, 0.0, 0.028), wp.quat_identity()),
        hx=0.035, hy=0.028, hz=0.0015,
        color=wp.vec3(0.04, 0.38, 0.14),
        label="raspberry_pi_ai_hat_plus"
    )
    builder.shape_is_solid[hat_sid] = True
    builder.shape_flags[hat_sid] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[hat_sid] = 0

    # Hailo-8 / Hailo-8L NPU Metal Heatsink (Silver Metallic Finish)
    npu_sid = builder.add_shape_box(
        body_id,
        xform=wp.transform(wp.vec3(-0.015, 0.005, 0.034), wp.quat_identity()),
        hx=0.012, hy=0.012, hz=0.004,
        color=wp.vec3(0.85, 0.88, 0.92),
        label="hailo8_npu_heatsink"
    )
    builder.shape_is_solid[npu_sid] = True
    builder.shape_flags[npu_sid] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[npu_sid] = 0

    # Pi 5 USB / Ethernet Shield Ports (Metallic Block)
    ports_sid = builder.add_shape_box(
        body_id,
        xform=wp.transform(wp.vec3(0.018, -0.012, 0.022), wp.quat_identity()),
        hx=0.008, hy=0.012, hz=0.007,
        color=wp.vec3(0.72, 0.74, 0.78),
        label="pi5_ports"
    )
    builder.shape_is_solid[ports_sid] = True
    builder.shape_flags[ports_sid] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[ports_sid] = 0

    # 6. HC-SR04 Ultrasonic Distance Sensor (Front Bumper)
    # Blue Sensor PCB
    us_pcb = builder.add_shape_box(
        body_id,
        xform=wp.transform(wp.vec3(config.chassis_length / 2.0 + 0.012, 0.0, 0.020), wp.quat_identity()),
        hx=0.002, hy=0.024, hz=0.011,
        color=wp.vec3(0.10, 0.35, 0.85),
        label="ultrasonic_hc_sr04_pcb"
    )
    builder.shape_is_solid[us_pcb] = True
    builder.shape_flags[us_pcb] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[us_pcb] = 0

    # Ultrasonic Transducer 1 (Left Silver Cylinder Eye)
    eye1 = builder.add_shape_cylinder(
        body_id,
        xform=wp.transform(wp.vec3(config.chassis_length / 2.0 + 0.018, 0.012, 0.020), wp.quat_rpy(0.0, math.pi/2.0, 0.0)),
        radius=0.0075, half_height=0.006,
        color=wp.vec3(0.80, 0.82, 0.86),
        label="ultrasonic_eye_left"
    )
    builder.shape_is_solid[eye1] = True
    builder.shape_flags[eye1] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[eye1] = 0

    # Ultrasonic Transducer 2 (Right Silver Cylinder Eye)
    eye2 = builder.add_shape_cylinder(
        body_id,
        xform=wp.transform(wp.vec3(config.chassis_length / 2.0 + 0.018, -0.012, 0.020), wp.quat_rpy(0.0, math.pi/2.0, 0.0)),
        radius=0.0075, half_height=0.006,
        color=wp.vec3(0.80, 0.82, 0.86),
        label="ultrasonic_eye_right"
    )
    builder.shape_is_solid[eye2] = True
    builder.shape_flags[eye2] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[eye2] = 0

    # 7. Stereo Camera Module (Front Upper Vision Mast)
    cam_bar = builder.add_shape_box(
        body_id,
        xform=wp.transform(wp.vec3(config.chassis_length / 2.0 + 0.015, 0.0, 0.075), wp.quat_identity()),
        hx=0.005, hy=0.045, hz=0.008,
        color=wp.vec3(0.12, 0.12, 0.15),
        label="stereo_camera_bar"
    )
    builder.shape_is_solid[cam_bar] = True
    builder.shape_flags[cam_bar] = int(newton.ShapeFlags.VISIBLE)
    builder.shape_collision_group[cam_bar] = 0

    # Dual Camera Optical Lenses (Deep Midnight Blue Optical Glass)
    for cam_side, y_off in [("left", 0.030), ("right", -0.030)]:
        lens = builder.add_shape_cylinder(
            body_id,
            xform=wp.transform(wp.vec3(config.chassis_length / 2.0 + 0.022, y_off, 0.075), wp.quat_rpy(0.0, math.pi/2.0, 0.0)),
            radius=0.006, half_height=0.003,
            color=wp.vec3(0.10, 0.20, 0.40),
            label=f"camera_lens_{cam_side}"
        )
        builder.shape_is_solid[lens] = True
        builder.shape_flags[lens] = int(newton.ShapeFlags.VISIBLE)
        builder.shape_collision_group[lens] = 0

    # 8. Internal analytical collision box for stable chassis collision
    shape_box = builder.add_shape_box(
        body_id,
        hx=config.chassis_length / 2.0,
        hy=config.chassis_width / 2.0,
        hz=config.chassis_height / 2.0,
        color=wp.vec3(0.0, 0.0, 0.0),
        label="chassis_collision_box"
    )
    builder.shape_opacity[shape_box] = 0.0  # Invisible collision box, keeps CAD visual crisp
    builder.shape_is_solid[shape_box] = True
    builder.shape_collision_group[shape_box] = 1


def attach_nasa_rocker_mesh(builder: newton.ModelBuilder, body_id: int, side: str, config: RoverConfig):
    """
    Attaches authentic NASA JPL OSR Rocker arm CAD mesh.
    """
    # Main Rocker Arm (Bright aerospace aluminum silver)
    _register_visual_mesh(
        builder, body_id, get_newton_mesh(f"bases/{side}_rocker_asm.stl", double_sided=True),
        color=wp.vec3(0.78, 0.80, 0.85), label=f"nasa_rocker_{side}"
    )


def attach_nasa_bogie_mesh(builder: newton.ModelBuilder, body_id: int, side: str, config: RoverConfig):
    """
    Attaches authentic NASA JPL OSR Bogie arm CAD mesh.
    """
    # Main Bogie Arm (Bright aerospace aluminum silver)
    _register_visual_mesh(
        builder, body_id, get_newton_mesh(f"bases/{side}_bogie_asm.stl", double_sided=True),
        color=wp.vec3(0.72, 0.75, 0.80), label=f"nasa_bogie_{side}"
    )


def attach_nasa_corner_mesh(builder: newton.ModelBuilder, body_id: int, side: str, lon: str, config: RoverConfig):
    """
    Attaches authentic NASA JPL OSR Corner Steering Knuckle / Upright CAD mesh.
    Connected to corner steering servo for active independent 4-wheel steering.
    """
    # Steering Knuckle CAD mesh (Titanium / anodized bracket)
    _register_visual_mesh(
        builder, body_id, get_newton_mesh(f"bases/{lon}_{side}_steering_asm.stl", double_sided=True),
        color=wp.vec3(0.48, 0.52, 0.60), label=f"nasa_{lon}_{side}_knuckle"
    )
    # Inertial mass helper shape (solid non-colliding box for accurate rigid body inertia computation)
    box_id = builder.add_shape_box(
        body_id,
        hx=0.035, hy=0.035, hz=0.040,
        color=wp.vec3(0.0, 0.0, 0.0),
        label=f"{lon}_{side}_knuckle_inertial_box"
    )
    builder.shape_opacity[box_id] = 0.0
    builder.shape_is_solid[box_id] = True
    builder.shape_collision_group[box_id] = 0



def attach_nasa_wheel_mesh(builder: newton.ModelBuilder, body_id: int, side: str, config: RoverConfig, label: str = "wheel"):
    """
    Attaches authentic NASA JPL OSR high-traction treaded wheel CAD mesh,
    paired with an invisible cylindrical collision surface for robust ground contact.
    """
    sign = 1.0 if side == "left" else -1.0
    
    # 1. Authentic NASA JPL Wheel CAD Mesh (Visual: treaded dark titanium)
    q_wheel_mesh = wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), sign * math.pi / 2.0)
    xform_mesh = wp.transform(wp.vec3(0.0, 0.0, 0.0), q_wheel_mesh)
    _register_visual_mesh(
        builder, body_id, get_newton_mesh("wheels/wheel_asm.stl"),
        color=wp.vec3(0.25, 0.26, 0.28), label=f"{label}_visual_cad", xform=xform_mesh
    )
    
    # 2. Smooth Ground-Contact Cylinder (Physical Collision)
    q_align_y = wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), math.pi / 2.0)
    xform_col = wp.transform(wp.vec3(0.0, 0.0, 0.0), q_align_y)
    
    shape_col = builder.add_shape_cylinder(
        body_id,
        xform=xform_col,
        radius=config.wheel_radius,
        half_height=config.wheel_width / 2.0,
        color=wp.vec3(0.25, 0.26, 0.28),
        label=f"{label}_collider"
    )
    builder.shape_opacity[shape_col] = 0.0  # Invisible collider: only the authentic NASA CAD wheel is seen!
    builder.shape_is_solid[shape_col] = True
    builder.shape_collision_group[shape_col] = 1
    builder.shape_material_mu[shape_col] = config.wheel_friction
    builder.shape_material_restitution[shape_col] = config.wheel_restitution
    
    return shape_col
