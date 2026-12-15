"""
M.I.N.E.R.S. Complete Rover & Missing Component STL Exporter
Generates:
  1. Complete assembled rover STL (1:1 mm scale) -> 3d_print_models/complete_rover/miners_rover_complete_assembly.stl
  2. Individual component STLs for chassis, LiDAR, stereo camera head, and 45-deg ultrasonic pod
     in 3d_print_models/complete_rover/components/
"""

import os
import math
import numpy as np
import trimesh

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH_BASE = os.path.join(PROJECT_ROOT, "assets", "rover", "nasa_osr_curio", "curio_description", "meshes")
MAST_DIR = os.path.join(PROJECT_ROOT, "3d_print_models", "telescopic_sensor_mast")
OUT_DIR = os.path.join(PROJECT_ROOT, "3d_print_models", "complete_rover")
COMP_DIR = os.path.join(OUT_DIR, "components")

os.makedirs(COMP_DIR, exist_ok=True)

print("=" * 75)
print("  M.I.N.E.R.S. COMPLETE ROVER & COMPONENT STL EXPORTER (1:1 mm SCALE)")
print("=" * 75)

# 1. Export Chassis Body Frame STL (mm)
chassis_src = os.path.join(MESH_BASE, "bases", "body_box.stl")
chassis_mesh = trimesh.load(chassis_src)
chassis_mm = chassis_mesh.copy()
chassis_mm.apply_scale(1000.0)
chassis_out = os.path.join(COMP_DIR, "chassis_body_frame.stl")
chassis_mm.export(chassis_out)
print(f"  [OK] {os.path.basename(chassis_out):38s} | {chassis_mm.extents.round(1)} mm")

# 2. Export 360 LiDAR Unit STL (mm)
lidar_body = trimesh.creation.cylinder(radius=38.0, height=35.0, sections=36)
lidar_body.apply_translation([0, 0, 17.5])
lidar_lens = trimesh.creation.cylinder(radius=39.0, height=12.0, sections=36)
lidar_lens.apply_translation([0, 0, 22.0])
lidar_mm = trimesh.util.concatenate([lidar_body, lidar_lens])
lidar_out = os.path.join(COMP_DIR, "lidar_360_unit.stl")
lidar_mm.export(lidar_out)
print(f"  [OK] {os.path.basename(lidar_out):38s} | {lidar_mm.extents.round(1)} mm")

# 3. Export Stereo Camera Gimbal Head STL (mm) - IMX219-83 (60mm baseline)
cam_bar = trimesh.creation.box(extents=[28.0, 88.0, 26.0])
cam_bar.apply_translation([0, 0, 13.0])
lens_l = trimesh.creation.cylinder(radius=9.0, height=10.0, sections=24)
lens_l.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 1, 0]))
lens_l.apply_translation([16.0, 30.0, 13.0])
lens_r = trimesh.creation.cylinder(radius=9.0, height=10.0, sections=24)
lens_r.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 1, 0]))
lens_r.apply_translation([16.0, -30.0, 13.0])
cam_mm = trimesh.util.concatenate([cam_bar, lens_l, lens_r])
cam_out = os.path.join(COMP_DIR, "stereo_camera_gimbal_head.stl")
cam_mm.export(cam_out)
print(f"  [OK] {os.path.basename(cam_out):38s} | {cam_mm.extents.round(1)} mm")

# 4. Export 45-deg Ground Ultrasonic Sensor Pod STL (mm)
us_base = trimesh.creation.box(extents=[22.0, 46.0, 18.0])
us_tx = trimesh.creation.cylinder(radius=8.0, height=12.0, sections=24)
us_tx.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 1, 0]))
us_tx.apply_translation([14.0, 12.0, 0.0])
us_rx = trimesh.creation.cylinder(radius=8.0, height=12.0, sections=24)
us_rx.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 1, 0]))
us_rx.apply_translation([14.0, -12.0, 0.0])
us_mm = trimesh.util.concatenate([us_base, us_tx, us_rx])
us_out = os.path.join(COMP_DIR, "ultrasonic_45deg_pod.stl")
us_mm.export(us_out)
print(f"  [OK] {os.path.basename(us_out):38s} | {us_mm.extents.round(1)} mm")

# 5. Assemble Full Rover STL (1:1 mm scale)
assembly_parts = [chassis_mm]

def add_part(rel_path, pos_m, rot_mat=None):
    p = os.path.join(MESH_BASE, rel_path)
    m = trimesh.load(p).copy()
    m.apply_scale(1000.0)
    T = np.eye(4)
    if rot_mat is not None:
        T[:3, :3] = rot_mat[:3, :3]
    T[:3, 3] = np.array(pos_m) * 1000.0
    m.apply_transform(T)
    assembly_parts.append(m)

# Kinematic offsets (meters)
rp_x, rp_y, rp_z = 0.071, 0.155, 0.0118
fc_x, fc_y, fc_z = 0.2116, 0.075, -0.0279
drop_z = -0.132
bp_x, bp_y, bp_z = -0.181, 0.025, -0.062
mw_x, mw_y, mw_z = 0.1063, 0.0929, -0.0959
bc_x, bc_y, bc_z = -0.149, 0.050, 0.0338
diff_z = 0.0681

add_part("bases/differential.stl", [0.0, 0.0, diff_z])

for side_sign, s_name in [(1.0, "left"), (-1.0, "right")]:
    add_part("bases/turnbuckle.stl", [0.035, side_sign * 0.170, 0.070])
    rocker_pos = np.array([rp_x, side_sign * rp_y, rp_z])
    add_part(f"bases/{s_name}_rocker_asm.stl", rocker_pos)

    corner_f_pos = rocker_pos + np.array([fc_x, side_sign * fc_y, fc_z])
    add_part(f"bases/front_{s_name}_steering_asm.stl", corner_f_pos)

    rot_y = trimesh.transformations.rotation_matrix(side_sign * math.pi / 2.0, [1, 0, 0])
    add_part("wheels/wheel_asm.stl", corner_f_pos + np.array([0.0, 0.0, drop_z]), rot_y)

    bogie_pos = rocker_pos + np.array([bp_x, side_sign * bp_y, bp_z])
    add_part(f"bases/{s_name}_bogie_asm.stl", bogie_pos)
    add_part("wheels/wheel_asm.stl", bogie_pos + np.array([mw_x, side_sign * mw_y, mw_z]), rot_y)

    corner_r_pos = bogie_pos + np.array([bc_x, side_sign * bc_y, bc_z])
    add_part(f"bases/back_{s_name}_steering_asm.stl", corner_r_pos)
    add_part("wheels/wheel_asm.stl", corner_r_pos + np.array([0.0, 0.0, drop_z]), rot_y)

# Add LiDAR at (0, 0, 88 mm)
lidar_placed = lidar_mm.copy()
lidar_placed.apply_translation([0.0, 0.0, 88.0])
assembly_parts.append(lidar_placed)

# Add Stereo Camera at front deck (180 mm, 0, 88 mm)
cam_placed = cam_mm.copy()
cam_placed.apply_translation([180.0, 0.0, 88.0])
assembly_parts.append(cam_placed)

# Add Retracted Telescopic Mast at rear deck (-220 mm, 0, 50 mm)
mast_stl_path = os.path.join(MAST_DIR, "assembled_telescopic_mast_retracted.stl")
if os.path.exists(mast_stl_path):
    mast_mm = trimesh.load(mast_stl_path).copy()
    mast_mm.apply_translation([-220.0, 0.0, 50.0])
    assembly_parts.append(mast_mm)

full_rover_stl = trimesh.util.concatenate(assembly_parts)
full_out = os.path.join(OUT_DIR, "miners_rover_complete_assembly.stl")
full_rover_stl.export(full_out)
size_mb = os.path.getsize(full_out) / (1024.0 * 1024.0)
print(f"\n  [OK] Complete Rover STL: {full_out}")
print(f"       Dimensions: {full_rover_stl.extents.round(1)} mm | Size: {size_mb:.2f} MB")
print("=" * 75)
