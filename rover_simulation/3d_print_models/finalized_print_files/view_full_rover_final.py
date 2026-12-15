"""
M.I.N.E.R.S. Complete Rover 3D Assembly Viewer (with Finalized 3D-Printed Parts)
Loads all finalized STLs from finalized_print_files/ and assembles them onto
the 13x13mm steel rocker-bogie + 20x20mm chassis + 6x 150mm wheels.

Usage:
  python view_full_rover_final.py              # Open interactive Open3D 3D viewer
  python view_full_rover_final.py --export     # Also export rover_final_complete.stl
"""

import argparse
import math
from pathlib import Path
import numpy as np
import open3d as o3d

DIR = Path(__file__).resolve().parent


def make_beam(p1, p2, size_yz, color):
    p1 = np.array(p1, dtype=float)
    p2 = np.array(p2, dtype=float)
    v = p2 - p1
    length = np.linalg.norm(v)
    if length < 1e-6:
        return o3d.geometry.TriangleMesh()
    m = o3d.geometry.TriangleMesh.create_box(length, size_yz, size_yz)
    m.translate([-length / 2.0, -size_yz / 2.0, -size_yz / 2.0])

    # Align local +X with v
    vx = v / length
    up = np.array([0.0, 0.0, 1.0]) if abs(vx[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    vy = np.cross(up, vx)
    vy /= np.linalg.norm(vy)
    vz = np.cross(vx, vy)
    R = np.column_stack([vx, vy, vz])
    m.rotate(R, center=(0, 0, 0))
    m.translate((p1 + p2) / 2.0)
    m.paint_uniform_color(color)
    return m


def make_cyl(center, radius, height, axis="y", color=(0.3, 0.3, 0.35)):
    m = o3d.geometry.TriangleMesh.create_cylinder(radius=radius, height=height, resolution=24)
    if axis == "x":
        m.rotate(m.get_rotation_matrix_from_xyz((0, math.pi / 2, 0)), center=(0, 0, 0))
    elif axis == "y":
        m.rotate(m.get_rotation_matrix_from_xyz((math.pi / 2, 0, 0)), center=(0, 0, 0))
    m.translate(center)
    m.paint_uniform_color(color)
    return m


def load_stl(name, color, translate=(0, 0, 0), rot_z_deg=0.0, mirror_y=False):
    m = o3d.io.read_triangle_mesh(str(DIR / name))
    if mirror_y:
        verts = np.asarray(m.vertices)
        verts[:, 1] *= -1.0
        m.vertices = o3d.utility.Vector3dVector(verts)
        tris = np.asarray(m.triangles)
        m.triangles = o3d.utility.Vector3iVector(tris[:, ::-1])
    if rot_z_deg != 0.0:
        m.rotate(m.get_rotation_matrix_from_xyz((0, 0, math.radians(rot_z_deg))), center=(0, 0, 0))
    m.translate(translate)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def build_rover_meshes():
    meshes = []
    steel_col = (0.65, 0.70, 0.76)
    chassis_col = (0.45, 0.50, 0.56)
    cyan_col = (0.18, 0.74, 0.96)     # Front Saddle (7.5 deg)
    amber_col = (0.96, 0.62, 0.08)    # Rear Saddle (12.8 deg)
    blue_col = (0.15, 0.42, 0.88)     # Reinforced C-Knuckle & Motor Mount
    green_col = (0.12, 0.68, 0.32)    # MG996R Servo
    gold_col = (0.92, 0.75, 0.12)     # KFL08 Bearings
    wheel_col = (0.16, 0.18, 0.21)    # 150mm Wheels
    motor_col = (0.28, 0.32, 0.38)    # 12V Motors

    # 1. Main Chassis Frame (485 x 290 x 120 mm, 20x20mm steel)
    cx0, cx1 = -245, 240
    cy0, cy1 = -145, 145
    cz0, cz1 = 0, 120
    for z in (cz0, cz1):
        meshes.append(make_beam((cx0, cy0, z), (cx1, cy0, z), 20, chassis_col))
        meshes.append(make_beam((cx0, cy1, z), (cx1, cy1, z), 20, chassis_col))
        meshes.append(make_beam((cx0, cy0, z), (cx0, cy1, z), 20, chassis_col))
        meshes.append(make_beam((cx1, cy0, z), (cx1, cy1, z), 20, chassis_col))
    for x in (cx0, cx1):
        for y in (cy0, cy1):
            meshes.append(make_beam((x, y, cz0), (x, y, cz1), 20, chassis_col))

    # Differential Bridge & Center Pivot in the EXACT MIDDLE of the rover (X=0.0, Y=0.0, Z=145mm)
    meshes.append(make_beam((0, -215, 145), (0, 215, 145), 13, (0.85, 0.48, 0.05)))
    meshes.append(make_cyl((0, 0, 145), 16, 16, axis="z", color=gold_col))

    # 2. Left (-1) & Right (+1) Rocker-Bogie + Finalized 3D-Printed Parts
    for side in (-1, 1):
        yR = side * 225.0   # 80mm OSR lateral standoff from 145mm chassis wall -> 0 steering collision!
        yB = side * 262.0   # +37mm outside Rocker plane

        # Blue Turnbuckle Link (OSR-style: from middle diff crossbar X=0, Z=145 forward to Rocker horn X=71, Z=135)
        meshes.append(make_beam((0, side * 215, 145), (71, yR, 135), 8, (0.15, 0.48, 0.96)))
        meshes.append(make_cyl((0, side * 215, 145), 9, 14, axis="y", color=gold_col))
        meshes.append(make_cyl((71, yR, 135), 9, 14, axis="y", color=gold_col))

        # Rocker-to-Body KFL08 Bearing + 80mm Lateral Standoff Shaft (145mm -> 225mm)
        meshes.append(make_cyl((71, side * 148, 35), 13, 14, axis="y", color=gold_col))
        meshes.append(make_cyl((71, side * 185, 35), 6, 80, axis="y", color=steel_col))

        # 13x13mm Rocker Arms
        meshes.append(make_beam((71, yR, 35), (282, yR, 7), 13, steel_col))
        meshes.append(make_beam((71, yR, 35), (-110, yR, -27), 13, steel_col))
        meshes.append(make_beam((71, yR, 35), (71, yR, 135), 13, steel_col))

        # Bogie-to-Rocker KFL08 Bearing + 37mm Pivot Shaft
        meshes.append(make_cyl((-110, side * 244, -27), 13, 14, axis="y", color=gold_col))
        meshes.append(make_cyl((-110, side * 244, -27), 5, 37, axis="y", color=steel_col))

        # 13x13mm Bogie Arms (front leg cut to 118mm at 25.2 deg coaxially into motor_nut_mount_plate)
        meshes.append(make_beam((-110, yB, -27), (-3.8, yB, -76.9), 13, steel_col))
        meshes.append(make_beam((-110, yB, -27), (-259, yB, 7), 13, steel_col))

        # Front Servo Saddle (7.5 deg) + MG996R + Reinforced C-Knuckle + REES52 Motor + 70x38mm Wheel
        meshes.append(load_stl("servo_saddle_front_7p5deg.stl", cyan_col, translate=(282, yR, 7)))
        meshes.append(make_beam((282 - 10.35, yR, 7 - 5), (282 - 10.35, yR, 7 + 35), 20, green_col))
        meshes.append(load_stl(
            "c_steering_knuckle_reinforced.stl", blue_col,
            translate=(282, yR, 7),
            rot_z_deg=(0.0 if side > 0 else 180.0),
        ))
        meshes.append(make_cyl((282, yR - side * 39, 7 - 125), 18.5, 27, axis="y", color=motor_col))
        meshes.append(make_cyl((282, yR - side * 76, 7 - 125), 16.0, 48, axis="y", color=motor_col))
        meshes.append(make_cyl((282, yR - side * 4,  7 - 125), 3.0,  26, axis="y", color=steel_col))
        meshes.append(make_cyl((282, yR + side * 14, 7 - 125), 35.0, 38, axis="y", color=wheel_col))

        # Rear Servo Saddle (12.8 deg, finalized) + MG996R + Reinforced C-Knuckle + REES52 Motor + 70x38mm Wheel
        meshes.append(load_stl("servo_saddle_rear_12p8deg_final.stl", amber_col, translate=(-259, yB, 7), rot_z_deg=180.0))
        meshes.append(make_beam((-259 + 10.35, yB, 7 - 5), (-259 + 10.35, yB, 7 + 35), 20, green_col))
        meshes.append(load_stl(
            "c_steering_knuckle_reinforced.stl", blue_col,
            translate=(-259, yB, 7),
            rot_z_deg=(0.0 if side > 0 else 180.0),
        ))
        meshes.append(make_cyl((-259, yB - side * 39, 7 - 125), 18.5, 27, axis="y", color=motor_col))
        meshes.append(make_cyl((-259, yB - side * 76, 7 - 125), 16.0, 48, axis="y", color=motor_col))
        meshes.append(make_cyl((-259, yB - side * 4,  7 - 125), 3.0,  26, axis="y", color=steel_col))
        meshes.append(make_cyl((-259, yB + side * 14, 7 - 125), 35.0, 38, axis="y", color=wheel_col))

        # Middle Bogie Motor Nut Mount Plate (25.2 deg) + REES52 Motor + 70x38mm Wheel
        meshes.append(load_stl(
            "motor_nut_mount_plate.stl", blue_col,
            translate=(-4, yB + side * 10.7, -112),
            mirror_y=(side < 0),
        ))
        meshes.append(make_cyl((-4, yB - side * 6,  -118), 18.5, 27, axis="y", color=motor_col))
        meshes.append(make_cyl((-4, yB - side * 43, -118), 16.0, 48, axis="y", color=motor_col))
        meshes.append(make_cyl((-4, yB + side * 20, -118), 3.0,  20, axis="y", color=steel_col))
        meshes.append(make_cyl((-4, yB + side * 38, -118), 35.0, 38, axis="y", color=wheel_col))

    for m in meshes:
        m.compute_vertex_normals()
    return meshes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--export", action="store_true", help="Export combined rover_final_complete.stl")
    args = parser.parse_args()

    meshes = build_rover_meshes()
    if args.export:
        combined = o3d.geometry.TriangleMesh()
        for m in meshes:
            combined += m
        out_path = DIR / "rover_final_complete.stl"
        o3d.io.write_triangle_mesh(str(out_path), combined)
        print(f"Exported: {out_path}")
    else:
        o3d.visualization.draw_geometries(meshes, window_name="M.I.N.E.R.S. Finalized Rover 3D Model", width=1400, height=850)


if __name__ == "__main__":
    main()
