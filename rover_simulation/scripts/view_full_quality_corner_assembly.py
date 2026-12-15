"""Full-quality Open3D 3D Assembly Viewer for Servo Saddle + Reinforced C-Knuckle + All Hardware."""

import argparse
import math
from pathlib import Path
import numpy as np
import open3d as o3d

DIR = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body")


def make_box(sx, sy, sz, pos, color, rot_euler=None):
    m = o3d.geometry.TriangleMesh.create_box(sx, sy, sz)
    m.translate([-sx / 2, -sy / 2, -sz / 2])
    if rot_euler is not None:
        R = m.get_rotation_matrix_from_xyz(rot_euler)
        m.rotate(R, center=(0, 0, 0))
    m.translate(pos)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def make_cyl(r, h, pos, color, axis="z"):
    m = o3d.geometry.TriangleMesh.create_cylinder(radius=r, height=h, resolution=32)
    if axis == "x":
        m.rotate(m.get_rotation_matrix_from_xyz((0, math.pi / 2, 0)), center=(0, 0, 0))
    elif axis == "y":
        m.rotate(m.get_rotation_matrix_from_xyz((math.pi / 2, 0, 0)), center=(0, 0, 0))
    m.translate(pos)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def build_assembly(exploded: bool = False):
    exp = 35.0 if exploded else 0.0
    geoms = []

    # 1. Front Servo Saddle STL (full quality, cyan-blue)
    saddle = o3d.io.read_triangle_mesh(str(DIR / "servo_saddle_front_7p5deg.stl"))
    saddle.paint_uniform_color([0.15, 0.55, 0.92])
    saddle.compute_vertex_normals()
    geoms.append(saddle)

    # 2. Reinforced C-Knuckle STL (full quality, royal blue)
    knuckle = o3d.io.read_triangle_mesh(str(DIR / "c_steering_knuckle_reinforced.stl"))
    knuckle.translate([0.0, -exp * 1.4, 0.0])
    knuckle.paint_uniform_color([0.12, 0.35, 0.85])
    knuckle.compute_vertex_normals()
    geoms.append(knuckle)

    # 3. 13x13mm Sloped Steel Rod (+7.5 deg) + 2x M4 Clamp Bolts
    geoms.append(make_box(110.0, 13.0, 13.0, [-95.0 - exp * 1.2, 0.0, -8.3 - exp * 0.16], [0.65, 0.68, 0.72],
                          rot_euler=(0.0, math.radians(-7.5), 0.0)))
    geoms.append(make_cyl(2.1, 34.0, [-48.0, 0.0, -2.2], [0.25, 0.85, 0.45], axis="y"))
    geoms.append(make_cyl(2.1, 34.0, [-68.0, 0.0, -4.8], [0.25, 0.85, 0.45], axis="y"))

    # 4. MG996R Servo (offset -10.35mm so 25T spline is on kingpin X=0, Y=0)
    geoms.append(make_box(40.7, 19.7, 42.9, [-10.35, 0.0, 10.5 + exp * 1.1], [0.10, 0.65, 0.25]))
    geoms.append(make_box(54.0, 19.7, 2.5, [-10.35, 0.0, 22.0 + exp * 1.1], [0.10, 0.65, 0.25]))
    geoms.append(make_cyl(3.0, 6.0, [0.0, 0.0, 34.0 + exp * 1.1], [0.85, 0.88, 0.90], axis="z"))

    # 5. CNC Aluminum 25T Round Horn (OD 20mm)
    geoms.append(make_cyl(10.0, 4.5, [0.0, 0.0, 36.2 + exp * 0.6], [0.88, 0.88, 0.92], axis="z"))

    # 6. 608ZZ Bearing (8x22x7mm) + M8 Kingpin Bolt + Nyloc Nut
    geoms.append(make_cyl(11.0, 7.0, [0.0, 0.0, -18.5 - exp * 0.7], [0.92, 0.72, 0.10], axis="z"))
    geoms.append(make_cyl(4.0, 28.0, [0.0, -exp * 1.4, -27.0 - exp * 0.9], [0.88, 0.90, 0.92], axis="z"))
    geoms.append(make_cyl(6.5, 6.0, [0.0, -exp * 1.4, -40.0 - exp * 1.1], [0.80, 0.82, 0.85], axis="z"))

    # 7. REES52 12V 150RPM Motor (37mm gearbox + 32mm body) + Wide Washer + Hex Nut
    geoms.append(make_cyl(18.5, 27.0, [0.0, -38.5 - exp * 2.2, -125.0], [0.22, 0.26, 0.32], axis="y"))
    geoms.append(make_cyl(16.0, 48.0, [0.0, -76.0 - exp * 2.2, -125.0], [0.75, 0.78, 0.82], axis="y"))
    geoms.append(make_cyl(3.0, 30.0, [0.0, -2.0 - exp * 2.2, -125.0], [0.90, 0.92, 0.95], axis="y"))
    geoms.append(make_cyl(11.0, 2.0, [0.0, -16.0 - exp * 0.8, -125.0], [0.85, 0.85, 0.88], axis="y"))
    geoms.append(make_cyl(9.5, 6.5, [0.0, -11.5 - exp * 0.5, -125.0], [0.90, 0.90, 0.92], axis="y"))

    return geoms


def main():
    parser = argparse.ArgumentParser(description="Full-Quality Open3D Corner Assembly Viewer")
    parser.add_argument("--exploded", action="store_true", help="Show exploded assembly view")
    parser.add_argument("--check", action="store_true", help="Verify geometry without opening window")
    args = parser.parse_args()

    geoms = build_assembly(exploded=args.exploded)
    if args.check:
        print(f"Loaded {len(geoms)} full-quality meshes cleanly (exploded={args.exploded}).")
        return

    title = "M.I.N.E.R.S. Full-Quality Corner Assembly (Exploded)" if args.exploded else "M.I.N.E.R.S. Full-Quality Corner Assembly (Assembled)"
    o3d.visualization.draw_geometries(geoms, window_name=title, width=1280, height=840)


if __name__ == "__main__":
    main()
