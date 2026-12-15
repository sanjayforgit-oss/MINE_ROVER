"""Full-Quality Open3D 3D Assembly of the Entire M.I.N.E.R.S. Rover (Final STLs + DXF Metal Gussets + 13x13mm Steel Rods)."""

import argparse
import math
from pathlib import Path
import numpy as np
import open3d as o3d
import trimesh

ROOT = Path(r"e:\miners\rover_simulation\3d_print_models")
FINAL_STL_DIR = Path(r"e:\miners\rover_simulation\3d_print_final_4_parts")
DXF_DIR = ROOT / "steel_frame_body"


def make_box(sx, sy, sz, pos, color):
    m = o3d.geometry.TriangleMesh.create_box(sx, sy, sz)
    m.translate([-sx / 2, -sy / 2, -sz / 2])
    m.translate(pos)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def make_beam(p1, p2, w, color):
    p1 = np.array(p1, dtype=float)
    p2 = np.array(p2, dtype=float)
    d = p2 - p1
    length = float(np.linalg.norm(d))
    u = d / max(length, 1e-6)
    m = o3d.geometry.TriangleMesh.create_box(length, w, w)
    m.translate([0.0, -w / 2, -w / 2])
    # Rotate +X axis onto u
    x_axis = np.array([1.0, 0.0, 0.0])
    v = np.cross(x_axis, u)
    c = float(np.dot(x_axis, u))
    if np.linalg.norm(v) > 1e-6:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))
        m.rotate(R, center=(0, 0, 0))
    elif c < 0:
        m.rotate(m.get_rotation_matrix_from_xyz((0, 0, math.pi)), center=(0, 0, 0))
    m.translate(p1)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def make_cyl(r, h, pos, color, axis="z"):
    m = o3d.geometry.TriangleMesh.create_cylinder(radius=r, height=h, resolution=24)
    if axis == "x":
        m.rotate(m.get_rotation_matrix_from_xyz((0, math.pi / 2, 0)), center=(0, 0, 0))
    elif axis == "y":
        m.rotate(m.get_rotation_matrix_from_xyz((math.pi / 2, 0, 0)), center=(0, 0, 0))
    m.translate(pos)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def load_dxf_extruded(dxf_name: str, thickness: float, pos, color):
    from scipy.spatial import Delaunay
    from matplotlib.path import Path as MplPath

    lines = (DXF_DIR / dxf_name).read_text().splitlines()
    pts = np.array([(float(lines[lines.index("10", i) + 1]), float(lines[lines.index("20", i) + 1]))
                    for i, l in enumerate(lines) if l == "LINE"])
    tri = Delaunay(pts)
    centroids = pts[tri.simplices].mean(axis=1)
    keep = MplPath(pts).contains_points(centroids)
    tris2d = tri.simplices[keep]

    n = len(pts)
    hz = thickness / 2.0
    verts = np.vstack([
        np.column_stack([pts, np.full(n, -hz)]),
        np.column_stack([pts, np.full(n,  hz)]),
    ])
    faces = []
    for a, b, c in tris2d:
        faces.append([a, c, b])
        faces.append([a + n, b + n, c + n])
    for i in range(n):
        j = (i + 1) % n
        faces.append([i, j, j + n])
        faces.append([i, j + n, i + n])

    tm = trimesh.Trimesh(vertices=verts, faces=np.array(faces), process=False)
    tm.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1.0, 0.0, 0.0]))
    tm.apply_translation(pos)
    m = o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector(tm.vertices),
        o3d.utility.Vector3iVector(tm.faces),
    )
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def build_full_rover():
    geoms = []
    steel_col = [0.62, 0.66, 0.72]
    gusset_col = [0.85, 0.55, 0.12]
    saddle_f_col = [0.15, 0.55, 0.92]
    saddle_r_col = [0.92, 0.58, 0.08]
    knuckle_col = [0.12, 0.35, 0.85]
    servo_col = [0.10, 0.65, 0.25]
    bearing_col = [0.92, 0.75, 0.10]
    wheel_col = [0.18, 0.20, 0.24]

    # Load actual final STLs
    stl_saddle_f = o3d.io.read_triangle_mesh(str(FINAL_STL_DIR / "servo_saddle_front_7p5deg.stl"))
    stl_saddle_r = o3d.io.read_triangle_mesh(str(FINAL_STL_DIR / "servo_saddle_rear_12p8deg.stl"))
    stl_knuckle  = o3d.io.read_triangle_mesh(str(FINAL_STL_DIR / "c_steering_knuckle_reinforced.stl"))
    stl_plate    = o3d.io.read_triangle_mesh(str(FINAL_STL_DIR / "motor_nut_mount_plate.stl"))
    stl_wheel    = o3d.io.read_triangle_mesh(str(ROOT / "rocker_bogie_and_wheels" / "11_high_traction_wheel_treaded.stl"))

    # 1. Central 13x13mm Steel Body Frame (440 x 250 x 80 mm)
    for z in [0.0, 80.0]:
        geoms.append(make_box(440, 13, 13, [0, -125, z], steel_col))
        geoms.append(make_box(440, 13, 13, [0,  125, z], steel_col))
        geoms.append(make_box(13, 250, 13, [-220, 0, z], steel_col))
        geoms.append(make_box(13, 250, 13, [ 220, 0, z], steel_col))
    for x in [-220.0, 220.0]:
        for y in [-125.0, 125.0]:
            geoms.append(make_box(13, 13, 80, [x, y, 40], steel_col))
    geoms.append(make_box(13, 250, 13, [0, 0, 80], steel_col))

    # Top Differential Crossbar + Center KFL08
    geoms.append(make_box(13, 320, 13, [0, 0, 135], [0.80, 0.55, 0.15]))
    geoms.append(make_box(27, 48, 12, [0, 0, 122], bearing_col))

    # 2. Left (+Y) and Right (-Y) Rocker-Bogie + DXF Gussets + Actual STLs
    for side in [-1, 1]:
        yR = side * 165.0
        yB = side * 202.0

        # 13x13mm Rocker & Bogie Arms
        geoms.append(make_beam([71, yR, 40], [282, yR, 12], 13, steel_col))
        geoms.append(make_beam([71, yR, 40], [-110, yR, -22], 13, steel_col))
        geoms.append(make_beam([71, yR, 40], [71, yR, 140], 13, steel_col))
        geoms.append(make_beam([-110, yB, -22], [-4, yB, -118], 13, steel_col))
        geoms.append(make_beam([-110, yB, -22], [-259, yB, 12], 13, steel_col))
        geoms.append(make_beam([0, side * 155, 135], [71, yR, 140], 8, [0.25, 0.50, 0.85]))

        # Actual DXF-extruded 3mm Metal Gusset Plates (sandwich pairs!)
        for dy in [-8.5, 8.5]:
            geoms.append(load_dxf_extruded("rocker_apex_gusset_plate.dxf", 3.0, [71, yR + dy, 40], gusset_col))
            geoms.append(load_dxf_extruded("bogie_apex_gusset_plate.dxf", 3.0, [-110, yB + dy, -22], gusset_col))

        # KFL08 Pivot Bearings
        geoms.append(make_box(48, 12, 27, [71, side * 145, 40], bearing_col))
        geoms.append(make_box(48, 12, 27, [-110, side * 184, -22], bearing_col))

        # Front Corner (7.5 deg Saddle STL + Reinforced C-Knuckle STL + MG996R + Motor + Wheel)
        sf = o3d.geometry.TriangleMesh(stl_saddle_f)
        sf.paint_uniform_color(saddle_f_col)
        sf.translate([282, yR, 12])
        sf.compute_vertex_normals()
        geoms.append(sf)

        kf = o3d.geometry.TriangleMesh(stl_knuckle)
        kf.paint_uniform_color(knuckle_col)
        if side < 0:
            kf.rotate(kf.get_rotation_matrix_from_xyz((0, 0, math.pi)), center=(0, 0, 0))
        kf.translate([282, yR, 12])
        kf.compute_vertex_normals()
        geoms.append(kf)

        # Rear Corner (12.8 deg Saddle STL rotated 180 deg + Reinforced C-Knuckle STL)
        sr = o3d.geometry.TriangleMesh(stl_saddle_r)
        sr.paint_uniform_color(saddle_r_col)
        sr.rotate(sr.get_rotation_matrix_from_xyz((0, 0, math.pi)), center=(0, 0, 0))
        sr.translate([-259, yB, 12])
        sr.compute_vertex_normals()
        geoms.append(sr)

        kr = o3d.geometry.TriangleMesh(stl_knuckle)
        kr.paint_uniform_color(knuckle_col)
        if side < 0:
            kr.rotate(kr.get_rotation_matrix_from_xyz((0, 0, math.pi)), center=(0, 0, 0))
        kr.translate([-259, yB, 12])
        kr.compute_vertex_normals()
        geoms.append(kr)

        # MG996R Servos & 608ZZ Bearings at all 4 corners
        for cx, cy, sdir in [(282, yR, 1), (-259, yB, -1)]:
            geoms.append(make_box(40.7, 19.7, 42.9, [cx - sdir * 10.35, cy, 22.5], servo_col))
            geoms.append(make_cyl(11.0, 7.0, [cx, cy, -6.5], bearing_col, axis="z"))
            geoms.append(make_cyl(18.5, 27.0, [cx, cy - side * 38.5, -113.0], [0.22, 0.25, 0.30], axis="y"))
            geoms.append(make_cyl(16.0, 48.0, [cx, cy - side * 76.0, -113.0], [0.75, 0.78, 0.82], axis="y"))
            w = o3d.geometry.TriangleMesh(stl_wheel)
            w.paint_uniform_color(wheel_col)
            w.rotate(w.get_rotation_matrix_from_xyz((math.pi / 2, 0, 0)), center=(0, 0, 0))
            w.translate([cx, cy + side * 62.0, -113.0])
            w.compute_vertex_normals()
            geoms.append(w)

        # Middle Fixed Motor Plate STL + Motor + Wheel
        mp = o3d.geometry.TriangleMesh(stl_plate)
        mp.paint_uniform_color([0.30, 0.62, 0.95])
        mp.rotate(mp.get_rotation_matrix_from_xyz((0, 0, math.pi / 2 if side > 0 else -math.pi / 2)), center=(0, 0, 0))
        mp.translate([-4, yB + side * 12.0, -118.0])
        mp.compute_vertex_normals()
        geoms.append(mp)
        geoms.append(make_cyl(18.5, 27.0, [-4, yB - side * 18.0, -118.0], [0.22, 0.25, 0.30], axis="y"))
        wm = o3d.geometry.TriangleMesh(stl_wheel)
        wm.paint_uniform_color(wheel_col)
        wm.rotate(wm.get_rotation_matrix_from_xyz((math.pi / 2, 0, 0)), center=(0, 0, 0))
        wm.translate([-4, yB + side * 62.0, -118.0])
        wm.compute_vertex_normals()
        geoms.append(wm)

    return geoms


def main():
    parser = argparse.ArgumentParser(description="Full-Quality Open3D Entire Rover Viewer")
    parser.add_argument("--check", action="store_true", help="Verify mesh assembly without opening window")
    args = parser.parse_args()

    geoms = build_full_rover()
    if args.check:
        print(f"Full-quality rover assembly ready: {len(geoms)} meshes (STLs + DXF gussets + 13x13mm steel).")
        return
    o3d.visualization.draw_geometries(geoms, window_name="M.I.N.E.R.S. Final Rover (Updated STLs + Metal Gussets)", width=1360, height=860)


if __name__ == "__main__":
    main()
