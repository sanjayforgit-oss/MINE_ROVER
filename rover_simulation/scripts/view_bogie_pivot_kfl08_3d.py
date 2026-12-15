"""Full-quality Open3D 3D model of the Backside Bogie-to-Rocker KFL08 Pivot Joint (13x13mm rods + DXF gussets)."""

import argparse
import math
from pathlib import Path
import numpy as np
import open3d as o3d
import trimesh
from scipy.spatial import Delaunay
from matplotlib.path import Path as MplPath

DXF_DIR = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body")


def make_beam(p1, p2, w, color):
    p1 = np.array(p1, dtype=float)
    p2 = np.array(p2, dtype=float)
    d = p2 - p1
    length = float(np.linalg.norm(d))
    u = d / max(length, 1e-6)
    m = o3d.geometry.TriangleMesh.create_box(length, w, w)
    m.translate([0.0, -w / 2, -w / 2])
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


def make_cyl(r, h, pos, color, axis="y"):
    m = o3d.geometry.TriangleMesh.create_cylinder(radius=r, height=h, resolution=28)
    if axis == "x":
        m.rotate(m.get_rotation_matrix_from_xyz((0, math.pi / 2, 0)), center=(0, 0, 0))
    elif axis == "y":
        m.rotate(m.get_rotation_matrix_from_xyz((math.pi / 2, 0, 0)), center=(0, 0, 0))
    m.translate(pos)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def make_box(sx, sy, sz, pos, color, rot_y_deg=0.0):
    m = o3d.geometry.TriangleMesh.create_box(sx, sy, sz)
    m.translate([-sx / 2, -sy / 2, -sz / 2])
    if rot_y_deg:
        m.rotate(m.get_rotation_matrix_from_xyz((0, math.radians(rot_y_deg), 0)), center=(0, 0, 0))
    m.translate(pos)
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def load_dxf_extruded(dxf_name: str, thickness: float, pos, color):
    lines = (DXF_DIR / dxf_name).read_text().splitlines()
    pts = np.array([(float(lines[lines.index("10", i) + 1]), float(lines[lines.index("20", i) + 1]))
                    for i, l in enumerate(lines) if l == "LINE"])
    tri = Delaunay(pts)
    keep = MplPath(pts).contains_points(pts[tri.simplices].mean(axis=1))
    tris2d = tri.simplices[keep]
    n = len(pts)
    hz = thickness / 2.0
    verts = np.vstack([np.column_stack([pts, np.full(n, -hz)]), np.column_stack([pts, np.full(n, hz)])])
    faces = []
    for a, b, c in tris2d:
        faces.append([a, c, b]); faces.append([a + n, b + n, c + n])
    for i in range(n):
        j = (i + 1) % n
        faces.append([i, j, j + n]); faces.append([i, j + n, i + n])
    tm = trimesh.Trimesh(vertices=verts, faces=np.array(faces), process=False)
    tm.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    tm.apply_translation(pos)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(tm.vertices), o3d.utility.Vector3iVector(tm.faces))
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m


def build_bogie_pivot(exploded: bool = False):
    e = 28.0 if exploded else 0.0
    geoms = []

    steel_col  = [0.64, 0.68, 0.74]
    gusset_col = [0.22, 0.52, 0.90]
    flange_col = [0.76, 0.78, 0.82]
    bear_col   = [0.92, 0.72, 0.10]
    bolt_col   = [0.88, 0.92, 0.96]
    m5_col     = [0.20, 0.82, 0.40]
    sleeve_col = [0.95, 0.45, 0.12]

    # 1. Bogie 13x13mm Steel Rods (at Y=0)
    geoms.append(make_beam([10, 0, -9], [105, 0, -95], 13, steel_col))     # Mid Bogie Leg
    geoms.append(make_beam([-12, 0, 3], [-145, 0, 33], 13, steel_col))     # Rear Bogie Leg

    # 2. Outboard & Inboard 3mm Bogie Boomerang Gussets (DXF)
    geoms.append(load_dxf_extruded("bogie_apex_gusset_plate.dxf", 3.0, [0,  8.5 + e * 0.8, 0], gusset_col))
    geoms.append(load_dxf_extruded("bogie_apex_gusset_plate.dxf", 3.0, [0, -8.5 - e * 0.6, 0], gusset_col))

    # 3. 4x M5x25mm Bolts + Nuts clamping the two 13x13mm Bogie rods to the gussets
    for bx, bz in [[28, -25], [44, -40], [-30, 6.8], [-52, 11.8]]:
        geoms.append(make_cyl(2.6, 26.0, [bx, e * 1.4, bz], m5_col, axis="y"))
        geoms.append(make_cyl(4.5, 5.0, [bx, -13.0 - e * 1.0, bz], m5_col, axis="y"))

    # 4. KFL08 Flange Bearing (twisted -27.4 deg, bolted to Inboard Bogie Gusset at Y=-14.5mm)
    #    - Diamond cast flange (48 x 5 x 27 mm) + 2x M5x12mm bolts
    #    - Rotating inner ball-bearing collar (r=8mm, 13mm tall)
    ky = -14.5 - e * 1.3
    geoms.append(make_box(48.0, 5.0, 27.0, [0, ky + 2.0, 0], flange_col, rot_y_deg=27.4))
    geoms.append(make_cyl(12.0, 7.0, [0, ky, 0], bear_col, axis="y"))         # Outer race
    geoms.append(make_cyl(6.8, 13.0, [0, ky - 3.0, 0], flange_col, axis="y")) # Inner collar
    for bx, bz in [[-15.98, 8.28], [15.98, -8.28]]:
        geoms.append(make_cyl(2.6, 14.0, [bx, ky + 4.0, bz], m5_col, axis="y"))

    # 5. M8 Inner-Race Spacer Washer (keeps Rear Rocker clear of KFL08 housing!)
    geoms.append(make_cyl(7.8, 2.0, [0, -25.0 - e * 1.9, 0], bolt_col, axis="y"))

    # 6. Rear Rocker 13x13mm Steel Rod (at Y=-33.5mm, +18.9 deg slope) + Anti-Crush Sleeve
    ry = -33.5 - e * 2.5
    geoms.append(make_beam([-15, ry, -5], [135, ry, 46], 13, steel_col))
    geoms.append(make_cyl(5.5, 14.0, [0, ry + e * 0.3, 0], sleeve_col, axis="y"))

    # 7. M8 x 50mm Pivot Bolt (from Outboard) + M8 Nyloc Nut (Inboard of Rocker)
    geoms.append(make_cyl(4.0, 56.0, [0, -14.0 + e * 1.8, 0], bolt_col, axis="y"))
    geoms.append(make_cyl(7.0, 5.0,  [0,  14.0 + e * 1.8, 0], bolt_col, axis="y"))  # Bolt head
    geoms.append(make_cyl(7.0, 6.5,  [0, -44.5 - e * 3.1, 0], bolt_col, axis="y")) # M8 Nyloc Nut

    return geoms


def main():
    parser = argparse.ArgumentParser(description="Backside Bogie-to-Rocker KFL08 Pivot 3D Viewer")
    parser.add_argument("--exploded", action="store_true", help="Show exploded pivot stack")
    parser.add_argument("--check", action="store_true", help="Verify geometry without opening window")
    args = parser.parse_args()

    geoms = build_bogie_pivot(exploded=args.exploded)
    if args.check:
        print(f"Bogie KFL08 Pivot ready: {len(geoms)} meshes (exploded={args.exploded}).")
        return
    title = "Bogie-to-Rocker KFL08 Pivot (Exploded)" if args.exploded else "Bogie-to-Rocker KFL08 Pivot (Assembled)"
    o3d.visualization.draw_geometries(geoms, window_name=title, width=1200, height=800)


if __name__ == "__main__":
    main()
