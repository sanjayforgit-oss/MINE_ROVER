"""Build complete articulated M.I.N.E.R.S. Rover (13x13mm steel + updated STLs + DXF gussets + bearings + bolts/nuts).
Outputs:
  1. e:/miners/rover_simulation/assets/rover_13mm_final/miners_rover_complete_with_bolts.glb
  2. e:/miners/rover_simulation/assets/rover_13mm_final/meshes/*.stl (per-link combined meshes in meters, Z-up)
  3. e:/miners/rover_simulation/assets/rover_13mm_final/miners_rover_13mm.urdf (15-DoF articulated physics model)
"""

import math
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial import Delaunay
from matplotlib.path import Path as MplPath

ROOT = Path(r"e:\miners\rover_simulation")
FINAL_STL_DIR = ROOT / "3d_print_final_4_parts"
DXF_DIR = ROOT / "3d_print_models" / "steel_frame_body"
WHEEL_STL = ROOT / "3d_print_models" / "rocker_bogie_and_wheels" / "11_high_traction_wheel_treaded.stl"

OUT_DIR = ROOT / "assets" / "rover_13mm_final"
MESH_DIR = OUT_DIR / "meshes"
MESH_DIR.mkdir(parents=True, exist_ok=True)


def box_mm(sx, sy, sz, pos_mm, rgba):
    m = trimesh.creation.box(extents=[sx, sy, sz])
    m.apply_translation(pos_mm)
    m.visual.face_colors = rgba
    return m


def beam_mm(p1, p2, w, rgba):
    p1 = np.array(p1, dtype=float)
    p2 = np.array(p2, dtype=float)
    d = p2 - p1
    length = float(np.linalg.norm(d))
    u = d / max(length, 1e-6)
    m = trimesh.creation.box(extents=[length, w, w])
    m.apply_translation([length / 2.0, 0.0, 0.0])
    x_axis = np.array([1.0, 0.0, 0.0])
    v = np.cross(x_axis, u)
    c = float(np.dot(x_axis, u))
    if np.linalg.norm(v) > 1e-6:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))
        T = np.eye(4); T[:3, :3] = R
        m.apply_transform(T)
    elif c < 0:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [0, 0, 1]))
    m.apply_translation(p1)
    m.visual.face_colors = rgba
    return m


def cyl_mm(r, h, pos_mm, rgba, axis="z"):
    m = trimesh.creation.cylinder(radius=r, height=h, sections=20)
    if axis == "x":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
    elif axis == "y":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation(pos_mm)
    m.visual.face_colors = rgba
    return m


def load_dxf_extruded_mm(dxf_name: str, thickness: float, pos_mm, rgba):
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
    tm.apply_translation(pos_mm)
    tm.visual.face_colors = rgba
    return tm


def load_stl_mm(path: Path, pos_mm, rgba, rot_z_deg=0.0, rot_x_deg=0.0):
    m = trimesh.load(str(path), force="mesh")
    if rot_x_deg:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_x_deg), [1, 0, 0]))
    if rot_z_deg:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z_deg), [0, 0, 1]))
    m.apply_translation(pos_mm)
    m.visual.face_colors = rgba
    return m


def build_and_export():
    C_STEEL  = [160, 170, 182, 255]
    C_GUSSET = [215, 145, 35, 255]
    C_SADF   = [40, 145, 235, 255]
    C_SADR   = [235, 150, 25, 255]
    C_KNUCK  = [32, 92, 220, 255]
    C_SERVO  = [28, 165, 65, 255]
    C_BEAR   = [235, 190, 28, 255]
    C_BOLT   = [225, 232, 240, 255]
    C_MOTOR  = [55, 65, 80, 255]
    C_WHEEL  = [45, 48, 56, 255]

    # Link origins in world mm (Z-up)
    origins = {
        "chassis":      np.array([0.0, 0.0, 40.0]),
        "diff_bar":     np.array([0.0, 0.0, 135.0]),
        "rocker_left":  np.array([71.0,  165.0, 40.0]),
        "rocker_right": np.array([71.0, -165.0, 40.0]),
        "bogie_left":   np.array([-110.0,  202.0, -22.0]),
        "bogie_right":  np.array([-110.0, -202.0, -22.0]),
        "knuckle_lf":   np.array([282.0,  165.0, 12.0]),
        "knuckle_rf":   np.array([282.0, -165.0, 12.0]),
        "knuckle_lr":   np.array([-259.0,  202.0, 12.0]),
        "knuckle_rr":   np.array([-259.0, -202.0, 12.0]),
        "wheel_lf":     np.array([282.0,  227.0, -113.0]),
        "wheel_lm":     np.array([-4.0,   264.0, -118.0]),
        "wheel_lr":     np.array([-259.0, 264.0, -113.0]),
        "wheel_rf":     np.array([282.0, -227.0, -113.0]),
        "wheel_rm":     np.array([-4.0,  -264.0, -118.0]),
        "wheel_rr":     np.array([-259.0,-264.0, -113.0]),
    }

    links = {k: [] for k in origins}

    # 1. CHASSIS (13x13 steel frame + top center KFL08 + side M8 pivot bolts + electronics box)
    for z in [-40.0, 40.0]:
        links["chassis"].append(box_mm(440, 13, 13, [0, -125, z], C_STEEL))
        links["chassis"].append(box_mm(440, 13, 13, [0,  125, z], C_STEEL))
        links["chassis"].append(box_mm(13, 250, 13, [-220, 0, z], C_STEEL))
        links["chassis"].append(box_mm(13, 250, 13, [ 220, 0, z], C_STEEL))
    for x in [-220, 220]:
        for y in [-125, 125]:
            links["chassis"].append(box_mm(13, 13, 80, [x, y, 0], C_STEEL))
    links["chassis"].append(box_mm(13, 250, 13, [0, 0, 40], C_STEEL))
    links["chassis"].append(box_mm(180, 130, 50, [-20, 0, 0], [35, 55, 95, 255]))  # Battery + Pi5 bay
    links["chassis"].append(cyl_mm(52, 32, [0, 0, 115], [30, 40, 55, 255]))       # 2D LiDAR
    links["chassis"].append(box_mm(27, 48, 12, [0, 0, 82], C_BEAR))                # Center KFL08
    links["chassis"].append(cyl_mm(4, 52, [0, 0, 92], C_BOLT, axis="z"))          # Diff M8 bolt

    # 2. DIFF BAR
    links["diff_bar"].append(box_mm(13, 320, 13, [0, 0, 0], C_GUSSET))
    for side in [-1, 1]:
        links["diff_bar"].append(beam_mm([0, side * 155, 0], [71, side * 165, 5], 8, [60, 125, 210, 255]))

    # 3. LEFT & RIGHT ROCKERS, BOGIES, KNUCKLES, WHEELS
    for side in [-1, 1]:
        s = "left" if side > 0 else "right"
        sc = "l" if side > 0 else "r"
        rk = f"rocker_{s}"
        bg = f"bogie_{s}"

        # Rocker 13x13 arms + KFL08 + M8 bolt + 2x DXF gussets + 5x M5 bolts + Front Servo Saddle + MG996R + 608ZZ + M4 bolts
        links[rk].append(beam_mm([0, 0, 0], [211, 0, -28], 13, C_STEEL))
        links[rk].append(beam_mm([0, 0, 0], [-181, 0, -62], 13, C_STEEL))
        links[rk].append(beam_mm([0, 0, 0], [0, 0, 100], 13, C_STEEL))
        for dy in [-8.5, 8.5]:
            links[rk].append(load_dxf_extruded_mm("rocker_apex_gusset_plate.dxf", 3.0, [0, dy, 0], C_GUSSET))
        links[rk].append(box_mm(48, 12, 27, [0, -side * 20, 0], C_BEAR))
        links[rk].append(cyl_mm(4, 52, [0, -side * 15, 0], C_BOLT, axis="y"))
        for bx, bz in [[32, -4.2], [54, -7.1], [-30, -10.3], [-52, -17.8], [0, 32], [0, 48], [-18, 0], [18, 0]]:
            links[rk].append(cyl_mm(2.6, 28, [bx, 0, bz], C_BOLT, axis="y"))

        # Front Servo Saddle + MG996R + 608ZZ + 4x M3 + 2x M4 (attached rigidly to rocker!)
        links[rk].append(load_stl_mm(FINAL_STL_DIR / "servo_saddle_front_7p5deg.stl", [211, 0, -28], C_SADF))
        links[rk].append(box_mm(40.7, 19.7, 42.9, [211 - 10.35, 0, -17.5], C_SERVO))
        links[rk].append(cyl_mm(11.0, 7.0, [211, 0, -46.5], C_BEAR))
        for dx in [-48, -68]:
            links[rk].append(cyl_mm(2.1, 32, [211 + dx, 0, -26], C_BOLT, axis="y"))

        # Bogie 13x13 arms + KFL08 + M8 bolt + 2x DXF gussets + 7x M5 bolts + Rear Servo Saddle + MG996R + 608ZZ + Mid Motor Plate
        links[bg].append(beam_mm([0, 0, 0], [106, 0, -96], 13, C_STEEL))
        links[bg].append(beam_mm([0, 0, 0], [-149, 0, 34], 13, C_STEEL))
        for dy in [-8.5, 8.5]:
            links[bg].append(load_dxf_extruded_mm("bogie_apex_gusset_plate.dxf", 3.0, [0, dy, 0], C_GUSSET))
        links[bg].append(box_mm(48, 12, 27, [0, -side * 18, 0], C_BEAR))
        links[bg].append(cyl_mm(4, 52, [0, -side * 14, 0], C_BOLT, axis="y"))
        for bx, bz in [[28, -25], [44, -40], [-30, 6.8], [-52, 11.8], [-15.98, 8.28], [15.98, -8.28]]:
            links[bg].append(cyl_mm(2.6, 28, [bx, 0, bz], C_BOLT, axis="y"))

        links[bg].append(load_stl_mm(FINAL_STL_DIR / "servo_saddle_rear_12p8deg.stl", [-149, 0, 34], C_SADR, rot_z_deg=180.0))
        links[bg].append(box_mm(40.7, 19.7, 42.9, [-149 + 10.35, 0, 44.5], C_SERVO))
        links[bg].append(cyl_mm(11.0, 7.0, [-149, 0, 15.5], C_BEAR))
        for dx in [48, 68]:
            links[bg].append(cyl_mm(2.1, 32, [-149 + dx, 0, 36], C_BOLT, axis="y"))

        # Mid Fixed Motor Plate + REES52 Motor + Washer + Hex Nut
        links[bg].append(load_stl_mm(FINAL_STL_DIR / "motor_nut_mount_plate.stl", [106, side * 12, -96], C_SADF, rot_z_deg=90.0 if side > 0 else -90.0))
        links[bg].append(cyl_mm(18.5, 27.0, [106, -side * 18, -96], C_MOTOR, axis="y"))
        links[bg].append(cyl_mm(16.0, 48.0, [106, -side * 55, -96], C_BOLT, axis="y"))
        links[bg].append(cyl_mm(11.0, 2.0,  [106, side * 15, -96], C_BEAR, axis="y"))

        # Front & Rear Steerable C-Knuckles + 25T Aluminum Horn + M8 Kingpin + REES52 Motor + Hex Nut
        for kf_name in [f"knuckle_{sc}f", f"knuckle_{sc}r"]:
            links[kf_name].append(load_stl_mm(FINAL_STL_DIR / "c_steering_knuckle_reinforced.stl", [0, 0, 0], C_KNUCK, rot_z_deg=180.0 if side < 0 else 0.0))
            links[kf_name].append(cyl_mm(10.0, 4.5, [0, 0, 36.2], C_BOLT))          # 25T Metal Horn
            links[kf_name].append(cyl_mm(4.0, 30.0, [0, 0, -25.0], C_BOLT))         # M8 Kingpin Bolt
            links[kf_name].append(cyl_mm(18.5, 27.0, [0, -side * 38.5, -125.0], C_MOTOR, axis="y"))
            links[kf_name].append(cyl_mm(16.0, 48.0, [0, -side * 76.0, -125.0], C_BOLT, axis="y"))
            links[kf_name].append(cyl_mm(11.0, 2.0,  [0, -side * 16.0, -125.0], C_BEAR, axis="y"))

        # 3x Wheels per side
        for w_name in [f"wheel_{sc}f", f"wheel_{sc}m", f"wheel_{sc}r"]:
            links[w_name].append(load_stl_mm(WHEEL_STL, [0, 0, 0], C_WHEEL, rot_x_deg=90.0))

    # Export per-link STLs (in meters) + assembled colored GLB (in meters)
    scene = trimesh.Scene()
    for name, parts in links.items():
        comb = trimesh.util.concatenate(parts)
        comb.apply_scale(0.001)  # mm -> meters
        comb.export(str(MESH_DIR / f"{name}.stl"))
        world_m = comb.copy()
        world_m.apply_translation(origins[name] * 0.001)
        scene.add_geometry(world_m, node_name=name)

    glb_path = OUT_DIR / "miners_rover_complete_with_bolts.glb"
    scene.export(str(glb_path))
    print(f"Exported complete GLB: {glb_path} ({glb_path.stat().st_size:,} bytes)")

    # Write articulated URDF (15 DoF, zero floating parts!)
    urdf_lines = [
        '<?xml version="1.0"?>',
        '<robot name="miners_rover_13mm_final">',
    ]
    masses = {
        "chassis": 5.20, "diff_bar": 0.35,
        "rocker_left": 0.55, "rocker_right": 0.55,
        "bogie_left": 0.45, "bogie_right": 0.45,
        "knuckle_lf": 0.32, "knuckle_rf": 0.32, "knuckle_lr": 0.32, "knuckle_rr": 0.32,
        "wheel_lf": 0.28, "wheel_lm": 0.28, "wheel_lr": 0.28,
        "wheel_rf": 0.28, "wheel_rm": 0.28, "wheel_rr": 0.28,
    }
    for name in origins:
        m = masses[name]
        urdf_lines.extend([
            f'  <link name="{name}">',
            f'    <inertial><mass value="{m:.3f}"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>',
            f'    <visual><geometry><mesh filename="meshes/{name}.stl"/></geometry></visual>',
            f'    <collision><geometry><mesh filename="meshes/{name}.stl"/></geometry></collision>',
            '  </link>',
        ])

    joints = [
        ("diff_center_pivot",  "chassis",      "diff_bar",     "revolute",   "0 0 1", "-0.6 0.6", "20", "3.0"),
        ("rocker_left_pivot",  "chassis",      "rocker_left",  "revolute",   "0 1 0", "-0.78 0.78", "50", "5.0"),
        ("rocker_right_pivot", "chassis",      "rocker_right", "revolute",   "0 1 0", "-0.78 0.78", "50", "5.0"),
        ("bogie_left_pivot",   "rocker_left",  "bogie_left",   "revolute",   "0 1 0", "-0.78 0.78", "50", "5.0"),
        ("bogie_right_pivot",  "rocker_right", "bogie_right",  "revolute",   "0 1 0", "-0.78 0.78", "50", "5.0"),
        ("steer_lf",           "rocker_left",  "knuckle_lf",   "revolute",   "0 0 1", "-0.78 0.78", "1.08", "6.16"),
        ("steer_rf",           "rocker_right", "knuckle_rf",   "revolute",   "0 0 1", "-0.78 0.78", "1.08", "6.16"),
        ("steer_lr",           "bogie_left",   "knuckle_lr",   "revolute",   "0 0 1", "-0.78 0.78", "1.08", "6.16"),
        ("steer_rr",           "bogie_right",  "knuckle_rr",   "revolute",   "0 0 1", "-0.78 0.78", "1.08", "6.16"),
        ("wheel_lf_drive",     "knuckle_lf",   "wheel_lf",     "continuous", "0 1 0", None, "2.75", "15.71"),
        ("wheel_rf_drive",     "knuckle_rf",   "wheel_rf",     "continuous", "0 1 0", None, "2.75", "15.71"),
        ("wheel_lr_drive",     "knuckle_lr",   "wheel_lr",     "continuous", "0 1 0", None, "2.75", "15.71"),
        ("wheel_rr_drive",     "knuckle_rr",   "wheel_rr",     "continuous", "0 1 0", None, "2.75", "15.71"),
        ("wheel_lm_drive",     "bogie_left",   "wheel_lm",     "continuous", "0 1 0", None, "2.75", "15.71"),
        ("wheel_rm_drive",     "bogie_right",  "wheel_rm",     "continuous", "0 1 0", None, "2.75", "15.71"),
    ]
    for jname, parent, child, jtype, axis, lim, eff, vel in joints:
        rel = (origins[child] - origins[parent]) * 0.001
        urdf_lines.append(f'  <joint name="{jname}" type="{jtype}">')
        urdf_lines.append(f'    <parent link="{parent}"/><child link="{child}"/>')
        urdf_lines.append(f'    <origin xyz="{rel[0]:.4f} {rel[1]:.4f} {rel[2]:.4f}" rpy="0 0 0"/>')
        urdf_lines.append(f'    <axis xyz="{axis}"/>')
        if lim:
            lo, hi = lim.split()
            urdf_lines.append(f'    <limit lower="{lo}" upper="{hi}" effort="{eff}" velocity="{vel}"/>')
        else:
            urdf_lines.append(f'    <limit effort="{eff}" velocity="{vel}"/>')
        urdf_lines.append('  </joint>')

    urdf_lines.append('</robot>')
    urdf_path = OUT_DIR / "miners_rover_13mm.urdf"
    urdf_path.write_text("\n".join(urdf_lines), encoding="utf-8")
    print(f"Exported articulated 15-DoF URDF: {urdf_path} (Total mass = {sum(masses.values()):.2f} kg)")


if __name__ == "__main__":
    build_and_export()
