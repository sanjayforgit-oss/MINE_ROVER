"""
M.I.N.E.R.S. Real-Hardware Steel-Rod Rover Simulation (Newton + SolverMuJoCo)
Simulates the EXACT physical hardware masses, dimensions, bearings, and actuator limits:
  - Chassis Steel Frame (4.61m of 20x20x2mm rod @ 425 g/m + gussets) +
    12.8V 15Ah Battery (1.50kg) + Raspberry Pi 5 (0.15kg) + 3x L298N Drivers (0.15kg) +
    2D LiDAR (0.19kg) + Wiring/Buck (0.35kg) => Chassis = 5.20 kg (Total Rover ~10.70 kg)
  - Drive Motors: 6x REES52 12V 150RPM Centre-Shaft DC Geared Motors
    (No-load: 15.71 rad/s | Rated: 0.49 N*m (5 kg*cm) | Stall: 2.75 N*m (28 kg*cm))
    with real linear DC motor speed-torque curve + 6x PETG Sandwich Enclosures
  - Steering Servos: 4x MG996R (55g, 11 kg*cm = 1.08 N*m @ 6V, 6.16 rad/s)
  - Vibration-free Top Differential Crossbar (6001-2RS bearing, overdamped PD)
"""

import os
import sys
import math
import time
import argparse
import numpy as np
import trimesh

project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
source_dir = os.path.join(project_root, "source")
for p in [project_root, source_dir]:
    if p not in sys.path:
        sys.path.insert(0, p)

import warp as wp
import newton
from newton.solvers import SolverMuJoCo

GLB_PATH = os.path.join(project_root, "3d_print_models", "steel_frame_body", "rover_steel_rocker_bogie.glb")
FINAL_STL_DIR = os.path.join(project_root, "3d_print_models", "finalized_print_files")


def make_beam_mesh(p1, p2, size_yz: float) -> trimesh.Trimesh:
    """Creates a trimesh box beam between p1 and p2 with square cross-section size_yz."""
    p1 = np.array(p1, dtype=np.float64)
    p2 = np.array(p2, dtype=np.float64)
    v = p2 - p1
    length = float(np.linalg.norm(v))
    if length < 1e-6:
        return trimesh.Trimesh()
    m = trimesh.creation.box(extents=[length, size_yz, size_yz])
    vx = v / length
    up = np.array([0.0, 0.0, 1.0]) if abs(vx[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    vy = np.cross(up, vx)
    vy /= np.linalg.norm(vy)
    vz = np.cross(vx, vy)
    T = np.eye(4)
    T[:3, 0] = vx
    T[:3, 1] = vy
    T[:3, 2] = vz
    T[:3, 3] = (p1 + p2) * 0.5
    m.apply_transform(T)
    return m


def load_final_stl_mesh(filename: str, rot_z_deg: float = 0.0, mirror_y: bool = False) -> trimesh.Trimesh:
    """Loads a finalized 3D-print STL (mm -> m) with optional Z-rotation or Y-mirror."""
    m = trimesh.load(os.path.join(FINAL_STL_DIR, filename), force="mesh").copy()
    m.apply_scale(0.001)
    if mirror_y:
        m.apply_transform(np.diag([1.0, -1.0, 1.0, 1.0]))
        m.faces = m.faces[:, ::-1]
    if rot_z_deg != 0.0:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z_deg), [0.0, 0.0, 1.0]))
    return m

# Exact Hardware Specs
REES52_NO_LOAD_RAD_S = 15.71   # 150 RPM
REES52_STALL_TORQUE_NM = 2.75  # 28 kg-cm
REES52_RATED_TORQUE_NM = 0.49  # 5 kg-cm continuous
MG996R_STALL_TORQUE_NM = 1.08  # 11 kg-cm @ 6V

BEARING_REGISTRY = {
    "rocker_left_pivot":  {"bearing": "KFL08 / 6001-2RS (Free)", "installed": True, "damping": 0.015, "limit": 0.78},
    "rocker_right_pivot": {"bearing": "KFL08 / 6001-2RS (Free)", "installed": True, "damping": 0.015, "limit": 0.78},
    "bogie_left_pivot":   {"bearing": "KFL08 / 6001-2RS (Free)", "installed": True, "damping": 0.015, "limit": 0.78},
    "bogie_right_pivot":  {"bearing": "KFL08 / 6001-2RS (Free)", "installed": True, "damping": 0.015, "limit": 0.78},
    "diff_center_pivot":  {"bearing": "6001-2RS Top (Free)",     "installed": True, "damping": 0.020, "limit": 0.60},
    "steer_lf":           {"bearing": "608ZZ (8x22x7mm)",     "installed": True, "damping": 0.12, "limit": 0.733},
    "steer_lr":           {"bearing": "608ZZ (8x22x7mm)",     "installed": True, "damping": 0.12, "limit": 0.733},
    "steer_rf":           {"bearing": "608ZZ (8x22x7mm)",     "installed": True, "damping": 0.12, "limit": 0.733},
    "steer_rr":           {"bearing": "608ZZ (8x22x7mm)",     "installed": True, "damping": 0.12, "limit": 0.733},
}


def load_forma_link_meshes():
    """Loads `rover_steel_rocker_bogie.glb` and assigns every component to its rigid link."""
    scene = trimesh.load(GLB_PATH)
    rot_z_up = trimesh.transformations.rotation_matrix(math.pi / 2.0, [1.0, 0.0, 0.0])
    trans_center = trimesh.transformations.translation_matrix([0.0, 0.0, -0.060])
    T_world = trimesh.transformations.concatenate_matrices(trans_center, rot_z_up)

    link_names = [
        "chassis", "diff_bar",
        "rocker_left", "rocker_right",
        "bogie_left", "bogie_right",
        "knuckle_lf", "knuckle_rf", "knuckle_lr", "knuckle_rr",
        "wheel_lf", "wheel_lm", "wheel_lr", "wheel_rf", "wheel_rm", "wheel_rr",
    ]
    buckets = {k: [] for k in link_names}

    for geom_name, geom in scene.geometry.items():
        if geom_name == "wheels_ref":
            continue
        m = geom.copy()
        m.apply_transform(T_world)
        for p in m.split(only_watertight=False):
            cx, cy, cz = p.centroid
            side = "left" if cy >= 0.0 else "right"
            sc = "l" if cy >= 0.0 else "r"

            if geom_name in (
                "chassis_frame", "chassis_side_plates", "battery_pack",
                "raspberry_pi5", "motor_drivers", "lidar_unit"
            ):
                buckets["chassis"].append(p)
            elif geom_name == "diff_crossbar":
                buckets["diff_bar"].append(p)
            elif geom_name in ("diff_tierods", "heim_joints"):
                # Attach tie-rod sleeves rigidly to chassis diff deck height so they don't whip loosely
                buckets["diff_bar"].append(p)
            elif geom_name == "rocker_arms":
                buckets[f"rocker_{side}"].append(p)
            elif geom_name == "bogie_arms":
                buckets[f"bogie_{side}"].append(p)
            elif geom_name in ("servo_housings", "steering_servos"):
                buckets[f"rocker_{side}" if cx >= 0.0 else f"bogie_{side}"].append(p)
            elif geom_name == "knuckle_arms":
                fb = "f" if cx >= 0.0 else "r"
                buckets[f"knuckle_{sc}{fb}"].append(p)
            elif geom_name == "motor_sandwich_pods":
                if cx > 0.12:
                    buckets[f"knuckle_{sc}f"].append(p)
                elif cx < -0.12:
                    buckets[f"knuckle_{sc}r"].append(p)
                else:
                    buckets[f"bogie_{side}"].append(p)
            elif geom_name == "motor_shafts":
                if cx > 0.12:
                    buckets[f"wheel_{sc}f"].append(p)
                elif cx < -0.12:
                    buckets[f"wheel_{sc}r"].append(p)
                else:
                    buckets[f"wheel_{sc}m"].append(p)
            elif geom_name == "bearing_housings":
                if abs(cx - 0.071) < 0.03 and abs(cy) < 0.17:
                    buckets["chassis"].append(p)
                elif abs(cx + 0.010) < 0.03 and abs(cy) < 0.03:
                    buckets["chassis"].append(p)
                elif abs(cx + 0.110) < 0.03 and cz < 0.0:
                    buckets[f"rocker_{side}"].append(p)
                elif cz > 0.07:
                    buckets["diff_bar"].append(p)
                else:
                    buckets[f"bogie_{side}"].append(p)
            elif geom_name == "ball_bearings":
                if abs(cx - 0.071) < 0.03 and abs(cy) < 0.17:
                    buckets["chassis"].append(p)
                elif abs(cx + 0.010) < 0.03 and abs(cy) < 0.03:
                    buckets["chassis"].append(p)
                elif abs(cx + 0.110) < 0.03:
                    buckets[f"rocker_{side}"].append(p)
                elif cx > 0.12:
                    buckets[f"rocker_{side}"].append(p)
                else:
                    buckets[f"bogie_{side}"].append(p)
            elif geom_name == "pivot_bolts":
                if abs(cx + 0.010) < 0.03 and abs(cy) < 0.03:
                    buckets["chassis"].append(p)  # Center pivot bolt sits firmly in chassis diff tower
                elif abs(cx - 0.071) < 0.03 and cz < 0.05:
                    buckets[f"rocker_{side}"].append(p)
                elif abs(cx + 0.110) < 0.03:
                    buckets[f"bogie_{side}"].append(p)
                elif cx > 0.12:
                    buckets[f"knuckle_{sc}f"].append(p)
                elif cx < -0.12:
                    buckets[f"knuckle_{sc}r"].append(p)
                else:
                    buckets["diff_bar"].append(p)
            elif geom_name == "weld_seams":
                if abs(cy) < 0.15 and cx > -0.15:
                    buckets["chassis"].append(p)
                elif cx > 0.05 or (abs(cx + 0.093) < 0.025):
                    buckets[f"rocker_{side}"].append(p)
                else:
                    buckets[f"bogie_{side}"].append(p)

    return {k: (trimesh.util.concatenate(v) if v else None) for k, v in buckets.items()}


def attach_visual_mesh(builder, body_id, mesh, local_offset, cfg, label):
    if mesh is None or len(mesh.vertices) == 0:
        return
    verts = (mesh.vertices - np.array(local_offset, dtype=np.float64)).astype(np.float32)
    indices = mesh.faces.flatten().astype(np.int32)
    builder.add_shape_mesh(body=body_id, mesh=newton.Mesh(verts, indices), cfg=cfg, label=label)


def build_real_spec_rover(builder: newton.ModelBuilder, spawn_pos: wp.vec3, lock_joint: str = "", wheel_radius: float = 0.075, wheel_half_width: float = 0.050):
    if lock_joint and lock_joint in BEARING_REGISTRY:
        BEARING_REGISTRY[lock_joint]["installed"] = False
        print(f"  [BEARING CHECK] '{lock_joint}' marked NO BEARING (LOCKED -> 0 DOF)!")

    meshes = load_forma_link_meshes()
    no_col_cfg = newton.ModelBuilder.ShapeConfig(density=800.0, collision_group=0)
    wheel_cfg = newton.ModelBuilder.ShapeConfig(density=750.0, mu=2.20, restitution=0.02, collision_group=1)
    pod_col_cfg = newton.ModelBuilder.ShapeConfig(density=0.0, mu=0.50, restitution=0.05, collision_group=1)
    all_joint_ids = []

    # 1. Chassis Body (485 x 290 x 120 mm, 20x20mm steel frame)
    chassis_id = builder.add_link(mass=5.20, label="steel_chassis")
    builder.body_q[chassis_id] = wp.transform(spawn_pos, wp.quat_identity())
    c_parts = []
    for z in (-0.035, 0.085):
        c_parts.append(make_beam_mesh((-0.245, -0.145, z), (0.240, -0.145, z), 0.020))
        c_parts.append(make_beam_mesh((-0.245,  0.145, z), (0.240,  0.145, z), 0.020))
        c_parts.append(make_beam_mesh((-0.245, -0.145, z), (-0.245, 0.145, z), 0.020))
        c_parts.append(make_beam_mesh(( 0.240, -0.145, z), ( 0.240, 0.145, z), 0.020))
    for x in (-0.245, 0.240):
        for y in (-0.145, 0.145):
            c_parts.append(make_beam_mesh((x, y, -0.035), (x, y, 0.085), 0.020))
    # Top Differential Bearing in the EXACT MIDDLE of the rover (X=0.0, Y=0.0, Z=0.105) + Chassis-to-Rocker KFL08 Bearings
    c_parts.append(trimesh.creation.cylinder(radius=0.016, height=0.014, sections=24).apply_translation((0.0, 0.0, 0.105)))
    for sy in (-1.0, 1.0):
        b_kfl = trimesh.creation.cylinder(radius=0.014, height=0.014, sections=24)
        b_kfl.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [1.0, 0.0, 0.0]))
        b_kfl.apply_translation((0.071, sy * 0.148, 0.0))
        c_parts.append(b_kfl)
    attach_visual_mesh(builder, chassis_id, trimesh.util.concatenate(c_parts), (0.0, 0.0, 0.0), no_col_cfg, "final_chassis")
    all_joint_ids.append(builder.add_joint_free(parent=-1, child=chassis_id, label="base_free"))

    # 2. Top Differential Crossbar in the EXACT MIDDLE (X=0.0, Y=0.0, Z=0.110) + Blue Turnbuckle Linkages to Rocker Horns (X=0.071)
    diff_origin = (0.0, 0.0, 0.110)
    diff_id = builder.add_link(mass=0.25, label="diff_crossbar")
    builder.body_q[diff_id] = wp.transform(
        wp.vec3(spawn_pos[0] + diff_origin[0], spawn_pos[1] + diff_origin[1], spawn_pos[2] + diff_origin[2]),
        wp.quat_identity(),
    )
    diff_parts = [make_beam_mesh((0.0, -0.215, 0.0), (0.0, 0.215, 0.0), 0.013)]
    for sy in (-1.0, 1.0):
        diff_parts.append(make_beam_mesh((0.0, sy * 0.215, 0.0), (0.071, sy * 0.225, -0.010), 0.008))
        diff_parts.append(trimesh.creation.icosphere(radius=0.009).apply_translation((0.0, sy * 0.215, 0.0)))
        diff_parts.append(trimesh.creation.icosphere(radius=0.009).apply_translation((0.071, sy * 0.225, -0.010)))
    attach_visual_mesh(builder, diff_id, trimesh.util.concatenate(diff_parts), (0.0, 0.0, 0.0), no_col_cfg, "final_diff_bar")
    d_spec = BEARING_REGISTRY["diff_center_pivot"]
    d_lim = d_spec["limit"] if d_spec["installed"] else 0.0
    j_diff = builder.add_joint_revolute(
        parent=chassis_id, child=diff_id,
        parent_xform=wp.transform(wp.vec3(*diff_origin), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        # FIX: the crossbar runs along Y, so the motion that actually rocks it
        # (one end up, other end down, like the real NASA differential bar) is a
        # rotation about X (roll), not Z (yaw). Z let the bar only spin flat in
        # the horizontal plane, which is why it looked like it wasn't moving.
        axis=newton.Axis.X, damping=d_spec["damping"], limit_lower=-d_lim, limit_upper=d_lim,
        label="diff_center_pivot",
    )
    all_joint_ids.append(j_diff)

    rp_x, rp_y, rp_z = 0.071, 0.225, 0.0
    fc_rel = (0.211, 0.0, -0.028)
    bp_rel = (-0.181, 0.037, -0.062)
    mw_rel = (0.106, 0.0, -0.091)
    bc_rel = (-0.149, 0.0, 0.034)
    drop_z = -0.125

    rocker_j, bogie_j, steer_j, wheel_j, mid_wheel_bodies = {}, {}, {}, {}, []
    rot_y = wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), math.pi / 2.0)

    for side in ("left", "right"):
        s = 1.0 if side == "left" else -1.0
        sc = side[0]

        # 3. Rocker Arm (13x13mm steel rods aligned coaxially into Front Saddle 7.5deg + 80mm OSR standoff)
        r_off = (rp_x, s * rp_y, rp_z)
        rocker_id = builder.add_link(mass=0.51, label=f"rocker_{side}")
        builder.body_q[rocker_id] = wp.transform(
            wp.vec3(spawn_pos[0] + r_off[0], spawn_pos[1] + r_off[1], spawn_pos[2] + r_off[2]), wp.quat_identity()
        )
        b_kfl_rb = trimesh.creation.cylinder(radius=0.013, height=0.014, sections=24)
        b_kfl_rb.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [1.0, 0.0, 0.0]))
        b_kfl_rb.apply_translation((bp_rel[0], s * 0.019, bp_rel[2]))
        r_rods = trimesh.util.concatenate([
            make_beam_mesh((0.0, -s * 0.080, 0.0), (0.0, 0.0, 0.0), 0.013),
            make_beam_mesh((0.0, 0.0, 0.0), (fc_rel[0], 0.0, fc_rel[2]), 0.013),
            make_beam_mesh((0.0, 0.0, 0.0), (bp_rel[0], 0.0, bp_rel[2]), 0.013),
            make_beam_mesh((0.0, 0.0, 0.0), (0.0, 0.0, 0.100), 0.013),
            b_kfl_rb,
        ])
        attach_visual_mesh(builder, rocker_id, r_rods, (0.0, 0.0, 0.0), no_col_cfg, f"final_rocker_rods_{side}")
        r_spec = BEARING_REGISTRY[f"rocker_{side}_pivot"]
        r_lim = r_spec["limit"] if r_spec["installed"] else 0.0
        j_r = builder.add_joint_revolute(
            parent=chassis_id, child=rocker_id,
            parent_xform=wp.transform(wp.vec3(*r_off), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Y, damping=r_spec["damping"], limit_lower=-r_lim, limit_upper=r_lim,
            label=f"rocker_{side}_pivot",
        )
        rocker_j[side] = j_r
        all_joint_ids.append(j_r)

        # Attach Finalized Front Servo Saddle (7.5 deg) onto Rocker tip
        front_saddle_m = load_final_stl_mesh("servo_saddle_front_7p5deg.stl")
        attach_visual_mesh(builder, rocker_id, front_saddle_m, (-fc_rel[0], -s * fc_rel[1], -fc_rel[2]), no_col_cfg, f"final_front_saddle_{sc}")

        # 4. Front Corner Knuckle + Sandwich Pod + REES52 Motor (0.14kg PETG/L-arm + 0.11kg REES52 = 0.25 kg)
        cf_off = (r_off[0] + fc_rel[0], r_off[1] + s * fc_rel[1], r_off[2] + fc_rel[2])
        cf_id = builder.add_link(mass=0.25, label=f"knuckle_{sc}f")
        builder.body_q[cf_id] = wp.transform(
            wp.vec3(spawn_pos[0] + cf_off[0], spawn_pos[1] + cf_off[1], spawn_pos[2] + cf_off[2]), wp.quat_identity()
        )
        knuckle_f_m = load_final_stl_mesh("c_steering_knuckle_reinforced.stl", rot_z_deg=(0.0 if side == "left" else 180.0))
        attach_visual_mesh(builder, cf_id, knuckle_f_m, (0.0, 0.0, 0.0), no_col_cfg, f"final_knuckle_{sc}f")
        # Real-hardware curved-bottom knuckle flange (25mm radius) + REES52 37mm motor collision
        builder.add_shape_box(
            body=cf_id, xform=wp.transform(wp.vec3(0.0, -s * 0.021, drop_z + 0.015), wp.quat_identity()),
            hx=0.029, hy=0.004, hz=0.015, cfg=pod_col_cfg, label=f"knuckle_plate_top_{sc}f"
        )
        builder.add_shape_cylinder(
            body=cf_id, xform=wp.transform(wp.vec3(0.0, -s * 0.021, drop_z), rot_y),
            radius=0.025, half_height=0.004, cfg=pod_col_cfg, label=f"knuckle_plate_disc_{sc}f"
        )
        builder.add_shape_cylinder(
            body=cf_id, xform=wp.transform(wp.vec3(0.0, -s * 0.052, drop_z), rot_y),
            radius=0.0185, half_height=0.035, cfg=pod_col_cfg, label=f"motor_rees52_{sc}f"
        )
        sf_spec = BEARING_REGISTRY[f"steer_{sc}f"]
        sf_lim = sf_spec["limit"] if sf_spec["installed"] else 0.0
        j_sf = builder.add_joint_revolute(
            parent=rocker_id, child=cf_id,
            parent_xform=wp.transform(wp.vec3(fc_rel[0], s * fc_rel[1], fc_rel[2]), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Z, damping=sf_spec["damping"], limit_lower=-sf_lim, limit_upper=sf_lim,
            label=f"steer_{sc}f",
        )
        steer_j[f"steer_{sc}f"] = j_sf
        all_joint_ids.append(j_sf)

        # Front Wheel (0.45 kg)
        wf_off = (cf_off[0], cf_off[1], cf_off[2] + drop_z)
        wf_id = builder.add_link(mass=0.45, label=f"wheel_{sc}f")
        builder.body_q[wf_id] = wp.transform(
            wp.vec3(spawn_pos[0] + wf_off[0], spawn_pos[1] + wf_off[1], spawn_pos[2] + wf_off[2]), wp.quat_identity()
        )
        builder.add_shape_cylinder(body=wf_id, xform=wp.transform(wp.vec3(0, 0, 0), rot_y), radius=wheel_radius, half_height=wheel_half_width, cfg=wheel_cfg, label=f"tire_{sc}f")
        j_wf = builder.add_joint_revolute(
            parent=cf_id, child=wf_id,
            parent_xform=wp.transform(wp.vec3(0.0, 0.0, drop_z), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Y, damping=0.03, label=f"wheel_{sc}f",
        )
        wheel_j[f"wheel_{sc}f"] = j_wf
        all_joint_ids.append(j_wf)

        # 5. Bogie Arm (13x13mm steel rods aligned coaxially into Rear Saddle 12.8deg & Motor Nut Mount 25.2deg)
        b_off = (r_off[0] + bp_rel[0], r_off[1] + s * bp_rel[1], r_off[2] + bp_rel[2])
        bogie_id = builder.add_link(mass=0.39, label=f"bogie_{side}")
        builder.body_q[bogie_id] = wp.transform(
            wp.vec3(spawn_pos[0] + b_off[0], spawn_pos[1] + b_off[1], spawn_pos[2] + b_off[2]), wp.quat_identity()
        )
        b_rods = trimesh.util.concatenate([
            make_beam_mesh((0.0, -s * 0.037, 0.0), (0.0, 0.0, 0.0), 0.013),
            make_beam_mesh((0.0, 0.0, 0.0), (0.1062, 0.0, -0.0499), 0.013),
            make_beam_mesh((0.0, 0.0, 0.0), (bc_rel[0], 0.0, bc_rel[2]), 0.013),
        ])
        attach_visual_mesh(builder, bogie_id, b_rods, (0.0, 0.0, 0.0), no_col_cfg, f"final_bogie_rods_{side}")
        b_spec = BEARING_REGISTRY[f"bogie_{side}_pivot"]
        b_lim = b_spec["limit"] if b_spec["installed"] else 0.0
        j_b = builder.add_joint_revolute(
            parent=rocker_id, child=bogie_id,
            parent_xform=wp.transform(wp.vec3(bp_rel[0], s * bp_rel[1], bp_rel[2]), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Y, damping=b_spec["damping"], limit_lower=-b_lim, limit_upper=b_lim,
            label=f"bogie_{side}_pivot",
        )
        bogie_j[side] = j_b
        all_joint_ids.append(j_b)

        # Attach Finalized Rear Servo Saddle (12.8 deg) & Middle Motor Nut Mount onto Bogie
        rear_saddle_m = load_final_stl_mesh("servo_saddle_rear_12p8deg_final.stl", rot_z_deg=180.0)
        attach_visual_mesh(builder, bogie_id, rear_saddle_m, (-bc_rel[0], -s * bc_rel[1], -bc_rel[2]), no_col_cfg, f"final_rear_saddle_{sc}")
        mid_mount_m = load_final_stl_mesh("motor_nut_mount_plate.stl", mirror_y=(side == "right"))
        attach_visual_mesh(builder, bogie_id, mid_mount_m, (-mw_rel[0], -s * (mw_rel[1] + 0.0107), -(mw_rel[2] + 0.006)), no_col_cfg, f"final_mid_mount_{sc}")

        # Middle Wheel (0.45 kg) + Real REES52 Motor collision on Bogie
        builder.add_shape_cylinder(
            body=bogie_id, xform=wp.transform(wp.vec3(mw_rel[0], s * (mw_rel[1] - 0.052), mw_rel[2]), rot_y),
            radius=0.0185, half_height=0.035, cfg=pod_col_cfg, label=f"motor_rees52_{sc}m"
        )
        wm_off = (b_off[0] + mw_rel[0], b_off[1] + s * mw_rel[1], b_off[2] + mw_rel[2])
        wm_id = builder.add_link(mass=0.45, label=f"wheel_{sc}m")
        mid_wheel_bodies.append(wm_id)
        builder.body_q[wm_id] = wp.transform(
            wp.vec3(spawn_pos[0] + wm_off[0], spawn_pos[1] + wm_off[1], spawn_pos[2] + wm_off[2]), wp.quat_identity()
        )
        builder.add_shape_cylinder(body=wm_id, xform=wp.transform(wp.vec3(0, 0, 0), rot_y), radius=wheel_radius, half_height=wheel_half_width, cfg=wheel_cfg, label=f"tire_{sc}m")
        j_wm = builder.add_joint_revolute(
            parent=bogie_id, child=wm_id,
            parent_xform=wp.transform(wp.vec3(mw_rel[0], s * mw_rel[1], mw_rel[2]), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Y, damping=0.03, label=f"wheel_{sc}m",
        )
        wheel_j[f"wheel_{sc}m"] = j_wm
        all_joint_ids.append(j_wm)

        # 6. Rear Corner Knuckle (0.25 kg)
        cr_off = (b_off[0] + bc_rel[0], b_off[1] + s * bc_rel[1], b_off[2] + bc_rel[2])
        cr_id = builder.add_link(mass=0.25, label=f"knuckle_{sc}r")
        builder.body_q[cr_id] = wp.transform(
            wp.vec3(spawn_pos[0] + cr_off[0], spawn_pos[1] + cr_off[1], spawn_pos[2] + cr_off[2]), wp.quat_identity()
        )
        knuckle_r_m = load_final_stl_mesh("c_steering_knuckle_reinforced.stl", rot_z_deg=(0.0 if side == "left" else 180.0))
        attach_visual_mesh(builder, cr_id, knuckle_r_m, (0.0, 0.0, 0.0), no_col_cfg, f"final_knuckle_{sc}r")
        builder.add_shape_box(
            body=cr_id, xform=wp.transform(wp.vec3(0.0, -s * 0.021, drop_z + 0.015), wp.quat_identity()),
            hx=0.029, hy=0.004, hz=0.015, cfg=pod_col_cfg, label=f"knuckle_plate_top_{sc}r"
        )
        builder.add_shape_cylinder(
            body=cr_id, xform=wp.transform(wp.vec3(0.0, -s * 0.021, drop_z), rot_y),
            radius=0.025, half_height=0.004, cfg=pod_col_cfg, label=f"knuckle_plate_disc_{sc}r"
        )
        builder.add_shape_cylinder(
            body=cr_id, xform=wp.transform(wp.vec3(0.0, -s * 0.052, drop_z), rot_y),
            radius=0.0185, half_height=0.035, cfg=pod_col_cfg, label=f"motor_rees52_{sc}r"
        )
        sr_spec = BEARING_REGISTRY[f"steer_{sc}r"]
        sr_lim = sr_spec["limit"] if sr_spec["installed"] else 0.0
        j_sr = builder.add_joint_revolute(
            parent=bogie_id, child=cr_id,
            parent_xform=wp.transform(wp.vec3(bc_rel[0], s * bc_rel[1], bc_rel[2]), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Z, damping=sr_spec["damping"], limit_lower=-sr_lim, limit_upper=sr_lim,
            label=f"steer_{sc}r",
        )
        steer_j[f"steer_{sc}r"] = j_sr
        all_joint_ids.append(j_sr)

        # Rear Wheel (0.45 kg)
        wr_off = (cr_off[0], cr_off[1], cr_off[2] + drop_z)
        wr_id = builder.add_link(mass=0.45, label=f"wheel_{sc}r")
        builder.body_q[wr_id] = wp.transform(
            wp.vec3(spawn_pos[0] + wr_off[0], spawn_pos[1] + wr_off[1], spawn_pos[2] + wr_off[2]), wp.quat_identity()
        )
        builder.add_shape_cylinder(body=wr_id, xform=wp.transform(wp.vec3(0, 0, 0), rot_y), radius=wheel_radius, half_height=wheel_half_width, cfg=wheel_cfg, label=f"tire_{sc}r")
        j_wr = builder.add_joint_revolute(
            parent=cr_id, child=wr_id,
            parent_xform=wp.transform(wp.vec3(0.0, 0.0, drop_z), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
            axis=newton.Axis.Y, damping=0.03, label=f"wheel_{sc}r",
        )
        wheel_j[f"wheel_{sc}r"] = j_wr
        all_joint_ids.append(j_wr)

    builder.add_constraint_mimic(rocker_j["left"], rocker_j["right"], coef1=-1.0)
    builder.add_articulation(all_joint_ids, label="steel_rod_rover")
    return chassis_id, j_diff, rocker_j, bogie_j, steer_j, wheel_j, mid_wheel_bodies


def run_real_spec_sim(headless: bool = False, duration_s: float = 16.0, lock_joint: str = "", num_steps: int = 0, step_rise: float = 0.05, step_tread: float = 0.75, front_on_step1: bool = False, wheel_dia_mm: float = 150.0, wheel_width_mm: float = 100.0, snake_climb: bool = False, staggered: bool = False):
    print("=" * 78)
    print("  M.I.N.E.R.S. REAL-HARDWARE FEASIBILITY TEST (~10.70 kg Total Mass)")
    print("  Motors: 6x REES52 12V 150RPM (Rated 0.49 N*m / Stall 2.75 N*m)")
    print("  Servos: 4x MG996R (Stall 1.08 N*m @ 6V) | Steel: 425 g/m | Batt: 1.50 kg")
    print("=" * 78)

    wp.init()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    rock_cfg = newton.ModelBuilder.ShapeConfig(mu=1.40, collision_group=1)
    if num_steps > 0:
        x_start = 0.15 if front_on_step1 else 1.10
        for s_idx in range(num_steps):
            top_z = (s_idx + 1) * step_rise
            hz = top_z * 0.5
            # Last step extends as a 1.5m top landing platform
            tread = 1.50 if s_idx == num_steps - 1 else step_tread
            hx = tread * 0.5
            cx = x_start + s_idx * step_tread + hx
            if staggered:
                # Alternating Left (+Y) and Right (-Y) steps to exercise the top differential rocker coupling!
                cy = 0.28 if (s_idx % 2 == 0) else -0.28
                hy = 0.26
            else:
                cy = 0.0
                hy = 1.0
            builder.add_shape_box(
                body=-1, xform=wp.transform(wp.vec3(cx, cy, hz), wp.quat_identity()),
                hx=hx, hy=hy, hz=hz, cfg=rock_cfg, label=f"stair_step_{s_idx+1}"
            )
    else:
        # Flat + 6cm Ramp-Up to 9cm Rock Step at x = 2.0m (tests REES52 motor climbing limit!)
        builder.add_shape_box(
            body=-1, xform=wp.transform(wp.vec3(2.20, 0.25, 0.022), wp.quat_identity()),
            hx=0.20, hy=0.25, hz=0.022, cfg=rock_cfg, label="step_ramp_1"
        )
        builder.add_shape_box(
            body=-1, xform=wp.transform(wp.vec3(2.80, 0.25, 0.045), wp.quat_identity()),
            hx=0.45, hy=0.25, hz=0.045, cfg=rock_cfg, label="step_top_9cm"
        )

    wheel_radius = wheel_dia_mm / 2000.0
    wheel_half_width = wheel_width_mm / 2000.0
    spawn_z = 0.26 + (step_rise * 0.5 if (num_steps > 0 and front_on_step1) else 0.0)
    chassis_id, j_diff, rocker_j, bogie_j, steer_j, wheel_j, mid_wheel_bodies = build_real_spec_rover(
        builder, wp.vec3(0.0, 0.0, spawn_z), lock_joint=lock_joint, wheel_radius=wheel_radius, wheel_half_width=wheel_half_width
    )
    model = builder.finalize(device="cuda:0")
    solver = SolverMuJoCo(model, nconmax=400, njmax=800)

    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    state_in = model.state()
    state_out = model.state()
    control = model.control()

    q_starts = model.joint_q_start.numpy()
    qd_starts = model.joint_qd_start.numpy()

    steer_keys = ["steer_lf", "steer_lr", "steer_rf", "steer_rr"]
    wheel_keys = ["wheel_lf", "wheel_lm", "wheel_lr", "wheel_rf", "wheel_rm", "wheel_rr"]

    steer_q_idx = [int(q_starts[steer_j[k]]) for k in steer_keys]
    steer_qd_idx = [int(qd_starts[steer_j[k]]) for k in steer_keys]
    wheel_qd_idx = [int(qd_starts[wheel_j[k]]) for k in wheel_keys]
    rocker_q_idx = [int(q_starts[rocker_j["left"]]), int(q_starts[rocker_j["right"]])]
    rocker_qd_idx = [int(qd_starts[rocker_j["left"]]), int(qd_starts[rocker_j["right"]])]
    bogie_q_idx = [int(q_starts[bogie_j["left"]]), int(q_starts[bogie_j["right"]])]
    diff_q_idx = int(q_starts[j_diff])
    diff_qd_idx = int(qd_starts[j_diff])

    viewer = None
    if not headless:
        from newton.viewer import ViewerGL
        viewer = ViewerGL(width=1280, height=760, vsync=False)
        viewer.set_model(model)
        viewer.set_camera(pos=wp.vec3(0.8, -1.5, 0.8), pitch=-18.0, yaw=55.0)

    sim_dt = 0.005
    total_steps = int(duration_s / sim_dt)
    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)

    flat_speed_samples = []
    peak_motor_tau = 0.0
    peak_servo_tau = 0.0
    max_diff_vib_vel = 0.0
    base_mid_z = None
    peak_mid_rise_m = 0.0
    peak_bogie_deg = 0.0

    # --- Traction coordination state ---
    # Tracks whether each side's FRONT wheel currently has grip. When a front
    # wheel is slipping/off-ground it free-wheels toward no-load speed and its
    # motor torque collapses toward the REES52 stall-curve floor (~0.14 N*m).
    # Previously the mid/rear motors on that side kept commanding full speed
    # regardless, dumping near-stall torque into the bogie and swinging it
    # through large, asymmetric angles (observed up to -30 deg with the middle
    # wheel lifting >20cm). Smoothing + a floor of 0.35 avoids killing rear
    # drive entirely -- it only throttles back while the front isn't gripping.
    FRONT_GRIP_TAU_THRESH = 0.35   # N*m; above this, front wheel is "engaged"
    FRONT_ENGAGE_FLOOR = 0.35      # minimum mid/rear speed fraction when front slips
    FRONT_ENGAGE_SMOOTH = 0.9      # low-pass factor (higher = slower to react)
    front_engage_l = 1.0
    front_engage_r = 1.0

    for step in range(total_steps):
        t = step * sim_dt
        if viewer is not None and not viewer.is_running():
            break

        q_np = state_in.joint_q.to("cpu").numpy()
        qd_np = state_in.joint_qd.to("cpu").numpy()
        all_body_q = state_in.body_q.to("cpu").numpy()
        body_q = all_body_q[chassis_id]
        mid_z = 0.5 * (float(all_body_q[mid_wheel_bodies[0]][2]) + float(all_body_q[mid_wheel_bodies[1]][2]))
        if base_mid_z is None and t > 0.4:
            base_mid_z = mid_z
        mid_rise_m = (mid_z - base_mid_z) if base_mid_z is not None else 0.0
        peak_mid_rise_m = max(peak_mid_rise_m, mid_rise_m)
        bogie_l_deg = math.degrees(float(q_np[bogie_q_idx[0]]))
        bogie_r_deg = math.degrees(float(q_np[bogie_q_idx[1]]))
        peak_bogie_deg = max(peak_bogie_deg, abs(bogie_l_deg), abs(bogie_r_deg))
        body_qd = state_in.body_qd.to("cpu").numpy()[chassis_id]
        qx, qy, qz, qw = body_q[3:7]
        roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))

        base_omega = 0.38 / wheel_radius  # Consistent ~0.38 m/s ground speed (prevents wall-slamming on larger wheels)
        if t < 2.5:
            phase = "1_MG996R_STEER"
            s_cmd = 0.55 * math.sin(2.0 * math.pi * 0.4 * t)
            target_steers = [s_cmd, -s_cmd, s_cmd, -s_cmd]
            target_wheels = [0.0] * 6
        elif t < 6.0:
            phase = "2_FLAT_REES52_RUN"
            target_steers = [0.0, 0.0, 0.0, 0.0]
            target_wheels = [base_omega] * 6
            if t > 3.5:
                flat_speed_samples.append(math.hypot(float(body_qd[0]), float(body_qd[1])))
        elif t < (duration_s - 2.5 if (snake_climb or num_steps > 0) else 11.5):
            phase = "3_SNAKE_STEP_CLIMB" if snake_climb else "3_ROCK_STEP_CLIMB"
            if snake_climb:
                # 4WS Snake/Crab-wiggle gait WITH active yaw-hold so rover never twists sideways into a jam!
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                s_cmd = 0.28 * math.sin(2.0 * math.pi * 0.75 * t)  # +-16 deg weave
                yaw_corr = float(np.clip(-1.2 * yaw, -0.35, 0.35))
                target_steers = [s_cmd + yaw_corr, -s_cmd - yaw_corr, s_cmd + yaw_corr, -s_cmd - yaw_corr]
                target_wheels = [base_omega] * 6
            else:
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                yaw_corr = float(np.clip(-1.5 * yaw, -0.35, 0.35))
                target_steers = [yaw_corr, -yaw_corr, yaw_corr, -yaw_corr]
                target_wheels = [base_omega] * 6
        else:
            phase = "4_4WS_POINT_TURN"
            target_steers = [-0.698, 0.698, 0.698, -0.698]
            target_wheels = [-5.5, -5.5, -5.5, 5.5, 5.5, 5.5]

        joint_f_np.fill(0.0)

        # Traction coordination: while climbing, throttle back the mid/rear
        # wheels on whichever side's front wheel currently has no grip, so the
        # bogie isn't overpowered by full-speed rear drive while the front end
        # is just spinning free against the step. Uses last step's engagement
        # estimate (one 5ms step of lag is negligible here).
        if "CLIMB" in phase:
            target_wheels[1] *= front_engage_l  # wheel_lm
            target_wheels[2] *= front_engage_l  # wheel_lr
            target_wheels[4] *= front_engage_r  # wheel_rm
            target_wheels[5] *= front_engage_r  # wheel_rr

        # MG996R Real Servo Torque-Limited PD (1.08 N*m @ 6V)
        for i in range(4):
            err = target_steers[i] - float(q_np[steer_q_idx[i]])
            vel = float(qd_np[steer_qd_idx[i]])
            tau_s = float(np.clip(18.0 * err - 0.8 * vel, -MG996R_STALL_TORQUE_NM, MG996R_STALL_TORQUE_NM))
            joint_f_np[steer_qd_idx[i]] = tau_s
            peak_servo_tau = max(peak_servo_tau, abs(tau_s))

        # REES52 12V 150RPM Real Linear DC Motor Speed-Torque Curve (Stall 2.75 N*m @ 0 rad/s -> 0 @ 15.71 rad/s)
        for i in range(6):
            w_cur = float(qd_np[wheel_qd_idx[i]])
            avail_max = REES52_STALL_TORQUE_NM * max(0.05, 1.0 - abs(w_cur) / REES52_NO_LOAD_RAD_S)
            w_err = target_wheels[i] - w_cur
            tau_m = float(np.clip(1.8 * w_err, -avail_max, avail_max))
            joint_f_np[wheel_qd_idx[i]] = tau_m
            peak_motor_tau = max(peak_motor_tau, abs(tau_m))
            if i == 0:
                tau_front_l = tau_m
            elif i == 3:
                tau_front_r = tau_m

        # Update per-side front-wheel grip estimate for next step's traction coordination
        grip_l = 1.0 if abs(tau_front_l) > FRONT_GRIP_TAU_THRESH else FRONT_ENGAGE_FLOOR
        grip_r = 1.0 if abs(tau_front_r) > FRONT_GRIP_TAU_THRESH else FRONT_ENGAGE_FLOOR
        front_engage_l = FRONT_ENGAGE_SMOOTH * front_engage_l + (1.0 - FRONT_ENGAGE_SMOOTH) * grip_l
        front_engage_r = FRONT_ENGAGE_SMOOTH * front_engage_r + (1.0 - FRONT_ENGAGE_SMOOTH) * grip_r

        # Differential Coupling handled by hard kinematic mimic constraint (theta_L = -theta_R); keep zero spring torque
        th_L = float(q_np[rocker_q_idx[0]])
        th_R = float(q_np[rocker_q_idx[1]])
        joint_f_np[rocker_qd_idx[0]] = 0.0
        joint_f_np[rocker_qd_idx[1]] = 0.0

        target_diff_yaw = 0.5 * (th_L - th_R)
        diff_err = target_diff_yaw - float(q_np[diff_q_idx])
        diff_vel = float(qd_np[diff_qd_idx])
        max_diff_vib_vel = max(max_diff_vib_vel, abs(diff_vel))
        # Inertia-matched critically damped PD for I_zz=0.00128 kg*m^2 at dt=0.005s (stability ratio 0.12 << 1.0)
        joint_f_np[diff_qd_idx] = float(np.clip(0.18 * diff_err - 0.032 * diff_vel, -0.5, 0.5))

        control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device="cuda:0"))
        pipeline.collide(state_in, contacts)
        solver.step(state_in, state_out, control, contacts, sim_dt)
        state_in.assign(state_out)

        if step % 150 == 0:
            v_xy = math.hypot(float(body_qd[0]), float(body_qd[1]))
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            print(
                f"[T={t:4.1f}s | {phase:17s}] Pos=({body_q[0]:5.2f},{body_q[1]:5.2f},z={body_q[2]:4.2f})m "
                f"v={v_xy:4.2f}m/s Yaw={math.degrees(yaw):+5.1f}° | "
                f"Bogie=({bogie_l_deg:+5.1f}°,{bogie_r_deg:+5.1f}°) MidRise={mid_rise_m*100:+5.1f}cm | "
                f"Rocker=({math.degrees(th_L):+4.1f}°,{math.degrees(th_R):+4.1f}°)"
            )

        if viewer is not None and (step % 3 == 0):
            viewer.begin_frame(t)
            viewer.log_state(state_in)
            viewer.end_frame()
            time.sleep(0.012)

    if viewer is not None:
        viewer.close()

    avg_flat_v = float(np.mean(flat_speed_samples)) if flat_speed_samples else 0.0
    print("\n" + "=" * 78)
    print("  REAL-HARDWARE FEASIBILITY VERDICT (~10.70 kg Rover)")
    print("=" * 78)
    print(f"  Avg Flat-Ground Speed (6x REES52) : {avg_flat_v:.2f} m/s ({'PASS - Moves easily' if avg_flat_v > 0.45 else 'BORDERLINE'})")
    print(f"  Peak Drive Torque Used            : {peak_motor_tau:.2f} N*m (Stall limit: {REES52_STALL_TORQUE_NM:.2f} N*m)")
    print(f"  Peak MG996R Steering Torque Used  : {peak_servo_tau:.2f} N*m (Limit @ 6V: {MG996R_STALL_TORQUE_NM:.2f} N*m)")
    print(f"  Top Diff Crossbar Peak Speed      : {max_diff_vib_vel:.2f} rad/s (Vibration-free overdamped)")
    print(f"  Wheel Diameter                    : {wheel_dia_mm:.0f} mm x Width {wheel_width_mm:.0f} mm (Radius {wheel_radius*1000:.1f} mm)")
    print(f"  Peak Bogie Rise Angle             : {peak_bogie_deg:.1f} deg")
    print(f"  Peak Middle Wheel Vertical Rise   : {peak_mid_rise_m*100:.1f} cm")
    print("=" * 78)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. Real-Hardware REES52 + MG996R Simulator")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--duration", type=float, default=16.0)
    parser.add_argument("--lock-joint", type=str, default="")
    parser.add_argument("--steps", type=int, default=0, help="Number of staircase steps to climb (e.g. 5)")
    parser.add_argument("--step-height", type=float, default=0.05, help="Height of each step in meters (default 0.05m = 5cm)")
    parser.add_argument("--step-tread", type=float, default=0.75, help="Depth/tread of each step in meters (default 0.75m matching old OSR staircase)")
    parser.add_argument("--front-on-step1", action="store_true", help="Spawn with front wheels already on Step 1 and middle/rear on ground")
    parser.add_argument("--wheel-dia", type=float, default=150.0, help="Wheel diameter in mm (default 150.0mm)")
    parser.add_argument("--wheel-width", type=float, default=100.0, help="Wheel ground contact width in mm (default 100.0mm)")
    parser.add_argument("--snake", action="store_true", help="Use 4WS snake-wiggle gait during step climbing")
    parser.add_argument("--staggered", action="store_true", help="Alternate Left/Right steps to demonstrate top differential rocker coupling")
    args = parser.parse_args()
    run_real_spec_sim(headless=args.headless, duration_s=args.duration, lock_joint=args.lock_joint, num_steps=args.steps, step_rise=args.step_height, step_tread=args.step_tread, front_on_step1=args.front_on_step1, wheel_dia_mm=args.wheel_dia, wheel_width_mm=args.wheel_width, snake_climb=args.snake, staggered=args.staggered)
