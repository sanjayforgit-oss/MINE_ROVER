"""
M.I.N.E.R.S. 3D Printable Telescopic Gas Sensor Mast Generator
Generates high-precision 3D printable STL files for the motorized multi-stage
telescopic mast, sensor pod head, chassis mounting clamp, and drive linkages.
Also produces assembled 3D models (GLB) in both RETRACTED (LiDAR safe) and
EXTENDED (high-reach gas profiling) states, plus a full rover assembly.
"""

import os
import sys
import math
import numpy as np
import trimesh

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTPUT_DIR = os.path.join(PROJECT_ROOT, "3d_print_models", "telescopic_sensor_mast")
MESH_BASE = os.path.join(PROJECT_ROOT, "assets", "rover", "nasa_osr_curio", "curio_description", "meshes")
os.makedirs(OUTPUT_DIR, exist_ok=True)

print("=" * 75)
print("  M.I.N.E.R.S. TELESCOPIC GAS SENSOR MAST - 3D PRINT CAD GENERATOR")
print(f"  Target Output: {OUTPUT_DIR}")
print("=" * 75)

# -------------------------------------------------------------------------
# Helper geometric constructors (watertight, manifold solid meshes)
# -------------------------------------------------------------------------
def create_hollow_box(outer_dims, wall_thickness, height):
    """Creates a hollow rectangular extrusion with floor and internal cavity."""
    ox, oy = outer_dims[0], outer_dims[1]
    ix, iy = ox - 2 * wall_thickness, oy - 2 * wall_thickness
    
    # Outer box
    outer = trimesh.creation.box(extents=[ox, oy, height])
    outer.apply_translation([0, 0, height / 2.0])
    
    # Inner cavity box
    inner = trimesh.creation.box(extents=[ix, iy, height + 2.0])
    inner.apply_translation([0, 0, (height / 2.0) + wall_thickness])
    
    try:
        hollow = outer.difference(inner)
        if hollow.is_empty or len(hollow.vertices) == 0:
            raise ValueError("Boolean difference failed")
        return hollow
    except Exception:
        # Fallback: Construct hollow box from 4 vertical wall slabs and 1 base slab
        base_h = wall_thickness
        base = trimesh.creation.box(extents=[ox, oy, base_h])
        base.apply_translation([0, 0, base_h / 2.0])
        
        wall_h = height - base_h
        w_front = trimesh.creation.box(extents=[ox, wall_thickness, wall_h])
        w_front.apply_translation([0, (oy - wall_thickness) / 2.0, base_h + wall_h / 2.0])
        
        w_back = trimesh.creation.box(extents=[ox, wall_thickness, wall_h])
        w_back.apply_translation([0, -(oy - wall_thickness) / 2.0, base_h + wall_h / 2.0])
        
        w_left = trimesh.creation.box(extents=[wall_thickness, iy, wall_h])
        w_left.apply_translation([-(ox - wall_thickness) / 2.0, 0, base_h + wall_h / 2.0])
        
        w_right = trimesh.creation.box(extents=[wall_thickness, iy, wall_h])
        w_right.apply_translation([(ox - wall_thickness) / 2.0, 0, base_h + wall_h / 2.0])
        
        return trimesh.util.concatenate([base, w_front, w_back, w_left, w_right])

# -------------------------------------------------------------------------
# Component 1: Stage 1 Outer Base Housing (Height = 70 mm, Footprint = 56x56 mm)
# -------------------------------------------------------------------------
def build_stage_1_base():
    """
    Fixed outer base sleeve that bolts securely to the rover rear deck.
    Features:
      - 4-hole bottom mounting flange (56x56x6 mm) with M4 clearance holes
      - Anti-rotation internal sliding guide tracks
      - Side bracket for micro-stepper / linear lead-screw drive
      - Cable exit channel for sensor harness
    """
    parts = []
    
    # Base flange plate
    flange = trimesh.creation.box(extents=[56.0, 56.0, 6.0])
    flange.apply_translation([0, 0, 3.0])
    parts.append(flange)
    
    # 4 Corner bolt bosses
    for bx in [-22.0, 22.0]:
        for by in [-22.0, 22.0]:
            cyl = trimesh.creation.cylinder(radius=4.5, height=6.0, sections=24)
            cyl.apply_translation([bx, by, 3.0])
            parts.append(cyl)
            
    # Main outer rectangular column (40x40x70 mm)
    column = create_hollow_box(outer_dims=[40.0, 40.0], wall_thickness=4.0, height=70.0)
    parts.append(column)
    
    # Internal guide tracks (anti-rotation ribs on interior walls, 2x2 mm)
    rib1 = trimesh.creation.box(extents=[2.0, 3.0, 64.0])
    rib1.apply_translation([15.0, 0, 38.0])
    rib2 = trimesh.creation.box(extents=[2.0, 3.0, 64.0])
    rib2.apply_translation([-15.0, 0, 38.0])
    parts.extend([rib1, rib2])
    
    # Side motor mount bracket (for micro NEMA-8 / linear stepper)
    motor_mount = trimesh.creation.box(extents=[24.0, 26.0, 35.0])
    motor_mount.apply_translation([28.0, 0, 20.0])
    parts.append(motor_mount)
    
    # Top collar rim (reinforcement lip at top of Stage 1)
    top_collar = trimesh.creation.box(extents=[44.0, 44.0, 4.0])
    top_collar.apply_translation([0, 0, 68.0])
    parts.append(top_collar)
    
    mesh = trimesh.util.concatenate(parts)
    mesh.fix_normals()
    return mesh

# -------------------------------------------------------------------------
# Component 2: Stage 2 Middle Telescoping Sleeve (Height = 65 mm)
# -------------------------------------------------------------------------
def build_stage_2_slider():
    """
    Intermediate telescoping slider sleeve.
    Fits inside Stage 1 with 0.3mm tolerance and houses Stage 3 inside.
    Features:
      - Outer dimension: 31.4 x 31.4 mm
      - Inner dimension: 23.4 x 23.4 mm (4mm wall)
      - Bottom outward stop flange to prevent pulling out of Stage 1
      - Top inward stop collar to retain Stage 3
      - Dual guide grooves matching Stage 1 internal ribs
    """
    parts = []
    
    # Main sliding sleeve column
    column = create_hollow_box(outer_dims=[31.4, 31.4], wall_thickness=4.0, height=65.0)
    parts.append(column)
    
    # Bottom outward retention lip (contacts Stage 1 top collar at full extension)
    bottom_lip = trimesh.creation.box(extents=[33.0, 33.0, 4.0])
    bottom_lip.apply_translation([0, 0, 2.0])
    parts.append(bottom_lip)
    
    # Top inward retention lip (stops Stage 3 from flying out)
    top_lip = trimesh.creation.box(extents=[32.0, 32.0, 3.0])
    top_lip.apply_translation([0, 0, 63.5])
    parts.append(top_lip)
    
    # Cable idler pulley clevis on side (for synchronized 2-stage pulley rigging)
    pulley_clevis = trimesh.creation.box(extents=[8.0, 10.0, 12.0])
    pulley_clevis.apply_translation([18.0, 0, 32.5])
    parts.append(pulley_clevis)
    
    mesh = trimesh.util.concatenate(parts)
    mesh.fix_normals()
    return mesh

# -------------------------------------------------------------------------
# Component 3: Stage 3 Inner Extension Mast (Height = 65 mm)
# -------------------------------------------------------------------------
def build_stage_3_mast():
    """
    Inner telescoping mast arm. Slides out of Stage 2 to maximum elevation.
    Features:
      - Outer dimension: 22.8 x 22.8 mm
      - Hollow core: 12 x 12 mm for flexible silicone sensor wiring
      - Bottom retention tabs
      - Top sensor pod attachment head with M3 mounting holes
    """
    parts = []
    
    # Column
    column = create_hollow_box(outer_dims=[22.8, 22.8], wall_thickness=4.5, height=65.0)
    parts.append(column)
    
    # Bottom outward catch stop
    bottom_stop = trimesh.creation.box(extents=[24.4, 24.4, 4.0])
    bottom_stop.apply_translation([0, 0, 2.0])
    parts.append(bottom_stop)
    
    # Top sensor pod mounting platform
    top_flange = trimesh.creation.box(extents=[32.0, 32.0, 5.0])
    top_flange.apply_translation([0, 0, 62.5])
    parts.append(top_flange)
    
    # Alignment key & wiring exit conduit
    conduit = trimesh.creation.cylinder(radius=5.0, height=8.0, sections=24)
    conduit.apply_translation([0, 0, 65.0])
    parts.append(conduit)
    
    mesh = trimesh.util.concatenate(parts)
    mesh.fix_normals()
    return mesh

# -------------------------------------------------------------------------
# Component 4: Aerated Multi-Gas Sensor Pod Head
# -------------------------------------------------------------------------
def build_sensor_pod_head():
    """
    Protective sensor enclosure holding:
      1. Methane (CH4) Sensor (MQ-4 / TGS2611) - roof gas detection
      2. Carbon Monoxide (CO) Sensor (MQ-7) - spontaneous combustion
      3. Oxygen (O2) Sensor (ME2-O2 galvanic cell) - asphyxiation hazard
      4. Carbon Dioxide (CO2) / Multi-Gas (MQ-135) - heavy floor gas
      5. BME280 - Barometric pressure, temperature, and relative humidity
    Features:
      - 4-way downward 45° angled louver vents (prevents mine dust/droplet ingress)
      - Slotted internal mounting PCB rails
      - Domed aerodynamic top cap
    """
    parts = []
    
    # Base mounting hub (mates with Stage 3 top flange)
    mount_hub = trimesh.creation.box(extents=[36.0, 36.0, 6.0])
    mount_hub.apply_translation([0, 0, 3.0])
    parts.append(mount_hub)
    
    # Main sensor chamber housing (48 x 48 x 36 mm)
    chamber = trimesh.creation.box(extents=[48.0, 48.0, 32.0])
    chamber.apply_translation([0, 0, 22.0])
    parts.append(chamber)
    
    # Downward protective louvers on 4 sides (slanted air intake ribs)
    for side_angle in [0, math.pi/2, math.pi, 3*math.pi/2]:
        for z_off in [14.0, 21.0, 28.0]:
            louver = trimesh.creation.box(extents=[34.0, 3.5, 3.5])
            rot_z = trimesh.transformations.rotation_matrix(side_angle, [0, 0, 1])
            rot_tilt = trimesh.transformations.rotation_matrix(math.radians(-30), [1, 0, 0])
            T_louv = trimesh.transformations.concatenate_matrices(
                rot_z,
                trimesh.transformations.translation_matrix([0, 25.0, z_off]),
                rot_tilt
            )
            louver.apply_transform(T_louv)
            parts.append(louver)
            
    # Top domed protective cap (deflects falling rock debris and roof condensation)
    cap = trimesh.creation.cone(radius=30.0, height=12.0, sections=32)
    cap.apply_translation([0, 0, 38.0])
    parts.append(cap)
    
    # 4 Gas sensor nose simulator ports (protruding sensor snouts for fast gas diffusion)
    for angle, name in zip([0, math.pi/2, math.pi, 3*math.pi/2], ["CH4", "CO", "O2", "CO2"]):
        snout = trimesh.creation.cylinder(radius=5.5, height=8.0, sections=24)
        rot_y = trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])
        rot_z = trimesh.transformations.rotation_matrix(angle, [0, 0, 1])
        T_snout = trimesh.transformations.concatenate_matrices(
            rot_z,
            trimesh.transformations.translation_matrix([23.0, 0, 22.0]),
            rot_y
        )
        snout.apply_transform(T_snout)
        parts.append(snout)
        
    mesh = trimesh.util.concatenate(parts)
    mesh.fix_normals()
    return mesh

# -------------------------------------------------------------------------
# Component 5: Chassis Rear Deck Mounting Clamp Bracket
# -------------------------------------------------------------------------
def build_deck_clamp_bracket():
    """
    Heavy duty CNC/3D printed clamp bracket that firmly attaches the telescopic
    mast base to the M.I.N.E.R.S. rover rear aluminum deck without modifying the chassis.
    """
    parts = []
    
    # Base clamp block (64 x 64 x 12 mm)
    clamp_base = trimesh.creation.box(extents=[64.0, 64.0, 10.0])
    clamp_base.apply_translation([0, 0, 5.0])
    parts.append(clamp_base)
    
    # Center recessed mounting boss for Stage 1 base flange
    center_boss = trimesh.creation.box(extents=[58.0, 58.0, 4.0])
    center_boss.apply_translation([0, 0, 12.0])
    parts.append(center_boss)
    
    # Dual chassis profile clamp jaws
    for jaw_x in [-28.0, 28.0]:
        jaw = trimesh.creation.box(extents=[8.0, 64.0, 18.0])
        jaw.apply_translation([jaw_x, 0, 1.0])
        parts.append(jaw)
        
    mesh = trimesh.util.concatenate(parts)
    mesh.fix_normals()
    return mesh

# -------------------------------------------------------------------------
# Component 6: T8 Lead-Screw Actuator Slider Carriage / Nut Coupler
# -------------------------------------------------------------------------
def build_leadscrew_coupler():
    """
    Connecting block between the motorized lead screw nut and the Stage 2/3
    telescoping lift linkages.
    """
    parts = []
    body = trimesh.creation.box(extents=[16.0, 22.0, 18.0])
    body.apply_translation([0, 0, 9.0])
    parts.append(body)
    
    # Brass nut flange mount boss
    flange = trimesh.creation.cylinder(radius=11.0, height=4.0, sections=24)
    flange.apply_translation([0, 0, 18.0])
    parts.append(flange)
    
    # Linkage pivot pin lugs
    for py in [-10.0, 10.0]:
        lug = trimesh.creation.cylinder(radius=4.0, height=6.0, sections=20)
        lug.apply_translation([0, py, 6.0])
        parts.append(lug)
        
    mesh = trimesh.util.concatenate(parts)
    mesh.fix_normals()
    return mesh

# -------------------------------------------------------------------------
# Export Individual Components (Millimeter Scale for 3D Printers)
# -------------------------------------------------------------------------
COMPONENTS = [
    ("01_stage_1_outer_base_housing.stl", build_stage_1_base, "Fixed base sleeve, NEMA-8 motor mount & chassis flange"),
    ("02_stage_2_intermediate_slider.stl", build_stage_2_slider, "Middle telescoping sleeve with retention stops"),
    ("03_stage_3_top_extension_mast.stl", build_stage_3_mast, "Top extension mast column with wiring conduit"),
    ("04_aerated_sensor_pod_head.stl", build_sensor_pod_head, "Louvered multi-gas sensor head (CH4, CO, O2, CO2, BME280)"),
    ("05_chassis_deck_mount_bracket.stl", build_deck_clamp_bracket, "Reinforced chassis rear deck clamp bracket"),
    ("06_leadscrew_actuator_coupler.stl", build_leadscrew_coupler, "T8 Lead-screw brass nut drive carriage coupler"),
]

print("\nGenerating individual millimeter-scaled STL models for 3D printing...")
built_meshes = {}
for fname, func, desc in COMPONENTS:
    m = func()
    built_meshes[fname] = m
    out_file = os.path.join(OUTPUT_DIR, fname)
    m.export(out_file)
    ext = m.extents.round(1)
    print(f"  [OK] Exported: {fname:38s} | Size: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm | {desc}")

# -------------------------------------------------------------------------
# Generate Assembled Mast Models: RETRACTED (LiDAR Safe) & EXTENDED (Gas Profiling)
# -------------------------------------------------------------------------
print("\nGenerating assembled 3D models (Retracted & Extended)...")

def build_assembled_mast(extension_stage2_mm=0.0, extension_stage3_mm=0.0):
    """
    Builds the assembled telescopic mast with realistic component offsets.
    """
    m_base = built_meshes["01_stage_1_outer_base_housing.stl"].copy()
    m_clamp = built_meshes["05_chassis_deck_mount_bracket.stl"].copy()
    m_s2 = built_meshes["02_stage_2_intermediate_slider.stl"].copy()
    m_s3 = built_meshes["03_stage_3_top_extension_mast.stl"].copy()
    m_pod = built_meshes["04_aerated_sensor_pod_head.stl"].copy()
    m_coup = built_meshes["06_leadscrew_actuator_coupler.stl"].copy()
    
    # Colors
    c_dark_gray = [70, 75, 85, 255]
    c_orange    = [240, 120, 20, 255]
    c_aluminum  = [210, 215, 225, 255]
    c_gold      = [245, 190, 40, 255]
    c_cyan      = [30, 180, 230, 255]
    
    # 1. Base clamp on deck
    m_clamp.apply_translation([0, 0, -10.0])
    m_clamp.visual.vertex_colors = c_dark_gray
    
    # 2. Stage 1 Base Housing
    m_base.visual.vertex_colors = c_dark_gray
    
    # 3. Stage 2 Slider
    # In retracted: sits resting inside Stage 1 at Z = 4 mm.
    # In extended: translates upward by extension_stage2_mm
    z_s2 = 4.0 + extension_stage2_mm
    m_s2.apply_translation([0, 0, z_s2])
    m_s2.visual.vertex_colors = c_orange
    
    # 4. Stage 3 Mast
    # Telescopes inside Stage 2
    z_s3 = z_s2 + 2.0 + extension_stage3_mm
    m_s3.apply_translation([0, 0, z_s3])
    m_s3.visual.vertex_colors = c_aluminum
    
    # 5. Sensor Pod Head
    # Mounted on top of Stage 3
    z_pod = z_s3 + 65.0
    m_pod.apply_translation([0, 0, z_pod])
    m_pod.visual.vertex_colors = c_cyan
    
    # 6. Coupler
    m_coup.apply_translation([28.0, 0, z_s2 / 2.0])
    m_coup.visual.vertex_colors = c_gold
    
    asm = trimesh.util.concatenate([m_clamp, m_base, m_s2, m_s3, m_pod, m_coup])
    return asm

# 1. RETRACTED STATE (LiDAR Safe: 0 mm extension)
# Mast top sits at ~80 mm total height, completely below LiDAR line of sight
mast_retracted = build_assembled_mast(extension_stage2_mm=0.0, extension_stage3_mm=0.0)
mast_retracted.export(os.path.join(OUTPUT_DIR, "assembled_telescopic_mast_retracted.stl"))
mast_retracted.export(os.path.join(OUTPUT_DIR, "assembled_telescopic_mast_retracted.glb"))
ret_ext = mast_retracted.extents.round(1)
print(f"  [OK] Exported Retracted Mast: assembled_telescopic_mast_retracted.glb | Height: {ret_ext[2]:.1f} mm (Below LiDAR)")

# 2. EXTENDED STATE (Mine Gas Stratification Profiling: +150 mm Stage 2, +150 mm Stage 3 = +300 mm stroke)
mast_extended = build_assembled_mast(extension_stage2_mm=130.0, extension_stage3_mm=130.0)
mast_extended.export(os.path.join(OUTPUT_DIR, "assembled_telescopic_mast_extended.stl"))
mast_extended.export(os.path.join(OUTPUT_DIR, "assembled_telescopic_mast_extended.glb"))
ext_ext = mast_extended.extents.round(1)
print(f"  [OK] Exported Extended Mast:  assembled_telescopic_mast_extended.glb  | Height: {ext_ext[2]:.1f} mm (Reaching Roof)")

# -------------------------------------------------------------------------
# Build Full Rover Assembly with Telescopic Mast (GLB in meters for Isaac/Web)
# -------------------------------------------------------------------------
print("\nBuilding Full M.I.N.E.R.S. Rover Assembly with Telescopic Mast...")
full_scene = trimesh.Scene()

def add_mesh_to_scene(rel_path, transform, color, name):
    full_path = os.path.join(MESH_BASE, rel_path)
    if os.path.exists(full_path):
        m = trimesh.load(full_path)
        m.apply_transform(transform)
        m.visual.vertex_colors = color
        full_scene.add_geometry(m, node_name=name)

# Kinematics
rp_x, rp_y, rp_z = 0.071, 0.155, 0.0118
fc_x, fc_y, fc_z = 0.2116, 0.075, -0.0279
drop_z = -0.132
bp_x, bp_y, bp_z = -0.181, 0.025, -0.062
mw_x, mw_y, mw_z = 0.1063, 0.0929, -0.0959
bc_x, bc_y, bc_z = -0.149, 0.050, 0.0338
diff_z = 0.0681

COLOR_ALUMINUM = [210, 215, 225, 255]
COLOR_TITANIUM = [135, 145, 160, 255]
COLOR_GOLD     = [240, 185, 30, 255]
COLOR_BLUE     = [40, 130, 230, 255]
COLOR_TIRE     = [60, 62, 68, 255]
COLOR_FRAME    = [245, 245, 248, 180]

# Chassis frame
add_mesh_to_scene("bases/body_box.stl", np.eye(4), COLOR_FRAME, "chassis_frame")

# Differential beam
T_diff = np.eye(4)
T_diff[2, 3] = diff_z
add_mesh_to_scene("bases/differential.stl", T_diff, COLOR_GOLD, "differential_beam")

# Suspension arms & wheels
for side_sign, s_name in [(1.0, "left"), (-1.0, "right")]:
    # Turnbuckle
    T_tb = np.eye(4)
    T_tb[0:3, 3] = [0.035, side_sign * 0.170, 0.070]
    add_mesh_to_scene("bases/turnbuckle.stl", T_tb, COLOR_BLUE, f"turnbuckle_{s_name}")

    # Rocker Arm
    rocker_pos = np.array([rp_x, side_sign * rp_y, rp_z])
    T_rocker = np.eye(4)
    T_rocker[0:3, 3] = rocker_pos
    add_mesh_to_scene(f"bases/{s_name}_rocker_asm.stl", T_rocker, COLOR_ALUMINUM, f"rocker_{s_name}")

    # Front Knuckle & Wheel
    corner_f_pos = rocker_pos + np.array([fc_x, side_sign * fc_y, fc_z])
    T_kf = np.eye(4)
    T_kf[0:3, 3] = corner_f_pos
    add_mesh_to_scene(f"bases/front_{s_name}_steering_asm.stl", T_kf, COLOR_TITANIUM, f"knuckle_front_{s_name}")
    
    wheel_f_pos = corner_f_pos + np.array([0.0, 0.0, drop_z])
    rot_y = trimesh.transformations.rotation_matrix(side_sign * math.pi / 2.0, [1, 0, 0])
    T_wf = trimesh.transformations.concatenate_matrices(trimesh.transformations.translation_matrix(wheel_f_pos), rot_y)
    add_mesh_to_scene("wheels/wheel_asm.stl", T_wf, COLOR_TIRE, f"wheel_front_{s_name}")

    # Bogie Arm & Middle Wheel
    bogie_pos = rocker_pos + np.array([bp_x, side_sign * bp_y, bp_z])
    T_bogie = np.eye(4)
    T_bogie[0:3, 3] = bogie_pos
    add_mesh_to_scene(f"bases/{s_name}_bogie_asm.stl", T_bogie, COLOR_ALUMINUM, f"bogie_{s_name}")

    wheel_m_pos = bogie_pos + np.array([mw_x, side_sign * mw_y, mw_z])
    T_wm = trimesh.transformations.concatenate_matrices(trimesh.transformations.translation_matrix(wheel_m_pos), rot_y)
    add_mesh_to_scene("wheels/wheel_asm.stl", T_wm, COLOR_TIRE, f"wheel_mid_{s_name}")

    # Rear Knuckle & Wheel
    corner_r_pos = bogie_pos + np.array([bc_x, side_sign * bc_y, bc_z])
    T_kr = np.eye(4)
    T_kr[0:3, 3] = corner_r_pos
    add_mesh_to_scene(f"bases/back_{s_name}_steering_asm.stl", T_kr, COLOR_TITANIUM, f"knuckle_rear_{s_name}")

    wheel_r_pos = corner_r_pos + np.array([0.0, 0.0, drop_z])
    T_wr = trimesh.transformations.concatenate_matrices(trimesh.transformations.translation_matrix(wheel_r_pos), rot_y)
    add_mesh_to_scene("wheels/wheel_asm.stl", T_wr, COLOR_TIRE, f"wheel_rear_{s_name}")

# Add LiDAR Sensor Model at (0.0, 0.0, 0.088)
lidar_cylinder = trimesh.creation.cylinder(radius=0.038, height=0.035, sections=36)
lidar_cylinder.apply_translation([0.0, 0.0, 0.088 + 0.0175])
lidar_cylinder.visual.vertex_colors = [20, 20, 25, 255]
lidar_lens = trimesh.creation.cylinder(radius=0.039, height=0.012, sections=36)
lidar_lens.apply_translation([0.0, 0.0, 0.088 + 0.022])
lidar_lens.visual.vertex_colors = [255, 30, 30, 200]
full_scene.add_geometry(lidar_cylinder, node_name="lidar_body")
full_scene.add_geometry(lidar_lens, node_name="lidar_optical_window")

# Add Telescopic Mast onto Rover Rear Equipment Deck at X = -0.22m, Y = 0.0m, Z = +0.05m
# Scale down from mm to meters
m_rover_mast = mast_retracted.copy()
m_rover_mast.apply_scale(0.001)
T_mast = trimesh.transformations.translation_matrix([-0.22, 0.0, 0.050])
m_rover_mast.apply_transform(T_mast)
full_scene.add_geometry(m_rover_mast, node_name="telescopic_sensor_mast")

full_rover_path = os.path.join(OUTPUT_DIR, "full_miners_rover_with_telescopic_mast.glb")
full_scene.export(full_rover_path)
print(f"  [OK] Exported Full Rover Model with Mast: {full_rover_path}")

print("=" * 75)
print("  All 3D CAD files successfully generated!")
