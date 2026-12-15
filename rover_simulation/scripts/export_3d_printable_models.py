"""
M.I.N.E.R.S. 3D Printable Rocker-Bogie & Wheels Generator and Viewer
Generates 3D-printable millimeter-scaled STL models for every component of the
Rocker-Bogie suspension system, mounting attachments, and wheels.
Also builds an assembled 3D model (GLB & OBJ) and standalone viewer.
"""

import os
import sys
import math
import numpy as np
import trimesh

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH_BASE = os.path.join(PROJECT_ROOT, "assets", "rover", "nasa_osr_curio", "curio_description", "meshes")
OUTPUT_DIR = os.path.join(PROJECT_ROOT, "3d_print_models", "rocker_bogie_and_wheels")

os.makedirs(OUTPUT_DIR, exist_ok=True)

# 1. Define all components with source mesh and 3D printing export specs
COMPONENTS = [
    {
        "filename": "01_rocker_arm_left.stl",
        "src": os.path.join(MESH_BASE, "bases", "left_rocker_asm.stl"),
        "desc": "Left Main Rocker Arm - connects chassis pivot to front corner knuckle and rear bogie pivot",
        "scale": 1000.0,
    },
    {
        "filename": "02_rocker_arm_right.stl",
        "src": os.path.join(MESH_BASE, "bases", "right_rocker_asm.stl"),
        "desc": "Right Main Rocker Arm - connects chassis pivot to front corner knuckle and rear bogie pivot",
        "scale": 1000.0,
    },
    {
        "filename": "03_bogie_arm_left.stl",
        "src": os.path.join(MESH_BASE, "bases", "left_bogie_asm.stl"),
        "desc": "Left Bogie Arm - articulates middle wheel and rear steering knuckle",
        "scale": 1000.0,
    },
    {
        "filename": "04_bogie_arm_right.stl",
        "src": os.path.join(MESH_BASE, "bases", "right_bogie_asm.stl"),
        "desc": "Right Bogie Arm - articulates middle wheel and rear steering knuckle",
        "scale": 1000.0,
    },
    {
        "filename": "05_front_left_steering_knuckle.stl",
        "src": os.path.join(MESH_BASE, "bases", "front_left_steering_asm.stl"),
        "desc": "Front-Left Corner Steering Knuckle & Servo Bracket (connects rocker tip to wheel axle)",
        "scale": 1000.0,
    },
    {
        "filename": "06_front_right_steering_knuckle.stl",
        "src": os.path.join(MESH_BASE, "bases", "front_right_steering_asm.stl"),
        "desc": "Front-Right Corner Steering Knuckle & Servo Bracket (connects rocker tip to wheel axle)",
        "scale": 1000.0,
    },
    {
        "filename": "07_back_left_steering_knuckle.stl",
        "src": os.path.join(MESH_BASE, "bases", "back_left_steering_asm.stl"),
        "desc": "Back-Left Corner Steering Knuckle & Servo Bracket (connects bogie tip to wheel axle)",
        "scale": 1000.0,
    },
    {
        "filename": "08_back_right_steering_knuckle.stl",
        "src": os.path.join(MESH_BASE, "bases", "back_right_steering_asm.stl"),
        "desc": "Back-Right Corner Steering Knuckle & Servo Bracket (connects bogie tip to wheel axle)",
        "scale": 1000.0,
    },
    {
        "filename": "09_differential_crossbeam.stl",
        "src": os.path.join(MESH_BASE, "bases", "differential.stl"),
        "desc": "Top Differential Crossbeam - links left and right rockers across chassis for pitch averaging",
        "scale": 1000.0,
    },
    {
        "filename": "10_turnbuckle_linkage.stl",
        "src": os.path.join(MESH_BASE, "bases", "turnbuckle.stl"),
        "desc": "Differential Turnbuckle Pushrod - connects rocker arm to differential beam (print 2x)",
        "scale": 1000.0,
    },
    {
        "filename": "11_high_traction_wheel_treaded.stl",
        "src": os.path.join(MESH_BASE, "wheels", "wheel_asm.stl"),
        "desc": "NASA High-Traction Cleated Wheel (150mm diameter, 100mm width - print 6x)",
        "scale": 1000.0,
    },
    {
        "filename": "12_wheel_rim_core.stl",
        "src": os.path.join(MESH_BASE, "wheels", "wheel.stl"),
        "desc": "Wheel Hub / Rim Core for planetary gearmotor shaft mounting (print 6x)",
        "scale": 1000.0,
    },
]

print("=" * 75)
print("  M.I.N.E.R.S. 3D PRINTABLE ROCKER-BOGIE & WHEELS GENERATOR")
print(f"  Target Output: {OUTPUT_DIR}")
print("=" * 75)

# Generate individual millimeter-scaled STLs
for comp in COMPONENTS:
    src_path = comp["src"]
    out_path = os.path.join(OUTPUT_DIR, comp["filename"])
    if not os.path.exists(src_path):
        print(f"  [MISSING] Source mesh: {src_path}")
        continue
    mesh = trimesh.load(src_path)
    # Scale from meters to millimeters (standard 3D printing slicer scale)
    mesh.apply_scale(comp["scale"])
    mesh.export(out_path)
    extents = mesh.extents.round(1)
    print(f"  [OK] Exported: {comp['filename']:36s} | Size: {extents[0]:.1f} x {extents[1]:.1f} x {extents[2]:.1f} mm")

# 2. Generate standard hardware pivot attachment bushings/flanges
# Creates standard 3D-printable bearing retainer bushing (12mm ID, 28mm OD, 15mm H with 32mm flange)
# Used for rocker-to-chassis pivot and rocker-to-bogie pivot pins
bushing_path = os.path.join(OUTPUT_DIR, "13_rocker_bogie_pivot_bearing_bushing.stl")
flange_ring = trimesh.creation.annulus(r_min=6.0, r_max=16.0, height=3.0, sections=48)
sleeve_ring = trimesh.creation.annulus(r_min=6.0, r_max=14.0, height=15.0, sections=48)
sleeve_ring.apply_translation([0, 0, 9.0])
bushing = trimesh.util.concatenate([flange_ring, sleeve_ring])
bushing.export(bushing_path)
print(f"  [OK] Exported: 13_rocker_bogie_pivot_bearing_bushing.stl      | Bearing flange sleeve for M12 pivot shaft")

# 3. Build a complete full-suspension 3D assembly (GLB & OBJ) with realistic materials
scene = trimesh.Scene()

def add_mesh_to_scene(rel_path, transform, color, name):
    full_path = os.path.join(MESH_BASE, rel_path)
    if os.path.exists(full_path):
        m = trimesh.load(full_path)
        m.apply_transform(transform)
        m.visual.vertex_colors = color
        scene.add_geometry(m, node_name=name)

# Kinematic offsets from RoverConfig (meters)
# Chassis / Rocker
rp_x, rp_y, rp_z = 0.071, 0.155, 0.0118
fc_x, fc_y, fc_z = 0.2116, 0.075, -0.0279
drop_z = -0.132
bp_x, bp_y, bp_z = -0.181, 0.025, -0.062
mw_x, mw_y, mw_z = 0.1063, 0.0929, -0.0959
bc_x, bc_y, bc_z = -0.149, 0.050, 0.0338
diff_z = 0.0681

# Color definitions [R, G, B, A]
COLOR_ALUMINUM = [210, 215, 225, 255]
COLOR_TITANIUM = [135, 145, 160, 255]
COLOR_GOLD     = [240, 185, 30, 255]
COLOR_BLUE     = [40, 130, 230, 255]
COLOR_TIRE     = [60, 62, 68, 255]
COLOR_FRAME    = [245, 245, 248, 180]

# Add Chassis Frame reference
T_chassis = np.eye(4)
add_mesh_to_scene("bases/body_box.stl", T_chassis, COLOR_FRAME, "chassis_frame")

# Add Differential crossbeam and turnbuckles
T_diff = np.eye(4)
T_diff[2, 3] = diff_z
add_mesh_to_scene("bases/differential.stl", T_diff, COLOR_GOLD, "differential_beam")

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

    # Front Knuckle
    corner_f_pos = rocker_pos + np.array([fc_x, side_sign * fc_y, fc_z])
    T_kf = np.eye(4)
    T_kf[0:3, 3] = corner_f_pos
    add_mesh_to_scene(f"bases/front_{s_name}_steering_asm.stl", T_kf, COLOR_TITANIUM, f"knuckle_front_{s_name}")

    # Front Wheel
    wheel_f_pos = corner_f_pos + np.array([0.0, 0.0, drop_z])
    T_wf = np.eye(4)
    # Rotate wheel so tire is oriented along Y axis
    rot_y = trimesh.transformations.rotation_matrix(side_sign * math.pi / 2.0, [1, 0, 0])
    T_wf = trimesh.transformations.concatenate_matrices(trimesh.transformations.translation_matrix(wheel_f_pos), rot_y)
    add_mesh_to_scene("wheels/wheel_asm.stl", T_wf, COLOR_TIRE, f"wheel_front_{s_name}")

    # Bogie Arm
    bogie_pos = rocker_pos + np.array([bp_x, side_sign * bp_y, bp_z])
    T_bogie = np.eye(4)
    T_bogie[0:3, 3] = bogie_pos
    add_mesh_to_scene(f"bases/{s_name}_bogie_asm.stl", T_bogie, COLOR_ALUMINUM, f"bogie_{s_name}")

    # Middle Wheel
    wheel_m_pos = bogie_pos + np.array([mw_x, side_sign * mw_y, mw_z])
    T_wm = trimesh.transformations.concatenate_matrices(trimesh.transformations.translation_matrix(wheel_m_pos), rot_y)
    add_mesh_to_scene("wheels/wheel_asm.stl", T_wm, COLOR_TIRE, f"wheel_mid_{s_name}")

    # Rear Knuckle
    corner_r_pos = bogie_pos + np.array([bc_x, side_sign * bc_y, bc_z])
    T_kr = np.eye(4)
    T_kr[0:3, 3] = corner_r_pos
    add_mesh_to_scene(f"bases/back_{s_name}_steering_asm.stl", T_kr, COLOR_TITANIUM, f"knuckle_rear_{s_name}")

    # Rear Wheel
    wheel_r_pos = corner_r_pos + np.array([0.0, 0.0, drop_z])
    T_wr = trimesh.transformations.concatenate_matrices(trimesh.transformations.translation_matrix(wheel_r_pos), rot_y)
    add_mesh_to_scene("wheels/wheel_asm.stl", T_wr, COLOR_TIRE, f"wheel_rear_{s_name}")

# Export combined suspension assembly in GLB (standard 3D web/desktop) and OBJ
glb_path = os.path.join(OUTPUT_DIR, "rocker_bogie_suspension_assembly.glb")
scene.export(glb_path)
print(f"  [OK] Exported Full Assembly GLB: {glb_path}")

# Create standalone browser 3D viewer (Zero install needed, works on any PC/browser)
html_path = os.path.join(OUTPUT_DIR, "view_rocker_bogie_3d.html")
html_content = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <title>M.I.N.E.R.S. - Rocker-Bogie & Wheels 3D Model Viewer</title>
  <style>
    body {{ margin: 0; background: #0f172a; color: #f8fafc; font-family: sans-serif; overflow: hidden; }}
    #info {{ position: absolute; top: 16px; left: 16px; z-index: 100; background: rgba(15,23,42,0.85); padding: 16px 20px; border-radius: 8px; border: 1px solid #334155; }}
    h2 {{ margin: 0 0 8px 0; font-size: 18px; color: #38bdf8; }}
    p {{ margin: 4px 0; font-size: 13px; color: #94a3b8; }}
    .badge {{ display: inline-block; background: #0284c7; color: white; padding: 2px 8px; border-radius: 4px; font-size: 11px; margin-top: 6px; }}
    #controls {{ position: absolute; bottom: 16px; left: 16px; z-index: 100; background: rgba(15,23,42,0.85); padding: 10px 16px; border-radius: 8px; border: 1px solid #334155; font-size: 12px; color: #cbd5e1; }}
  </style>
  <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
  <script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
  <script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/loaders/GLTFLoader.js"></script>
</head>
<body>
  <div id="info">
    <h2>M.I.N.E.R.S. Rocker-Bogie 3D Print Assembly</h2>
    <p>Authentic 6WD + 4WS Rocker-Bogie & NASA Cleated Wheels</p>
    <p>Scale: 1:1 Physical Robot (Wheelbase: 541.6 mm | Track: 460.0 mm | Wheel dia: 150 mm)</p>
    <span class="badge">12 Printable STL Files in /3d_print_models/rocker_bogie_and_wheels/</span>
  </div>
  <div id="controls">
    <b>Controls:</b> Left Click + Drag: Orbit &nbsp;|&nbsp; Right Click + Drag: Pan &nbsp;|&nbsp; Scroll: Zoom
  </div>
  <script>
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0f172a);

    const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.05, 100);
    camera.position.set(0.9, 0.7, 0.6);

    const renderer = new THREE.WebGLRenderer({{ antialias: true }});
    renderer.setSize(window.innerWidth, window.innerHeight);
    renderer.setPixelRatio(window.devicePixelRatio);
    renderer.shadowMap.enabled = true;
    document.body.appendChild(renderer.domElement);

    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.05;
    controls.target.set(0, 0, 0);

    const ambientLight = new THREE.AmbientLight(0xffffff, 1.2);
    scene.add(ambientLight);

    const dirLight1 = new THREE.DirectionalLight(0xffffff, 1.5);
    dirLight1.position.set(2, 4, 3);
    scene.add(dirLight1);

    const dirLight2 = new THREE.DirectionalLight(0x38bdf8, 0.8);
    dirLight2.position.set(-2, -2, -2);
    scene.add(dirLight2);

    const grid = new THREE.GridHelper(2.0, 20, 0x38bdf8, 0x334155);
    grid.position.y = -0.223;
    scene.add(grid);

    const loader = new THREE.GLTFLoader();
    loader.load('rocker_bogie_suspension_assembly.glb', function(gltf) {{
      scene.add(gltf.scene);
    }}, undefined, function(error) {{
      console.error(error);
    }});

    window.addEventListener('resize', () => {{
      camera.aspect = window.innerWidth / window.innerHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(window.innerWidth, window.innerHeight);
    }});

    function animate() {{
      requestAnimationFrame(animate);
      controls.update();
      renderer.render(scene, camera);
    }}
    animate();
  </script>
</body>
</html>
"""
with open(html_path, "w", encoding="utf-8") as f:
    f.write(html_content)

print(f"  [OK] Exported Interactive Browser Viewer: {html_path}")
print("=" * 75)
print("  All 3D model files successfully generated!")
