"""
Precision Kinematic Forward-Kinematics Assembly for NASA JPL Open Source Rover (OSR)
Re-assembles every STL part using the exact forward kinematics from curio.urdf.xacro.
Connects:
  - Chassis (body_box)
  - Top Differential beam & Turnbuckles
  - Left & Right Rocker arms
  - Front-Left & Front-Right Corner Steering uprights
  - Bogie arms
  - Back-Left & Back-Right Corner Steering uprights
  - All 6 Wheels (flushed directly to the hub brackets)
"""

import os
import trimesh
import numpy as np

def make_transform(xyz, rpy=(0, 0, 0)):
    T = np.eye(4)
    # Euler angles ZYX / RPY
    cr, cp, cy = np.cos(rpy)
    sr, sp, sy = np.sin(rpy)
    # Rotation matrix
    R = np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr]
    ])
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T

def assemble_precise_osr():
    mesh_base = r"assets/rover/nasa_osr_curio/curio_description/meshes"
    out_glb = r"assets/rover/miners_nasa_osr.glb"
    
    print("Building precision kinematic assembly of NASA JPL Open Source Rover...")
    
    # 1. Base Link & Body Box
    body_mesh = trimesh.load(os.path.join(mesh_base, "bases/body_box.stl"))
    body_mesh.visual.face_colors = [240, 242, 248, 255] # White / Silver Chassis
    
    diff_mesh = trimesh.load(os.path.join(mesh_base, "bases/differential.stl"))
    diff_mesh.visual.face_colors = [218, 140, 32, 255] # Gold Anodized
    T_diff = make_transform([0.0, 0.0, 0.0681])
    diff_mesh.apply_transform(T_diff)
    
    # Turnbuckles connecting differential to rockers
    tb_l = trimesh.load(os.path.join(mesh_base, "bases/turnbuckle.stl"))
    tb_l.visual.face_colors = [40, 110, 210, 255] # NASA Blue
    tb_l.apply_transform(make_transform([0.035, 0.170, 0.070], rpy=[0, 0.2, 0.3]))
    
    tb_r = trimesh.load(os.path.join(mesh_base, "bases/turnbuckle.stl"))
    tb_r.visual.face_colors = [40, 110, 210, 255]
    tb_r.apply_transform(make_transform([0.035, -0.170, 0.070], rpy=[0, 0.2, -0.3]))
    
    lidar_mesh = trimesh.load(os.path.join(mesh_base, "sensors/rplidar_a1_assembly_low.stl"))
    lidar_mesh.visual.face_colors = [20, 22, 28, 255] # Black Optic Scanner
    lidar_mesh.apply_transform(make_transform([0.0, 0.0, 0.088]))
    
    geometries = [
        ("body_box", body_mesh),
        ("differential", diff_mesh),
        ("turnbuckle_l", tb_l),
        ("turnbuckle_r", tb_r),
        ("lidar", lidar_mesh)
    ]
    
    # Assembly loop for Left (+1) and Right (-1) sides
    for side, reflect in [("left", 1.0), ("right", -1.0)]:
        # --- Rocker ---
        rocker_mesh = trimesh.load(os.path.join(mesh_base, f"bases/{side}_rocker_asm.stl"))
        rocker_mesh.visual.face_colors = [45, 48, 55, 255] # Titanium Dark Gray
        T_rocker = make_transform([0.071, reflect * 0.155, 0.0118])
        rocker_mesh.apply_transform(T_rocker)
        geometries.append((f"{side}_rocker", rocker_mesh))
        
        # --- Front Corner Steering Upright (Joint on Rocker) ---
        f_corner_mesh = trimesh.load(os.path.join(mesh_base, f"bases/front_{side}_steering_asm.stl"))
        f_corner_mesh.visual.face_colors = [35, 38, 44, 255]
        # Rocker -> Front Corner Joint origin
        T_f_corner_rel = make_transform([0.2116, reflect * 0.075, -0.0279])
        T_f_corner_world = T_rocker @ T_f_corner_rel
        f_corner_mesh.apply_transform(T_f_corner_world)
        geometries.append((f"front_{side}_corner", f_corner_mesh))
        
        # --- Front Wheel (Joint on Front Corner Upright) ---
        f_wheel_mesh = trimesh.load(os.path.join(mesh_base, "wheels/wheel_asm.stl"))
        f_wheel_mesh.visual.face_colors = [25, 25, 30, 255]
        # Corner -> Wheel Joint: [0, 0, -0.132], orientation reflect * pi/2 around X
        T_f_wheel_rel = make_transform([0.0, 0.0, -0.132], rpy=[reflect * np.pi / 2.0, 0.0, 0.0])
        T_f_wheel_world = T_f_corner_world @ T_f_wheel_rel
        f_wheel_mesh.apply_transform(T_f_wheel_world)
        geometries.append((f"front_{side}_wheel", f_wheel_mesh))
        
        # --- Bogie (Joint on Rocker) ---
        bogie_mesh = trimesh.load(os.path.join(mesh_base, f"bases/{side}_bogie_asm.stl"))
        bogie_mesh.visual.face_colors = [45, 48, 55, 255]
        # Rocker -> Bogie Joint: [-0.181, reflect * 0.025, -0.062]
        T_bogie_rel = make_transform([-0.181, reflect * 0.025, -0.062])
        T_bogie_world = T_rocker @ T_bogie_rel
        bogie_mesh.apply_transform(T_bogie_world)
        geometries.append((f"{side}_bogie", bogie_mesh))
        
        # --- Middle Wheel (Joint on Bogie) ---
        m_wheel_mesh = trimesh.load(os.path.join(mesh_base, "wheels/wheel_asm.stl"))
        m_wheel_mesh.visual.face_colors = [25, 25, 30, 255]
        # Bogie -> Mid Wheel Joint: [0.1063, reflect * 0.0929, -0.0959]
        T_m_wheel_rel = make_transform([0.1063, reflect * 0.0929, -0.0959], rpy=[reflect * np.pi / 2.0, 0.0, 0.0])
        T_m_wheel_world = T_bogie_world @ T_m_wheel_rel
        m_wheel_mesh.apply_transform(T_m_wheel_world)
        geometries.append((f"mid_{side}_wheel", m_wheel_mesh))
        
        # --- Back Corner Steering Upright (Joint on Bogie) ---
        b_corner_mesh = trimesh.load(os.path.join(mesh_base, f"bases/back_{side}_steering_asm.stl"))
        b_corner_mesh.visual.face_colors = [35, 38, 44, 255]
        # Bogie -> Back Corner Joint: [-0.149, reflect * 0.050, 0.0338]
        T_b_corner_rel = make_transform([-0.149, reflect * 0.050, 0.0338])
        T_b_corner_world = T_bogie_world @ T_b_corner_rel
        b_corner_mesh.apply_transform(T_b_corner_world)
        geometries.append((f"back_{side}_corner", b_corner_mesh))
        
        # --- Back Wheel (Joint on Back Corner Upright) ---
        b_wheel_mesh = trimesh.load(os.path.join(mesh_base, "wheels/wheel_asm.stl"))
        b_wheel_mesh.visual.face_colors = [25, 25, 30, 255]
        # Corner -> Wheel Joint: [0, 0, -0.132]
        T_b_wheel_rel = make_transform([0.0, 0.0, -0.132], rpy=[reflect * np.pi / 2.0, 0.0, 0.0])
        T_b_wheel_world = T_b_corner_world @ T_b_wheel_rel
        b_wheel_mesh.apply_transform(T_b_wheel_world)
        geometries.append((f"back_{side}_wheel", b_wheel_mesh))
        
    scene = trimesh.Scene()
    for name, geo in geometries:
        scene.add_geometry(geo, node_name=name)
        
    scene.export(out_glb)
    print(f"SUCCESS: Exported fully articulated NASA OSR assembly to {out_glb}")
    
    # Also update USDA for Isaac Sim
    try:
        import re
        from pxr import Usd, UsdGeom, Gf
        out_usd = r"assets/rover/miners_nasa_osr.usda"
        if os.path.exists(out_usd):
            os.remove(out_usd)
        stage = Usd.Stage.CreateNew(out_usd)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        root_xform = UsdGeom.Xform.Define(stage, "/miners_rover")
        stage.SetDefaultPrim(root_xform.GetPrim())
        
        for idx, (name, geom) in enumerate(scene.geometry.items()):
            clean_name = re.sub(r'[^a-zA-Z0-9_]', '_', name)
            prim_path = f"/miners_rover/mesh_{idx}_{clean_name}"
            mesh_prim = UsdGeom.Mesh.Define(stage, prim_path)
            mesh_prim.CreatePointsAttr([Gf.Vec3f(*p) for p in geom.vertices])
            mesh_prim.CreateFaceVertexCountsAttr([3] * len(geom.faces))
            mesh_prim.CreateFaceVertexIndicesAttr(geom.faces.flatten().tolist())
            if geom.vertex_normals is not None and len(geom.vertex_normals) > 0:
                mesh_prim.CreateNormalsAttr([Gf.Vec3f(*n) for n in geom.vertex_normals])
                mesh_prim.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        stage.GetRootLayer().Save()
        print(f"SUCCESS: Exported Isaac Sim USD to {out_usd}")
    except Exception as e:
        print(f"USD export skipped: {e}")

if __name__ == "__main__":
    assemble_precise_osr()
