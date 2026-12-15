"""
M.I.N.E.R.S. - 3D Rocker-Bogie & Wheels Desktop & Browser Viewer
Interactive 3D viewer for inspecting the Rocker-Bogie suspension assembly,
individual 3D-printable parts, attachments, and wheels.

Usage:
  # View full assembled Rocker-Bogie + wheels in interactive 3D window:
  python scripts/view_rocker_bogie_3d.py

  # View in web browser:
  python scripts/view_rocker_bogie_3d.py --browser

  # View a specific 3D-printable component:
  python scripts/view_rocker_bogie_3d.py --part wheel
  python scripts/view_rocker_bogie_3d.py --part rocker_left
  python scripts/view_rocker_bogie_3d.py --part bogie_left
  python scripts/view_rocker_bogie_3d.py --part knuckle_fl
  python scripts/view_rocker_bogie_3d.py --part differential
"""

import os
import sys
import argparse
import webbrowser
import open3d as o3d
import trimesh

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_DIR = os.path.join(PROJECT_ROOT, "3d_print_models", "rocker_bogie_and_wheels")
ASSEMBLY_GLB = os.path.join(MODELS_DIR, "rocker_bogie_suspension_assembly.glb")
VIEWER_HTML = os.path.join(MODELS_DIR, "view_rocker_bogie_3d.html")

PART_MAP = {
    "rocker_left": "01_rocker_arm_left.stl",
    "rocker_right": "02_rocker_arm_right.stl",
    "bogie_left": "03_bogie_arm_left.stl",
    "bogie_right": "04_bogie_arm_right.stl",
    "knuckle_fl": "05_front_left_steering_knuckle.stl",
    "knuckle_fr": "06_front_right_steering_knuckle.stl",
    "knuckle_bl": "07_back_left_steering_knuckle.stl",
    "knuckle_br": "08_back_right_steering_knuckle.stl",
    "differential": "09_differential_crossbeam.stl",
    "turnbuckle": "10_turnbuckle_linkage.stl",
    "wheel": "11_high_traction_wheel_treaded.stl",
    "rim": "12_wheel_rim_core.stl",
    "bushing": "13_rocker_bogie_pivot_bearing_bushing.stl",
}

def main():
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. Rocker-Bogie 3D Model Viewer")
    parser.add_argument("--browser", action="store_true", help="Open interactive Three.js viewer in default web browser")
    parser.add_argument("--part", type=str, default="assembly", choices=["assembly"] + list(PART_MAP.keys()),
                        help="Specific 3D printable part to inspect (default: full assembly)")
    args = parser.parse_args()

    if args.browser:
        if os.path.exists(VIEWER_HTML):
            print(f"[Viewer] Opening interactive 3D web viewer in browser: {VIEWER_HTML}")
            webbrowser.open(f"file:///{os.path.abspath(VIEWER_HTML).replace(os.sep, '/')}")
            return
        else:
            print(f"[Error] HTML viewer not found at {VIEWER_HTML}")
            return

    target_file = ASSEMBLY_GLB if args.part == "assembly" else os.path.join(MODELS_DIR, PART_MAP[args.part])

    if not os.path.exists(target_file):
        print(f"[Error] Model file not found at: {target_file}")
        return

    print("=" * 75)
    print("  M.I.N.E.R.S. - ROCKER-BOGIE & WHEELS 3D VIEWER")
    print(f"  Viewing: {os.path.basename(target_file)}")
    print("=" * 75)
    print("  Controls:")
    print("    - Left Mouse Drag:  Orbit / Rotate view")
    print("    - Right Mouse Drag: Pan camera")
    print("    - Mouse Scroll:     Zoom in / out")
    print("    - Key 'W':          Toggle wireframe")
    print("    - Key 'Q' or ESC:   Exit viewer")
    print("=" * 75)

    mesh = o3d.io.read_triangle_mesh(target_file, enable_post_processing=True)
    mesh.compute_vertex_normals()

    # Dynamic coordinate frame scale based on bounding box
    bbox = mesh.get_axis_aligned_bounding_box()
    extent = max(bbox.get_extent())
    coord_size = max(0.08, extent * 0.25)
    coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
        size=coord_size,
        origin=bbox.get_min_bound()
    )

    o3d.visualization.draw_geometries(
        [mesh, coord_frame],
        window_name=f"M.I.N.E.R.S. 3D Model - {os.path.basename(target_file)}",
        width=1280,
        height=800,
        left=100,
        top=100,
        mesh_show_wireframe=False,
        mesh_show_back_face=True,
    )

if __name__ == "__main__":
    main()
