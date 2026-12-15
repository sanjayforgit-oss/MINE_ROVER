"""
M.I.N.E.R.S. - 3D Telescopic Gas Sensor Mast Desktop & Browser Viewer
Interactive 3D viewer for inspecting the Telescopic Mast assembly in retracted
(LiDAR-safe) and extended (gas-profiling) positions, individual 3D printable
parts, and the full rover assembly.

Usage:
  # View retracted mast (LiDAR safe):
  python scripts/view_telescopic_mast_3d.py

  # View extended mast (high reach gas sampling):
  python scripts/view_telescopic_mast_3d.py --extended

  # View full rover with telescopic mast & LiDAR:
  python scripts/view_telescopic_mast_3d.py --rover

  # Open interactive real-time animated web viewer:
  python scripts/view_telescopic_mast_3d.py --browser

  # Inspect specific printable parts:
  python scripts/view_telescopic_mast_3d.py --part base
  python scripts/view_telescopic_mast_3d.py --part slider
  python scripts/view_telescopic_mast_3d.py --part mast
  python scripts/view_telescopic_mast_3d.py --part sensor_pod
  python scripts/view_telescopic_mast_3d.py --part bracket
  python scripts/view_telescopic_mast_3d.py --part coupler
"""

import os
import sys
import argparse
import webbrowser
import open3d as o3d

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_DIR = os.path.join(PROJECT_ROOT, "3d_print_models", "telescopic_sensor_mast")
RETRACTED_GLB = os.path.join(MODELS_DIR, "assembled_telescopic_mast_retracted.glb")
EXTENDED_GLB = os.path.join(MODELS_DIR, "assembled_telescopic_mast_extended.glb")
ROVER_GLB = os.path.join(MODELS_DIR, "full_miners_rover_with_telescopic_mast.glb")
VIEWER_HTML = os.path.join(MODELS_DIR, "view_telescopic_mast_3d.html")

PART_MAP = {
    "base": "01_stage_1_outer_base_housing.stl",
    "slider": "02_stage_2_intermediate_slider.stl",
    "mast": "03_stage_3_top_extension_mast.stl",
    "sensor_pod": "04_aerated_sensor_pod_head.stl",
    "bracket": "05_chassis_deck_mount_bracket.stl",
    "coupler": "06_leadscrew_actuator_coupler.stl",
}

def main():
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. Telescopic Sensor Mast 3D Viewer")
    parser.add_argument("--browser", action="store_true", help="Open interactive Three.js viewer in browser")
    parser.add_argument("--extended", action="store_true", help="View fully extended mast (gas profiling state)")
    parser.add_argument("--rover", action="store_true", help="View full rover with telescopic mast installed")
    parser.add_argument("--part", type=str, default=None, choices=list(PART_MAP.keys()),
                        help="Specific 3D printable part to inspect")
    args = parser.parse_args()

    if args.browser:
        if os.path.exists(VIEWER_HTML):
            print(f"[Viewer] Opening interactive 3D web viewer in browser: {VIEWER_HTML}")
            webbrowser.open(f"file:///{os.path.abspath(VIEWER_HTML).replace(os.sep, '/')}")
            return
        else:
            print(f"[Error] HTML viewer not found at {VIEWER_HTML}")
            return

    if args.part:
        target_file = os.path.join(MODELS_DIR, PART_MAP[args.part])
        desc = f"Printable Part: {PART_MAP[args.part]}"
    elif args.rover:
        target_file = ROVER_GLB
        desc = "Full M.I.N.E.R.S. Rover with Telescopic Mast & LiDAR"
    elif args.extended:
        target_file = EXTENDED_GLB
        desc = "Assembled Telescopic Mast - EXTENDED State (Roof Gas Profiling)"
    else:
        target_file = RETRACTED_GLB
        desc = "Assembled Telescopic Mast - RETRACTED State (LiDAR Safe)"

    if not os.path.exists(target_file):
        print(f"[Error] Model file not found at: {target_file}")
        return

    print("=" * 75)
    print("  M.I.N.E.R.S. - TELESCOPIC GAS SENSOR MAST 3D VIEWER")
    print(f"  Viewing: {desc}")
    print(f"  File: {target_file}")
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

    bbox = mesh.get_axis_aligned_bounding_box()
    extent = max(bbox.get_extent())
    coord_size = max(0.05, extent * 0.25)
    coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
        size=coord_size,
        origin=bbox.get_min_bound()
    )

    o3d.visualization.draw_geometries(
        [mesh, coord_frame],
        window_name=f"M.I.N.E.R.S. 3D Model - {desc}",
        width=1280,
        height=800,
        left=100,
        top=100
    )

if __name__ == "__main__":
    main()
