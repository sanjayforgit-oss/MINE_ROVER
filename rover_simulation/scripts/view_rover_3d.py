"""
M.I.N.E.R.S. - NASA JPL Open Source Rover 3D Desktop Viewer
Opens a standalone interactive 3D window using Open3D (No Isaac Sim required).
Controls:
  - Left Mouse Drag: Rotate / Orbit
  - Right Mouse Drag / Shift + Left Drag: Pan
  - Mouse Scroll Wheel: Zoom in / Zoom out
  - Key 'R': Reset view
  - Key 'W': Toggle wireframe mode
  - Key 'Q' or ESC: Close window
"""

import os
import sys
import open3d as o3d

def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)
    model_path = os.path.join(project_root, "assets", "rover", "miners_nasa_osr.glb")
    
    if not os.path.exists(model_path):
        print(f"Error: Model file not found at {model_path}")
        return
        
    print("=" * 70)
    print("OPENING M.I.N.E.R.S. - NASA JPL ROVER 3D WINDOW")
    print("=" * 70)
    print("Controls:")
    print("  - Left Mouse Drag:  Rotate / Orbit 3D camera")
    print("  - Right Mouse Drag: Pan across rover")
    print("  - Scroll Wheel:     Zoom in / Zoom out")
    print("  - Press 'W':        Toggle wireframe")
    print("  - Press 'Q' or ESC: Exit")
    print("=" * 70)
    
    mesh = o3d.io.read_triangle_mesh(model_path, enable_post_processing=True)
    mesh.compute_vertex_normals()
    
    # Coordinate frame (X: Red, Y: Green, Z: Blue)
    coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.15, origin=[0, 0, -0.16])
    
    o3d.visualization.draw_geometries(
        [mesh, coord_frame],
        window_name="M.I.N.E.R.S. - NASA JPL Open Source Rover 3D Model",
        width=1280,
        height=800,
        left=100,
        top=100,
        mesh_show_wireframe=False,
        mesh_show_back_face=True
    )
    print("Viewer closed.")

if __name__ == "__main__":
    main()
