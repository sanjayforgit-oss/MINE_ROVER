r"""
M.I.N.E.R.S. 3D Model Desktop Viewer
Launches the native Newton OpenGL 3D viewer (newton_gl) to inspect the 6-wheel Rocker-Bogie rover.

Execution:
    $env:UV_CACHE_DIR="E:\orzo\zuko-isaac-lab\.uv_cache"
    cd E:\orzo\zuko-isaac-lab\IsaacLab
    uv run python E:\miners\rover_simulation\scripts\view_rover.py --visualizer newton_gl
"""

from simulate_rover import main

if __name__ == "__main__":
    main()
