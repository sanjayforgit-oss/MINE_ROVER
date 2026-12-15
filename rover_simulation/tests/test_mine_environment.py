"""
Test Subterranean Mine Environment
"""

import sys
from pathlib import Path
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

import numpy as np
import warp as wp
import newton
from source.miners.environment.mine_environment import SubterraneanMineEnvironment
from source.miners.sensors.lidar import SimulatedLiDAR

def test_mine_env():
    print("=" * 65)
    print("TESTING SUBTERRANEAN MINE ENVIRONMENT & HAZARDS")
    print("=" * 65)

    wp.init()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    env = SubterraneanMineEnvironment(tunnel_length=25.0, tunnel_width=3.2)
    env.build_in_newton(builder)

    print(f"[ModelBuilder] Shapes after adding mine environment: {builder.shape_count}")
    assert builder.shape_count > 15, "Mine walls and boulders should add multiple shapes"

    # 1. Test LiDAR Obstacle Raycasting
    lidar = SimulatedLiDAR()
    obstacles = env.get_lidar_obstacles()
    print(f"[LiDAR] Registered {len(obstacles)} obstacle elements (walls, boulders, face, target)")

    # Sample at starting pose (0, 0)
    chassis_quat = np.array([0.0, 0.0, 0.0, 1.0])
    scan_data = lidar.scan(current_time=0.1, chassis_pos=np.array([0.0, 0.0, 0.2]), chassis_quat=chassis_quat, obstacles=obstacles)
    ranges = scan_data["ranges"]
    
    # Left wall is at y = +1.6m -> 90 deg ray (index 90) should be ~1.6m
    left_ray = ranges[90]
    # Right wall is at y = -1.6m -> -90 deg ray (index 270) should be ~1.6m
    right_ray = ranges[270]
    # Forward ray at index 180 should detect boulder 1 (at x=4.2, y=-0.45, hx=0.35 -> distance ~ 3.85m) or see forward
    fwd_ray = ranges[180]

    print(f"[LiDAR Scan at Origin] Left Wall: {left_ray:.2f}m | Right Wall: {right_ray:.2f}m | Forward: {fwd_ray:.2f}m")
    assert abs(left_ray - 1.6) < 0.25, f"Expected left wall ~1.6m, got {left_ray}"
    assert abs(right_ray - 1.6) < 0.25, f"Expected right wall ~1.6m, got {right_ray}"

    # 2. Test Environmental Hazards Sampling
    # Entrance (x=1.0m)
    h_entrance = env.sample_environmental_hazards(1.0, 0.0)
    assert h_entrance["o2_pct"] == 20.9
    assert h_entrance["methane_lel_pct"] == 0.0
    assert not h_entrance["water_detected"]

    # Sump (x=10.0m)
    h_sump = env.sample_environmental_hazards(10.0, 0.0)
    assert h_sump["water_detected"], "Must detect water in sump area"
    print(f"[Hazard Test at Sump x=10m] Water Detected: {h_sump['water_detected']}")

    # Deep tunnel head (x=20.0m)
    h_deep = env.sample_environmental_hazards(20.0, 0.0)
    assert h_deep["o2_pct"] < 19.5, "O2 must be depleted in deep tunnel"
    assert h_deep["methane_lel_pct"] > 10.0, "Methane must be elevated"
    print(f"[Hazard Test at Mine Face x=20m] O2: {h_deep['o2_pct']:.1f}% | Methane: {h_deep['methane_lel_pct']:.1f}% LEL")

    print("\nAll Subterranean Mine Environment tests PASSED successfully!")

if __name__ == "__main__":
    test_mine_env()
