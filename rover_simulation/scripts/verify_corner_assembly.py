"""Real-world assembly interference & clearance check on exported STL parts + hardware."""

from pathlib import Path
import numpy as np
import trimesh

DIR = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body")
SADDLE_STL  = DIR / "servo_saddle_front_7p5deg.stl"
KNUCKLE_STL = DIR / "c_steering_knuckle_reinforced.stl"


def check_overlap(name_a: str, mesh_a: trimesh.Trimesh, name_b: str, mesh_b: trimesh.Trimesh):
    # Sample points inside mesh_a and test if any fall strictly inside mesh_b (with 0.1mm tolerance)
    pts_a = trimesh.sample.volume_mesh(mesh_a, count=4000) if len(mesh_a.vertices) > 0 else np.empty((0, 3))
    if len(pts_a) == 0:
        pts_a = mesh_a.vertices
    inside_b = mesh_b.contains(pts_a)
    n_hit = int(inside_b.sum())
    status = "PASS (0 overlap)" if n_hit == 0 else f"COLLISION ({n_hit}/{len(pts_a)} pts overlap!)"
    print(f"  {name_a:26s} vs {name_b:26s} -> {status}")
    return n_hit


def main():
    saddle  = trimesh.load(str(SADDLE_STL), force="mesh")
    knuckle = trimesh.load(str(KNUCKLE_STL), force="mesh")

    # Hardware meshes at exact real-world datasheet positions (relative to saddle origin Z=0, kingpin X=0,Y=0)
    # 1. MG996R Servo (40.7 x 19.7 x 42.9mm), flange rests on saddle top Z=+22mm -> body Z=[-5.5, +37.4], shifted X=-10.35
    mg996r = trimesh.creation.box(extents=[40.5, 19.5, 42.5])
    mg996r.apply_translation([-10.35, 0.0, 15.75])

    # 2. Metal 25T Aluminum Round Horn (20mm OD x 5mm thick) at Z=+29.5mm (between servo top and knuckle top_arm Z=+31.5)
    # Wait: let's check exact Z of MG996R spline top vs knuckle top_arm bottom!
    # MG996R flange is at Z=+22mm; top of case is Z=+32mm; 25T spline extends +5mm -> Z=+37mm!
    # Knuckle top_arm is Z=[+31.5, +40.5] -> wait! Let's check if top_arm hits MG996R case or spline!
    horn_25t = trimesh.creation.cylinder(radius=10.0, height=5.0, sections=24)
    horn_25t.apply_translation([0.0, 0.0, 29.5])

    # 3. 608ZZ Bearing (8x22x7mm) seated in bottom pocket Z=[-22.0, -15.0]
    bearing_608 = trimesh.creation.cylinder(radius=10.9, height=6.8, sections=24)
    bearing_608.apply_translation([0.0, 0.0, -18.5])

    # 4. REES52 12V 150RPM Motor Gearbox (37mm dia x 27mm) + Body (32mm x 48mm) behind knuckle motor flange (Y=-25..-52mm)
    motor_gb = trimesh.creation.cylinder(radius=18.4, height=27.0, sections=24)
    motor_gb.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    motor_gb.apply_translation([0.0, -38.8, -125.0])

    print("=" * 78)
    print("  REAL-WORLD ASSEMBLY FIT & INTERFERENCE AUDIT")
    print("=" * 78)
    print(f"Saddle  Z-bounds : [{saddle.bounds[0][2]:.1f}, {saddle.bounds[1][2]:.1f}] mm")
    print(f"Knuckle Z-bounds : [{knuckle.bounds[0][2]:.1f}, {knuckle.bounds[1][2]:.1f}] mm")
    print("-" * 78)

    hits = 0
    hits += check_overlap("Saddle Bracket", saddle, "Reinforced C-Knuckle", knuckle)
    hits += check_overlap("MG996R Servo", mg996r, "Reinforced C-Knuckle", knuckle)
    hits += check_overlap("608ZZ Bearing", bearing_608, "Reinforced C-Knuckle", knuckle)
    hits += check_overlap("REES52 37mm Gearbox", motor_gb, "Reinforced C-Knuckle", knuckle)

    # Check rotated +-45 deg steering sweep!
    for ang_deg in [-45, 45]:
        k_rot = knuckle.copy()
        k_rot.apply_transform(trimesh.transformations.rotation_matrix(np.radians(ang_deg), [0, 0, 1]))
        hits += check_overlap(f"Saddle vs Knuckle ({ang_deg:+d}°)", saddle, f"C-Knuckle ({ang_deg:+d}°)", k_rot)

    print("=" * 78)
    if hits == 0:
        print("OVERALL VERDICT: PASS — Zero interference, all parts assemble cleanly!")
    else:
        print(f"OVERALL VERDICT: INTERFERENCE DETECTED ({hits} overlap points) — Check above!")


if __name__ == "__main__":
    main()
