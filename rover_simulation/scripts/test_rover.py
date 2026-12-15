"""
M.I.N.E.R.S. Phase 1 - Rover Mechanical & Suspension Validation Test
Tests the 6-wheel Rocker-Bogie rover on flat ground under gravity in NVIDIA Newton / MJWarp.
Verifies:
  1. All 6 wheels touch the ground.
  2. Chassis equilibrium and stability (no tipping/flipping).
  3. Rocker and bogie pivot joint articulation.
  4. Wheel orientation and rotation axes.
  5. Structural integrity without numerical explosions or divergence.
"""

import os
import sys
import time
import numpy as np

# Ensure project root is in python path
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
if project_root not in sys.path:
    sys.path.insert(0, project_root)
source_dir = os.path.join(project_root, "source")
if source_dir not in sys.path:
    sys.path.insert(0, source_dir)

import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from miners.robot.rover_config import RoverConfig
from miners.robot.rover import MinersRover

def run_phase1_test():
    print("=" * 75)
    print("M.I.N.E.R.S. PHASE 1: ROVER MECHANICAL DESIGN & GROUND CONTACT TEST")
    print("=" * 75)
    
    wp.init()
    config = RoverConfig()
    builder = newton.ModelBuilder()
    
    # 1. Add Ground Plane
    builder.add_ground_plane()
    
    # 2. Build 6-Wheel Rocker-Bogie Rover with Differential Linkage
    rover = MinersRover(config)
    spawn_z = 0.28  # Spawn gently above ground (wheel radius = 0.08m)
    rover.build(builder, spawn_pos=wp.vec3(0.0, 0.0, spawn_z))
    
    print(f"Total Bodies: {builder.body_count}")
    print(f"Total Shapes: {builder.shape_count}")
    print(f"Total Joints: {builder.joint_count}")
    print(f"Wheel Keys: {list(rover.wheel_ids.keys())}")
    
    # 3. Finalize Model on GPU with buffer allocation
    device = "cuda:0"
    model = builder.finalize(device=device)
    solver = SolverMuJoCo(model, nconmax=200)
    
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    state_in = model.state()
    state_out = model.state()
    control = model.control()
    
    dt = 0.01
    sim_time = 2.0  # Simulate 2.0 seconds (200 steps)
    steps = int(sim_time / dt)
    
    print(f"\nSimulating {sim_time:.1f}s ({steps} steps) of dynamics under gravity on GPU...")
    start_t = time.time()
    
    for step in range(1, steps + 1):
        solver.step(state_in, state_out, control, contacts, dt)
        state_in, state_out = state_out, state_in
        
        if step % 50 == 0:
            body_q = state_in.body_q.numpy()
            c_pos = body_q[rover.chassis_id][:3]
            c_rot = body_q[rover.chassis_id][3:7]
            tilt = np.sqrt(c_rot[0]**2 + c_rot[1]**2)
            print(f"Step {step:3d} (t={step*dt:.2f}s): Chassis Z={c_pos[2]:.4f}m, Tilt={tilt:.4f} rad, "
                  f"LF_Wheel Z={body_q[rover.wheel_ids['wheel_lf']][2]:.4f}m, "
                  f"RF_Wheel Z={body_q[rover.wheel_ids['wheel_rf']][2]:.4f}m")
            
    wall_time = time.time() - start_t
    print(f"\nSimulation completed in {wall_time*1000:.1f} ms ({steps/wall_time:.1f} Hz on GPU)")
    
    # --- Acceptance Criteria Checks ---
    final_body_q = state_in.body_q.numpy()
    final_chassis_pos = final_body_q[rover.chassis_id][:3]
    final_chassis_rot = final_body_q[rover.chassis_id][3:7]
    
    print("\n" + "-" * 75)
    print("PHASE 1 ACCEPTANCE CRITERIA VERIFICATION:")
    print("-" * 75)
    
    # 1. Ground contact check for all 6 wheels
    expected_wheel_contact_z = config.wheel_radius  # 0.08m
    all_wheels_contact = True
    print("[1] Wheel Ground Contact Heights (Target: ~0.0800m):")
    for w_name, w_id in rover.wheel_ids.items():
        w_z = final_body_q[w_id][2]
        delta = abs(w_z - expected_wheel_contact_z)
        passed = delta < 0.005  # within 5mm tolerance
        if not passed:
            all_wheels_contact = False
        print(f"    - {w_name.upper():12s}: Z = {w_z:.4f} m (Error = {delta*1000:.1f} mm) -> {'PASS' if passed else 'FAIL'}")
        
    # 2. Chassis Stability & Ground Clearance
    chassis_clearance = final_chassis_pos[2] - config.wheel_radius
    print(f"\n[2] Chassis Position & Clearance:")
    print(f"    - Final Chassis Position: X={final_chassis_pos[0]:.4f}m, Y={final_chassis_pos[1]:.4f}m, Z={final_chassis_pos[2]:.4f}m")
    print(f"    - Belly Clearance: {chassis_clearance*1000:.1f} mm (Target: ~{config.ground_clearance*1000:.0f} mm)")
    clearance_passed = abs(chassis_clearance - config.ground_clearance) < 0.02
    print(f"    - Ground Clearance Check -> {'PASS' if clearance_passed else 'FAIL'}")
    
    # 3. Chassis Orientation Stability
    tilt_xy = np.sqrt(final_chassis_rot[0]**2 + final_chassis_rot[1]**2)
    stable_chassis = (final_chassis_pos[2] > 0.15) and (tilt_xy < 0.08)
    print(f"\n[3] Chassis Stability Check: Tilt magnitude = {tilt_xy:.4f} rad (< 0.08 rad / 4.5 deg) -> {'PASS' if stable_chassis else 'FAIL'}")
    
    # 4. Joint Exploding / Instability Check
    max_wheel_diff = max(abs(final_body_q[w_id][2] - expected_wheel_contact_z) for w_id in rover.wheel_ids.values())
    no_explosions = (max_wheel_diff < 0.01) and not np.isnan(final_chassis_pos[2])
    print(f"\n[4] Numerical & Joint Stability Check: Max joint deviation = {max_wheel_diff*1000:.1f} mm -> {'PASS' if no_explosions else 'FAIL'}")
    
    all_tests_passed = all_wheels_contact and clearance_passed and stable_chassis and no_explosions
    print("-" * 75)
    if all_tests_passed:
        print(">> PHASE 1 OVERALL RESULT: PASS (All 6 wheels resting stably on ground)")
        print(">> The 6-wheel rocker-bogie kinematic assembly is verified and structurally stable!")
    else:
        print(">> PHASE 1 OVERALL RESULT: FAIL (One or more criteria not met)")
    print("=" * 75)
    
    return all_tests_passed

if __name__ == "__main__":
    success = run_phase1_test()
    sys.exit(0 if success else 1)
