r"""
M.I.N.E.R.S. Subterranean Rover Simulation
NVIDIA Isaac Lab 3.0 / Newton Physics Engine (newton_mjwarp)
Optimized for 16GB RAM + RTX 5050 GPU (8GB VRAM)

Execution:
    $env:UV_CACHE_DIR="E:\orzo\zuko-isaac-lab\.uv_cache"
    cd E:\orzo\zuko-isaac-lab\IsaacLab
    uv run python E:\miners\rover_simulation\scripts\simulate_rover.py --visualizer newton_gl
"""

import os
import sys
import time
import argparse
import numpy as np

# Force unbuffered output
sys.stdout.reconfigure(line_buffering=True)

# Add project root to sys.path
project_root = r"E:\miners\rover_simulation"
source_dir = os.path.join(project_root, "source")
for p in [project_root, source_dir]:
    if p not in sys.path:
        sys.path.insert(0, p)

import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from miners.robot.rover_config import RoverConfig
from miners.robot.rover import MinersRover


def parse_args():
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. Rover Simulation with Newton Physics")
    parser.add_argument("--visualizer", type=str, default="newton_gl", choices=["newton_gl", "none", "usd"],
                        help="Lightweight 3D visualizer backend (<300MB RAM)")
    parser.add_argument("--drive", type=str, default="forward", choices=["forward", "turn", "idle"],
                        help="Mobility drive mode: 'forward' (drive straight), 'turn' (skid-steer spin), 'idle' (parked)")
    parser.add_argument("--num_envs", type=int, default=1,
                        help="Number of parallel environments (1 for interactive debugging)")
    parser.add_argument("--device", type=str, default="cuda:0",
                        help="Compute device (cuda:0)")
    parser.add_argument("--duration", type=float, default=60.0,
                        help="Simulation run duration in seconds (0 for indefinite)")
    return parser.parse_args()


def main():
    args = parse_args()
    
    print("=" * 75)
    print("  M.I.N.E.R.S. DIGITAL TWIN SIMULATION")
    print("  Engine: NVIDIA Newton (newton_mjwarp) on CUDA")
    print(f"  Visualizer: {args.visualizer} | Envs: {args.num_envs} | Device: {args.device}")
    print("=" * 75)
    
    # 1. Initialize Warp on GPU
    wp.init()
    
    # 2. Configure Rover & ModelBuilder
    config = RoverConfig()
    builder = newton.ModelBuilder()
    
    # 3. Add Flat Ground Plane
    builder.add_ground_plane()
    
    # 4. Build Articulated 6-Wheel Rocker-Bogie Rover
    rover = MinersRover(config)
    spawn_z = 0.28  # Safe clearance above ground
    
    # Enforce strict quaternion convention: (0.0, 0.0, 0.0, 1.0)
    spawn_pos = wp.vec3(0.0, 0.0, spawn_z)
    rover.build(builder, spawn_pos=spawn_pos)
    
    print(f"\n[ModelBuilder] Bodies: {builder.body_count} | Shapes: {builder.shape_count} | Joints: {builder.joint_count}")
    print(f"[ModelBuilder] Wheel Links: {list(rover.wheel_ids.keys())}")
    
    # 5. Finalize Model & Solver
    model = builder.finalize(device=args.device)
    solver = SolverMuJoCo(model, nconmax=200)
    
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    state_in = model.state()
    state_out = model.state()
    control = model.control()
    
    # 5b. Configure Wheel Motor Drive Actuators
    # Map joint DOFs dynamically for the 6 Rocker-Bogie drive wheels and 4 corner steering servos
    qd_starts = model.joint_qd_start.numpy()
    wheel_names = ["lf", "lm", "lr", "rf", "rm", "rr"]
    wheel_dofs = [int(qd_starts[rover.wheel_joint_ids[f"wheel_{w}"]]) for w in wheel_names]
    left_wheel_dofs = wheel_dofs[:3]   # LF, LM, LR
    right_wheel_dofs = wheel_dofs[3:]  # RF, RM, RR

    steer_names = ["lf", "lr", "rf", "rr"]
    steer_dofs = [int(qd_starts[rover.steer_joint_ids[f"steer_{s}"]]) for s in steer_names]
    
    torque_val = 2.5  # 2.5 N*m smooth driving torque per wheel
    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)
    if args.drive == "forward":
        for dof in left_wheel_dofs + right_wheel_dofs:
            joint_f_np[dof] = torque_val
        print(f"\n[Drive Motor Controller] Mode: FORWARD | Applied Torque: +{torque_val} N*m on all 6 wheels")
    elif args.drive == "turn":
        # Universal Skid-Steer Rule: Opposite rotation for turning!
        # Turn Left: Left wheels rotate BACK (-), Right wheels rotate FRONT (+)
        for dof in left_wheel_dofs:
            joint_f_np[dof] = -torque_val
        for dof in right_wheel_dofs:
            joint_f_np[dof] = +torque_val

        # Corner steering servos converge inward (~40 deg)
        steer_target_angles = [-0.70, +0.70, +0.70, -0.70]
        kp_steer = 65.0
        for idx, dof in enumerate(steer_dofs):
            joint_f_np[dof] = kp_steer * steer_target_angles[idx]

        print(f"\n[Drive Motor Controller] Mode: SKID-STEER TURN (Universal Rule)")
        print(f"  Left Wheels (LF, LM, LR):  -{torque_val} N*m (BACK)")
        print(f"  Right Wheels (RF, RM, RR): +{torque_val} N*m (FRONT)")
        print(f"  Corner Steer Servos:       [-40°, +40°, +40°, -40°] (INWARD TANGENT)")
    else:
        print("\n[Drive Motor Controller] Mode: IDLE / PARKED (0.0 N*m)")
        
    control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device=args.device))
    
    sim_dt = 0.005  # 200 Hz discrete Euler physics step
    
    # 6. Initialize Visualizer
    viewer = None
    if args.visualizer == "newton_gl":
        from newton.viewer import ViewerGL
        viewer = ViewerGL(width=1280, height=720, vsync=True)
        viewer.set_model(model)
        
        # Ensure 100% two-sided visibility for CAD sheet metal & open space-frames
        for name, obj in viewer.objects.items():
            if hasattr(obj, "backface_culling"):
                obj.backface_culling = False
            if hasattr(obj, "mesh") and hasattr(obj.mesh, "backface_culling"):
                obj.mesh.backface_culling = False
                
        # Initial third-person camera focus
        viewer.set_camera(
            pos=wp.vec3(0.75, -0.90, 0.55),
            pitch=-22.0,
            yaw=130.0
        )
        print("\n[Visualizer] NewtonGL OpenGL viewport active (<300MB RAM budget).")
        print("[Visualizer] Controls: Left-drag = Orbit | Right-drag = Pan | Scroll = Zoom | ESC = Exit")
        
    print("\n[Simulation] Starting real-time physics stepping at 200 Hz (dt = 0.005s)...")
    
    step = 0
    t_start = time.perf_counter()
    sim_time = 0.0
    start_pos_x = 0.0
    
    try:
        while True:
            t_step_start = time.perf_counter()
            
            # Check visualizer exit
            if viewer is not None and not viewer.is_running():
                print("\n[Visualizer] Window closed by user.")
                break
                
            # Physics Step (Newton / MuJoCo Warp GPU)
            solver.step(state_in, state_out, control, contacts, sim_dt)
            state_in, state_out = state_out, state_in
            sim_time += sim_dt
            step += 1
            
            # Render frame with NewtonGL (Camera remains freely orbitable by user with mouse)
            if viewer is not None:
                viewer.begin_frame(sim_time)
                viewer.log_state(state_in)
                viewer.end_frame()
                
            # Periodic telemetry log (every 1.0s of sim time)
            if step % 200 == 0:
                body_q = state_in.body_q.numpy()
                c_pos = body_q[rover.chassis_id][:3]
                c_rot = body_q[rover.chassis_id][3:7]
                traveled = float(c_pos[0]) - start_pos_x
                speed = traveled / max(sim_time, 0.001)
                print(f"[t={sim_time:5.1f}s] Pos=(X={c_pos[0]:5.2f}m, Y={c_pos[1]:5.2f}m, Z={c_pos[2]:.3f}m) | Traveled={traveled:5.2f}m | AvgSpeed={speed:4.2f}m/s")
                
            # Check duration limit if set
            if args.duration > 0 and sim_time >= args.duration:
                print(f"\n[Simulation] Completed requested duration ({args.duration}s).")
                break
                
            # Real-Time Visualizer Pacing (Rule 4: pace simulation to real-time wall clock)
            t_step_elapsed = time.perf_counter() - t_step_start
            sleep_time = sim_dt - t_step_elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
                
    except KeyboardInterrupt:
        print("\n[Simulation] Stopped by user (Ctrl+C).")
    finally:
        if viewer is not None:
            viewer.close()
            
    wall_time = time.perf_counter() - t_start
    print(f"\n[Finished] Total simulated time: {sim_time:.2f}s ({step} steps in {wall_time:.2f}s wall time)")


if __name__ == "__main__":
    main()
