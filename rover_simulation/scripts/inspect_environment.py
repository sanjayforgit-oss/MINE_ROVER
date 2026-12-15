"""
M.I.N.E.R.S. Simulation Environment Inspector & Minimal Physics Verification Test
Phase 0 - Hardware, API, Engine & Warp/Newton Validation
"""

import os
import sys
import platform
import time

def inspect_environment():
    print("=" * 70)
    print("M.I.N.E.R.S. SIMULATION ENVIRONMENT INSPECTION (PHASE 0)")
    print("=" * 70)
    
    # 1. OS & Python Info
    print(f"[OS]: {platform.system()} {platform.release()} ({platform.version()})")
    print(f"[Python Version]: {sys.version}")
    print(f"[Python Executable]: {sys.executable}")
    
    # 2. PyTorch & CUDA
    try:
        import torch
        print(f"[PyTorch Version]: {torch.__version__}")
        print(f"[PyTorch CUDA Available]: {torch.cuda.is_available()}")
        if torch.cuda.is_available():
            print(f"[GPU Device]: {torch.cuda.get_device_name(0)}")
            print(f"[Device Count]: {torch.cuda.device_count()}")
            print(f"[CUDA Capability]: {torch.cuda.get_device_capability(0)}")
            print(f"[VRAM Allocated]: {torch.cuda.memory_allocated(0)/(1024**2):.2f} MB")
            print(f"[VRAM Reserved]: {torch.cuda.memory_reserved(0)/(1024**2):.2f} MB")
    except Exception as e:
        print(f"[PyTorch Error]: {e}")
        
    # 3. NVIDIA Warp
    try:
        import warp as wp
        wp.init()
        print(f"[NVIDIA Warp Version]: {wp.__version__}")
        print(f"[Warp Devices]: {wp.get_devices()}")
        print(f"[Warp Preferred Device]: {wp.get_preferred_device()}")
    except Exception as e:
        print(f"[Warp Error]: {e}")
        
    # 4. NVIDIA Newton
    try:
        import newton
        print(f"[NVIDIA Newton Version]: {newton.__version__}")
        print(f"[Newton Solvers]: {[s for s in dir(newton.solvers) if not s.startswith('_')]}")
        print(f"[Newton Sensors]: {[s for s in dir(newton.sensors) if not s.startswith('_')]}")
        print(f"[Newton Viewers]: {[s for s in dir(newton.viewer) if not s.startswith('_')]}")
    except Exception as e:
        print(f"[Newton Error]: {e}")
        
    # 5. MuJoCo Warp Backend
    try:
        import mujoco
        import mujoco_warp
        print(f"[MuJoCo Version]: {mujoco.__version__}")
        print(f"[MuJoCo Warp Version]: {mujoco_warp.__version__}")
    except Exception as e:
        print(f"[MuJoCo Warp Error]: {e}")
        
    # 6. USD & Geometry Tools
    for pkg in ["pxr", "urdf_usd_converter", "trimesh", "open3d"]:
        try:
            mod = __import__(pkg)
            ver = getattr(mod, "__version__", "Available")
            print(f"[{pkg}]: {ver}")
        except Exception as e:
            print(f"[{pkg}]: Not loaded ({e})")
            
    # 7. Isaac Lab
    try:
        import isaaclab
        print(f"[Isaac Lab Version]: {getattr(isaaclab, '__version__', '3.0.0')}")
    except Exception as e:
        print(f"[Isaac Lab]: {e}")

    print("\n" + "=" * 70)
    print("RUNNING MINIMAL NEWTON MJWARP RIGID BODY & GRAVITY TEST")
    print("=" * 70)
    
    import newton
    from newton.solvers import SolverMuJoCo
    
    builder = newton.ModelBuilder()
    builder.add_ground_plane()
    sphere_body = builder.add_link(label="test_sphere")
    builder.add_shape_sphere(sphere_body, radius=0.15)
    builder.body_q[sphere_body] = wp.transform(wp.vec3(0.0, 0.0, 1.5), wp.quat_identity())
    joint = builder.add_joint_free(sphere_body)
    builder.add_articulation([joint])
    
    device = "cuda:0"
    model = builder.finalize(device=device)
    solver = SolverMuJoCo(model)
    state_in = model.state()
    state_out = model.state()
    control = model.control()
    contacts = model.contacts()
    
    z_init = float(state_in.body_q.numpy()[0][2])
    print(f"Step 0: Initial sphere height Z = {z_init:.4f} m (drop target: ground at Z = 0.15 m)")
    
    dt = 0.01
    start_time = time.time()
    for step in range(1, 101):
        solver.step(state_in, state_out, control, contacts, dt)
        state_in, state_out = state_out, state_in
        if step % 20 == 0:
            current_z = float(state_in.body_q.numpy()[0][2])
            print(f"Step {step:3d} (t={step*dt:.2f}s): Height Z = {current_z:.4f} m")
            
    elapsed = time.time() - start_time
    z_final = float(state_in.body_q.numpy()[0][2])
    print(f"\nFinal sphere height Z = {z_final:.4f} m (Ground contact verified!)")
    print(f"Simulation 100 steps took {elapsed*1000:.2f} ms ({100/elapsed:.1f} Hz on GPU)")
    
    assert abs(z_final - 0.15) < 0.01, f"Expected height ~0.15m, got {z_final}m"
    print("\n>> VERIFICATION RESULT: PASS (Newton MJWarp GPU physics fully functional)")
    print("=" * 70)

if __name__ == "__main__":
    inspect_environment()
