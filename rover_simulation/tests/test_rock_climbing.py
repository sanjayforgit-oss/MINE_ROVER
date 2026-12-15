"""
Test Rocker-Bogie Obstacle Climbing with Real Rock Geometry
"""

import sys
from pathlib import Path
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

import numpy as np
import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from source.miners.robot.rover_config import RoverConfig
from source.miners.robot.rover import MinersRover

def test_climb():
    wp.init()
    config = RoverConfig()
    
    # 1. Reduce joint damping to realistic low-friction bearing values
    config.rocker_pivot_damping = 0.05
    config.bogie_pivot_damping = 0.05
    # 2. Increase articulation limits to allow full 45 degree travel
    config.rocker_limit_lower = -0.78  # -45 deg
    config.rocker_limit_upper = 0.78   # +45 deg
    config.bogie_limit_lower = -0.78   # -45 deg
    config.bogie_limit_upper = 0.78    # +45 deg
    
    # 3. 150mm tire diameter (75mm radius)
    config.wheel_radius = 0.075
    config.wheel_friction = 1.4

    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    # Add a realistic beveled mine rock at x = 1.2m
    # Base slab (height 4cm) + Top slab (height 4cm, stepped back) creating natural rock step
    sid1 = builder.add_shape_box(
        body=-1,
        xform=wp.transform(wp.vec3(1.10, 0.0, 0.020), wp.quat_identity()),
        hx=0.25, hy=0.60, hz=0.020,
        color=wp.vec3(0.40, 0.35, 0.30),
        label="rock_base_step"
    )
    builder.shape_material_mu[sid1] = 1.2

    sid2 = builder.add_shape_box(
        body=-1,
        xform=wp.transform(wp.vec3(1.22, 0.0, 0.050), wp.quat_identity()),
        hx=0.18, hy=0.55, hz=0.015,
        color=wp.vec3(0.45, 0.40, 0.35),
        label="rock_top_step"
    )
    builder.shape_material_mu[sid2] = 1.2

    rover = MinersRover(config)
    rover.build(builder, spawn_pos=wp.vec3(0.0, 0.0, 0.28))

    model = builder.finalize(device="cuda:0")
    solver = SolverMuJoCo(model, nconmax=250)

    state_in = model.state()
    state_out = model.state()
    control = model.control()
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()

    # Apply 4.0 N*m forward torque on all 6 wheels
    wheel_dofs = [7, 9, 10, 12, 14, 15]
    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)
    for dof in wheel_dofs:
        joint_f_np[dof] = 4.0
    control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device="cuda:0"))

    sim_dt = 0.005
    # Simulate for 3.0s (600 steps)
    start_x = 0.0
    front_wheel_z_history = []
    chassis_z_history = []

    wf_l = rover.wheel_ids["wheel_lf"]
    chassis_id = rover.chassis_id

    print("Simulating 6-wheel rover climbing rock obstacle...")
    for step in range(600):
        t = step * sim_dt
        pipeline.collide(state_in, contacts)
        solver.step(state_in, state_out, control, contacts, sim_dt)
        state_in.assign(state_out)

        body_q = state_in.body_q.to("cpu").numpy()
        c_pos = body_q[chassis_id][:3]
        wf_pos = body_q[wf_l][:3]

        if step % 20 == 0:
            front_wheel_z_history.append(float(wf_pos[2]))
            chassis_z_history.append(float(c_pos[2]))

        if step % 100 == 0:
            print(f"T={t:.2f}s | PosX={c_pos[0]:.2f}m | FrontWheelZ={wf_pos[2]:.3f}m | ChassisZ={c_pos[2]:.3f}m")

    max_fw_z = max(front_wheel_z_history)
    initial_fw_z = front_wheel_z_history[0]
    lift = max_fw_z - initial_fw_z
    final_x = c_pos[0]

    print("\n" + "=" * 60)
    print("CLIMBING RESULTS:")
    print("=" * 60)
    print(f"Initial Front Wheel Z: {initial_fw_z:.3f}m")
    print(f"Peak Front Wheel Z:    {max_fw_z:.3f}m (LIFT = {lift*100:.1f} cm)")
    print(f"Final Chassis Pos X:   {final_x:.2f}m (Traveled across the obstacle)")
    
    assert lift > 0.04, f"Front wheel must lift over the rock! Lifted: {lift:.3f}m"
    assert final_x > 1.30, f"Rover must cross the rock! Final X: {final_x:.2f}m"
    print("SUCCESS: The rocker articulated and the rover climbed over the obstacle!")

if __name__ == "__main__":
    test_climb()
