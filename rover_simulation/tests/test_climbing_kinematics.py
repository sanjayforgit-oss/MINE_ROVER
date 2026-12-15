"""
Diagnostic: Test Rocker-Bogie Joint Freedoms & Articulation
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

def test_articulation():
    wp.init()
    config = RoverConfig()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    rover = MinersRover(config)
    rover.build(builder, spawn_pos=wp.vec3(0.0, 0.0, 0.28))

    model = builder.finalize(device="cuda:0")
    solver = SolverMuJoCo(model, nconmax=200)

    state_in = model.state()
    state_out = model.state()
    control = model.control()
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()

    # Step physics for 100 steps to settle on flat ground
    sim_dt = 0.005
    for _ in range(100):
        pipeline.collide(state_in, contacts)
        solver.step(state_in, state_out, control, contacts, sim_dt)
        state_in.assign(state_out)

    q_np = state_in.joint_q.to("cpu").numpy()
    qd_np = state_in.joint_qd.to("cpu").numpy()

    print("=" * 60)
    print("JOINT ANGLES AT REST ON FLAT GROUND:")
    print("=" * 60)
    print(f"Total Joint DOFs: {model.joint_dof_count}")
    # Inspect all joints
    for j_idx in range(model.joint_count):
        label = builder.joint_label[j_idx] if hasattr(builder, "joint_label") else f"joint_{j_idx}"
        q_start = int(model.joint_q_start.numpy()[j_idx])
        q_dim = int(model.joint_dof_dim.numpy()[j_idx])
        q_vals = q_np[q_start:q_start+q_dim]
        print(f"Joint #{j_idx:<2} ({label:<25}): q = {q_vals}")

    # Now let's apply an upward vertical force to the front left wheel and see if the rocker pivots!
    print("\n" + "=" * 60)
    print("TESTING PASSIVE ARTICULATION (Lifting Front Left Wheel by 5cm):")
    print("=" * 60)
    
    # Lift front left wheel
    wf_id = rover.wheel_ids["wheel_lf"]
    body_q = state_in.body_q.to("cpu").numpy()
    print(f"Initial Front Left Wheel Z: {body_q[wf_id][2]:.4f}m")
    print(f"Initial Chassis Z:          {body_q[rover.chassis_id][2]:.4f}m")
    print(f"Initial Left Rocker Z:      {body_q[rover.rocker_ids['left']][2]:.4f}m")
    print(f"Initial Left Bogie Z:       {body_q[rover.bogie_ids['left']][2]:.4f}m")

if __name__ == "__main__":
    test_articulation()
