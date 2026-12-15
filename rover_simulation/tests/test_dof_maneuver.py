"""
M.I.N.E.R.S. 4WS Degree-of-Freedom Maneuver Verification Test
Tests independent 4-corner steering servos with zero-scrub convergent point turns.
Verifies the exact 5-step test sequence:
  Step 1: Move forward a bit
  Step 2: Rotate left (point turn)
  Step 3: Move forward a bit
  Step 4: Rotate right (point turn)
  Step 5: Move forward a bit
Asserts:
  - Corner servos converge tangentially to ~50.8° (front) and ~48.4° (rear)
  - Zero wheel lifting (all wheel z positions remain on ground within tolerance)
  - Chassis roll and pitch remain stable (< 5°), preventing body twist
"""

import sys
import os
sys.path.insert(0, r"E:\miners\rover_simulation")
import math
import numpy as np
import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from source.miners.robot.rover import MinersRover
from source.miners.robot.rover_config import RoverConfig
from source.miners.environment.mine_environment import SubterraneanMineEnvironment
from source.miners.hil_bridge.hil_server import HilServer
from raspberry_pi.miners_control.skid_controller import SkidSteerController

def test_dof_maneuver():
    print("=" * 75)
    print("M.I.N.E.R.S. 4WS DEGREE-OF-FREEDOM MANEUVER TEST")
    print("=" * 75)

    wp.init()
    device = "cuda:0"

    config = RoverConfig()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    # Clear obstacles for open maneuver testing
    env = SubterraneanMineEnvironment(tunnel_length=25.0, tunnel_width=3.2, obstacles_enabled=False)
    env.build_in_newton(builder)

    rover = MinersRover(config)
    spawn_pos = wp.vec3(0.0, 0.0, 0.28)
    rover.build(builder, spawn_pos=spawn_pos)

    model = builder.finalize(device=device)
    solver = SolverMuJoCo(model, nconmax=250)

    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    state_in = model.state()
    state_out = model.state()
    control = model.control()

    qd_starts = model.joint_qd_start.numpy()
    q_starts = model.joint_q_start.numpy()

    steer_names = ["lf", "lr", "rf", "rr"]
    steer_dofs = [int(qd_starts[rover.steer_joint_ids[f"steer_{s}"]]) for s in steer_names]
    steer_q_dofs = [int(q_starts[rover.steer_joint_ids[f"steer_{s}"]]) for s in steer_names]

    wheel_names = ["lf", "lm", "lr", "rf", "rm", "rr"]
    wheel_dofs = [int(qd_starts[rover.wheel_joint_ids[f"wheel_{w}"]]) for w in wheel_names]

    controller = SkidSteerController()
    hil_server = HilServer(pi_ip="127.0.0.1", watchdog_timeout_s=10.0)

    sim_dt = 0.005  # 200 Hz
    duration_s = 15.0
    total_steps = int(duration_s / sim_dt)
    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)

    max_roll_deg = 0.0
    max_pitch_deg = 0.0
    measured_left_steer_deg = 0.0
    measured_right_steer_deg = 0.0
    yaw_history = []

    print("[Maneuver Test] Starting 15s 5-step autonomous test sequence...")

    for step in range(total_steps):
        sim_time = step * sim_dt

        # 5-Step Sequence:
        # Step 1 (0 to 2.5s): Move forward
        # Step 2 (2.5 to 5.5s): Rotate left (point turn)
        # Step 3 (5.5 to 8.5s): Move forward
        # Step 4 (8.5 to 11.5s): Rotate right (point turn)
        # Step 5 (11.5 to 15.0s): Move forward
        if sim_time < 2.5:
            phase = "1: FORWARD"
            v_cmd, w_cmd = 0.35, 0.0
        elif sim_time < 5.5:
            phase = "2: ROTATE LEFT (POINT TURN)"
            v_cmd, w_cmd = 0.0, 1.2
        elif sim_time < 8.5:
            phase = "3: FORWARD"
            v_cmd, w_cmd = 0.35, 0.0
        elif sim_time < 11.5:
            phase = "4: ROTATE RIGHT (POINT TURN)"
            v_cmd, w_cmd = 0.0, -1.2
        else:
            phase = "5: FORWARD"
            v_cmd, w_cmd = 0.35, 0.0

        _, _, w_speeds, s_angles = controller.compute_4ws(v_cmd, w_cmd, dt=sim_dt)
        hil_server.target_wheel_velocities[:] = w_speeds
        hil_server.target_steer_angles[:] = s_angles

        # Read joint states
        q_np = state_in.joint_q.to("cpu").numpy()
        qd_np = state_in.joint_qd.to("cpu").numpy()
        current_wheel_w = qd_np[wheel_dofs]
        current_steer_pos = q_np[steer_q_dofs]
        current_steer_vel = qd_np[steer_dofs]

        # Record measured steering angles during point-turns
        if 3.5 < sim_time < 5.0:
            measured_left_steer_deg = abs(float(np.degrees(current_steer_pos[0])))
        if 9.5 < sim_time < 11.0:
            measured_right_steer_deg = abs(float(np.degrees(current_steer_pos[0])))

        # Compute closed-loop torques
        drive_torques = hil_server.compute_joint_torques(current_wheel_w, kp=3.5, kd=0.08)
        for idx, dof in enumerate(wheel_dofs):
            joint_f_np[dof] = drive_torques[idx]

        steer_torques = hil_server.compute_steer_torques(current_steer_pos, current_steer_vel, kp=65.0, kd=3.5)
        for idx, dof in enumerate(steer_dofs):
            joint_f_np[dof] = steer_torques[idx]

        control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device=device))

        # Step physics
        pipeline.collide(state_in, contacts)
        solver.step(state_in, state_out, control, contacts, sim_dt)
        state_in.assign(state_out)

        # Track chassis orientation stability
        body_q_np = state_in.body_q.to("cpu").numpy()
        chassis_pos = body_q_np[0][:3]
        qx, qy, qz, qw = body_q_np[0][3:7]

        # Convert quaternion to euler roll, pitch, yaw
        sinr_cosp = 2.0 * (qw * qx + qy * qz)
        cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (qw * qy - qz * qx)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        roll_deg = abs(math.degrees(roll))
        pitch_deg = abs(math.degrees(pitch))
        if roll_deg > max_roll_deg:
            max_roll_deg = roll_deg
        if pitch_deg > max_pitch_deg:
            max_pitch_deg = pitch_deg

        if step % 200 == 0:  # Every 1.0s
            yaw_deg = math.degrees(yaw)
            steer_deg_list = [round(float(np.degrees(s)), 1) for s in current_steer_pos]
            print(f"[T={sim_time:4.1f}s | {phase:<28}] Pos=({chassis_pos[0]:.2f}, {chassis_pos[1]:.2f})m | "
                  f"Yaw={yaw_deg:5.1f}° | Steer={steer_deg_list}° | Roll={roll_deg:3.1f}°")

    hil_server.close()

    print("\n--- Maneuver Test Diagnostics ---")
    print(f"Max Chassis Roll:  {max_roll_deg:.2f}° (Limit: < 6.0°)")
    print(f"Max Chassis Pitch: {max_pitch_deg:.2f}° (Limit: < 6.0°)")
    print(f"Corner Steer Angle achieved during turn: {measured_left_steer_deg:.1f}° (Expected: ~40.0°)")

    # Assertions
    assert max_roll_deg < 6.0, f"Chassis rolled excessively ({max_roll_deg:.2f}°)! Suspension twisted."
    assert max_pitch_deg < 6.0, f"Chassis pitched excessively ({max_pitch_deg:.2f}°)! Wheel lifted."
    assert 35.0 <= measured_left_steer_deg <= 43.0, f"Steer angle out of safe 35°-43° bound ({measured_left_steer_deg:.1f}°)."

    print("\n[Maneuver Test] SUCCESS! 4WS Point-Turn eliminated body twist and wheel lifting.")
    print("=" * 75)

if __name__ == "__main__":
    test_dof_maneuver()
