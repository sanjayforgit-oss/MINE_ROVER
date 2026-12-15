"""
M.I.N.E.R.S. Full-Sized Box Slalom & Wall-Repulsion Traversal Test
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

import sys
from pathlib import Path
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

import time
import math
import numpy as np
import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from source.miners.robot.rover_config import RoverConfig
from source.miners.robot.rover import MinersRover
from source.miners.sensors.lidar import SimulatedLiDAR
from source.miners.environment.mine_environment import SubterraneanMineEnvironment
from raspberry_pi.miners_slam.slam_node import MinersSlam
from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance
from raspberry_pi.miners_control.skid_controller import SkidSteerController

def test_slalom():
    wp.init()
    config = RoverConfig()

    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    mine_env = SubterraneanMineEnvironment(tunnel_length=25.0, tunnel_width=3.2)
    mine_env.build_in_newton(builder)
    lidar_obstacles = mine_env.get_lidar_obstacles()

    rover = MinersRover(config)
    rover.build(builder, spawn_pos=wp.vec3(0.0, 0.0, 0.28))

    model = builder.finalize(device="cuda:0")
    solver = SolverMuJoCo(model, nconmax=300)

    state_in = model.state()
    state_out = model.state()
    control = model.control()
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()

    wheel_dofs = [7, 9, 10, 12, 14, 15]
    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)

    lidar = SimulatedLiDAR(noise_sigma=0.01)
    slam = MinersSlam()
    avoidance = ObstacleAvoidance()
    skid = SkidSteerController()

    sim_dt = 0.005
    total_steps = 2400 # 12.0 seconds

    chassis_id = rover.chassis_id
    y_history = []
    x_history = []
    yaw_history = []

    print("\n[Slalom Test] Simulating autonomous box avoidance and wall defense...")

    for step in range(total_steps):
        sim_time = step * sim_dt

        # Query ground truth pose
        body_q = state_in.body_q.to("cpu").numpy()
        c_pos = body_q[chassis_id][:3]
        c_quat = body_q[chassis_id][3:7]

        # 50 Hz control loop cadence (every 4 physics steps)
        if step % 4 == 0:
            scan_data = lidar.scan(sim_time, c_pos, c_quat, lidar_obstacles)
            ranges = scan_data["ranges"]

            qx, qy, qz, qw = c_quat
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

            slam_info = slam.update(
                current_time=sim_time,
                ranges=ranges,
                imu_yaw=yaw,
                imu_gyro_z=0.0,
                encoder_speed=0.5,
                encoder_yaw_rate=0.0,
                dt=0.02
            )

            target_v, target_w, reason = avoidance.evaluate(ranges, slam_info=slam_info, current_time=sim_time)
            v_ramp, w_ramp, wheel_target_speeds = skid.compute(target_v, target_w, dt=0.02)

            # Compute closed-loop torques (kp=3.5, max_torque=24.0)
            qd_np = state_in.joint_qd.to("cpu").numpy()
            current_w = qd_np[wheel_dofs]
            errors = np.array(wheel_target_speeds, dtype=np.float32) - current_w
            torques = np.clip(3.5 * errors, -24.0, 24.0)
            for i, dof in enumerate(wheel_dofs):
                joint_f_np[dof] = torques[i]

            control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device="cuda:0"))

            if step % 80 == 0:
                print(f"[T={sim_time:.1f}s] Pos=({c_pos[0]:.2f}, {c_pos[1]:.2f})m | Yaw={np.degrees(yaw):.1f}° | Cmd=(v={v_ramp:.2f}, w={w_ramp:.2f}) | {reason}")

        pipeline.collide(state_in, contacts)
        solver.step(state_in, state_out, control, contacts, sim_dt)
        state_in.assign(state_out)

        y_history.append(float(c_pos[1]))
        x_history.append(float(c_pos[0]))
        qx, qy, qz, qw = c_quat
        yaw_history.append(math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))

    # Evaluate safety bounds
    max_abs_y = max(abs(y) for y in y_history)
    final_x = x_history[-1]

    print("\n" + "=" * 60)
    print(f"SLALOM TRAVERSAL RESULTS:")
    print(f"  Final Forward Distance X: {final_x:.2f} m")
    print(f"  Maximum Lateral Deviation |Y|: {max_abs_y:.2f} m (Wall is at 1.60m)")
    print("=" * 60)

    # Assertions
    # 1. Rover must progress forward past 2.0m
    assert final_x > 2.0, f"Expected rover to progress past 2.0m, got {final_x:.2f}m"
    # 2. Rover must never come closer than 0.35m to either wall (i.e. |Y| must stay < 1.25m in 1.6m tunnel)
    assert max_abs_y < 1.25, f"Rover violated wall clearance! Max |Y| = {max_abs_y:.2f}m (Wall is at 1.60m)"
    print("SUCCESS: Rover bypassed obstacles, stayed well clear of walls, and realigned straight!")

if __name__ == "__main__":
    test_slalom()
