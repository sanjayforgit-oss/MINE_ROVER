"""
M.I.N.E.R.S. Stereo 2.5D Costmap & Rock-Climb Physics Calibration Test
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)

Tests:
  1. SimulatedStereoCamera (B=0.12m, 640x480 @ 30 FPS) + Costmap25D (5cm x 5cm cells)
     decision rules (DETOUR_FLAT vs CLIMB_ALIGN vs IMPASSABLE_STOP_DETOUR).
  2. Real Newton + SolverMuJoCo physics climb/stall thresholds across rock heights:
     5 cm, 10 cm, 14 cm, 18 cm, and 22 cm.
"""

import os
import sys
import math
import numpy as np

sys.stdout.reconfigure(line_buffering=True)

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
from miners.sensors.stereo_camera import SimulatedStereoCamera
from miners.hil_bridge.hil_server import HilServer
from raspberry_pi.miners_control.skid_controller import SkidSteerController
from raspberry_pi.miners_navigation.costmap_25d import Costmap25D


def test_stereo_and_costmap_rules():
    print("=" * 72)
    print("  1. STEREO CAMERA (B=0.12m, 640x480) & 2.5D COSTMAP RULE VERIFICATION")
    print("=" * 72)
    cam = SimulatedStereoCamera(width=640, height=480, fps=30.0, baseline_m=0.12)
    cmap = Costmap25D(resolution=0.05)

    chassis_pos = np.array([0.0, 0.0, 0.22], dtype=np.float32)
    chassis_quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)

    # Case A: Narrow rock in center (flat bypass gap exists) -> MUST choose DETOUR_FLAT
    obs_detour = [{"pos": [1.8, 0.0, 0.15], "hx": 0.30, "hy": 0.30, "hz": 0.15}]
    pkt_a = cam.capture(0.0, chassis_pos, chassis_quat, obstacles=obs_detour)
    assert pkt_a["left_image"].shape == (480, 640, 3)
    assert pkt_a["depth_m"].shape == (480, 640)
    assert pkt_a["disparity_px"].shape == (480, 640)
    cmap.update(pkt_a["points_robot"])
    res_a = cmap.evaluate_corridor(corridor_half_width=2.0)
    print(f"  [Case A: 30cm rock w/ flat gap] Action={res_a['action']} | flat_detour_y={res_a['flat_detour_y']}")
    assert res_a["action"] == "DETOUR_FLAT" and res_a["flat_detour_y"] is not None

    # Case B: Full-width 10 cm rock (no flat gap, <= 12 cm) -> MUST choose CLIMB_ALIGN
    obs_climb = [{"pos": [1.8, 0.0, 0.05], "hx": 0.25, "hy": 2.80, "hz": 0.05}]
    pkt_b = cam.capture(0.05, chassis_pos, chassis_quat, obstacles=obs_climb)
    cmap.update(pkt_b["points_robot"])
    res_b = cmap.evaluate_corridor(corridor_half_width=2.0)
    print(f"  [Case B: Full-width 10cm rock] Action={res_b['action']} | max_dh={res_b['center_max_dh']:.3f}m")
    assert res_b["action"] == "CLIMB_ALIGN"

    # Case C: Full-width 20 cm rock (> 15 cm) -> MUST choose IMPASSABLE_STOP_DETOUR
    obs_impass = [{"pos": [1.8, 0.0, 0.10], "hx": 0.25, "hy": 2.80, "hz": 0.10}]
    pkt_c = cam.capture(0.10, chassis_pos, chassis_quat, obstacles=obs_impass)
    cmap.update(pkt_c["points_robot"])
    res_c = cmap.evaluate_corridor(corridor_half_width=2.0)
    print(f"  [Case C: Full-width 20cm rock] Action={res_c['action']} | max_dh={res_c['center_max_dh']:.3f}m | impassable={res_c['impassable']}")
    assert res_c["action"] == "IMPASSABLE_STOP_DETOUR" and res_c["impassable"]
    print("  [PASS] Stereo Camera & 2.5D Costmap Rules Verified!\n")


def run_single_rock_physics(height_m: float, device: str = "cuda:0") -> dict:
    config = RoverConfig()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    # Rock slab across corridor at x = 1.50 m
    rock_x = 1.50
    rock_hx = 0.22
    sid = builder.add_shape_box(
        body=-1,
        xform=wp.transform(wp.vec3(rock_x, 0.0, height_m / 2.0), wp.quat_identity()),
        hx=rock_hx,
        hy=1.20,
        hz=height_m / 2.0,
        color=wp.vec3(0.45, 0.40, 0.35),
        label=f"test_rock_{int(height_m*100)}cm",
    )
    builder.shape_material_mu[sid] = 1.0

    rover = MinersRover(config)
    rover.build(builder, spawn_pos=wp.vec3(0.0, 0.0, 0.28))

    model = builder.finalize(device=device)
    solver = SolverMuJoCo(model, nconmax=500, njmax=1000)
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

    ctrl = SkidSteerController(wheel_radius=config.wheel_radius, track_width=0.45)
    hil = HilServer(pi_ip="127.0.0.1", telemetry_port=9890, command_port=9891, watchdog_timeout_s=1.0)

    sim_dt = 0.005
    total_steps = int(10.0 / sim_dt)
    max_x = 0.0
    max_z = 0.0

    try:
        for step in range(total_steps):
            joint_qd_np = state_in.joint_qd.to("cpu").numpy()
            joint_q_np = state_in.joint_q.to("cpu").numpy()
            current_wheel_w = np.array([joint_qd_np[dof] for dof in wheel_dofs], dtype=np.float32)
            current_steer_pos = np.array([joint_q_np[dof] for dof in steer_q_dofs], dtype=np.float32)
            current_steer_vel = np.array([joint_qd_np[dof] for dof in steer_dofs], dtype=np.float32)

            _, _, w_speeds, s_angles = ctrl.compute_4ws(0.38, 0.0, dt=sim_dt, actual_steer_angles=list(current_steer_pos))
            hil.target_wheel_velocities[:] = w_speeds
            hil.target_steer_angles[:] = s_angles

            joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)
            torques = hil.compute_joint_torques(current_wheel_w, kp=4.0, kd=0.08)
            for idx, dof in enumerate(wheel_dofs):
                joint_f_np[dof] = torques[idx]
            steer_torques = hil.compute_steer_torques(current_steer_pos, current_steer_vel, kp=120.0, kd=5.0)
            for idx, dof in enumerate(steer_dofs):
                joint_f_np[dof] = steer_torques[idx]

            control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device=device))
            pipeline.collide(state_in, contacts)
            solver.step(state_in, state_out, control, contacts, sim_dt)
            state_in.assign(state_out)

            if step % 20 == 0:
                cpos = state_in.body_q.to("cpu").numpy()[0][:3]
                max_x = max(max_x, float(cpos[0]))
                max_z = max(max_z, float(cpos[2]))
    finally:
        hil.close()

    final_pos = state_in.body_q.to("cpu").numpy()[0][:3]
    cleared = bool(final_pos[0] > (rock_x + rock_hx + 0.35))
    return {
        "height_cm": int(round(height_m * 100)),
        "final_x": float(final_pos[0]),
        "max_x": max_x,
        "max_z": max_z,
        "cleared": cleared,
    }


if __name__ == "__main__":
    wp.init()
    test_stereo_and_costmap_rules()

    print("=" * 72)
    print("  2. NEWTON PHYSICS ROCK-CLIMB CALIBRATION (5, 10, 14, 18, 22 cm)")
    print("=" * 72)
    heights = [0.05, 0.10, 0.14, 0.18, 0.22]
    results = []
    for h in heights:
        r = run_single_rock_physics(h, device="cuda:0")
        results.append(r)
        status = "CLEARED (CLIMBABLE)" if r["cleared"] else "STALLED / BLOCKED"
        print(f"  Rock {r['height_cm']:2d} cm -> final_x={r['final_x']:.2f}m | max_z={r['max_z']:.2f}m | {status}")
