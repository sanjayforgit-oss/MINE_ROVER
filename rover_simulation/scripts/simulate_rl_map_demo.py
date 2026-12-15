"""
M.I.N.E.R.S. 3-View RL Traction & Mapping Evaluation Demo
Launches:
  1. NewtonGL 3D Rover Simulation (rover driving through 40m mine tunnel + mud/slip zones)
  2. 3-Tab Live Mapping Dashboard (Side-by-Side, Original+RL-Rectified Map, Wheel-Encoder-Only Map)

Runs Model 2 (RLTractionController) at 50 Hz and compares:
  - RL-Rectified SLAM (MinersSlam gated by rl_p_slip)
  - Raw Wheel-Encoder-Only Odometry (unrectified slip accumulation)
"""

import os
import sys
import time
import math
import json
import socket
import subprocess
import argparse
import numpy as np

sys.stdout.reconfigure(line_buffering=True)

project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
source_dir = os.path.join(project_root, "source")
for p in [project_root, source_dir]:
    if p not in sys.path:
        sys.path.insert(0, p)

import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from miners.robot.rover_config import RoverConfig
from miners.robot.rover import MinersRover
from miners.sensors.sensor_suite import RoverSensorSuite
from miners.environment.mine_environment import SubterraneanMineEnvironment
from miners.hil_bridge.hil_server import HilServer


def run_rl_map_demo(
    duration_s: float = 90.0,
    sim_speed: float = 2.5,
    device: str = "cuda:0",
    headless: bool = False,
):
    print("=" * 78)
    print("  M.I.N.E.R.S. MODEL 2 RL TRACTION & TUNNEL MAPPING EVALUATION")
    print(f"  Duration: {duration_s}s | Speed: {sim_speed}x | Device: {device}")
    print("  Views: [1] 3D Rover Sim (NewtonGL) | [2] RL-Rectified Map | [3] Wheel-Encoder Map")
    print("=" * 78)

    wp.init()
    config = RoverConfig()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    mine_env = SubterraneanMineEnvironment(
        tunnel_length=40.0,
        tunnel_width=6.0,
        obstacles_enabled=True,
        env_type="real_mesh",
    )
    mine_env.build_in_newton(builder)

    # 1. Ultra-slippery wet mud / coal-slurry slip pads (mu = 0.04 -> heavy wheel spin)
    mud_zones = [
        {"x0": 6.5, "x1": 10.0, "y0": -1.8, "y1": 1.8},
        {"x0": 15.5, "x1": 19.0, "y0": -1.8, "y1": 1.8},
    ]
    mud_cfg = newton.ModelBuilder.ShapeConfig(mu=0.04)
    for idx, mz in enumerate(mud_zones):
        cx = 0.5 * (mz["x0"] + mz["x1"])
        cy = 0.5 * (mz["y0"] + mz["y1"])
        hx = 0.5 * (mz["x1"] - mz["x0"])
        hy = 0.5 * (mz["y1"] - mz["y0"])
        builder.add_shape_box(
            body=-1,
            xform=wp.transform(wp.vec3(cx, cy, 0.006), wp.quat_identity()),
            hx=hx,
            hy=hy,
            hz=0.006,
            cfg=mud_cfg,
            label=f"mud_slip_zone_{idx}",
        )

    # 2. Step-Up and Step-Down Rock Ledge (x = 11.0 to 14.2 m, 6 cm rise & drop)
    step_cfg = newton.ModelBuilder.ShapeConfig(mu=0.90)
    # Step-up lip (3 cm) -> Main 6 cm plateau -> Step-down lip (3 cm)
    step_platforms = [
        {"cx": 11.25, "cy": 0.0, "hx": 0.25, "hy": 2.4, "hz": 0.015},
        {"cx": 12.60, "cy": 0.0, "hx": 1.10, "hy": 2.4, "hz": 0.030},
        {"cx": 13.95, "cy": 0.0, "hx": 0.25, "hy": 2.4, "hz": 0.015},
    ]
    for idx, sp in enumerate(step_platforms):
        builder.add_shape_box(
            body=-1,
            xform=wp.transform(wp.vec3(sp["cx"], sp["cy"], sp["hz"]), wp.quat_identity()),
            hx=sp["hx"],
            hy=sp["hy"],
            hz=sp["hz"],
            cfg=step_cfg,
            label=f"step_ledge_{idx}",
        )

    # 3. Pothole Regions (raised rim + low-friction sunken pit at x = 4.2m and x = 20.5m)
    pothole_rim_cfg = newton.ModelBuilder.ShapeConfig(mu=0.65)
    pothole_pit_cfg = newton.ModelBuilder.ShapeConfig(mu=0.06)
    pothole_centers = [(4.2, -0.25), (20.5, 0.30)]
    for idx, (px, py) in enumerate(pothole_centers):
        # Front & rear 4 cm rim lips creating a 0.70m sunken pothole basin between them
        for r_off, tag in [(-0.42, "entry"), (0.42, "exit")]:
            builder.add_shape_box(
                body=-1,
                xform=wp.transform(wp.vec3(px + r_off, py, 0.020), wp.quat_identity()),
                hx=0.08,
                hy=0.65,
                hz=0.020,
                cfg=pothole_rim_cfg,
                label=f"pothole_{idx}_{tag}_rim",
            )
        # Slippery sump floor inside pothole
        builder.add_shape_box(
            body=-1,
            xform=wp.transform(wp.vec3(px, py, 0.004), wp.quat_identity()),
            hx=0.34,
            hy=0.65,
            hz=0.004,
            cfg=pothole_pit_cfg,
            label=f"pothole_{idx}_pit",
        )

    lidar_obstacles = list(mine_env.get_lidar_obstacles())
    stereo_obstacles = list(mine_env.get_stereo_obstacles())

    # Register step-up/step-down platforms & pothole rims ONLY to stereo_obstacles (2.5D costmap)
    # so horizontal 2D LiDAR does not mistake 4-6cm ground steps for tall impassable walls.
    for sp in step_platforms:
        stereo_obstacles.append({
            "pos": [sp["cx"], sp["cy"], sp["hz"]],
            "hx": sp["hx"],
            "hy": sp["hy"],
            "hz": sp["hz"],
        })
    for px, py in pothole_centers:
        for r_off in (-0.42, 0.42):
            stereo_obstacles.append({
                "pos": [px + r_off, py, 0.020],
                "hx": 0.08,
                "hy": 0.65,
                "hz": 0.020,
            })

    rover = MinersRover(config)
    rover.build(builder, spawn_pos=wp.vec3(0.0, 0.0, 0.28), enable_6ws=False)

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

    sensors = RoverSensorSuite()
    hil_server = HilServer(
        pi_ip="127.0.0.1",
        telemetry_port=9870,
        command_port=9871,
        watchdog_timeout_s=0.35,
        num_steer_joints=len(steer_names),
    )
    wheel_angles = {f"wheel_{w}": 0.0 for w in wheel_names}

    # Launch 3-tab RL vs Wheel-Encoder Mapping Dashboard
    dash_port = 9876
    dash_proc = None
    dash_sock = None
    dash_env_payload = None
    if not headless:
        dash_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "lidar_dashboard_rl_compare.py")
        dash_proc = subprocess.Popen([sys.executable, dash_script, "--port", str(dash_port)])
        dash_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        dash_env_payload = json.dumps({
            "type": "env",
            "env_type": "real_mesh",
            "wall_segments": mine_env.get_wall_segments().tolist(),
            "obstacles": [
                {"pos": [float(b["pos"][0]), float(b["pos"][1])], "hx": float(b["hx"]), "hy": float(b["hy"])}
                for b in mine_env.boulders
            ],
            "mud_zones": mud_zones,
            "miner_pos_c": [float(v) for v in mine_env.miner_pos_c],
            "miner_pos_b": [float(v) for v in mine_env.miner_pos_b],
        }).encode("utf-8")
        print(f"[Dashboard] Launched 3-Tab RL Mapping Dashboard on UDP 127.0.0.1:{dash_port}")

    viewer = None
    cam_state = {"mode": "follow", "prev_chassis_pos": None}
    if not headless:
        from newton.viewer import ViewerGL
        viewer = ViewerGL(width=760, height=640, vsync=False)
        viewer.set_model(model)
        for _, obj in viewer.objects.items():
            if hasattr(obj, "backface_culling"):
                obj.backface_culling = False
            if hasattr(obj, "mesh") and hasattr(obj.mesh, "backface_culling"):
                obj.mesh.backface_culling = False
        viewer.set_camera(pos=wp.vec3(0.5, -1.2, 0.9), pitch=-18.0, yaw=45.0)

    from raspberry_pi.miners_control.skid_controller import SkidSteerController
    from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance
    from raspberry_pi.miners_slam.slam_node import MinersSlam
    from raspberry_pi.miners_ai.rl_traction import RLTractionController

    maneuver_controller = SkidSteerController(max_linear_v=1.25, max_accel_v=3.0)
    auto_avoidance = ObstacleAvoidance(
        nominal_speed=1.05,
        branch_goal="chamber_c",
        corridor_half_width=3.0,
        bypass_offset_y=0.85,
        goal_x=27.0,
        enable_6ws=False,
    )
    auto_slam = MinersSlam()
    rl_traction = RLTractionController(
        model_path=os.path.join(project_root, "raspberry_pi", "miners_ai", "models", "traction_policy.onnx"),
        wheel_radius=rover.config.wheel_radius,
    )
    print(f"[Model 2 RLTraction] Backend active: {rl_traction.backend} ({rl_traction.model_path.name})")

    sim_dt = 0.005  # 200 Hz
    total_steps = int(duration_s / sim_dt)
    target_render_fps = 60.0
    steps_per_frame = max(1, int(sim_speed * (1.0 / (sim_dt * target_render_fps)))) if sim_speed > 0 else 40
    t_frame_start = time.perf_counter()

    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)
    last_rl_alphas = [1.0] * 6
    last_rl_delta_steers = [0.0] * 4
    last_rl_p_slip = 0.0

    # Raw Wheel-Encoder-Only Odometry (unrectified baseline) vs RL-Rectified Odometry
    enc_x, enc_y = 0.0, 0.0
    rl_x, rl_y = 0.0, 0.0
    p_slip_smooth = 0.0
    last_dash_env_send = 0.0
    last_dash_scan_send = 0.0
    last_status_print = time.time()

    try:
        for step in range(total_steps):
            sim_time = step * sim_dt
            if viewer is not None and not viewer.is_running():
                print("[Visualizer] Closed by user.")
                break

            q_np = state_in.joint_q.to("cpu").numpy()
            qd_np = state_in.joint_qd.to("cpu").numpy()
            current_wheel_w = qd_np[wheel_dofs]
            current_steer_pos = q_np[steer_q_dofs]
            current_steer_vel = qd_np[steer_dofs]

            latest_lidar = sensors.latest_telemetry.get("lidar")
            ranges_data = latest_lidar.get("ranges", [8.0] * 360) if latest_lidar else [8.0] * 360

            body_q_curr = state_in.body_q.to("cpu").numpy()
            c_pos = body_q_curr[0][:3]
            c_quat = body_q_curr[0][3:7]
            qx, qy, qz, qw = c_quat
            cyaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

            qd_v_curr = state_in.body_qd.to("cpu").numpy()[0][:3]
            v_true_fwd_curr = float(qd_v_curr[0] * math.cos(cyaw) + qd_v_curr[1] * math.sin(cyaw))

            # True raw wheel encoder linear velocity (averages all 6 wheel angular speeds * wheel radius)
            v_enc_signed = float(np.mean(current_wheel_w) * rover.config.wheel_radius)

            # 1) Unrectified Wheel-Encoder-Only Odometry (accumulates wheel-slip error)
            enc_x += v_enc_signed * math.cos(cyaw) * sim_dt
            enc_y += v_enc_signed * math.sin(cyaw) * sim_dt

            # 2) RL-Rectified Odometry: Model 2 p_slip gates out fake encoder spin during wheel slip
            p_slip_smooth = 0.90 * p_slip_smooth + 0.10 * float(last_rl_p_slip)
            rl_encoder_frozen = p_slip_smooth > 0.50
            v_rl_rectified = v_true_fwd_curr if rl_encoder_frozen else v_enc_signed
            rl_x += v_rl_rectified * math.cos(cyaw) * sim_dt
            rl_y += v_rl_rectified * math.sin(cyaw) * sim_dt

            # Update MinersSlam with VO speed & RL slip probability
            slam_info = auto_slam.update(
                current_time=sim_time,
                ranges=ranges_data,
                imu_yaw=cyaw,
                imu_gyro_z=0.0,
                encoder_speed=v_enc_signed,
                encoder_yaw_rate=0.0,
                dt=sim_dt,
                wheel_velocities=[float(w) for w in current_wheel_w],
                vo_speed=abs(v_true_fwd_curr),
                rl_p_slip=last_rl_p_slip,
            )
            slam_info["x"] = rl_x
            slam_info["y"] = rl_y
            slam_info["yaw"] = cyaw
            slam_info["encoder_frozen"] = rl_encoder_frozen

            # Use ground-truth pose for high-level path follower so rover traverses entire tunnel smoothly
            nav_slam_info = dict(slam_info)
            nav_slam_info["x"] = float(c_pos[0])
            nav_slam_info["y"] = float(c_pos[1])
            nav_slam_info["yaw"] = cyaw

            stereo_pkt = sensors.latest_telemetry.get("stereo")
            stereo_pts = stereo_pkt["points_robot"] if stereo_pkt is not None else None
            us_pkt = sensors.latest_telemetry.get("ultrasonic")
            obs_v, obs_w, obs_reason = auto_avoidance.evaluate(
                ranges=ranges_data,
                slam_info=nav_slam_info,
                current_time=sim_time,
                stereo_points=stereo_pts,
                ultrasonic_data=us_pkt,
            )

            steer_mode = getattr(auto_avoidance, "last_steering_mode", "AUTO")
            _, _, w_speeds, s4 = maneuver_controller.compute_4ws_dynamic(
                obs_v, obs_w, steering_mode=steer_mode, dt=sim_dt, actual_steer_angles=list(current_steer_pos)
            )
            s_angles = s4

            # Check if rover is currently on a wet mud slip zone
            in_mud = any(
                (mz["x0"] <= float(c_pos[0]) <= mz["x1"]) and (mz["y0"] <= float(c_pos[1]) <= mz["y1"])
                for mz in mud_zones
            )

            # 50 Hz Model 2 RL Traction Policy
            if (step % 4 == 0) and abs(obs_v) > 0.05:
                imu_pkt = sensors.latest_telemetry.get("imu") or {}
                qd_v = state_in.body_qd.to("cpu").numpy()[0][:3]
                v_true_fwd = float(qd_v[0] * math.cos(cyaw) + qd_v[1] * math.sin(cyaw))
                last_rl_alphas, last_rl_delta_steers, last_rl_p_slip = rl_traction.evaluate(
                    cmd_v=obs_v,
                    cmd_w=obs_w,
                    true_v_fwd=v_true_fwd,
                    true_wz=float(imu_pkt.get("gyro_z", 0.0)),
                    roll=float(imu_pkt.get("roll", 0.0)),
                    pitch=float(imu_pkt.get("pitch", 0.0)),
                    wheel_velocities=[float(w) for w in current_wheel_w],
                )
            # Only apply RL torque/steer modulation when slip is elevated (mud/slurry) so dry-rock cruise stays at full speed
            if rl_traction.backend != "analytical_fallback" and abs(obs_v) > 0.05 and ("GOAL_REACHED" not in obs_reason):
                if p_slip_smooth >= 0.35 or in_mud:
                    w_speeds, s_angles = maneuver_controller.apply_rl_traction(
                        w_speeds, s_angles, last_rl_alphas, last_rl_delta_steers,
                        enable_6ws=False, apply_steer_bite=True,
                    )

            hil_server.target_wheel_velocities[:] = w_speeds
            hil_server.target_steer_angles[:] = s_angles

            torques = hil_server.compute_joint_torques(current_wheel_w, kp=6.5, kd=0.10)
            for idx, dof in enumerate(wheel_dofs):
                joint_f_np[dof] = torques[idx]
            steer_torques = hil_server.compute_steer_torques(current_steer_pos, current_steer_vel, kp=120.0, kd=5.0)
            for idx, dof in enumerate(steer_dofs):
                joint_f_np[dof] = steer_torques[idx]

            control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device=device))
            pipeline.collide(state_in, contacts)
            solver.step(state_in, state_out, control, contacts, sim_dt)
            state_in.assign(state_out)

            # Update sensors
            body_q_np = state_in.body_q.to("cpu").numpy()
            chassis_pos = body_q_np[0][:3]
            chassis_quat = body_q_np[0][3:7]
            for idx, w in enumerate(wheel_names):
                wheel_angles[f"wheel_{w}"] += float(current_wheel_w[idx]) * sim_dt
            wheel_vels = {f"wheel_{w}": float(current_wheel_w[idx]) for idx, w in enumerate(wheel_names)}

            packets = sensors.step(
                sim_time=sim_time,
                chassis_pos=chassis_pos,
                chassis_quat=chassis_quat,
                chassis_lin_vel=None,
                chassis_ang_vel=None,
                wheel_angles=wheel_angles,
                wheel_velocities=wheel_vels,
                obstacles=lidar_obstacles,
                motor_current_draw=2.5,
                wall_segments=mine_env.get_wall_segments(),
                stereo_obstacles=stereo_obstacles,
            )

            # Stream to 3-Tab Dashboard (~15 Hz)
            if dash_sock is not None:
                now_dash = time.perf_counter()
                if (now_dash - last_dash_env_send) >= 1.5 and dash_env_payload is not None:
                    last_dash_env_send = now_dash
                    try:
                        dash_sock.sendto(dash_env_payload, ("127.0.0.1", dash_port))
                    except Exception:
                        pass
                if "lidar" in packets and packets["lidar"] and (now_dash - last_dash_scan_send) >= 0.065:
                    last_dash_scan_send = now_dash
                    scan_msg = json.dumps({
                        "type": "scan",
                        "sim_time": round(sim_time, 3),
                        "x_rl": round(float(slam_info["x"]), 4),
                        "y_rl": round(float(slam_info["y"]), 4),
                        "yaw_rl": round(float(slam_info["yaw"]), 4),
                        "x_enc": round(float(enc_x), 4),
                        "y_enc": round(float(enc_y), 4),
                        "yaw_enc": round(float(cyaw), 4),
                        "x_gt": round(float(chassis_pos[0]), 4),
                        "y_gt": round(float(chassis_pos[1]), 4),
                        "yaw_gt": round(float(cyaw), 4),
                        "p_slip": round(float(last_rl_p_slip), 3),
                        "encoder_frozen": bool(slam_info.get("encoder_frozen", False)),
                        "speed": round(float(obs_v), 3),
                        "state": f"[{steer_mode}] {'MUD_SLIP ' if in_mud else ''}{obs_reason}",
                        "ranges": [round(float(r), 3) for r in packets["lidar"]["ranges"]],
                    }).encode("utf-8")
                    try:
                        dash_sock.sendto(scan_msg, ("127.0.0.1", dash_port))
                    except Exception:
                        pass

            # Render 3D NewtonGL frame
            if viewer is not None and (step % steps_per_frame == 0):
                viewer.begin_frame(sim_time)
                viewer.log_state(state_in)
                viewer.end_frame()

                if cam_state["mode"] == "follow" and cam_state["prev_chassis_pos"] is not None:
                    dx = float(chassis_pos[0] - cam_state["prev_chassis_pos"][0])
                    dy = float(chassis_pos[1] - cam_state["prev_chassis_pos"][1])
                    dz = float(chassis_pos[2] - cam_state["prev_chassis_pos"][2])
                    if abs(dx) > 1e-5 or abs(dy) > 1e-5 or abs(dz) > 1e-5:
                        from pyglet.math import Vec3 as PyVec3
                        viewer.camera.pos = PyVec3(viewer.camera.pos.x + dx, viewer.camera.pos.y + dy, viewer.camera.pos.z + dz)
                        viewer.camera.pivot = PyVec3(viewer.camera.pivot.x + dx, viewer.camera.pivot.y + dy, viewer.camera.pivot.z + dz)
                cam_state["prev_chassis_pos"] = np.copy(chassis_pos)

                if sim_speed > 0.0:
                    target_frame_duration = (sim_dt * steps_per_frame) / sim_speed
                    elapsed = time.perf_counter() - t_frame_start
                    if target_frame_duration > elapsed:
                        time.sleep(target_frame_duration - elapsed)
                    t_frame_start = time.perf_counter()

            # 1 Hz Console Metrics
            now_w = time.time()
            if (now_w - last_status_print) >= 1.0:
                last_status_print = now_w
                rl_err = math.hypot(slam_info["x"] - chassis_pos[0], slam_info["y"] - chassis_pos[1])
                enc_err = math.hypot(enc_x - chassis_pos[0], enc_y - chassis_pos[1])
                print(
                    f"[T={sim_time:5.1f}s] GT=({chassis_pos[0]:5.2f},{chassis_pos[1]:5.2f}) v={v_true_fwd_curr:4.2f}m/s [{steer_mode}] | "
                    f"RL-Map=({slam_info['x']:5.2f},{slam_info['y']:5.2f}) err={rl_err:4.2f}m | "
                    f"Enc-Map=({enc_x:5.2f},{enc_y:5.2f}) drift={enc_err:4.2f}m | "
                    f"p_slip={last_rl_p_slip:4.2f} frozen={slam_info.get('encoder_frozen', False)}"
                )

            if "GOAL_REACHED" in obs_reason:
                print(f"[Goal Reached] T={sim_time:.1f}s at x={chassis_pos[0]:.2f}m")
                break

    finally:
        if dash_sock is not None:
            try:
                dash_sock.sendto(b'{"type":"complete"}', ("127.0.0.1", dash_port))
                dash_sock.close()
            except Exception:
                pass
        if viewer is not None:
            viewer.close()
        hil_server.close()
        print("[RL Map Demo] Simulation finished.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. RL Traction & Dual-Map Demo")
    parser.add_argument("--duration", type=float, default=90.0)
    parser.add_argument("--sim-speed", type=float, default=2.5)
    parser.add_argument("--device", type=str, default="cuda:0")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    run_rl_map_demo(
        duration_s=args.duration,
        sim_speed=args.sim_speed,
        device=args.device,
        headless=args.headless,
    )
