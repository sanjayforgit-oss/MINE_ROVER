r"""
M.I.N.E.R.S. Hardware-in-the-Loop (HIL) Simulation Runner
NVIDIA Isaac Lab 3.0 / Newton Physics Engine (newton_mjwarp)
Digital Twin: NASA JPL Open Source Rover (OSR) in Subterranean Mine Drift

Execution:
    $env:UV_CACHE_DIR="E:\orzo\zuko-isaac-lab\.uv_cache"
    cd E:\orzo\zuko-isaac-lab\IsaacLab
    uv run python E:\miners\rover_simulation\scripts\simulate_hil_rover.py --pi-ip 127.0.0.1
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
from miners.sensors.sensor_suite import RoverSensorSuite
from miners.environment.mine_environment import SubterraneanMineEnvironment
from miners.hil_bridge.hil_server import HilServer
from miners.hil_bridge.protocol import (
    TelemetryPacket,
    ImuPacket,
    OdometryPacket,
    EnvironmentalPacket,
    LidarPacket,
)

def run_hil_simulation(
    pi_ip: str = "127.0.0.1",
    duration_s: float = 60.0,
    visualizer: str = "none",
    device: str = "cuda:0",
    clear_path: bool = False,
    maneuver_test: bool = False,
    auto_branch: str = "none",
    sim_speed: float = 4.0,
    camera_mode: str = "follow",
    env_type: str = "real_mesh",
    enable_dashboard: bool = True,
    bogie_first: bool = False,
    enable_6ws: bool = False,
    manual_mode: bool = False,
):
    print("=" * 75)
    print("  M.I.N.E.R.S. HARDWARE-IN-THE-LOOP (HIL) DIGITAL TWIN")
    print(f"  Target Raspberry Pi IP: {pi_ip}")
    speed_label = "UNTHROTTLED (MAX GPU SPEED)" if sim_speed <= 0 else f"{sim_speed}x REAL-TIME"
    print(f"  Visualizer: {visualizer} | Duration: {duration_s}s | Device: {device} | Speed: {speed_label}")
    print(f"  Environment: {'AUTHENTIC 3D ARCHED MINE GALLERY (40m)' if env_type == 'real_mesh' else 'SYNTHETIC MULTI-CHAMBER'}")
    print(f"  Obstacles: {'CLEAR PATH' if clear_path or maneuver_test else 'BOX CRATES & ROCKFALL ACTIVE'}")
    print(f"  Autonomy Mode: {auto_branch.upper() if auto_branch != 'none' else ('MANEUVER_TEST' if maneuver_test else 'HIL_UDP_STREAM')}")
    print("=" * 75)

    # 1. Initialize Warp
    wp.init()

    # 2. Configure ModelBuilder & Mine Environment
    config = RoverConfig()
    builder = newton.ModelBuilder()
    builder.add_ground_plane()

    mine_env = SubterraneanMineEnvironment(
        tunnel_length=40.0 if env_type in ("real_mesh", "singareni") else (12.0 if env_type == "staircase" else 25.0),
        tunnel_width=6.0 if env_type in ("real_mesh", "singareni") else 3.2,
        obstacles_enabled=not (clear_path or maneuver_test),
        env_type=env_type
    )
    mine_env.build_in_newton(builder)
    lidar_obstacles = mine_env.get_lidar_obstacles()
    stereo_obstacles = mine_env.get_stereo_obstacles()

    # 3. Build Authentic NASA JPL OSR Rover
    rover = MinersRover(config)
    spawn_z = 0.28
    spawn_pos = wp.vec3(0.0, 0.0, spawn_z)
    rover.build(builder, spawn_pos=spawn_pos, enable_6ws=enable_6ws)

    # 4. Finalize Model & Solver
    model = builder.finalize(device=device)
    solver = SolverMuJoCo(model, nconmax=500, njmax=1000)

    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    state_in = model.state()
    state_out = model.state()
    control = model.control()

    if bogie_first:
        q_init = state_in.joint_q.to("cpu").numpy()
        q_init[3:7] = [0.0, 0.0, 1.0, 0.0]  # 180-deg yaw: bogie side faces +X
        state_in.joint_q.assign(wp.array(q_init, dtype=wp.float32, device=device))
        newton.eval_fk(model, state_in.joint_q, state_in.joint_qd, state_in)
        print("[Rover Config] BOGIE-FIRST MODE: Chassis flipped 180°, all sensors & drive facing bogie (+X).")

    # Dynamic joint DOFs from finalized model:
    qd_starts = model.joint_qd_start.numpy()
    q_starts = model.joint_q_start.numpy()

    steer_names = ["lf", "lm", "lr", "rf", "rm", "rr"] if enable_6ws else ["lf", "lr", "rf", "rr"]
    steer_dofs = [int(qd_starts[rover.steer_joint_ids[f"steer_{s}"]]) for s in steer_names]
    steer_q_dofs = [int(q_starts[rover.steer_joint_ids[f"steer_{s}"]]) for s in steer_names]

    wheel_names = ["lf", "lm", "lr", "rf", "rm", "rr"]
    wheel_dofs = [int(qd_starts[rover.wheel_joint_ids[f"wheel_{w}"]]) for w in wheel_names]

    # 5. Initialize Sensor Suite & HIL Server
    sensors = RoverSensorSuite()
    hil_server = HilServer(pi_ip=pi_ip, telemetry_port=9870, command_port=9871, watchdog_timeout_s=0.35, num_steer_joints=len(steer_names))

    wheel_angles = {f"wheel_{w}": 0.0 for w in wheel_names}

    # 5b. Launch Top-View 2D LiDAR Mapping & Comparison Dashboard (when enabled)
    dash_sock = None
    dash_proc = None
    dash_port = 9875
    dash_env_payload = None
    last_dash_env_send = 0.0
    last_dash_scan_send = 0.0
    if enable_dashboard:
        dash_script = os.path.join(os.path.dirname(__file__), "lidar_dashboard.py")
        if os.path.exists(dash_script):
            dash_proc = subprocess.Popen([sys.executable, dash_script, "--port", str(dash_port)])
            dash_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            dash_env_payload = json.dumps({
                "type": "env",
                "env_type": env_type,
                "wall_segments": mine_env.get_wall_segments().tolist(),
                "obstacles": [
                    {"pos": [float(b["pos"][0]), float(b["pos"][1])], "hx": float(b["hx"]), "hy": float(b["hy"])}
                    for b in mine_env.boulders
                ],
                "miner_pos_c": [float(v) for v in mine_env.miner_pos_c],
                "miner_pos_b": [float(v) for v in mine_env.miner_pos_b],
            }).encode("utf-8")
            print(f"[Dashboard] Launched 2D Top-View LiDAR Mapping Dashboard (UDP 127.0.0.1:{dash_port})")

    # 6. Optional Viewer
    viewer = None
    cam_state = {"mode": camera_mode, "prev_chassis_pos": None}
    if visualizer == "newton_gl":
        from newton.viewer import ViewerGL
        import pyglet
        viewer = ViewerGL(width=1280, height=720, vsync=False)
        viewer.set_model(model)

        # Ensure 100% two-sided visibility for CAD sheet metal & open space-frames
        for name, obj in viewer.objects.items():
            if hasattr(obj, "backface_culling"):
                obj.backface_culling = False
            if hasattr(obj, "mesh") and hasattr(obj.mesh, "backface_culling"):
                obj.mesh.backface_culling = False

        # Initial third-person camera focus looking down the authentic arched gallery
        viewer.set_camera(
            pos=wp.vec3(0.5, -1.2, 0.9),
            pitch=-18.0,
            yaw=45.0
        )

        def on_key_action(symbol, modifiers):
            toggle_key = pyglet.window.key.C if manual_mode else pyglet.window.key.F
            if symbol == toggle_key:
                if cam_state["mode"] == "follow":
                    cam_state["mode"] = "free"
                    print("\n[Camera] Mode: FREE UNLOCKED CAMERA (mouse to look freely).")
                else:
                    cam_state["mode"] = "follow"
                    print("\n[Camera] Mode: FOLLOW ROVER (Smooth rover tracking with full mouse orbit/zoom freedom).")
            elif symbol == pyglet.window.key.R:
                curr_body_q = state_in.body_q.to("cpu").numpy()
                c_pos = curr_body_q[0][:3]
                viewer.set_camera(
                    pos=wp.vec3(float(c_pos[0] - 1.40), float(c_pos[1] - 1.20), float(c_pos[2] + 1.10)),
                    pitch=-22.0,
                    yaw=45.0
                )
                print("\n[Camera] Reset to default chase view.")

        viewer.renderer.register_key_press(on_key_action)
        if manual_mode:
            # Disable ViewerGL's built-in WASD / F / Arrow keyboard camera movement so keys only drive the rover
            viewer._update_camera = lambda dt: None
        print("\n[Visualizer] NewtonGL OpenGL viewport active (<300MB RAM budget).")
        if manual_mode:
            print("[MANUAL GAMEPLAY CONTROLS ACTIVE]")
            print("  - FRONT WHEELS (LF, RF) : W (Fwd) | S (Back) | A (Steer Left) | D (Steer Right)")
            print("  - BACK WHEELS  (LR, RR) : 8 (Fwd) | 5 (Back) | 4 (Steer Left) | 6 (Steer Right)  [Top row or Numpad]")
            print("  - MIDDLE WHEELS(LM, RM) : 1 (Fwd) | 0 (Back)                                     [Top row or Numpad]")
            print("  - ALL WHEELS FORWARD    : SPACE")
            print("  - CAMERA                : Mouse Drag (Orbit/Pan) | Scroll (Zoom) | C (Follow/Free) | R (Reset)")
        else:
            print("[Visualizer Camera Controls - FULL FREEDOM]")
            print("  - Mouse Left / Middle Drag: Orbit / Rotate around rover (any angle, 360°)")
            print("  - Mouse Right Drag / Shift+Drag: Pan camera view")
            print("  - Mouse Scroll Wheel: Zoom in / out")
            print("  - W / A / S / D / Q / E: Fly camera freely anywhere in the mine")
            print("  - Press 'F': Toggle Camera Mode (Follow Rover <-> Free Unlocked Camera)")
            print("  - Press 'R': Snap Camera Back to Rover")

    sim_dt = 0.005  # 200 Hz
    total_steps = int(duration_s / sim_dt) if duration_s > 0 else 99999999

    # Decouple visual rendering from 200 Hz physics for true timelapse video playback
    # At 60 FPS visual rendering:
    # 1.0x speed = 3 steps/frame | 6.0x speed = 20 steps/frame | 12.0x speed = 40 steps/frame
    target_render_fps = 60.0
    effective_mult = sim_speed if sim_speed > 0 else 12.0
    steps_per_frame = max(1, int(effective_mult * (1.0 / (sim_dt * target_render_fps))))
    t_frame_start = time.perf_counter()

    print(f"\n[HIL Simulation] Starting simulation loop at 200 Hz (dt={sim_dt*1000:.1f}ms)...")
    print(f"[HIL Simulation] Telemetry streaming to {pi_ip}:9870 | Listening on 0.0.0.0:9871")

    joint_f_np = np.zeros(model.joint_dof_count, dtype=np.float32)
    start_wall_time = time.time()
    last_status_print = start_wall_time

    from raspberry_pi.miners_control.skid_controller import SkidSteerController
    maneuver_controller = SkidSteerController()

    auto_avoidance = None
    auto_slam = None
    rl_traction = None
    last_rl_alphas = [1.0] * 6
    last_rl_delta_steers = [0.0] * 4
    last_rl_p_slip = 0.0
    if auto_branch != "none":
        from raspberry_pi.miners_navigation.obstacle_avoidance import ObstacleAvoidance
        from raspberry_pi.miners_slam.slam_node import MinersSlam
        from raspberry_pi.miners_ai.rl_traction import RLTractionController
        auto_avoidance = ObstacleAvoidance(
            nominal_speed=0.90,
            branch_goal=auto_branch,
            corridor_half_width=3.0 if env_type in ("real_mesh", "singareni") else 1.6,
            bypass_offset_y=0.85 if env_type in ("real_mesh", "singareni") else 0.55,
            goal_x=10.5 if env_type == "staircase" else (27.0 if env_type in ("real_mesh", "singareni") else 22.0),
            enable_6ws=enable_6ws,
        )
        auto_slam = MinersSlam()
        rl_traction = RLTractionController(wheel_radius=rover.config.wheel_radius)
        print(f"[RLTraction] Backend active: {rl_traction.backend}")

    try:
        for step in range(total_steps):
            sim_time = step * sim_dt
            t_step_start = time.perf_counter()

            if viewer is not None and not viewer.is_running():
                print("\n[Visualizer] Window closed by user.")
                break

            # Read current wheel velocities and steering servo positions/velocities
            q_np = state_in.joint_q.to("cpu").numpy()
            qd_np = state_in.joint_qd.to("cpu").numpy()
            current_wheel_w = qd_np[wheel_dofs]
            current_steer_pos = q_np[steer_q_dofs]
            current_steer_vel = qd_np[steer_dofs]

            if manual_mode and viewer is not None:
                # Game-style independent axle control (supports both top-row numbers & Numpad):
                # Front (LF, RF): W/S drive, A/D steer
                # Middle (LM, RM): 1/0 drive
                # Back (LR, RR): 8/5 drive, 4/6 steer
                # SPACE: all 6 wheels forward
                import pyglet
                k = pyglet.window.key
                w_drive = 11.0  # ~0.825 m/s (increased from 6.5 rad/s)
                s_angle = 0.56  # ~32 deg

                all_fwd = viewer.is_key_down("space")
                f_spd = w_drive if (all_fwd or viewer.is_key_down("w")) else (-w_drive if viewer.is_key_down("s") else 0.0)
                m_fwd = viewer.is_key_down("1") or viewer.is_key_down(k.NUM_1)
                m_bwd = viewer.is_key_down("0") or viewer.is_key_down(k.NUM_0)
                m_spd = w_drive if (all_fwd or m_fwd) else (-w_drive if m_bwd else 0.0)

                r_fwd = viewer.is_key_down("8") or viewer.is_key_down(k.NUM_8)
                r_bwd = viewer.is_key_down("5") or viewer.is_key_down(k.NUM_5)
                r_spd = w_drive if (all_fwd or r_fwd) else (-w_drive if r_bwd else 0.0)

                f_str = s_angle if viewer.is_key_down("a") else (-s_angle if viewer.is_key_down("d") else 0.0)
                r_left = viewer.is_key_down("4") or viewer.is_key_down(k.NUM_4)
                r_right = viewer.is_key_down("6") or viewer.is_key_down(k.NUM_6)
                r_str = s_angle if r_left else (-s_angle if r_right else 0.0)

                # [LF, LM, LR, RF, RM, RR]
                hil_server.target_wheel_velocities[:] = [f_spd, m_spd, r_spd, f_spd, m_spd, r_spd]
                if enable_6ws:
                    hil_server.target_steer_angles[:] = [f_str, 0.0, r_str, f_str, 0.0, r_str]
                else:
                    hil_server.target_steer_angles[:] = [f_str, r_str, f_str, r_str]
                step_name = "MANUAL_GAME"
                obs_reason = f"F={f_spd:+.1f} M={m_spd:+.1f} R={r_spd:+.1f} | SteerF={math.degrees(f_str):+.0f}° SteerR={math.degrees(r_str):+.0f}°"

            elif auto_branch != "none":
                # Standalone Autonomous Digital Twin: Autonomy runs directly inside simulation
                latest_lidar = sensors.latest_telemetry.get("lidar")
                ranges_data = latest_lidar.get("ranges", [8.0]*360) if latest_lidar else [8.0]*360

                body_q_curr = state_in.body_q.to("cpu").numpy()
                c_pos = body_q_curr[0][:3]
                c_quat = body_q_curr[0][3:7]
                if bogie_first:
                    c_quat = np.array([c_quat[1], -c_quat[0], c_quat[3], -c_quat[2]], dtype=np.float32)
                qx, qy, qz, qw = c_quat
                cyaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

                slam_info = auto_slam.update(
                    current_time=sim_time,
                    ranges=ranges_data,
                    imu_yaw=cyaw,
                    imu_gyro_z=0.0,
                    encoder_speed=0.45,
                    encoder_yaw_rate=0.0,
                    dt=sim_dt,
                    wheel_velocities=[float(w) for w in current_wheel_w],
                    rl_p_slip=last_rl_p_slip,
                )
                slam_info["x"] = float(c_pos[0])
                slam_info["y"] = float(c_pos[1])
                slam_info["yaw"] = cyaw

                stereo_pkt = sensors.latest_telemetry.get("stereo")
                stereo_pts = stereo_pkt["points_robot"] if stereo_pkt is not None else None
                us_pkt = sensors.latest_telemetry.get("ultrasonic")
                obs_v, obs_w, obs_reason = auto_avoidance.evaluate(
                    ranges=ranges_data,
                    slam_info=slam_info,
                    current_time=sim_time,
                    stereo_points=stereo_pts,
                    ultrasonic_data=us_pkt,
                )
                drive_v = -obs_v if bogie_first else obs_v
                if enable_6ws and "CRAB_6WS_CLIMB" in obs_reason:
                    crab_ang = -obs_w if bogie_first else obs_w
                    _, _, w_speeds, s_angles = maneuver_controller.compute_6ws_crab(
                        drive_v, crab_ang, dt=sim_dt, actual_steer_angles_6=list(current_steer_pos)
                    )
                elif "STAIR_SNAKE_CLIMB" in obs_reason or "APPROACH_STEER" in obs_reason:
                    snake_steer = -obs_w if bogie_first else obs_w
                    _, _, w_speeds, s4 = maneuver_controller.compute_4ws_snake(
                        drive_v, snake_steer, dt=sim_dt
                    )
                    s_angles = [s4[0], 0.0, s4[1], s4[2], 0.0, s4[3]] if enable_6ws else s4
                else:
                    corner_actual = [current_steer_pos[0], current_steer_pos[2], current_steer_pos[3], current_steer_pos[5]] if enable_6ws else list(current_steer_pos)
                    _, _, w_speeds, s4 = maneuver_controller.compute_4ws(
                        drive_v, obs_w, dt=sim_dt, actual_steer_angles=corner_actual
                    )
                    s_angles = [s4[0], 0.0, s4[1], s4[2], 0.0, s4[3]] if enable_6ws else s4
                if slam_info.get("tcs_active", False):
                    w_speeds = maneuver_controller.apply_traction_control(w_speeds, slam_info.get("wheel_slips", []))

                # Run Model 2 RL Traction Policy at 50 Hz (control decimation = 4 steps)
                if rl_traction is not None and (step % 4 == 0) and abs(obs_v) > 0.05:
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
                if rl_traction is not None and rl_traction.backend != "analytical_fallback" and abs(obs_v) > 0.05 and ("GOAL_REACHED" not in obs_reason):
                    snake_active = "STAIR_SNAKE_CLIMB" in obs_reason
                    safe_alphas = [float(np.clip(a, 0.75, 1.35)) for a in last_rl_alphas] if snake_active else last_rl_alphas
                    w_speeds, s_angles = maneuver_controller.apply_rl_traction(
                        w_speeds, s_angles, safe_alphas, last_rl_delta_steers,
                        enable_6ws=enable_6ws, apply_steer_bite=not snake_active,
                    )

                hil_server.target_wheel_velocities[:] = w_speeds
                hil_server.target_steer_angles[:] = s_angles
                step_name = f"AUTO_{auto_branch.upper()}"

            elif maneuver_test:
                # 5-Step Autonomous Maneuver Sequence requested by user:
                # 1. Move front a bit (0 to 2.5s)
                # 2. Rotate left with convergent 4WS point turn (2.5 to 5.5s)
                # 3. Move forward in new heading (5.5 to 8.5s)
                # 4. Rotate right with convergent 4WS point turn (8.5 to 11.5s)
                # 5. Move forward again (11.5 to 15.0s)
                if sim_time < 2.5:
                    step_name = "1/5: MOVE FORWARD"
                    cmd_v, cmd_w = 0.45, 0.0
                elif sim_time < 5.5:
                    step_name = "2/5: ROTATE LEFT (POINT TURN)"
                    cmd_v, cmd_w = 0.0, 1.4
                elif sim_time < 8.5:
                    step_name = "3/5: MOVE FORWARD"
                    cmd_v, cmd_w = 0.45, 0.0
                elif sim_time < 11.5:
                    step_name = "4/5: ROTATE RIGHT (POINT TURN)"
                    cmd_v, cmd_w = 0.0, -1.4
                else:
                    step_name = "5/5: MOVE FORWARD"
                    cmd_v, cmd_w = 0.45, 0.0

                _, _, w_speeds, s_angles = maneuver_controller.compute_4ws(
                    cmd_v, cmd_w, dt=sim_dt, actual_steer_angles=list(current_steer_pos)
                )
                hil_server.target_wheel_velocities[:] = w_speeds
                hil_server.target_steer_angles[:] = s_angles
            else:
                # Poll commands from Raspberry Pi & update Watchdog
                hil_server.poll_commands()
                step_name = "HIL_PI_CONTROL"

            # Compute closed-loop drive wheel torques (boost kp during staircase/rock climbing or manual mode)
            wheel_kp = 5.5 if (manual_mode or "STAIR" in step_name or (auto_branch != "none" and "CLIMB" in obs_reason)) else 3.5
            torques = hil_server.compute_joint_torques(current_wheel_w, kp=wheel_kp, kd=0.08)
            for idx, dof in enumerate(wheel_dofs):
                joint_f_np[dof] = torques[idx]

            # Compute closed-loop corner steering servo torques (smooth convergent point turns)
            steer_torques = hil_server.compute_steer_torques(current_steer_pos, current_steer_vel, kp=120.0, kd=5.0)
            for idx, dof in enumerate(steer_dofs):
                joint_f_np[dof] = steer_torques[idx]

            control.joint_f.assign(wp.array(joint_f_np, dtype=wp.float32, device=device))

            # Step Physics (Collision + MuJoCo Solver)
            pipeline.collide(state_in, contacts)
            solver.step(state_in, state_out, control, contacts, sim_dt)
            state_in.assign(state_out)

            # Query ground truth chassis pose
            body_q_np = state_in.body_q.to("cpu").numpy()
            chassis_pos = body_q_np[0][:3]
            chassis_quat = body_q_np[0][3:7]
            sensor_quat = (
                np.array([chassis_quat[1], -chassis_quat[0], chassis_quat[3], -chassis_quat[2]], dtype=np.float32)
                if bogie_first
                else chassis_quat
            )

            for idx, w in enumerate(wheel_names):
                wheel_angles[f"wheel_{w}"] += float(current_wheel_w[idx]) * sim_dt
            wheel_vels = {f"wheel_{w}": float(current_wheel_w[idx]) for idx, w in enumerate(wheel_names)}

            # Step Sensor Suite & Telemetry (Passing exact 30m multi-chamber wall segments)
            packets = sensors.step(
                sim_time=sim_time,
                chassis_pos=chassis_pos,
                chassis_quat=sensor_quat,
                chassis_lin_vel=None,
                chassis_ang_vel=None,
                wheel_angles=wheel_angles,
                wheel_velocities=wheel_vels,
                obstacles=lidar_obstacles,
                motor_current_draw=2.5,
                wall_segments=mine_env.get_wall_segments(),
                stereo_obstacles=stereo_obstacles,
            )

            # Sample dynamic environmental hazards based on 3D mine location
            env_hazards = mine_env.sample_environmental_hazards(chassis_pos[0], chassis_pos[1], float(chassis_pos[2]))

            latest_imu = sensors.latest_telemetry.get("imu")
            latest_odom = sensors.latest_telemetry.get("odometry")

            if latest_imu and latest_odom:
                lin_acc = latest_imu["linear_acceleration"]
                ang_vel = latest_imu["angular_velocity"]
                eul = latest_imu["euler_angles_deg"]
                imu_p = ImuPacket(
                    timestamp=sim_time,
                    accel_x=float(lin_acc["x"]),
                    accel_y=float(lin_acc["y"]),
                    accel_z=float(lin_acc["z"]),
                    gyro_x=float(ang_vel["x"]),
                    gyro_y=float(ang_vel["y"]),
                    gyro_z=float(ang_vel["z"]),
                    roll=float(np.radians(eul["roll"])),
                    pitch=float(np.radians(eul["pitch"])),
                    yaw=float(np.radians(eul["yaw"])),
                )
                pos_odom = latest_odom["pose"]["position"]
                twist_odom = latest_odom["twist"]
                odom_p = OdometryPacket(
                    timestamp=sim_time,
                    x=float(pos_odom["x"]),
                    y=float(pos_odom["y"]),
                    yaw=float(np.radians(eul["yaw"])),
                    linear_velocity=float(twist_odom["linear"]["x"]),
                    angular_velocity=float(twist_odom["angular"]["z"]),
                    wheel_velocities=[float(w) for w in current_wheel_w],
                )
                env_p = EnvironmentalPacket(
                    timestamp=sim_time,
                    o2_pct=float(env_hazards["o2_pct"]),
                    methane_lel_pct=float(env_hazards["methane_lel_pct"]),
                    coal_dust_mg_m3=float(env_hazards["coal_dust_mg_m3"]),
                    water_detected=bool(env_hazards["water_detected"]),
                    battery_soc_pct=float(sensors.latest_telemetry.get("environment", {}).get("battery_soc_pct", 98.5)),
                )
                lidar_p = None
                if "lidar" in packets and packets["lidar"]:
                    lidar_p = LidarPacket(
                        timestamp=sim_time,
                        ranges=[float(r) for r in packets["lidar"]["ranges"]],
                    )

                us_data = sensors.latest_telemetry.get("ultrasonic") or {}
                hil_pkt = TelemetryPacket(
                    sequence=step,
                    sim_time=sim_time,
                    wall_time=time.time(),
                    imu=imu_p,
                    odometry=odom_p,
                    environmental=env_p,
                    lidar=lidar_p,
                    ultrasonic=us_data,
                )
                hil_server.send_telemetry(hil_pkt)

                # Stream Top-View 2D LiDAR Mapping Dashboard (~15 Hz wall-clock)
                if dash_sock is not None:
                    now_dash = time.perf_counter()
                    if (now_dash - last_dash_env_send) >= 1.5 and dash_env_payload is not None:
                        last_dash_env_send = now_dash
                        try:
                            dash_sock.sendto(dash_env_payload, ("127.0.0.1", dash_port))
                        except Exception:
                            pass
                    if lidar_p is not None and (now_dash - last_dash_scan_send) >= 0.065:
                        last_dash_scan_send = now_dash
                        gas_alert = None
                        if env_p.methane_lel_pct >= 1.0 or env_p.o2_pct < 19.5:
                            gas_alert = f"CH4={env_p.methane_lel_pct:.1f}% O2={env_p.o2_pct:.1f}%"
                        scan_msg = json.dumps({
                            "type": "scan",
                            "sim_time": round(sim_time, 3),
                            "x": round(float(chassis_pos[0]), 4),
                            "y": round(float(chassis_pos[1]), 4),
                            "yaw": round(float(np.radians(eul["yaw"])), 4),
                            "speed": round(float(odom_p.linear_velocity), 3),
                            "state": obs_reason if auto_branch != "none" else step_name,
                            "gas_alert": gas_alert,
                            "ranges": [round(float(r), 3) for r in lidar_p.ranges],
                        }).encode("utf-8")
                        try:
                            dash_sock.sendto(scan_msg, ("127.0.0.1", dash_port))
                        except Exception:
                            pass

            # Render frame with NewtonGL at decoupled timelapse cadence
            if viewer is not None and (step % steps_per_frame == 0):
                viewer.begin_frame(sim_time)
                viewer.log_state(state_in)
                viewer.end_frame()

                # Smooth camera tracking down the 24m subterranean tunnel
                # In follow mode: translate camera position along with rover displacement
                # WITHOUT overriding or resetting user's mouse orbit (pitch/yaw), zoom, or pan!
                if cam_state["mode"] == "follow" and cam_state["prev_chassis_pos"] is not None:
                    dx = float(chassis_pos[0] - cam_state["prev_chassis_pos"][0])
                    dy = float(chassis_pos[1] - cam_state["prev_chassis_pos"][1])
                    dz = float(chassis_pos[2] - cam_state["prev_chassis_pos"][2])
                    if abs(dx) > 1e-5 or abs(dy) > 1e-5 or abs(dz) > 1e-5:
                        from pyglet.math import Vec3 as PyVec3
                        viewer.camera.pos = PyVec3(
                            viewer.camera.pos.x + dx,
                            viewer.camera.pos.y + dy,
                            viewer.camera.pos.z + dz
                        )
                        viewer.camera.pivot = PyVec3(
                            viewer.camera.pivot.x + dx,
                            viewer.camera.pivot.y + dy,
                            viewer.camera.pivot.z + dz
                        )
                cam_state["prev_chassis_pos"] = np.copy(chassis_pos)

                # Real-time pacing for true timelapse playback at exact requested sim_speed
                if sim_speed > 0.0:
                    target_frame_duration = (sim_dt * steps_per_frame) / sim_speed
                    elapsed = time.perf_counter() - t_frame_start
                    if target_frame_duration > elapsed:
                        time.sleep(target_frame_duration - elapsed)
                    t_frame_start = time.perf_counter()

            # 1 Hz Terminal Log
            now_w = time.time()
            if (now_w - last_status_print) >= 1.0:
                last_status_print = now_w
                status_watchdog = "TRIPPED" if hil_server.watchdog_tripped else "NOMINAL"
                steer_deg = [round(float(np.degrees(s)), 1) for s in current_steer_pos]
                extra_info = f" | {obs_reason}" if auto_branch != "none" else ""
                print(f"[Sim T={sim_time:.1f}s | {step_name}] Pos=({chassis_pos[0]:.2f}, {chassis_pos[1]:.2f}, {chassis_pos[2]:.2f})m | "
                      f"Speed={odom_p.linear_velocity:.2f}m/s | "
                      f"Steer={steer_deg}° | "
                      f"Watchdog={status_watchdog}{extra_info}")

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
        print("\n[HIL Simulation] Server closed safely.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. HIL Simulation Runner")
    parser.add_argument("--pi-ip", type=str, default="127.0.0.1", help="Target Raspberry Pi IP")
    parser.add_argument("--duration", type=float, default=120.0, help="Run duration in seconds (default: 120s)")
    parser.add_argument("--visualizer", type=str, default="none", choices=["none", "newton_gl"])
    parser.add_argument("--device", type=str, default="cuda:0")
    parser.add_argument("--clear-path", action="store_true", help="Clear all box obstacles from tunnel")
    parser.add_argument("--maneuver-test", "--test-maneuver", dest="maneuver_test", action="store_true", help="Execute 5-step forward/point-turn maneuver test")
    parser.add_argument("--auto-branch", type=str, default="chamber_c", choices=["none", "chamber_c", "chamber_b"], help="Execute onboard autonomy directly in simulator (default: chamber_c)")
    parser.add_argument("--env", type=str, default="real_mesh", choices=["real_mesh", "singareni", "staircase", "synthetic"], help="Mine environment geometry: real_mesh, singareni, staircase, or synthetic")
    parser.add_argument("--sim-speed", "--speed", dest="sim_speed", type=float, default=4.0, help="Simulation speed multiplier (default: 4.0 = 4x timelapse speed, 0 = unthrottled max GPU speed)")
    parser.add_argument("--fast", "--unthrottled", dest="unthrottled", action="store_true", help="Run at unthrottled maximum GPU warp speed")
    parser.add_argument("--camera-mode", type=str, default="follow", choices=["follow", "free"], help="Initial camera mode: follow (chase rover with full mouse orbit/zoom freedom) or free (unlocked world camera)")
    parser.add_argument("--dashboard", dest="dashboard", action="store_true", default=None, help="Force enable the 2D top-view LiDAR mapping dashboard")
    parser.add_argument("--no-dashboard", dest="dashboard", action="store_false", help="Disable the 2D top-view LiDAR mapping dashboard")
    parser.add_argument("--bogie-first", action="store_true", help="Flip rover 180 deg so the bogie (rear) side leads as front with all sensors")
    parser.add_argument("--6ws", "--6wd", dest="enable_6ws", action="store_true", help="Enable 6-Wheel Independent Steering (adds middle wheel steering servos for 6WS crab-walk)")
    parser.add_argument("--manual", "--game", dest="manual_mode", action="store_true", help="Interactive game mode: WSAD=Front, Arrows=Back, F/B=Middle")
    args = parser.parse_args()

    effective_speed = 0.0 if args.unthrottled else (1.0 if (args.manual_mode and args.sim_speed == 4.0) else args.sim_speed)
    use_dashboard = (args.visualizer == "newton_gl" and not args.manual_mode) if args.dashboard is None else args.dashboard

    run_hil_simulation(
        pi_ip=args.pi_ip,
        duration_s=args.duration,
        visualizer=args.visualizer,
        device=args.device,
        clear_path=args.clear_path,
        maneuver_test=args.maneuver_test,
        auto_branch=args.auto_branch,
        sim_speed=effective_speed,
        camera_mode=args.camera_mode,
        env_type=args.env,
        enable_dashboard=use_dashboard,
        bogie_first=args.bogie_first,
        enable_6ws=args.enable_6ws,
        manual_mode=args.manual_mode,
    )
