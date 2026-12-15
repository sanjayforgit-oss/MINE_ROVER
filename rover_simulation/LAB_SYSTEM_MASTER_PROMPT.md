# M.I.N.E.R.S. Lab System Master Handoff Prompt (RTX 3080)

Copy and paste the prompt below into Antigravity on your **Lab System (RTX 3080)** after transferring `rover_simulation`.

---

## Master Prompt for Lab Antigravity Agent

> You are working on the **M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)** subterranean rescue rover digital twin (`rover_simulation`).
>
> ### 1. About Our Mine Rover
> - **Platform:** Authentic 6-Wheel Drive (6WD), 4-Wheel Steering (4WS) Rocker-Bogie NASA JPL Open Source Rover (OSR) digital twin running in NVIDIA Newton / Warp (`SolverMuJoCo`), paired with a Hardware-in-the-Loop (HIL) Raspberry Pi 5 + Hailo-8 AI HAT+ autonomy stack.
> - **Dimensions (`source/miners/robot/rover_config.py`):**
>   - Inner Frame (Chassis): `425 mm × 285 mm × 93 mm`, mass `27.0 kg`
>   - Wheel Radius / Width: `75 mm` (`150 mm` dia) / `100 mm` width
>   - Wheelbase: `541.6 mm` (`691.6 mm` total length) | Mid Track: `545.8 mm` (`645.8 mm` total width)
>   - Motor Speeds: `0.90 m/s` (`12.0 rad/s`) cruise, `0.65 m/s` (`8.67 rad/s`) Snake Climb, `24.0 N·m` stall torque
> - **Sensors & Climbing:**
>   - Waveshare IMX219-83 Stereo Camera (`0.40–2.80 m` range, 2.5D elevation costmap)
>   - 360° RPLiDAR A1 + IMU + Wheel Encoders + Gas/Water environmental sensors (`MARK_AND_CONTINUE` policy)
>   - 4× `45°` downward-tilted ultrasonic sensors (`front_left_ground_45`, `front_right_ground_45`, `rear_left_ground_45`, `rear_right_ground_45`) for step detection and rear-wheel step clearance confirmation
>   - **4WS Snake Method (`STAIR_SNAKE_CLIMB`):** All 6 wheels drive forward while front/rear corners counter-steer `±30°` in an S-wave to climb `9.0 cm` steps cleanly.
>
> ### 2. Folder & File Architecture
> - `source/miners/robot/` — `rover_config.py`, `rover.py`, `geometry.py`, `joints.py` (NASA OSR CAD meshes & Newton articulation)
> - `source/miners/environment/` — `mine_environment.py` (synthetic multi-chamber, `staircase`, `real_mesh` 40m mine, `singareni` gallery)
> - `source/miners/sensors/` — `sensor_suite.py`, `stereo_camera.py` (IMX219-83 + Zero-Lux/dust), `ultrasonic.py` (including 4× 45° ground sensors), `lidar.py`, `imu.py`, `encoders.py`, `environmental.py`
> - `source/miners/rl/` — `traction_env.py` (**Step 3** Domain-Randomized multi-world Newton RL environment: randomizes rover body scale `0.80–1.25×`, wheel radius `52–92 mm`, wheel width `55–115 mm`, motor speed `7.5–17.5 rad/s`, torque `12–32 N·m`, and mud/slurry/gravel/rock_steps/ruts friction `μ = 0.22–2.20`)
> - `raspberry_pi/miners_ai/` — `rl_traction.py` (50 Hz hardware-agnostic ONNX/NumPy Model 2 inference), `hailo_inference.py` (YOLOv8s `.hef` Model 1), `models/traction_policy.onnx` & `.npz`
> - `raspberry_pi/miners_slam/` — `slam_node.py` (2D LiDAR SLAM + all-wheel slip odometry freeze when `S_global > 0.70` for `> 0.35 s`, fused with `rl_p_slip`)
> - `raspberry_pi/miners_navigation/` — `obstacle_avoidance.py`, `costmap_25d.py`
> - `raspberry_pi/miners_control/` — `skid_controller.py` (4WS point turn, Snake Method, `apply_rl_traction`)
> - `scripts/` — `train_traction_rl.py` (PPO trainer with `last.pt`/`best.pt` pause-resume + `training_metrics.csv`), `simulate_hil_rover.py` (main HIL simulator), `lidar_dashboard.py`
> - `assets/` — NASA OSR STL meshes (`assets/rover/`) and 3D mine `.obj` meshes (`assets/environment/`)
> - `checkpoints/rl_traction/` — `last.pt`, `best.pt`, `training_metrics.csv`
>
> ### 3. Your Tasks on This Lab System (RTX 3080)
> 1. **Standalone Python Environment Setup (No Isaac Sim / Isaac Lab Needed):**
>    - **Important:** This project runs directly on **NVIDIA Newton + MuJoCo-Warp + PyTorch**—you do **NOT** need to install the full Isaac Sim or Isaac Lab software.
>    - Create a Python 3.11 or 3.12 virtual environment (`python -m venv .venv` or `uv venv`) and install CUDA PyTorch + Newton (`newton`, `warp-lang`, `mujoco`, `mujoco-warp`) + `trimesh`, `numpy`, `onnx`, `onnxscript`, `gymnasium` (and `pyglet` only if using `--visualizer newton_gl`).
>    - Verify `python -c "import torch, warp, newton; from newton.solvers import SolverMuJoCo; print(torch.cuda.is_available())"` prints `True`.
>    - If the repo is not at `E:\miners\rover_simulation`, update `MESH_BASE` in `source/miners/robot/geometry.py` and `ASSET_DIR` in `source/miners/environment/mine_environment.py` to match the local path.
> 2. **Run Full Step 3 PPO Training (Fresh Start):**
>    Run `scripts/train_traction_rl.py --num-envs 64 --total-steps 5000000 --save-interval 10` (or `--num-envs 32` if VRAM is tight).
>    - Monitor `checkpoints/rl_traction/training_metrics.csv` (`mean_reward` increasing, `mean_slip` decreasing, `slip_pred_mse` converging toward `< 0.02`, `mean_fwd_speed_mps` stabilizing).
>    - When complete, verify `raspberry_pi/miners_ai/models/traction_policy.onnx` is `< 100 KB` and `checkpoints/rl_traction/best.pt` is saved.
> 3. **Post-Training Validation:**
>    Run `scripts/simulate_hil_rover.py --env staircase --auto chamber_c --duration 60.0 --fast --no-dashboard` and confirm the trained RL policy runs cleanly and reaches `CHAMBER_C_PRIMARY_GOAL_REACHED`.
> 4. **Summarize Metrics:** Report final `mean_reward`, `mean_slip`, `slip_pred_mse`, `mean_fwd_speed_mps`, and ONNX file size so we can copy `traction_policy.onnx`, `traction_policy.npz`, and `best.pt` back to the laptop / Raspberry Pi 5.
