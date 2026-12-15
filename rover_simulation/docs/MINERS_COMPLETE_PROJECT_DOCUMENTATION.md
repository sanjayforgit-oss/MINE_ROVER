# M.I.N.E.R.S. — Complete Engineering Process, Iterations, Failures & Resolutions

**Project:** M.I.N.E.R.S. (*Mobile Intelligent Navigation & Emergency Rescue System*)  
**Team ID:** `VK26-IITH-SM-0236`  
**Theme:** Sustainable Mining — Worker Health, Safety & Environmental Hazard Tracking  
**Simulation & Compute Stack:** NVIDIA Newton (`1.6.1`) + MuJoCo-Warp (`3.12.0`) + PyTorch (`2.11.0+cu130`) + Hardware-in-the-Loop (HIL) Raspberry Pi 5 & Hailo-8 AI HAT+  
**Document Scope:** End-to-end record of the development process, architectural iterations, hardware/software milestones, failures encountered, and engineering resolutions from **Phase 0** through **3D CAD & RL Deployment**.

---

## 1. Project Overview & Core Objectives

The **M.I.N.E.R.S.** rover is a 6-Wheel Drive (6WD), 4-Wheel Steering (4WS) Rocker-Bogie subterranean rescue robot modeled after the **NASA JPL Open Source Rover (OSR)**. Before committing to physical fabrication and deployment in hazardous coal and metalliferous mines, we built a **1:1 physics-accurate Digital Twin** and **Hardware-in-the-Loop (HIL) Autonomy Stack** to validate:
1. **Terramechanics & Mobility:** Traversing unpaved bedrock, loose rubble, $9.0\text{ cm}$ steps / $45\text{ cm}$ staircases, coal dust, and wet mud slurries without high-centering or excessive body roll.
2. **Zero-Lux & Hazardous Perception:** 360° 2D LiDAR, binocular stereo vision (`IMX219-83`) in `0.0 Lux` darkness with dust attenuation, 6-axis IMU, wheel encoders, 4× $45^\circ$ downward ground ultrasonics, and stratified multi-gas sensing ($CH_4$, $CO$, $CO_2$, $O_2$, water sump, dust).
3. **Hardware-in-the-Loop (HIL) Reusability:** Identical `raspberry_pi/` autonomy code communicating over UDP (`9870` telemetry / `9871` commands) in simulation and over GPIO/I2C/UART on physical Raspberry Pi 5 hardware via a Hardware Abstraction Layer (`BaseHardwareAdapter`).
4. **Domain-Randomized Reinforcement Learning (RL):** Training a lightweight (`< 100 KB` ONNX/NumPy) PPO traction & slip-estimation policy (`traction_policy.onnx`) running at 50 Hz on Raspberry Pi 5.
5. **3D-Printable Mechanical Fabrication:** Exporting 1:1 millimeter-scaled STL/GLB CAD models for the Rocker-Bogie suspension, cleated wheels, mounting bushings, and a LiDAR-safe telescopic gas sensor mast.

---

## 2. Chronological Development Process & Iterations

### Phase 0: Environment Inspection & GPU Physics Benchmarking
- **Goal:** Establish a fast, GPU-accelerated multi-body physics environment isolated on `E:\miners\rover_simulation` (protecting `C:\` storage).
- **Implementation:** Verified Python `3.12.13`, PyTorch `2.11.0+cu130`, NVIDIA Warp `1.17.0`, Newton `1.6.1`, and `mujoco_warp 3.12.0` on the development laptop (RTX 5050, 8 GB VRAM).
- **Verification:** `scripts/inspect_environment.py` ran a 100-step rigid-body drop test at **104.0 Hz** on CUDA (`documentation/ENVIRONMENT_REPORT.md`).

### Phase 1 & 2: NASA JPL OSR Mechanical Digital Twin & Drivetrain
- **Goal:** Build an authentic 6WD + 4WS Rocker-Bogie rover with realistic mass, inertia, and passive suspension articulation.
- **Specifications (`source/miners/robot/rover_config.py`, `rover.py`, `geometry.py`, `joints.py`):**
  - **Chassis:** `425 mm × 285 mm × 93 mm`, total rover mass `27.0 kg`, ground clearance `105 mm`.
  - **Wheelbase / Track:** `541.6 mm` wheelbase (`691.6 mm` total length), `545.8 mm` mid-track (`645.8 mm` total width).
  - **Wheels:** `150 mm` diameter (`75 mm` radius), `100 mm` width, high-traction knobby rubber treads ($\mu = 2.20$).
  - **Articulation:** 15 rigid bodies, 20 DOFs, mechanical top differential crossbeam coupling left/right rockers ($\theta_{\text{left}} = -\theta_{\text{right}}$).
  - **Actuators:** 6 planetary DC gearmotors (`24.0 N·m` stall torque, closed-loop PD velocity control) + 4 corner steering servos (`15.0 N·m`, bounded `±42°`).

### Phase 3 & 4: Sensor Suite & Subterranean Hazard Modeling
- **Goal:** Simulate realistic noisy sensors matching physical hardware.
- **Implementation (`source/miners/sensors/`):**
  - **360° 2D LiDAR (`lidar.py`):** 360 rays ($1^\circ$ resolution), `0.12–8.0 m` range, `0.015 m` Gaussian noise, raycasting against both 2D wall segments and 3D obstacle boxes.
  - **IMU (`imu.py`) & Encoders (`encoders.py`):** 100 Hz 6-axis gyro/accel and 50 Hz wheel tick odometry.
  - **Stereo Camera (`stereo_camera.py`):** Waveshare `IMX219-83` (`0.40–2.80 m` range, 2.5D elevation costmap) with `0.0 Lux` darkness and coal-dust attenuation.
  - **Environmental Sensors (`environmental.py`):** $O_2$ depletion (`< 19.5%`), $CH_4$ buoyancy stratification, coal dust (`mg/m³`), floor water sump detection, and 12.8V LiFePO4 battery SoC.
  - **4× 45° Ground Ultrasonics (`ultrasonic.py`):** `front_left_ground_45`, `front_right_ground_45`, `rear_left_ground_45`, `rear_right_ground_45` for step detection and rear-wheel step clearance confirmation.

### Phase 5 & HIL: Raspberry Pi 5 Autonomy Stack & UDP Bridge
- **Goal:** Decouple the autonomy brain (`raspberry_pi/`) from the physics engine (`source/miners/`) so zero code changes are needed for physical deployment.
- **Implementation:**
  - **HIL Bridge (`source/miners/hil_bridge/hil_server.py`, `protocol.py`):** Asynchronous UDP bridge (`9870` telemetry out, `9871` motor commands in) with a **350 ms safety watchdog**.
  - **SLAM & Occupancy Grid (`raspberry_pi/miners_slam/slam_node.py`, `occupancy_grid.py`):** 0.05 m resolution Bresenham log-odds 2D occupancy grid, IMU yaw fusion, proactive corridor-centering PD control, and slip-triggered encoder freeze.
  - **Obstacle Avoidance & Mission Manager (`obstacle_avoidance.py`, `mission_manager.py`):** Dimensional standoff braking (`1.05 m` stop, `2.80 m` slowdown), latched slalom lane selection (`LEFT`/`RIGHT`), `MARK_AND_CONTINUE` gas hazard pinning, and ATEX retreat logic.
  - **Edge AI (`hailo_inference.py`):** Hailo-8 NPU wrapper (`yolov8s_hailo8.hef`) with CPU fallback for trapped survivor detection.
  - **Validation:** Passed all 9 HIL criteria (A–I) in `tests/test_end_to_end_hil.py` and `tests/test_raspberry_pi_stack.py`.

### Phase 6 & 7: Multi-Chamber Mine, Staircase Snake Climb & Live 2D Dashboard
- **Goal:** Validate end-to-end rescue missions in authentic 3D mine geometry and 45 cm staircases.
- **Implementation:**
  - **Environments (`source/miners/environment/mine_environment.py`):** Synthetic multi-chamber 90° crosscut maze, `real_mesh` 40m arched DARPA SubT gallery (`real_subterranean_mine_40m.obj`), `singareni` gallery, and `staircase` (5-step `9.0 cm` rise / `45 cm` total climb).
  - **4WS Snake Method (`skid_controller.py`):** `STAIR_SNAKE_CLIMB` mode counter-steers front/rear corners `±30°` in an S-wave while all 6 wheels drive forward at `0.65 m/s` (`8.67 rad/s`).
  - **2D LiDAR Dashboard (`scripts/lidar_dashboard.py`):** Real-time Tkinter/Matplotlib subprocess over UDP (`127.0.0.1:9875`) with 3 tabs (Side-by-Side, Raw LiDAR Map, 3D Tunnel Overlay) and real-time gas hazard alert pins.
  - **Verified Results:** Reached `CHAMBER_C_PRIMARY_GOAL_REACHED` across both the 40m slalom mine (`T = 86.7 s`) and the 5-step staircase (`test_multi_chamber_junction.py`, `simulate_hil_rover.py`).

### Step 3: Domain-Randomized RL Traction & Slip Controller
- **Goal:** Replace fixed heuristic traction limits with an adaptive RL controller trained across diverse terrains and rover variations, small enough to run at 50 Hz on Raspberry Pi 5.
- **Implementation:**
  - **RL Environment (`source/miners/rl/traction_env.py`):** Multi-world Newton GPU environment (`DomainRandomizedTractionEnv`) randomizing chassis scale (`0.80–1.25×`), wheel radius (`52–92 mm`), wheel width (`55–115 mm`), motor speed (`7.5–17.5 rad/s`), stall torque (`12–32 N·m`), and 5 terrain types (mud, slurry, gravel, rock_steps, ruts; $\mu = 0.22\text{–}2.20$).
  - **PPO Trainer (`scripts/train_traction_rl.py`):** Supports `--num-envs` scaling, `NewtonGL` live visualization, `Ctrl+C` pause/resume via `checkpoints/rl_traction/last.pt` & `best.pt`, `training_metrics.csv` logging, and automatic ONNX/NPZ export (`raspberry_pi/miners_ai/models/traction_policy.onnx` at **54.4 KB**).
  - **Inference Engine (`raspberry_pi/miners_ai/rl_traction.py`):** 50 Hz hardware-agnostic ONNX/NumPy inference feeding slip probability `rl_p_slip` to SLAM and torque/speed modulation to `apply_rl_traction`.
  - **Lab Training Run (RTX 3060 12 GB):** Executed to ~500,000 steps (`simulation_tasklog.docx`), showing clear learning:
    - Mean reward rose from **`+0.096`** to **`+0.366`** (peak **`+0.716`**).
    - Mean slip decreased from **`0.583`** to **`0.557`**.
    - Slip prediction MSE dropped from **`0.1517`** to **`0.0828`**.

### Mechanical Fabrication & Telescopic Gas Mast Design (3D Printable CAD)
- **Rocker-Bogie & Wheels (`scripts/export_3d_printable_models.py`, `scripts/view_rocker_bogie_3d.py`):**
  - Exported 13 millimeter-scaled STLs (rocker arms, bogie arms, 4 steering knuckles, differential crossbeam, turnbuckles, cleated wheels, rim cores, and M12 pivot bearing bushings) + `rocker_bogie_suspension_assembly.glb` + interactive HTML viewer (`3d_print_models/rocker_bogie_and_wheels/`).
- **LiDAR-Safe Telescopic Gas Sensor Mast (`scripts/export_telescopic_mast_3d.py`, `scripts/view_telescopic_mast_3d.py`, `telescopic_gas_profiler.py`):**
  - Designed a 3-stage motorized mast + louvered multi-gas pod ($CH_4$, $CO$, $CO_2$, $O_2$, BME280) + rear-deck clamp + T8 lead-screw coupler (`3d_print_models/telescopic_sensor_mast/`).
  - Retracted height sits below the LiDAR optical plane (`z = 0.088 m`); extended height reaches `+260 mm` stroke (`399.0 mm` assembly height) to sample roof $CH_4$ vs. floor $CO_2$.
  - Integrated `TelescopicGasProfiler` + `slam.mapping_paused` and verified all transitions in `tests/test_telescopic_profiler.py`.

---

## 3. Failures Faced & How We Overcame Them

| # | Area | Failure / Problem Faced | Root Cause | Engineering Solution & Outcome |
|---|---|---|---|---|
| **1** | **Rocker-Bogie Climbing** | Rover wheels hung up or failed to articulate smoothly over uneven rock obstacles in early physics tests. | Passive rocker/bogie pivot damping was overly stiff, resisting natural terrain conformity. | Reduced joint damping to `0.05 N·m·s/rad` and aligned wheel ground contact within `0.2 mm` precision, restoring passive NASA OSR climbing behavior. |
| **2** | **In-Place Turning** | Pure skid-steering in place caused severe lateral tire scrub, twisting rocker arms, lifting wheels, and excessive body roll. | Fixed-heading wheels dragging sideways on high-friction ground ($\mu = 2.20$). | Implemented **4-Wheel Independent Steering (4WS)** with tangential corner alignment (`±40.0°` nominal, `±42°` bounded) and enforced `v = 0.0 m/s` during turns, reducing max roll to **`0.94°`** (`< 6.0°` limit). |
| **3** | **Corridor Navigation** | Rover drifted and collided with tunnel walls ("wall dashes") during straight-line travel. | Open-loop heading drift and delayed reactive avoidance near walls. | Added proactive corridor-centering PD control in `slam_node.py` using median left/right LiDAR rays (`d_left`, `d_right`) fused with IMU yaw (`test_slam_and_centering.py` passed). |
| **4** | **3D Mine Mesh Physics & LiDAR** | Driving on raw high-poly 3D mine `.obj` meshes caused wheel snagging, while discrete mesh seams leaked LiDAR rays. | Non-convex triangle mesh contact instabilities and tiny gaps between wall polygons. | Separated visual and collision representations: set the 40m 3D gallery mesh to visual-only (`shape_collision_group = 0`), added smooth lateral collision walls (`y = ±3.15 m`), and sliced 2D wall segments (`real_mine_wall_segments.npy`) with analytical boundary raycasting in `lidar.py`. |
| **5** | **Staircase Climbing** | Rover failed to initiate the 4WS "Snake Method" on the 45 cm staircase and risked dropping rear wheels prematurely. | Standard forward LiDAR could not see step edges below chassis height or confirm rear-wheel clearance. | Added 4× `45°` downward ground ultrasonic sensors (`ultrasonic.py`) and implemented `STAIR_SNAKE_CLIMB` (`±30°` counter-steer S-wave, all 6 wheels driving at `0.65 m/s`), reaching `CHAMBER_C_PRIMARY_GOAL_REACHED`. |
| **6** | **Zero-Lux & Slip Odometry** | Wheel encoders drastically over-reported forward distance when wheels spun in mud/slurry, corrupting SLAM map alignment. | Dead-reckoning trusted wheel ticks even under severe wheel slip. | Added global slip observer in `slam_node.py`: when `S_global > 0.70` for `> 0.35 s` (fused with `rl_p_slip`), encoder odometry freezes automatically (`encoder_frozen = True`). |
| **7** | **Multi-World RL Crash** | `ValueError: SolverMuJoCo requires homogeneous worlds` crashed `DomainRandomizedTractionEnv` at startup. | Procedural terrain randomization generated varying numbers of collision shapes across parallel worlds. | Standardized terrain generation in `traction_env.py` so every parallel world instantiates the exact same shape count (12 procedural terrain shapes per world). |
| **8** | **RL Joint Indexing Error** | `KeyError: 'lf'` raised during RL action/observation mapping. | Short wheel corner keys (`lf`, `rf`, etc.) did not match full Newton articulation joint names. | Mapped short corner keys cleanly to full joint labels (`wheel_lf`, `steer_lf`, etc.) inside `traction_env.py`. |
| **9** | **Lab PC Deployment (`No module named pip` & No Isaac Sim)** | Lab systems (RTX 3060 & RTX 3080) lacked full Isaac Sim / Isaac Lab installations and threw environment setup errors. | Assumption that full Omniverse Isaac Sim was required to run Newton RL training. | Decoupled the project to run natively on standalone **Newton + MuJoCo-Warp + PyTorch** (no Isaac Sim required). Documented exact pip setup, VRAM-tuned `--num-envs` (`12` / `24` / `64`), and `last.pt` cross-GPU resume in `LAB_SYSTEM_MASTER_PROMPT.md` and `TRAINING_COMMANDS.md`. |
| **10** | **3D CAD Boolean Failure** | `KeyError: Trimesh` occurred when generating hollow pivot bushings and telescopic sleeves via mesh boolean difference. | `trimesh` boolean difference requires external optional engines (Blender/OpenSCAD/Manifold) not installed in the venv. | Replaced boolean subtraction with native `trimesh.creation.annulus` (for bushings in `export_3d_printable_models.py`) and a multi-slab hollow-wall fallback builder in `export_telescopic_mast_3d.py`, producing clean, watertight STLs. |
| **11** | **Telescopic Mast vs. LiDAR Occlusion** | Elevating a vertical gas sensor mast inside the 360° LiDAR plane would create phantom obstacle walls on the SLAM occupancy grid. | 2D planar LiDAR at `z = 0.088 m` scans any structure protruding into its horizontal sweep. | Engineered a 2-part fix: (1) Mechanical mast retracts `< 85 mm` (below LiDAR plane) during transit; (2) Software `TelescopicGasProfiler` sets `slam.mapping_paused = True` while halting, extending (`+260 mm`), sampling Floor/Mid/Roof gases, retracting, and resuming SLAM cleanly. |

---

## 4. Key Repository Reference Map

| Component | Key File(s) |
|---|---|
| **Rover Config & Kinematics** | [rover_config.py](file:///e:/miners/rover_simulation/source/miners/robot/rover_config.py), [rover.py](file:///e:/miners/rover_simulation/source/miners/robot/rover.py) |
| **Mine Environments** | [mine_environment.py](file:///e:/miners/rover_simulation/source/miners/environment/mine_environment.py) |
| **Sensor Suite** | [sensor_suite.py](file:///e:/miners/rover_simulation/source/miners/sensors/sensor_suite.py), [lidar.py](file:///e:/miners/rover_simulation/source/miners/sensors/lidar.py), [ultrasonic.py](file:///e:/miners/rover_simulation/source/miners/sensors/ultrasonic.py), [stereo_camera.py](file:///e:/miners/rover_simulation/source/miners/sensors/stereo_camera.py) |
| **RL Traction & Training** | [traction_env.py](file:///e:/miners/rover_simulation/source/miners/rl/traction_env.py), [train_traction_rl.py](file:///e:/miners/rover_simulation/scripts/train_traction_rl.py), [rl_traction.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_ai/rl_traction.py) |
| **HIL Autonomy & SLAM** | [slam_node.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_slam/slam_node.py), [skid_controller.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_control/skid_controller.py), [mission_manager.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_mission/mission_manager.py), [telescopic_gas_profiler.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_mission/telescopic_gas_profiler.py) |
| **Simulators & Dashboards** | [simulate_hil_rover.py](file:///e:/miners/rover_simulation/scripts/simulate_hil_rover.py), [lidar_dashboard.py](file:///e:/miners/rover_simulation/scripts/lidar_dashboard.py) |
| **3D Printable CAD & Viewers** | [export_3d_printable_models.py](file:///e:/miners/rover_simulation/scripts/export_3d_printable_models.py), [export_telescopic_mast_3d.py](file:///e:/miners/rover_simulation/scripts/export_telescopic_mast_3d.py), [view_rocker_bogie_3d.py](file:///e:/miners/rover_simulation/scripts/view_rocker_bogie_3d.py), [view_telescopic_mast_3d.py](file:///e:/miners/rover_simulation/scripts/view_telescopic_mast_3d.py) |
| **Handoff & Commands** | [LAB_SYSTEM_MASTER_PROMPT.md](file:///e:/miners/rover_simulation/LAB_SYSTEM_MASTER_PROMPT.md), [TRAINING_COMMANDS.md](file:///e:/miners/rover_simulation/TRAINING_COMMANDS.md) |
