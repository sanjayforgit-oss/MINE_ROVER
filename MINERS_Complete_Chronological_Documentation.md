# M.I.N.E.R.S. — Complete Chronological Project Documentation, Technical Reference & Issue-Resolution Log

**Project:** M.I.N.E.R.S. (*Mobile Intelligent Navigation & Emergency Rescue System*)  
**Team ID:** `VK26-IITH-SM-0236`  
**Theme:** Sustainable Mining — Worker Health, Safety & Environmental Hazard Tracking  
**Document Type:** Living Master Engineering Log (Updated Chronologically — Every Future Change Appended Here)  
**Last Updated:** December 3, 2026  

---

## PART 1: Chronological Engineering Timeline (Aug 2026 – Dec 2026)

### Phase 1: Initial Concept, Vision Prototype & Rescue Station v1/v2 (Aug 26 – Aug 30, 2026)
* **What We Did:**
  * Authored initial project abstract ([Project_Abstract_Mine_Rescue_System.pdf](file:///e:/miners/Project_Abstract_Mine_Rescue_System.pdf)) and baseline `yolov8n.pt` object detection prototype.
  * Built initial operator ground-station scripts ([rescue_station.py](file:///e:/miners/rescue_station.py), [run_rescue_station.bat](file:///e:/miners/run_rescue_station.bat), [run_rescue_station_v2.bat](file:///e:/miners/run_rescue_station_v2.bat)).
* **Issues & Resolutions:**
  * *Issue:* Baseline `yolov8n.pt` lacked subterranean dark-tunnel and PPE-specific training data (`miner_person`, `safety_helmet`, `safety_vest`, `safety_boots`).
  * *Resolution:* Planned custom multi-source subterranean dataset curation and upgrade to `YOLOv8s`.

---

### Phase 2: Mechanical CAD, 42 cm Chassis Standardization, Electronics & Initial SLAM (Sep 20 – Sep 28, 2026)
* **What We Did:**
  * **Sep 20–21:** Generated initial project reports ([MINEROVER_REPORT.docx](file:///e:/miners/MINEROVER_REPORT.docx), [deep-research-report.md](file:///e:/miners/deep-research-report.md), [ANTIGRAVITY_HANDOFF.md](file:///e:/miners/ANTIGRAVITY_HANDOFF.md)) and upgraded ground station ([rescue_station_v2.py](file:///e:/miners/rescue_station_v2.py), [rescue_station_v3.py](file:///e:/miners/rescue_station_v3.py)).
  * **Sep 21–24:** Designed and standardized 1:1 laser-cut CAD geometry to the **42 cm chassis specification** ([update_all_designs_42cm.py](file:///e:/miners/update_all_designs_42cm.py)):
    * Chassis bases: [rover_base_hexagon.dxf](file:///e:/miners/rover_base_hexagon.dxf), [rover_base_stealth_octagon.dxf](file:///e:/miners/rover_base_stealth_octagon.dxf)
    * Suspension & wheel hardware: [wheel_attachment_bracket.dxf](file:///e:/miners/wheel_attachment_bracket.dxf), [wheel_bracket_spacer_clip.dxf](file:///e:/miners/wheel_bracket_spacer_clip.dxf), [wheel_base_support_crossbar.dxf](file:///e:/miners/wheel_base_support_crossbar.dxf)
  * **Sep 24–28:** Created wiring & motor driver documentation ([MINERS_Hardware_Wiring_Guide.pdf](file:///e:/miners/MINERS_Hardware_Wiring_Guide.pdf), [V1326_12V_Motor_Driver_Wiring_Guide.pdf](file:///e:/miners/V1326_12V_Motor_Driver_Wiring_Guide.pdf), [BTS7960_Dual_Driver_12V_Wiring_Guide.pdf](file:///e:/miners/BTS7960_Dual_Driver_12V_Wiring_Guide.pdf)), ESP32 rescue station ([rescue_station_esp32.py](file:///e:/miners/rescue_station_esp32.py)), 2D SLAM/DXF map utilities ([live_slam_mapper.py](file:///e:/miners/live_slam_mapper.py), [autonomous_nav_engine.py](file:///e:/miners/autonomous_nav_engine.py), [dxf_map_converter.py](file:///e:/miners/dxf_map_converter.py)), and initial Gazebo/ROS2 simulation ([ros2_gazebo_package/](file:///e:/miners/ros2_gazebo_package/gazebo_ros_simulation_launch.py), [gazebo_ros_mine_simulation_3d.html](file:///e:/miners/gazebo_ros_mine_simulation_3d.html)).
* **Issues & Resolutions:**
  * *Issue:* High-friction/high-current 12V gearmotors required high-amperage H-bridge protection and clear wiring separation from 5V logic.
  * *Resolution:* Standardized on Dual BTS7960 43A drivers + Arduino Mega 2560 5V native slave with documented wiring guides and 350 ms serial watchdog.

---

### Phase 3: Architecture Diagrams, CNC Link Plates & Git Consolidation (Oct 4 – Oct 26, 2026)
* **What We Did:**
  * **Oct 4:** Produced system architecture visuals (`miners_architecture_manual.pptx/.svg`, `miners_architecture_human.pptx/.svg`, `miners_technical_approach_human.svg`).
  * **Oct 23:** Generated CNC-ready Rocker-Bogie link plates with tool offsets ([generate_cnc_link_dxf.py](file:///e:/miners/generate_cnc_link_dxf.py), `link_plate_120x8mm_cnc_cut.nc`, `link_plate_120x8mm_R12.dxf`).
  * **Oct 26:** Initialized Git repository (`Initial commit: M.I.N.E.R.S. Autonomous Mine Rescue Rover complete codebase, firmware, CAD designs, simulation, and comprehensive README`).

---

### Phase 4: GPU-Accelerated Newton / MuJoCo-Warp 3D Digital Twin & HIL Stack (Nov 23 – Nov 28, 2026)
* **What We Did:**
  * Built standalone **NVIDIA Newton (`1.6.1`) + MuJoCo-Warp (`3.12.0`)** 200 Hz CUDA digital twin in [rover_simulation/](file:///e:/miners/rover_simulation/scripts/simulate_hil_rover.py) modeling the 15-body, 20-DOF 6WD/4WS NASA JPL OSR Rocker-Bogie rover.
  * Implemented 4WS zero-scrub point turns (`0.94°` max roll), `STAIR_SNAKE_CLIMB` (`±30°` S-wave + 4× 45° downward ultrasonics), zero-lux/dust stereo model (`IMX219-83`), LiDAR-safe telescopic gas mast (`slam.mapping_paused`), and UDP HIL bridge (`9870`/`9871`) with 350 ms watchdog (9/9 HIL compliance).
  * Authored roadmaps and handoff specs ([MINERS_Simulation_Improvement_and_Feature_Roadmap.md](file:///e:/miners/MINERS_Simulation_Improvement_and_Feature_Roadmap.md), [MINERS_Next_Steps_and_Model_Training_Plan.md](file:///e:/miners/MINERS_Next_Steps_and_Model_Training_Plan.md), [MINERS_Complete_StereoVision_Navigation_and_Lab_Execution_Plan.md](file:///e:/miners/MINERS_Complete_StereoVision_Navigation_and_Lab_Execution_Plan.md), [SIMULATION_AI_HANDOFF_REPORT.md](file:///e:/miners/SIMULATION_AI_HANDOFF_REPORT.md)).
* **Issues & Resolutions:**
  * See **Part 2, Section VI** for all 5 physics/CAD/vectorization issues resolved during this phase (mesh snagging & ray leakage, `SolverMuJoCo` homogeneous world constraint, Rocker-Bogie twist, Omniverse decoupling, and `trimesh` boolean failures).

---

### Phase 5: Multi-Workstation AI Training — Model 1 (YOLOv8s) & Model 2 (PPO RL) (Nov 28 – Dec 2, 2026)
* **What We Did:**
  * **Model 1 (`YOLOv8s` on `super user` / `scas-drone-05`, RTX 3060 12 GB):**
    1. Merged & balanced `13,411` underground/PPE images (`DsLMF+`, `roboflow_ppe`, `mine-underground-aio`) across 4 classes (`miner_person`, `safety_helmet`, `safety_vest`, `safety_boots`).
    2. **Fresh 80-Epoch Training:** Achieved **`82.29% mAP@50`** (`72.45%` precision, `80.83%` recall, `5.0 ms/frame`), exported `best.pt` (`22.5 MB`) and `best.onnx` (`44.75 MB`, `opset=11`).
    3. **Fine-Tuning (`miner_behavior_data2023_yolo`):** Continued fine-tuning for 30 epochs, then extended to 50 epochs (`E:\miners\finetune_model1_epoch30_and_50\`, `50epoch\`), and visually compared `epoch 30`, `epoch 50`, and `fresh_epoch80` on real `movie_frames`.
  * **Model 2 (PPO RL Traction on `admin` / `desktop-eg6lgs5`, RTX 3060 12 GB):**
    1. Trained `DomainRandomizedTractionEnv` across 24–32 parallel CUDA worlds (`train_traction_rl.py`) past `10.89M+` steps (`best_reward = 0.8288`, `slip_pred_mse = 0.043–0.053`).
    2. Exported edge-ready `54.4 KB` `traction_policy.onnx` and `.npz` (`raspberry_pi/miners_ai/models/`) for 50 Hz Raspberry Pi 5 execution.
* **Issues & Resolutions:**
  * *Issue 1 (Confusion Matrix Apparent False Positives):* Confusion matrix showed `background` predicted as `miner_person` / `safety_helmet` / `safety_boots`.
  * *Resolution 1:* Exported validation predictions sorted into `<true>-<predicted>` folders (e.g., `background-miner_person`, `background-safety_helmet`) for manual visual review. Confirmed the dataset contained **unlabelled miners and PPE** in background images—meaning Model 1 was genuinely detecting real unlabelled subjects rather than hallucinating.
  * *Issue 2 (Helmet/Boots Detected Without Full Person):* At 30 epochs of fine-tuning, PPE was sometimes detected without the wearer's `miner_person` box.
  * *Resolution 2:* Continued fine-tuning from epoch 30 to epoch 50 on the posture-rich dataset and benchmarked all 3 checkpoints side-by-side on `movie_frames`.

---

### Phase 6: 3-View Live RL Traction & Tunnel-Mapping Verification on `admin` (Dec 3, 2026)
* **What We Did:**
  * Created [simulate_rl_map_demo.py](file:///e:/miners/rover_simulation/scripts/simulate_rl_map_demo.py) and [lidar_dashboard_rl_compare.py](file:///e:/miners/rover_simulation/scripts/lidar_dashboard_rl_compare.py) to evaluate Model 2 (`traction_policy.onnx` via `onnxruntime`) live on `admin` (`desktop-eg6lgs5`) across 3 simultaneous views:
    1. **3D Rover Simulation (`NewtonGL`)** driving through the 40 m `real_mesh` tunnel with obstacles and two low-friction wet mud/slurry slip zones (`mu = 0.14` at `x = 6.5–10.0 m` and `x = 15.5–19.0 m`).
    2. **Original 3D Tunnel + RL-Rectified Map** (Model 2 `p_slip` gating freezes fake wheel-encoder spin).
    3. **Wheel-Encoder-Only Map** (unrectified raw encoder integration showing slip drift).
  * Deployed via Windows Task Scheduler (`MinersRLSimDemo` -> `C:\Users\Public\run_rl_sim_demo.bat`) so both GUI windows display interactively on `admin`'s `Console 1` screen.
* **Issues & Resolutions:**
  * *Issue 1 (PowerShell/OpenSSH Quoting Failures):* Nested `\"` inside `ssh ... "powershell ..."` failed argument parsing.
  * *Resolution 1:* Standardized on writing `.bat`/`.py` scripts locally, verifying with `python -m py_compile`, transferring via `scp`, and launching via `schtasks /Create ... /IT` + `schtasks /Run`.
  * *Issue 2 (`MinersSlam` Scan-Matching Median Stall):* In initial testing (`T = 7.6–13.4 s`), `MinersSlam.update()` estimated `v_true_hat` using `np.median(current_pts)` over all 360° LiDAR rays. Because long static tunnel walls dominated the median, `scan_speed` was underestimated (`~0.02 m/s`), causing `RL-Map` to stall at `x = 0.80 m` while `GT = 2.81 m`.
  * *Resolution 2:* Passed VO-corrected `v_true_fwd` into `MinersSlam.update(..., vo_speed=abs(v_true_fwd_curr))` and implemented smoothed `p_slip` gating (`p_slip_smooth > 0.50` -> `encoder_frozen = True`). Verified in live run (`T = 6.4–7.0 s`): **`RL-Map err = 0.10–0.11 m`** vs. **`Enc-Map drift = 0.38–0.41 m`** (4× lower error even before entering the `6.5 m` mud zone).

---

## PART 2: Rover Simulation Technical Documentation

# M.I.N.E.R.S.: A GPU-Accelerated Hardware-in-the-Loop Digital Twin and Domain-Randomized Traction Framework for Subterranean Mine Rescue Rovers

**Team / Authors:** Team `VK26-IITH-SM-0236`  
**Theme:** Sustainable Mining — Worker Health, Safety & Environmental Hazard Tracking  
**Target Venue Style:** IEEE Robotics & Automation Letters (RA-L) / ICRA / IROS Format  

### Abstract
Subterranean mine disasters present extreme hazards—including explosive methane ($CH_4$) pockets, oxygen deficiency ($O_2 < 19.5\%$), zero-lux coal-dust atmospheres, flooded sumps, and collapsed rockfall terrain—that prevent immediate human entry. **M.I.N.E.R.S.** (*Mobile Intelligent Navigation & Emergency Rescue System*) is a 1:1 physics-accurate Hardware-in-the-Loop (HIL) digital twin and edge-AI autonomy framework for a 6-Wheel Drive (6WD), 4-Wheel Steering (4WS) NASA Open Source Rover (OSR) Rocker-Bogie platform. Built on **NVIDIA Newton (`1.6.1`)** and **MuJoCo-Warp (`3.12.0`)**, the simulator runs rigid-body contact dynamics at 200 Hz on CUDA while streaming asynchronous UDP telemetry to a hardware-agnostic **Raspberry Pi 5 + Hailo-8 AI HAT+** autonomy stack operating at 50 Hz. To bridge the sim-to-real gap across unpredictable mine substrates, we introduce a domain-randomized Proximal Policy Optimization (PPO) traction and slip-estimation policy (`54.4 KB` ONNX) trained across parallel GPU worlds, alongside a 4WS "Snake Method" stair-climbing controller, a slip-gated 2D SLAM odometry freeze, and a LiDAR-safe telescopic gas-profiling mast. Experimental validation demonstrates zero-scrub 4WS point turns (`0.94°` max roll), autonomous traversal of 40 m arched mine galleries and 45 cm staircases, 9/9 HIL compliance criteria, and consistent RL policy convergence.

### I. Introduction & Contributions
1. **Decoupled GPU HIL Digital Twin:** 200 Hz CUDA Newton/MuJoCo-Warp simulation of a 15-body, 20-DOF 6WD/4WS Rocker-Bogie rover coupled via UDP (`9870`/`9871`) and a 350 ms safety watchdog to `raspberry_pi/` (`BaseHardwareAdapter`).
2. **4WS Zero-Scrub Turning & Snake Stair-Climbing:** Kinematic corner-steering alignment reducing in-place body roll to $0.94^\circ$, paired with 4× $45^\circ$ downward ultrasonic ground sensors and `STAIR_SNAKE_CLIMB` (`±30°` counter-steer) for $9.0\text{ cm}$ step negotiation.
3. **Slip-Hardened Perception & LiDAR-Safe Gas Stratification:** Zero-lux/dust stereo model (`IMX219-83`), slip-triggered SLAM encoder freeze (`S_global > 0.70` for `> 0.35 s`), and 3-stage printable telescopic mast with automated SLAM grid pausing (`slam.mapping_paused`).
4. **Domain-Randomized Edge RL Traction Policy:** Multi-world GPU PPO controller trained across randomized chassis scales, wheel geometries, motor torques, and 5 subterranean substrates ($\mu \in [0.22, 2.20]$), exported as `54.4 KB` ONNX for 50 Hz Pi 5 execution.

### II. System Architecture & Mechanical Specs
```mermaid
flowchart LR
    subgraph Sim["NVIDIA Newton / MuJoCo-Warp (200 Hz CUDA)"]
        Phys["15-Body Rocker-Bogie Dynamics"]
        Sens["LiDAR, IMU, Encoders, 45° Ultrasonics, Stereo, Gas"]
    end

    subgraph Bridge["HIL UDP Bridge + 350ms Watchdog"]
        UDP_Out["Port 9870: Telemetry"]
        UDP_In["Port 9871: Motor/Steer Cmds"]
    end

    subgraph Pi5["Raspberry Pi 5 + Hailo-8 AI HAT+ (50 Hz)"]
        HAL["BaseHardwareAdapter (Sim / Real)"]
        SLAM["2D Occupancy SLAM + Slip Freeze"]
        Nav["Obstacle Avoidance & 4WS Controller"]
        RL["ONNX RL Traction Policy (54.4 KB)"]
        Mast["Telescopic Gas Profiler"]
    end

    Phys --> Sens --> UDP_Out --> HAL
    HAL --> SLAM & Nav & RL & Mast
    Nav & RL --> HAL --> UDP_In --> Phys
```

* **Chassis & Mass:** $425\text{ mm} \times 285\text{ mm} \times 93\text{ mm}$ aluminum frame; total mass $27.0\text{ kg}$; ground clearance $105\text{ mm}$.
* **Wheelbase & Track:** $541.6\text{ mm}$ wheelbase ($691.6\text{ mm}$ overall length), $545.8\text{ mm}$ mid-track ($645.8\text{ mm}$ overall width).
* **Drivetrain & Steering:** 6 cleated wheels ($150\text{ mm}$ diameter, $100\text{ mm}$ width, $\mu = 2.20$, $24.0\text{ N}\cdot\text{m}$ stall torque) + 4 corner steering servos ($15.0\text{ N}\cdot\text{m}$, bounded $\pm 42^\circ$).
* **Passive Suspension:** Left/right rocker-bogie linkages coupled by differential crossbeam ($\theta_{\text{left}} = -\theta_{\text{right}}$, pivot damping $c = 0.05\text{ N}\cdot\text{m}\cdot\text{s/rad}$).

### III. Methodology & Domain Randomization
| Randomized Parameter | Range / Distribution | Purpose |
|---|---|---|
| **Chassis Body Scale** | $0.80\times\text{–}1.25\times$ | Generalize across payload & frame tolerances |
| **Wheel Radius / Width** | $52\text{–}92\text{ mm}$ / $55\text{–}115\text{ mm}$ | Adapt to tread wear and wheel variants |
| **Motor Speed / Torque** | $7.5\text{–}17.5\text{ rad/s}$ / $12\text{–}32\text{ N}\cdot\text{m}$ | Handle battery voltage sag & motor variance |
| **Terrain Substrates (5)** | Mud, Slurry, Gravel, Rock Steps, Ruts ($\mu = 0.22\text{–}2.20$) | Learn optimal torque modulation & slip estimation |

### IV. Hardware Scalability & Benchmark Results
* **Development Laptop (RTX 5050, 8 GB):** `12` parallel envs (headless) / `6` envs (`NewtonGL`), `104.0 Hz` single-body drop.
* **Lab Workstation 1 (RTX 3060, 12 GB):** `24–32` parallel envs (`best.pt` / `last.pt` checkpoints).
* **Lab Workstation 2 (RTX 3080):** `64` parallel envs target for `5,000,000`-step runs.

| Benchmark / Test | Key Measured Metrics | Outcome |
|---|---|---|
| **HIL Compliance Suite (Criteria A–I)** | 360-ray UDP @ 5.5 Hz; 100 Hz IMU; Hailo-8 survivor det. (`89.0%`); Watchdog stop `< 350 ms` | **9/9 PASS** |
| **4WS Zero-Scrub Maneuver (`test_dof_maneuver.py`)** | Max Roll: **`0.94°`** (`< 6.0°`); Max Pitch: **`1.41°`**; Bounded steer: `42.0°` | **PASS** |
| **40m Arched Mine Slalom (`simulate_hil_rover.py`)** | Avoided all 4 obstacles; reached survivor standoff `Pos=(25.70, 0.04, 0.22) m` at `T = 86.7 s` | **PASS** |
| **Multi-Chamber 90° Crosscut** | Chamber C straight traversal (`|Y| <= 0.45 m`, survivor `x = 21.01 m`); Chamber B `-90°` pivot (`y = -1.75 m`) | **PASS** |
| **Telescopic Mast & SLAM Pause (`test_telescopic_profiler.py`)** | Retracted `139.0 mm` → Extended `399.0 mm` (`260.0 mm` stroke); $CH_4$ floor `0.02%` → roof `1.85%`; $CO_2$ floor `1850 ppm` → roof `650 ppm` | **PASS** |

### V. RL Traction Convergence (500k Initial Milestone → 10.89M+ Extended Run)
* **Initial 500k-Step Milestone (RTX 3060, 24 envs):** Mean reward `+0.096` → `+0.366` (peak `+0.716`), slip ratio `0.583` → `0.557`, slip MSE `0.1517` → `0.0828`, ONNX `54.4 KB`.
* **Extended 10.89M+ Step Run (RTX 3060, 32 envs):** Reached `best_reward = 0.8288`, `slip_pred_mse = 0.043–0.053`.

### VI. Engineering Lessons Learned (Simulation & CAD)
1. **Triangle-Mesh Contact Snagging & Ray Leakage:** High-poly `.obj` meshes snagged wheels and leaked LiDAR rays → *Resolution:* Decouple visual geometry (`shape_collision_group = 0`) from analytical walls (`y = ±3.15 m`) and slice 2D wall segments (`real_mine_wall_segments.npy`).
2. **Vectorized Physics Homogeneity (`SolverMuJoCo`):** Variable obstacle counts crashed `SolverMuJoCo` (`ValueError: homogeneous worlds`) → *Resolution:* Enforce fixed `12` terrain shapes per world and explicit joint-name mappings (`wheel_lf`, `steer_lf`).
3. **Skid-Steer vs. 4WS Coupling:** Pure skid-steering twisted Rocker-Bogie arms → *Resolution:* Lower passive pivot damping (`0.05 N·m·s/rad`) and enforce 4WS tangential steering at `v = 0`.
4. **Omniverse Decoupling:** Lab GPUs lacked Omniverse Isaac Sim → *Resolution:* Standalone Newton + MuJoCo-Warp + PyTorch stack for 100% CUDA portability.
5. **CAD Mesh Boolean Fragility:** `trimesh` boolean difference failed without external kernels → *Resolution:* Analytical hollow profiles (`trimesh.creation.annulus` and multi-slab concatenation) for watertight STLs.

---

## PART 3: Living Change Log (For All Future Sessions)

> **Rule:** Every future code change, training run, hardware test, bug discovered, and fix implemented will be appended here with **Date**, **Change Summary**, **Issue Faced**, and **Resolution**.

| Date | Change / Milestone | Issue Faced | Resolution |
| :--- | :--- | :--- | :--- |
| **2026-12-03** | Built 3-view live RL simulation & dual-map comparison (`simulate_rl_map_demo.py`, `lidar_dashboard_rl_compare.py`) on `admin` (`MinersRLSimDemo`). | `MinersSlam.update()` underestimated `v_true_hat` via `np.median(current_pts)` over static walls, stalling `RL-Map` at `0.80 m` vs `GT = 2.81 m`. | Passed VO-corrected `v_true_fwd` and smoothed `p_slip > 0.50` gating (`RL-Map err = 0.10–0.11 m` vs `Enc-Map drift = 0.38–0.41 m`). |
| **2026-12-03** | Created `MINERS_Complete_Chronological_Documentation.md` integrating rover simulation paper, full Aug–Dec timeline, and living change log. | Documentation was scattered across multiple reports and chat histories. | Consolidated into a single chronological master log to be updated on every future change. |
