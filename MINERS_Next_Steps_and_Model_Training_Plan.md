# M.I.N.E.R.S. Subterranean Search & Rescue Rover
## Next Steps Roadmap & Simulation-Based Model Training Strategy
**Document Reference:** `MINERS-NEXT-STEPS-2026-V1`  
**Team ID:** `VK26-IITH-SM-0236`  
**Target Architecture:** NVIDIA Isaac Lab / Newton GPU Multi-Body Physics | Raspberry Pi 5 & Hailo-8 AI HAT+ (26 TOPS) | RTX 3080 Lab Station  
**Date:** November 25, 2026  

---

## 1. Executive Summary: What We Must Do Next

With Phase 7.0 successfully validated (40m authentic arched mine gallery, 4-wheel independent steering with zero-scrub skid turns, 1.05m obstacle standoff braking, and real-time dual 2D LiDAR dashboards running at 4.0x), the project has transitioned from **kinematic/geometric validation** to **perception intelligence, rough-terrain terramechanics, and physical deployment readiness**.

### The Core Answer: Should We Train Any Model Using the Simulation?
**YES, absolutely.** Specifically, you should train **two targeted models** using your RTX 3080 lab workstation and NVIDIA Isaac Sim:

```mermaid
flowchart TD
    subgraph IsaacSim["NVIDIA Isaac Sim + Newton Physics (RTX 3080 Lab Rig)"]
        A["Procedural Subterranean Mine Generator\n(Rubble, Fallen Timbers, Trapped Miners, Zero-Lux)"] --> B["Omniverse Replicator / Sensor Capture\n(Spotlight Variations, Dust Attenuation)"]
        B --> C["Synthetic Dataset (5,000+ Images)\n100% Auto-Labeled Bounding Boxes"]
        
        D["Multi-Terrain Physics Engine\n(Mud μ=0.3, Shale μ=0.4, Rocks μ=0.6)"] --> E["Isaac Lab Parallel Environments\n(64 Parallel Rovers on GPU)"]
        E --> F["RL Locomotion / Traction Policy (PPO)\n(Slip-Compensated Motor Torque Vectoring)"]
    end

    subgraph TrainingPipeline["Host Training Pipeline (RTX 3080)"]
        C --> G["YOLOv8s Subterranean Transfer Learning\n(PyTorch / CUDA)"]
        G --> H["ONNX Export & Hailo Dataflow Compiler (DFC)\n(INT8 Calibration & Quantization)"]
        F --> I["Lightweight ONNX Policy Export\n(Multi-Layer Perceptron 64x64)"]
    end

    subgraph EdgePi["Raspberry Pi 5 + AI HAT+ (26 TOPS) Deployment"]
        H --> J["miners_subt_yolov8s.hef\n(Executed on Hailo-8 NPU @ 30+ FPS, <5ms latency)"]
        I --> K["Traction Control Node (ROS 2 / Python)\n(Sub-millisecond inference on Pi 5 CPU)"]
    end
```

---

## 2. Detailed Model Training Plan

### 2.1 Model 1: Subterranean Disaster Reconnaissance Vision Model (Hailo-8 AI HAT+)
* **Architecture:** YOLOv8s / YOLOv11s Object Detection & Classification.
* **Why Simulation is Mandatory:** Real underground coal and metal mine disaster imagery is virtually non-existent or classified under mine inspection archives. You cannot safely stage human rescue volunteers buried under tons of unstable rock slabs, unventilated methane drifts, or burning coal timbers.
* **Synthetic Data Generation (SDG) Pipeline with NVIDIA Replicator:**
  1. **Scene Randomization:**
     - Vary tunnel wall textures (damp shale, coal seams, rough blasted rock, corrugated steel arches).
     - Procedurally spawn rockfall piles, cracked timber cribbing, and distorted steel props.
     - Place 3D digital human figures in disaster poses: crawling under low ceilings, recumbent against tunnel walls, partially trapped under slabs, wearing high-visibility rescue apparel and cap lamps.
  2. **Lighting & Atmospheric Domain Randomization:**
     - **0.0 Lux ambient illumination.** The only light sources are the rover's dual LED spotlights (5500K color temp) and reflective tape returns.
     - Exponential volumetric dust fog scattering ($\text{extinction coefficient} = 0.05\text{ to }0.25\text{ m}^{-1}$) to simulate airborne particulate kick-up.
     - Randomized spotlight intensity, pitch angle, and camera exposure noise.
  3. **Automated Annotation:**
     - Omniverse Replicator outputs 100% pixel-accurate 2D bounding boxes and segmentation masks automatically. No manual labeling required.
* **Target 6-Class Taxonomy:**
  | Class ID | Name | Operational Purpose |
  |---|---|---|
  | `0` | `trapped_survivor` | Detects human bodies in recumbent, trapped, or crawling states |
  | `1` | `rescue_gear` | Identifies helmets with reflective decals, cap lamps, and high-vis vests |
  | `2` | `structural_defect` | Detects cracked timber props, buckled steel arches, and fractured roof plates |
  | `3` | `hazard_signage` | Recognizes High Voltage, Explosives, and Refuge Station safety signs |
  | `4` | `smoke_fire` | Detects active combustion, smoldering coal, and smoke plumes |
  | `5` | `impassable_rockfall` | Detects rubble piles taller than $0.35\text{ m}$ exceeding rover climb threshold |
* **Compilation to Hailo-8 NPU:**
  1. Train model on RTX 3080 (`epochs=100`, batch size 32, ~2.5 hours).
  2. Export trained weights to ONNX: `yolo export model=best.pt format=onnx opset=11`.
  3. Run **Hailo Dataflow Compiler (DFC)** to quantize from FP32 to INT8 using an 800-image calibration set.
  4. Generate compiled executable: `miners_subt_yolov8s.hef`.
  5. Deploy onto Raspberry Pi 5 AI HAT+ via `hailo_inference.py`.

---

### 2.2 Model 2: Slip-Compensated Traction Control & Terramechanics Policy (Isaac Lab)
* **Architecture:** Proximal Policy Optimization (PPO) Reinforcement Learning policy (2-layer MLP, $64\times 64$).
* **Why Simulation is Mandatory:** When the rover traverses mud pools ($\mu = 0.3$), wet coal sludge ($\mu = 0.4$), or loose gravel ($\mu = 0.6$) on an incline, open-loop wheel velocity commands cause wheel spinning, trenching, and yaw loss.
* **RL Training Setup in Isaac Lab:**
  - **Simulation Count:** 64 parallel rover instances running simultaneously on your RTX 3080.
  - **Observation Space:** 6x wheel angular velocities, 6-axis IMU linear acceleration & angular velocity, rocker-bogie differential bar pitch angle, commanded $(v, \omega)$.
  - **Action Space:** 6x motor torque scaling multipliers $[\alpha_1, \dots, \alpha_6] \in [0.2, 1.2]$ to vector torque to wheels with high normal load.
  - **Reward Function:** Penalizes wheel slip ratio ($s_i > 0.20$), excessive chassis roll/pitch, and energy waste; rewards forward progress along the commanded velocity vector.
* **Deployment on Pi 5:**
  - Export trained policy to a lightweight ONNX model or raw C++/Python matrix multiplication.
  - Inference executes in **$< 0.8\text{ ms}$ on the Pi 5 CPU** at 50 Hz, operating as a low-level torque correction layer between the mission manager and motor drivers.

---

### 2.3 What NOT to Train (Use Classical Deterministic Modules Instead)
To ensure system safety and regulatory compliance (DGMS / MSHA mine standards), the following subsystems must remain **strictly classical, deterministic algorithms**:
1. **2D/3D SLAM:** Do NOT train end-to-end neural SLAM. Use fused **Cartographer / Fast-LIO / EKF** (LiDAR + Encoders + IMU). Classical scan-matching is mathematically provable, traceable, and debuggable in real-time.
2. **ATEX Explosive Atmosphere Emergency Stop:** Gas threshold triggers ($CH_4 \ge 1.0\%$ LEL) must be hard-coded safety interrupts that immediately lock drive motors into reverse along the historical trajectory.
3. **Hardware Watchdog:** The 350 ms UDP socket severance timeout must remain a direct deterministic timer.

---

## 3. Four-Phase Actionable Implementation Roadmap

```mermaid
gantt
    title M.I.N.E.R.S. Next Steps Execution Roadmap
    dateFormat  YYYY-MM-DD
    section Phase 7.1: Multi-Chamber & 90° Turn
    Assemble 90° Crosscut 3D Mesh in world.py     :active, p1_1, 2026-11-26, 2d
    Crosscut Opening LiDAR Detector & 90° Maneuver :p1_2, after p1_1, 2d
    section Phase 7.2: Model Training & Edge AI
    Synthetic Data Generation in Isaac Sim (5k img):p2_1, 2026-11-30, 2d
    YOLOv8s 6-Class Model Training (RTX 3080)      :p2_2, after p2_1, 1d
    Hailo DFC INT8 Quantization -> HEF Compilation :p2_3, after p2_2, 1d
    Deploy & Benchmark HEF on Pi 5 AI HAT+         :p2_4, after p2_3, 1d
    section Phase 7.3: Terramechanics & Slip Control
    Mud/Shale Variable Friction Mesh in Newton    :p3_1, 2026-12-05, 2d
    Wheel Slip Observer & TCS Torque Vectoring     :p3_2, after p3_1, 2d
    section Phase 8: Physical Hardware Bring-Up
    Production setup_pi.sh & systemd Autostart     :p4_1, 2026-12-09, 2d
    BTS7960 Motor Driver / GPIO Hardware Harness   :p4_2, after p4_1, 2d
    Final Integrated HIL Live Demo Sign-Off        :p4_3, after p4_2, 1d
```

---

## 4. Phase-by-Phase Technical Tasks

### Step 1: Complete the 90° Blind Crosscut Junction (Phase 7.1)
* **Objective:** Expand the 40m straight drift into a realistic branching mine layout.
* **Tasks:**
  1. Integrate the downloaded DARPA assets [rough_tunnel_turn_90](file:///e:/miners/rover_simulation/assets/environment/rough_tunnel_turn_90.obj) and [tunnel_intersection_t](file:///e:/miners/rover_simulation/assets/environment/tunnel_intersection_t.obj) into [mine_environment.py](file:///e:/miners/rover_simulation/source/miners/environment/mine_environment.py).
  2. Sliced updated boundary line segments for 360° LiDAR raycasting into `real_mine_wall_segments.npy`.
  3. In [obstacle_avoidance.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_navigation/obstacle_avoidance.py), add a **Crosscut Detection State**:
     - When LiDAR detects a lateral opening ($> 2.5\text{ m}$ gap on the right wall at $x \approx 20\text{ m}$), transition from `LANE_CENTERING` to `CROSSCUT_PIVOT`.
     - Execute an authentic zero-scrub 4WS point-turn ($90^\circ$ clockwise), center within the new drift, and resume exploration.

### Step 2: Synthetic Data Generation & Hailo-8 Model Training (Phase 7.2)
* **Objective:** Train and compile the 6-class disaster reconnaissance model for the Hailo-8 AI HAT+.
* **Tasks:**
  1. Create `generate_synthetic_mine_dataset.py` using Isaac Sim Replicator to record 5,000 randomized camera frames with dual spotlights and bounding box labels.
  2. Train YOLOv8s on your RTX 3080 workstation using Ultralytics PyTorch:
     ```bash
     yolo detect train data=miners_subt.yaml model=yolov8s.pt epochs=100 imgsz=640 device=0
     ```
  3. Compile the `.pt` model through the Hailo Dataflow Compiler (DFC) to output `miners_subt_yolov8s.hef`.
  4. Test live inference in [hailo_inference.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_ai/hailo_inference.py) on the Raspberry Pi 5 AI HAT+ at 30+ FPS.

### Step 3: Terramechanics, Slip Control & ATEX Safety (Phase 7.3)
* **Objective:** Prevent wheel slip on mud/gravel and enforce DGMS legal methane abort rules.
* **Tasks:**
  1. Assign variable friction patches in [mine_environment.py](file:///e:/miners/rover_simulation/source/miners/environment/mine_environment.py):
     - Standing water sump ($x \in [14, 17]\text{ m}$): $\mu = 0.30$.
     - Wet coal slurry ($x \in [28, 32]\text{ m}$): $\mu = 0.45$.
     - Dry bedrock ($x \in [0, 14]\text{ m}$): $\mu = 1.40$.
  2. In [skid_controller.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_control/skid_controller.py), implement the **Slip Ratio Observer**:
     $$s_i = \frac{\omega_i \cdot r - v_x}{\max(\omega_i \cdot r, v_x)}$$
     If slip $s_i > 0.25$, scale back torque to that motor driver channel and distribute power to non-slipping wheels.
  3. In [mission_manager.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_mission/mission_manager.py), implement the **ATEX Emergency Retreat State**:
     - If methane telemetry reaches $\ge 1.0\%$ LEL, immediately lock the rover into reverse, retrace historical SLAM waypoints, and alert the rescue station.

### Step 4: Physical Raspberry Pi 5 Bring-Up Bundle (Phase 8)
* **Objective:** Package the entire verified autonomy stack for instantaneous deployment onto the physical rover hardware.
* **Tasks:**
  1. Finalize [setup_pi.sh](file:///e:/miners/rover_simulation/raspberry_pi/setup_pi.sh):
     - Configures PCIe Gen 3 in `/boot/firmware/config.txt` (`dtparam=pciex1_gen=3`).
     - Installs `hailort`, Python 3.11 packages, and ROS 2 Humble/Iron core.
     - Enables `miners_autonomy.service` for automatic boot execution.
  2. Validate [real_adapter.py](file:///e:/miners/rover_simulation/raspberry_pi/miners_hal/real_adapter.py) pin mappings against BTS7960 motor driver H-bridges and metal-gear steering servos.
  3. Conduct end-to-end hardware validation on the workbench.

---

## 5. Summary Checklist of Next Deliverables

| Deliverable | Subsystem | Target Completion |
|---|---|---|
| **1. 90° Crosscut 3D Branch & Pivot Navigation** | `mine_environment.py`, `obstacle_avoidance.py` | Phase 7.1 |
| **2. Omniverse Replicator Synthetic Mine Dataset** | `rover_simulation/scripts/sdg_mine_dataset.py` | Phase 7.2 |
| **3. 6-Class YOLOv8s Model Trained & Compiled to HEF** | `raspberry_pi/miners_ai/models/` | Phase 7.2 |
| **4. Wheel Slip Ratio Observer & Anti-Slip TCS** | `skid_controller.py`, `slam_node.py` | Phase 7.3 |
| **5. ATEX Emergency Methane Retreat State Machine** | `mission_manager.py`, `safety_watchdog.py` | Phase 7.3 |
| **6. Physical Pi 5 Bring-Up Scripts & Systemd Daemons** | `setup_pi.sh`, `miners_autonomy.service` | Phase 8.0 |
