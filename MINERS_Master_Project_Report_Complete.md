# M.I.N.E.R.S. Subterranean Search & Rescue Rover
## Complete Engineering Report: Architecture, AI Systems, Accomplishments & Master Roadmap
**Project Identity:** M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)  
**Team ID:** `VK26-IITH-SM-0236`  
**Date:** December 1, 2026  

---

## 1. Executive Summary

The **M.I.N.E.R.S.** rover is an autonomous & teleoperated subterranean search-and-rescue robotic platform designed for post-collapse, toxic, and zero-visibility underground coal and metal mines. Instead of risking human rescue teams inside unventilated, unstable drifts, M.I.N.E.R.S. enters first to map collapsed tunnels, detect explosive/toxic gases, locate trapped miners and safety gear using AI vision, and maintain traction across mud, water puddles, and rockfall debris.

As of December 1, 2026, the project has completed:
* **Full 3D Physics Digital Twin** in NVIDIA Isaac Lab + Newton (`SolverMuJoCo`) with Hardware-in-the-Loop (HIL) Raspberry Pi 5 autonomy.
* **Model 1 (AI Vision — YOLOv8s):** Trained for 80 epochs across `13,411` merged underground mine & PPE images, achieving **`82.29% mAP@50`** on the held-out test split, and exported to both `best.pt` and `best.onnx` (`opset=11`).
* **Model 2 (AI Traction & All-Wheel Slip Detection — PPO RL):** Trained past **`10.89M+` simulation steps** across parallel Newton worlds on RTX 3060, reducing slip prediction MSE to **`~0.043–0.053`** and continuing toward convergence.
* **Prototype Firmware, CAD & Control Station:** Arduino Mega 2560 master firmware, Wemos D1 Wi-Fi bridge, 1:1 laser-cut chassis/bracket DXFs, wiring guides, and Python Rescue Station Dashboard.

---

## 2. Complete Rover Architecture

M.I.N.E.R.S. uses a **3-Tier Distributed Architecture** that separates heavy AI inference, autonomous navigation/SLAM, and hard real-time motor/sensor control—requiring **zero extra compute board purchases**.

```mermaid
flowchart TD
    subgraph Tier0["TIER 0: OPERATOR STATION & AI OFFLOAD (Laptop RTX 5050 / Optional Hailo-8 HAT+)"]
        CAM_IN["Live Video Stream (640x480 @ 20-30 FPS)"] --> YOLO["Model 1: YOLOv8s (RTX 5050 CUDA / Hailo-8)\nDetects: miner_person, safety_helmet, safety_vest, safety_boots"]
        YOLO --> DASH["Rescue Station Dashboard\n(Live Video, 2D LiDAR Map, Gas Gauges, WASD / Sector Switch)"]
        YOLO -- "JSON Detections (~500B)" --> PI5
    end

    subgraph Tier1["TIER 1: ONBOARD AUTONOMY BRAIN (Raspberry Pi 5 - 8GB RAM)"]
        LIDAR["YDLIDAR X2L 360° Laser Scanner"] --> SLAM["2D SLAM + Occupancy Grid\n(Protected by Slip Gate!)"]
        STEREO["Waveshare IMX219-83 Stereo Camera"] --> COSTMAP["2.5D Elevation Traversability Costmap\n(Prefers flat detours; climbs <=12cm; blocks >15cm)"]
        IMU["MPU6050 6-Axis IMU"] & ENC["LM393 Wheel Encoders"] --> RL["Model 2: PPO RL Traction & Slip Policy\n(<1ms ONNX MLP on Pi 5 CPU)"]
        RL -- "p_slip > 0.70 Freezes Fake Odom" --> SLAM
        SLAM & COSTMAP & RL --> PLAN["Mission Manager & ATEX Gas Safety"]
    end

    subgraph Tier2["TIER 2: REAL-TIME SPINAL CORD (Arduino Mega 2560 - 5V Native)"]
        PLAN <== "USB Serial (115200 baud) + 350ms Watchdog" ==> MEGA["Arduino Mega 2560"]
        MEGA --> DRV["Dual BTS7960 43A / L298N Motor Drivers\n(12V 150 RPM Gearmotors + 4WS Servos)"]
        US["8x HC-SR04 Ultrasonic (4 Directions x 2)"] --> MEGA
        GAS["Gas & Env Pod (MQ-4 CH4, MQ-7 CO, MQ-2/O2, Dust, Water)"] --> MEGA
    end
```

### Hardware & Compute Split
| Tier | Hardware | Responsibilities | Why This Split Works |
| :--- | :--- | :--- | :--- |
| **Tier 0 (Offload / Future Edge)** | **Laptop RTX 5050** *(or future Hailo-8 26 TOPS AI HAT+)* | Runs **Model 1 (`YOLOv8s`)** at 60+ FPS (`5.0 ms/frame`) + Operator Rescue Dashboard. Connected via **Cat6 Ethernet** (tethered tunnels, `<1 ms`) or **5 GHz Wi-Fi**. | Saves ₹15,250 immediately by offloading vision to your RTX 5050, while `best.onnx` (`opset=11`) is already exported for Hailo-8 whenever added. |
| **Tier 1 (Autonomy Brain)** | **Raspberry Pi 5 (8 GB RAM)** | Runs **2D SLAM**, **Stereo 2.5D Traversability Costmap**, **Model 2 RL Traction/Slip Control (`<1 ms` CPU)**, and **Mission State Machine**. | Even if Wi-Fi/Ethernet drops behind a rock corner, local navigation, obstacle safety, and traction control continue uninterrupted. |
| **Tier 2 (Real-Time Slave)** | **Arduino Mega 2560** *(5V native)* | Generates motor PWMs (BTS7960 43A / L298N) & steering servo signals, reads **8x HC-SR04** ultrasonic sensors, **MQ-4/MQ-7/O2/Dust/Water** sensors, and enforces a **350 ms serial watchdog**. | 5V native I/O connects directly to all ultrasonic and MQ gas sensors without level shifters; deterministic hardware safety stop. |

---

## 3. What We Have Done So Far (Verified Accomplishments)

### 3.1 Simulation Digital Twin & HIL Stack (`rover_simulation/`)
1. **6WD / 4WS Rocker-Bogie Physics Model:**
   - NASA JPL OSR kinematics running at `200 Hz` (`dt = 5.0 ms`) on CUDA (`newton` + `SolverMuJoCo`), with 15 rigid bodies, 20 DOFs, differential bar pitch coupling, and zero-scrub 4WS point-turn steering (`< 0.95°` body roll).
2. **Authentic 40m 3D Mine Gallery & Sensor Suite:**
   - Built from DARPA Subterranean Challenge (`real_subterranean_mine_40m.obj`) with sliced 2D wall boundaries for `360°` LiDAR raycasting (`0.12–8.0 m`), IMU, wheel encoders, ultrasonic, and 3D stratified gas zones.
3. **Full Autonomous Traversal Verified:**
   - Navigated 4 slalom obstacles (`1.05 m` standoff braking, zero collisions) and reached the primary trapped miner target at `T = 86.7 s`.
4. **Dual Top-View 2D LiDAR Mapping Dashboard (`lidar_dashboard.py`):**
   - Live comparison of raw 2D occupancy grid vs. ground-truth 3D tunnel map.

### 3.2 Model 1: Subterranean Miner & PPE Vision (`YOLOv8s`) — **COMPLETED**
* **Dataset Engineering ([prepare_model1_dataset.py](file:///e:/miners/scripts/prepare_model1_dataset.py)):**
  - Merged and class-remapped 3 sources on **`super user`** (`scas-drone-05`):
    1. `DsLMF+` (`coal_miner_data2023_yolo` + `mine_safety_helmet__data2023_yolo` — 6,000 dark underground coal-mine images sampled)
    2. `roboflow_ppe` (`cv-cbi-mining-safety-cs3l7-tjglu` — 7,117 valid PPE images)
    3. `dataset` (`mine-underground-aio` — 294 underground person images)
  - **Final Balanced Dataset:** **`13,411` images** (`10,728 train / 2,011 val / 672 test`), strictly filtered to 4 unified classes (`0..3`).
* **Training & Export ([train_model1_yolo.py](file:///e:/miners/scripts/train_model1_yolo.py)):**
  - Trained **YOLOv8s** (`640×640`, `batch=16`, `80 epochs`, `7,152.7 s` = ~1h 59m) on RTX 3060 12 GB.
  - **Held-Out Test Split Metrics (`672` unseen images, `5.0 ms/frame`):**
    | Class | Precision | Recall | mAP@50 | mAP@50-95 |
    | :--- | :---: | :---: | :---: | :---: |
    | **Overall (All 4 Classes)** | **72.45%** | **80.83%** | **82.29%** | **62.00%** |
    | `0: miner_person` | 53.4% | 69.5% | **63.2%** | 41.2% |
    | `1: safety_helmet` | 71.2% | 81.2% | **82.7%** | 54.7% |
    | `2: safety_vest` | 91.9% | 96.5% | **97.1%** | 84.6% |
    | `3: safety_boots` | 73.3% | 76.1% | **86.1%** | 67.6% |
  - **Saved Locally on Your Laptop (`C:\Users\sanja\Downloads\model1\`):**
    - `best.pt` (`22.5 MB`), `last.pt` (`22.5 MB`), `best.onnx` (`44.75 MB`, `opset=11` for Hailo-8).
  - **Visual Verification ([eval_and_show_model1.py](file:///e:/miners/scripts/eval_and_show_model1.py)):** Generated 10 side-by-side Input vs. Prediction comparisons (`report.html`).

### 3.3 Model 2: RL Traction Control & All-Wheel Slip Detection — **RUNNING ON `admin`**
* **Training (`train_traction_rl.py` on `admin` / `desktop-eg6lgs5`):**
  - Resumed cleanly via Windows Task Scheduler (`MINERS_RL_Train`) with `--num-envs 32` parallel rovers headless.
  - Reached **`10,895,608+` steps** (`best_reward = 0.8288`, `slip_pred_mse = 0.043–0.053`), continuing toward `20M` steps.
  - Latest checkpoints (`best.pt`, `last.pt`, `training_metrics.csv`) backed up locally at `C:\Users\sanja\Downloads\model2\`.

### 3.4 Mechanical CAD, Electronics & Firmware (Completed in `e:\miners\`)
* **1:1 Laser-Cut CAD:** `wheel_attachment_bracket.dxf`, `wheel_bracket_spacer_clip.dxf`, `rover_base_stealth_octagon.dxf`, `rover_base_hexagon.dxf`.
* **Microcontroller Firmware:** `mega2560_rover_master.ino` (4-direction dual sonar, MQ gas telemetry, dual serial/Wi-Fi, trial governor toggle), `wemos_d1_wifi_bridge.ino`, `motor_hardware_diagnostic.ino`.
* **Wiring Guides & Launchers:** `MINERS_Hardware_Wiring_Guide.pdf`, `BTS7960_Dual_Driver_12V_Wiring_Guide.pdf`, `rescue_station_esp32.py`.

---

## 4. All Rover Features & AI Capabilities

### 4.1 All Rover Features Included
1. **Dual Operating Sectors:**
   - **Sector 1 (Manual Teleop):** WASD / GUI D-pad control with optional 30 cm front collision governor.
   - **Sector 2 (Autonomous Navigation):** Map-following, `360°` LiDAR corridor centering, slalom obstacle avoidance, and automatic detour resumption.
2. **All-Around Close-Range Safety (`8x HC-SR04`):**
   - 4 directions $\times$ 2 ultrasonic sensors (`Front`, `Right`, `Rear`, `Left`) using `min()` clearance logic + 350 ms serial watchdog failsafe.
3. **Hazardous Atmosphere & Environmental Sensing:**
   - **Methane ($CH_4$ — MQ-4):** Tracks explosive atmospheres with **ATEX Auto-Retreat** trigger at $\ge 1.0\%$ LEL.
   - **Carbon Monoxide ($CO$ — MQ-7)**, **Oxygen ($O_2$ — ASAIR AO-03)**, **Coal Dust (`GP2Y1010AU0F`)**, **Water Sump Level**, and **Audio (`MAX9814` Mic)** for victim sound detection.
4. **Stereo Vision 2.5D Traversability Costmap (Rule-Based, Deterministic):**
   - Uses **Waveshare IMX219-83 Stereo Camera** ($120\text{ mm}$ baseline) to compute exact rock heights ($\Delta h$) and slopes ($\theta$):
     - $\Delta h < 5\text{ cm}$: **Flat Ground** (Highest preference — smoothly detours around rocks).
     - $5\text{–}12\text{ cm}$: **Climbable Rubble** (Engages rocker-bogie only when no flat detour exists).
     - $> 15\text{ cm}$ or $> 25^\circ$: **Impassable Boulder** (Halts at `1.05 m` standoff and executes 4WS point-turn).
5. **Operator Control Station:**
   - Live video with AI bounding boxes, dual-beam sonar/LiDAR radar, gas hazard alerts, and Dual Connection Mode (Wi-Fi / Direct USB / Ethernet).

### 4.2 Summary of All AI Models Used (and What Stays Classical)
| Subsystem | AI / Algorithm Type | Runs On | Purpose in the Mine |
| :--- | :--- | :--- | :--- |
| **Model 1: Miner & PPE Detection** | **YOLOv8s** (Deep Learning Object Detection) | **Laptop RTX 5050** *(or Hailo-8 AI HAT+)* | Detects trapped/unconscious miners (`miner_person`) and PPE (`safety_helmet`, `safety_vest`, `safety_boots`) in dark, dusty tunnels at `5 ms/frame`. |
| **Model 2: Traction & Slip Control** | **PPO Reinforcement Learning + Auxiliary Slip Head** (`<100 KB` MLP) | **Raspberry Pi 5 CPU** (`<1 ms` @ 50 Hz) | 1. Detects when **all wheels spin in place** (`p_slip > 0.70`) by comparing encoders vs. Stereo VO/LiDAR, **freezing fake distance in SLAM**.<br>2. Redistributes torque & micro-steers out of mud, water puddles, and loose rocks. |
| **Path Planning & Traversability** | **Deterministic 2.5D Elevation Costmap** *(No RL)* | **Raspberry Pi 5 CPU** (`<4 ms`) | Calculates metric rock height from stereo disparity to always pick flat paths over risky climbs. |
| **Mapping & ATEX Safety** | **Deterministic 2D SLAM + Hard-Coded Watchdogs** | **Pi 5 + Mega 2560** | Mathematically traceable mapping and instant motor cutoff on comms loss (`350 ms`) or methane $\ge 1.0\%$. |

---

## 5. Next Steps: Mine Rover Execution Plan

1. **Test & Finalize Model 2 (`admin`):**
   - Evaluate `C:\Users\sanja\Downloads\model2\best.pt` on synthetic slip scenarios and in 3D simulation (`newton_gl`) over mud/water/rock ledges; export to lightweight `.onnx` (`<100 KB`) for the Pi 5.
2. **Optional Model 1 `miner_person` Boost:**
   - Current `miner_person` mAP@50 is `63.2%` (while PPE is `82.7%–97.1%`). Fine-tuning `best.pt` for 20 epochs with `miner_behavior _data2023_yolo` (`24,711` underground posture images already extracted on `super user`) will raise `miner_person` recall significantly.
3. **Complete Phase 7.1 Simulation Features:**
   - Connect `rough_tunnel_turn_90.obj` and `tunnel_intersection_t.obj` for 90° blind crosscut navigation, zero-lux spotlight + dust fog testing, and Stereo 2.5D costmap validation.
4. **Physical Prototype Assembly & Procurement:**
   - Order core parts from `component list of minerover.xlsx` (**skipping the ₹15,250 AI HAT+** for now), making sure to include:
     - **2x Pi 5 22-pin-to-15-pin CSI camera cables** (required for Waveshare IMX219-83)
     - **5V / 5A (25W) buck converter** for Pi 5
     - **Wheels + 6mm shaft couplers** for your 12V 150 RPM motors
     - **Cat6 Ethernet tether cable** (15–30m) for reliable tunnel streaming to your RTX 5050 laptop.
5. **Deploy & Field Test (Phase 8):**
   - Flash Pi 5 with `setup_pi.sh` + `miners_autonomy.service`, link to Arduino Mega 2560 over USB Serial, stream camera to RTX 5050 Laptop Dashboard, and run end-to-end tunnel trials.
