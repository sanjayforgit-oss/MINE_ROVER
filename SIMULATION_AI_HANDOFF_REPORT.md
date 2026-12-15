# M.I.N.E.R.S. Simulation & Training Handoff Specification
**Project:** M.I.N.E.R.S. (Team ID: `VK26-IITH-SM-0236`)  
**Target Compute:** Raspberry Pi 5 (8GB) + AI HAT+ (Hailo-8 26 TOPS) + Arduino Mega 2560 (Zero additional hardware budget)  
**Simulation Rig:** RTX 3080 (32GB RAM) running NVIDIA Isaac Lab + Newton (`SolverMuJoCo`)  
**Date:** November 26, 2026  

---

## 1. Strategic Architecture & What We Need to Do Next

We are locking in our simulation, model training, and deployment split so that every subsystem fits comfortably within our existing **Pi 5 + Hailo-8 + Mega 2560** hardware:

1. **High-Level Navigation & Obstacle Avoidance (Stereo Camera + 2.5D Costmap — Rule-Based, NO RL):**
   - **Why:** Do NOT train an end-to-end RL model for high-level path planning. Hailo-8 NPU is a vision/CNN accelerator (cannot run general RL policies), and RL path planners are brittle in unseen mines.
   - **What to Implement in Simulation:**
     - Add a **Simulated Stereo Camera** on the rover mast (`B = 0.12 m` baseline, `640x480 @ 30 FPS`) publishing Left/Right images and depth/disparity.
     - Implement a **2.5D Elevation Traversability Costmap** (`5 cm x 5 cm` cells) that computes rock height (`Δh`) and slope (`θ`).
     - **Path Decision Rule:**
       - If a flat bypass gap exists around a rock (`Δh < 0.05 m`), **always detour onto the flat path** (lowest cost).
       - Only if no flat gap exists and the rock is climbable (`Δh ≤ 0.12 m`, calibrated to our 150mm wheels / 105mm clearance), align and climb.
       - If `Δh > 0.15 m` or slope `> 25°`, mark impassable (`Cost = ∞`), stop at `1.05 m` standoff, and 4WS point-turn detour.
     - Run physics tests in Isaac Lab with rocks at `5, 10, 14, 18, 22 cm` to verify exact climb/stall thresholds.

2. **Phase 7 Environment & Safety Completion:**
   - Splice `rough_tunnel_turn_90.obj` and `tunnel_intersection_t.obj` into `mine_environment.py` and add a **90° Crosscut Opening Detector** in `obstacle_avoidance.py`.
   - Add **Zero-Lux RTX Spotlights** + volumetric dust fog to test camera visibility.
   - Add **ATEX Methane Auto-Retreat** in `mission_manager.py` when `CH4 >= 1.0% LEL`.
   - Fix the **All-Wheel Slip Odometry Bug** in `slam_node.py`: compute Global Slip `S_global = 1.0 - (|v_true| / (|v_wheel| + eps))` using Stereo VO / LiDAR scan-matching vs. wheel encoders. Whenever `S_global > 0.70` for `> 0.35 s`, freeze wheel encoder updates in SLAM so the map stops adding fake distance when wheels spin in place.

---

## 2. Model 1 (Vision) — What Is Trained OUTSIDE Simulation vs. Inside

* **Options 1–3 (`trapped_survivor` / miner workers, `rescue_gear` / safety kits, `structural_defect` / cracked timber):**
  - **Trained SEPARATELY OUTSIDE Simulation.** Do NOT build a synthetic human/PPE SDG pipeline in Isaac Sim for these. We have collected real-world miner & safety kit image datasets (augmented with Kaggle/Roboflow/ExDark/DARPA SubT) and will train **YOLOv8s** directly on the RTX 3080 in PyTorch, then compile to INT8 `.hef` via the Hailo Dataflow Compiler for the AI HAT+.
  - *Simulation's only role for Model 1:* Stream simulated camera frames over the HIL bridge so we can verify `.hef` detection latency and spotlight/dust performance.
* **Option 4 (Climbable vs. Impassable Rubble):**
  - **No neural network.** Handled deterministically by the **Stereo 2.5D Elevation Costmap + physics-calibrated rules** described in Section 1.

---

## 3. Model 2 (Traction & All-Wheel Slip Detection) — ONLY Model Trained IN Simulation

**Model 2** is the **only** model we need to train inside **Isaac Lab + Newton**.
* **Why in simulation:** We need to expose the 6WD/4WS rocker-bogie to hundreds of mud (`μ = 0.30`), wet coal slurry (`μ = 0.45`), loose gravel (`μ = 0.60`), and small rock-stall traps across 64 parallel environments on the RTX 3080—something impossible to test safely on physical motors.
* **Deployment target:** Exported as a lightweight **ONNX MLP (`64x64`, `< 100 KB`)** running in `< 1 ms` at `50 Hz` on the **Raspberry Pi 5 CPU**.

### Exact Input Data (Observation Space) to Feed Model 2 for Slip Detection & Control:
To let the model distinguish **real movement** from **all-wheel spinning in place**, feed both wheel data and independent body-motion data:
1. **Wheel Encoder Angular Velocities (`ω_1 .. ω_6`):** Speed of all 6 drive wheels (`rad/s`).
2. **Average Encoder Linear Speed (`v_wheel`):** `(1/6) * sum(ω_i * r)`.
3. **Independent True Body Velocity Estimate (`v_true_hat`):** Simulated Stereo Visual Odometry + LiDAR scan-matching velocity (`v_body_ground_truth + realistic Gaussian sensor noise`). *Crucial so the model can compare wheel spin vs. actual displacement.*
4. **6-Axis IMU Telemetry (`ax, ay, az, gx, gy, gz`):** Captures forward acceleration spikes (or lack thereof when stuck), pitch/roll tilt, and high-frequency wheel-hop chatter (`15–40 Hz`).
5. **Rocker-Bogie Differential Bar Angle (`θ_diff`):** Pitch difference between left and right rockers (`θ_left - θ_right`).
6. **Commanded Velocity (`v_cmd, ω_cmd`):** Target linear and angular velocities from `obstacle_avoidance.py`.
7. **Motor Torque / Current Proxy (`τ_1 .. τ_6`):** Distinguishes *stalled against rock* (high torque, 0 RPM) vs. *spinning on wet mud* (low/medium torque, high RPM, 0 `v_true`).

### Model 2 Outputs (Action Space + Auxiliary Slip Head):
1. **Per-Wheel Torque Multipliers (`α_1 .. α_6 ∈ [0.0, 1.2]`):** Cut torque on slipping wheels, boost torque on gripping wheels.
2. **4WS Corner Micro-Steer Bite Offsets (`Δδ_1 .. Δδ_4 ∈ [-15°, +15°]`):** Slight steering wiggle to catch rock edges when stuck.
3. **Auxiliary Slip Probability (`p_slip ∈ [0.0, 1.0]`):** Supervised binary head trained against Isaac Lab's ground-truth slip flag (`y_slip = 1` when `S_global > 0.60`). Outputs directly to `slam_node.py` to gate/freeze fake encoder odometry.

### Required RL Reward Criteria (PPO):
* **`+R_progress`:** Reward **only true world-frame displacement** (`v_body_true · dir_target`), NOT wheel rotation.
* **`-R_stuck_spin` (Critical):** Heavy quadratic penalty on `max(0, |v_wheel| - |v_body_true|)^2`, plus a sustained `-3.0` penalty if `|v_wheel| > 0.15 m/s` while `|v_body_true| < 0.03 m/s` for `> 0.4 s`.
* **`-R_diff_slip`:** Penalize `sum(|ω_i * r - v_body_true|)` across all 6 wheels.
* **`-R_tilt` & `-R_energy`:** Penalize excessive `roll² + pitch²` and wasted motor torque `sum(τ_i²)`.
