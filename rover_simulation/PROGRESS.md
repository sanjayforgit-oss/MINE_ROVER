# M.I.N.E.R.S. Simulation Project Progress Tracker
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

## Phase Status Summary

| Phase | Title | Status | Completion Date | Key Verification Outputs |
| :---: | :--- | :---: | :---: | :--- |
| **0** | **Environment Inspection** | **DONE** | 2026-11-23 | Environment verified: Python 3.12, PyTorch 2.11 (CUDA), Newton 1.6.1 + MJWarp 3.12.0 running at 104 Hz on RTX 5050 GPU. `documentation/ENVIRONMENT_REPORT.md` generated. |
| **1** | **Rover Mechanical Design** | **DONE** | 2026-11-23 | Authentic NASA JPL OSR 6-wheel Rocker-Bogie mechanical model with differential rocker articulation. All 6 wheels touch ground with 0.2mm precision. Damping reduced to 0.05 N*m*s/rad for realistic passive rock climbing. |
| **2** | **Motor Control & Mobility** | **DONE** | 2026-11-23 | 6 planetary DC motors with closed-loop PD torque controllers (18.0 N*m peak torque). Skid-steering differential kinematics with acceleration limiting (2.0 m/s^2). |
| **3** | **Sensor Integration** | **DONE** | 2026-11-23 | 360° 2D LiDAR (YDLIDAR X2L, 5 Hz), MPU-6050 6-axis IMU (100 Hz), triplet HC-SR04 ultrasonic rangefinders (20 Hz), and optical wheel encoders (50 Hz). Verified with `test_sensor_suite.py`. |
| **4** | **Hazard Sensor Models** | **DONE** | 2026-11-23 | Subterranean mine environmental sensors: O2 (vol %), CH4 (% LEL), combustible coal dust (mg/m^3), sump water flood ingress probe, and 12.8V LiFePO4 battery SoC monitor. |
| **HIL** | **Raspberry Pi 5 + AI HAT+ HIL Digital Twin** | **DONE** | 2026-11-23 | Modular `raspberry_pi/` autonomy stack with Hardware Abstraction Layer (HAL). Streams UDP telemetry (port 9870) and receives motor commands (port 9871). 350ms active safety watchdog. Hailo-8/8L NPU wrapper. All 9 criteria (A–I) passed. |
| **5** | **SLAM & Corridor Centering Navigation** | **DONE** | 2026-11-23 | 2D LiDAR Occupancy Grid SLAM (0.05m resolution), scan-matching pose estimation, IMU yaw fusion, wheel-slip detection, and proactive corridor-centering PD control to eliminate wall dashes. Verified in `test_slam_and_centering.py`. |
| **6** | **Resilient Autonomy & Comms Dropout Fail-Safe** | **PENDING** | — | Offline autonomy during network drops, local trajectory caching, and automatic reverse rollback to safe comms zones. |
| **7** | **Complete Subterranean Mine Environment** | **PENDING** | — | Extended 30m drift tunnels, rubble fields, tight blind corners, water hazard sump traversal, and zero-light chambers. |
| **8** | **Human & Survivor Detection (AI HAT+)** | **PENDING** | — | Visual + thermal human recognition pipeline using Hailo-8 NPU / YOLOv8 for trapped miner location beacons. |
| **9** | **End-to-End Rescue Mission Scenarios** | **PENDING** | — | Scenarios A–F: Autonomous entry portal traversal, hazard detection & retreat, survivor discovery, and mission logging. |
| **10** | **Mission Control HUD & Telemetry Dashboard** | **PENDING** | — | Real-time monitoring GUI: live 2D SLAM occupancy grid display, sensor telemetry readouts, video feeds, and audible hazard alarms. |

---

## Current Active Task
- **Phase 5 (SLAM & Corridor Centering) Completed & Verified.**
- **Next Phase:** Phase 6 (Resilient Autonomy & Comms Dropout Fail-Safe) & Phase 7 (Complete 30m Mine Environment).
