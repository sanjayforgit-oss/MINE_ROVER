
# M.I.N.E.R.S. (Mobile Intelligent Navigation and Emergency Rescue System)
## NVIDIA Isaac Sim + Newton Physics Simulation Master Blueprint

> **Project Identity:** M.I.N.E.R.S. (Mine-Rescue Rover)  
> **Team ID:** `VK26-IITH-SM-0236`  
> **Theme:** Sustainable Mining — Worker Health, Safety & Environmental Hazard Tracking  
> **Target Simulator:** NVIDIA Isaac Sim (Omniverse) + PhysX / Newton Engine with ROS 2 Humble Integration  
> **Authoring Purpose:** Complete architectural, electrical, mechanical, sensor, and software specifications required to scaffold and execute a 1:1 digital twin simulation of the rover in subterranean mine environments.

---

## 1. Executive Summary & Simulation Objectives

The objective of this simulation project is to create an authentic, physics-accurate digital twin of the **M.I.N.E.R.S. Tracked/6-Wheel Mine Rover** inside **NVIDIA Isaac Sim**, powered by the **Newton/PhysX 5.x** physics engine. 

Before committing to physical fabrication and hardware deployment in hazardous coal/metalliferous mines, the simulation will validate:
1. **Mobility & Terramechanics:** High-traction traversal across unpaved bedrock, loose rubble, $45^\circ$ approach inclines, and coal dust slurries without chassis high-centering or track derailment.
2. **Sensor Suite & Perception:** Accurate synthetic rendering and ROS 2 publication of 360° 2D LiDAR, binocular stereo depth vision, 6-axis IMU, and environmental hazard telemetry.
3. **Underground Lighting & Vision Hardening:** Real-time RTX ray-traced illumination testing in pitch-black tunnels using onboard LED headlights and stereo camera exposure tuning.
4. **Autonomous Navigation & Mapping (SLAM):** Integration with ROS 2 Nav2 and Cartographer/Isaac ROS NvBlox in GPS-denied, enclosed tunnel geometry.
5. **Edge AI Inference:** Simulated deployment of lightweight YOLOv8 models for real-time human survivor detection under low-light and smoky conditions.
6. **Safety & Fail-Safe FMEA Testing:** Automated testing of bounded autonomy, watchdog timeouts (<350ms), and deterministic reverse-rollback routines upon underground RF wireless communication loss.

---

## 2. Complete Hardware Specifications & Bill of Materials (BOM)

| Subsystem | Component Name | Key Specifications / Technical Ratings | Simulation Representation |
| :--- | :--- | :--- | :--- |
| **Main Compute (SBC)** | **Raspberry Pi 5 (8GB RAM)** | Quad-core ARM Cortex-A76 @ 2.4GHz, 8GB LPDDR4X, PCIe 2.0 interface, Gigabit Ethernet, Ubuntu 22.04 LTS + ROS 2 Humble | High-level orchestrator node; runs Nav2, SLAM, sensor fusion, and ROS 2 action servers |
| **AI Accelerator** | **Raspberry Pi AI HAT+ (26 TOPS)** | Hailo-8 NPU accelerator, PCIe Gen 3 interface, 26 TOPS INT8 compute power | Edge AI node; processes camera feeds with YOLOv8 for human/obstacle detection |
| **Low-Level Microcontroller** | **Arduino Mega 2560** (or ESP32) | ATmega2560 @ 16MHz, 54 digital I/O, 16 analog inputs, 4 hardware UARTs, 5V logic | Micro-ROS / Serial controller; handles motor PWM, wheel encoders, and hardware E-Stop watchdog |
| **Motors & Drivetrain** | **6x High-Torque Planetary DC Motors** | 12V DC, rated speed ~150-200 RPM, stall torque ~15-20 kg-cm per motor, metal planetary gearbox | 6 continuous revolute joints (or continuous track link system) with PhysX velocity drive APIs |
| **Motor Drivers** | **2x BTS7960 43A High-Power H-Bridges** | Dual BTS7960 half-bridges, 43A peak current, PWM frequency up to 25kHz, current sense output | Simulated motor controller plugin applying torque limits and thermal/stall trip protection |
| **Odometry Sensors** | **LM393 Optical Couplers + 20-Slot Discs** | IR optocoupler speed sensor module with LM393 comparator, 20 ticks per rotation | Wheel joint encoder plugin calculating incremental wheel ticks and wheel odometry |
| **Primary Rangefinder (LiDAR)** | **360° 2D LiDAR (YDLIDAR X2L)** | Range: 0.12m – 8.0m, scan rate: 5–8Hz, angle resolution: 0.5°–1.0°, 360° FOV, serial UART | NVIDIA Isaac RTX LiDAR / Generic 2D LiDAR publishing `sensor_msgs/LaserScan` to `/scan` |
| **Vision System (Stereo)** | **Waveshare IMX219-83 Stereo Camera** | Dual 8MP Sony IMX219 sensors, 83° FOV, 60mm fixed baseline, stereoscopic disparity capture | Pair of Omniverse camera sensors publishing left/right RGB & depth to `/camera/...` |
| **Pan/Tilt Camera Gimbal** | **2-DOF Servo Bracket + Servos** | Dual micro-servos (SG90/MG90S), $180^\circ$ yaw and $120^\circ$ pitch actuation | 2 revolute joints (`camera_pan_joint`, `camera_tilt_joint`) commanded via `/camera/gimbal/cmd` |
| **Inertial Measurement (IMU)** | **MPU6050 6-Axis Gyro + Accelerometer** | 3-axis accelerometer ($\pm 2g$ to $\pm 16g$), 3-axis gyro ($\pm 250$ to $\pm 2000^\circ/s$), I2C interface | `IsaacReadIMU` sensor publishing `sensor_msgs/Imu` to `/imu/data` on `imu_link` |
| **Atmospheric O2 Sensor** | **ASAIR AO-03 Oxygen Sensor Module** | Electrochemical measurement, 0–25% O2 vol, linear analog voltage output, threshold alert < 19.5% | Simulated environmental topic publishing `std_msgs/Float32` to `/sensor/o2_level` |
| **Dust Particle Sensor** | **GP2Y1010AU0F Optical Dust Sensor** | Optical sensing of particulate matter (PM2.5/PM10), range 0–0.5 mg/m³, analog voltage output | Simulated environmental topic publishing `std_msgs/Float32` to `/sensor/dust_density` |
| **Acoustic Distress Sensor** | **MAX9814 Microphone Module** | Electret mic with integrated auto gain control (AGC), 20Hz–20kHz frequency response | Audio event trigger node for simulating human tap/voice detection |
| **Flood Water Sensor** | **Conductive Water Level Sensor** | Resistive/conductive liquid level detection in mine ground sumps and water traps | Simulated boolean alert publishing `std_msgs/Bool` to `/sensor/water_detected` |
| **Power Storage** | **12.8V 30Ah (384Wh) LiFePO4 Battery** | High thermal stability LiFePO4 cells, smart BMS, cell overcharge/discharge & 52°C NTC thermal cutoff | State-of-Charge (SoC) discharge model publishing `sensor_msgs/BatteryState` to `/battery_state` |
| **Power Management & Telemetry** | **INA219 I2C Current & Power Sensor** | High-side voltage and bi-directional current sensing, up to 26V and 3.2A (or shunt expansion) | Real-time current/voltage monitor monitoring motor draw and bus brownout risks |
| **Power Isolation & Switching** | **12V 80A Automotive Relay + Master Switch** | Heavy-duty master isolator, 12V 80A coil relay for instantaneous hardware E-stop disconnect | Simulated E-Stop service `/safety/emergency_stop` cutting all motor drive torques |
| **DC-DC Step-Down Converters** | **Isolated Buck Regulators (12V $\to$ 5.1V, 5V)** | Galvanically isolated dual-rail power supply; separates logic from noisy motor inductive spikes | Modeled in electrical power graph; logic stays alive even during high stall currents |
| **Illumination & Strobe Beacon** | **LED Strip Lights (Headlights) + Strobe** | High-lumen forward illumination + emergency orange/red flashing acoustic-visual beacon | RTX dynamic spotlights attached to chassis and pan/tilt camera head |

---

## 3. Digital Twin Kinematics & URDF / USD Structure

### 3.1 Kinematic Hierarchy (Tree View)
```text
base_footprint (virtual projection on ground plane)
 └── base_link (chassis geometric center)
      ├── chassis_link (6061-T6 aluminum space frame, battery bay, electronics enclosure)
      │    ├── left_front_wheel_link (continuous joint, velocity driven)
      │    ├── left_middle_wheel_link (continuous joint, velocity driven)
      │    ├── left_rear_wheel_link (continuous joint, velocity driven)
      │    ├── right_front_wheel_link (continuous joint, velocity driven)
      │    ├── right_middle_wheel_link (continuous joint, velocity driven)
      │    └── right_rear_wheel_link (continuous joint, velocity driven)
      ├── lidar_link (mounted top-center, unobstructed 360° FOV)
      ├── imu_link (placed at rover center of mass)
      ├── pan_tilt_base_link (front upper mounting plate)
      │    └── camera_pan_link (revolute joint: yaw [-90° to +90°])
      │         └── camera_tilt_link (revolute joint: pitch [-45° to +45°])
      │              ├── camera_left_optical_frame (IMX219 left sensor)
      │              ├── camera_right_optical_frame (IMX219 right sensor, baseline = 0.06m)
      │              └── spotlight_link (RTX dynamic cone light)
      ├── o2_sensor_link (front grill intake)
      ├── dust_sensor_link (top airflow intake)
      └── water_probe_link (lowest point of front bumper skid-plate)
```

### 3.2 Physical Dimensions & Inertia Estimates
- **Chassis Dimensions ($L \times W \times H$):** $520\,\text{mm} \times 380\,\text{mm} \times 240\,\text{mm}$ (chassis only) / $320\,\text{mm}$ (with sensor mast)
- **Ground Clearance:** $65\,\text{mm}$
- **Total Rover Mass:** $18.5\,\text{kg}$ (Aluminum structure: $6.0\,\text{kg}$, LiFePO4 Battery: $4.2\,\text{kg}$, Motors/Gearboxes: $4.8\,\text{kg}$, Electronics/Sensors: $3.5\,\text{kg}$)
- **Center of Gravity (CoG):** Located $35\,\text{mm}$ above ground plane, biased slightly forward ($+20\,\text{mm}$ along $X$) for climbing stability.
- **Estimated Principal Moments of Inertia:**
  $$I_{xx} \approx 0.22\,\text{kg}\cdot\text{m}^2,\quad I_{yy} \approx 0.38\,\text{kg}\cdot\text{m}^2,\quad I_{zz} \approx 0.45\,\text{kg}\cdot\text{m}^2$$

### 3.3 Terramechanics & PhysX Material Properties
Define the following friction parameters in Isaac Sim for underground mine realism:
- **Wheel/Track Material (Rubber/Nitrile Lugged Treads):**
  - Static Friction ($\mu_s$): `0.85`
  - Dynamic Friction ($\mu_k$): `0.70`
  - Restitution: `0.05`
- **Subterranean Mine Floor (Rough Sandstone / Granite Bedrock):**
  - Static Friction ($\mu_s$): `0.90`
  - Dynamic Friction ($\mu_k$): `0.75`
- **Hazard Zone: Fine Coal Dust Deposit:**
  - Static Friction ($\mu_s$): `0.40`
  - Dynamic Friction ($\mu_k$): `0.28` (induces wheel slip; validates IMU/encoder fusion)
- **Hazard Zone: Wet Mud / Slurry Sump:**
  - Static Friction ($\mu_s$): `0.30`
  - Dynamic Friction ($\mu_k$): `0.20`

---

## 4. NVIDIA Isaac Sim Sensor Configuration

### 4.1 RTX 2D LiDAR (`sensor_msgs/msg/LaserScan`)
- **Sensor Type:** Isaac Omniverse Generic 2D Lidar / RTX Lidar Primitive
- **ROS 2 Topic:** `/scan`
- **Frame ID:** `lidar_link`
- **Horizontal FOV:** $360^\circ$ ($0$ to $2\pi\,\text{rad}$)
- **Angular Resolution:** $0.5^\circ$ (720 beams per revolution)
- **Min / Max Range:** $0.12\,\text{m}$ to $8.0\,\text{m}$
- **Scan Frequency:** $10\,\text{Hz}$
- **Noise Model:** Gaussian range noise ($\sigma = 0.015\,\text{m}$)

### 4.2 Binocular Stereo Depth Vision (`sensor_msgs/msg/Image`, `CameraInfo`)
- **Sensor Type:** Dual Pin-hole Camera Primitives with calibrated baseline
- **Resolution:** $1280 \times 720$ @ $30\,\text{FPS}$
- **Horizontal FOV:** $83^\circ$
- **Stereo Baseline:** $60\,\text{mm}$ ($X_{\text{right}} - X_{\text{left}} = -0.06\,\text{m}$)
- **Published Topics:**
  - `/camera/left/image_raw` (`sensor_msgs/msg/Image`, RGB)
  - `/camera/right/image_raw` (`sensor_msgs/msg/Image`, RGB)
  - `/camera/left/camera_info` (`sensor_msgs/msg/CameraInfo`)
  - `/camera/right/camera_info` (`sensor_msgs/msg/CameraInfo`)
  - `/camera/depth/image_raw` (`sensor_msgs/msg/Image`, 32FC1 depth map)
- **Exposure Simulation:** Low-ambient light shader enabled; relies on the rover's spotlight in pitch-black tunnels.

### 4.3 Inertial Measurement Unit (`sensor_msgs/msg/Imu`)
- **Sensor Type:** `IsaacReadIMU`
- **ROS 2 Topic:** `/imu/data`
- **Frame ID:** `imu_link`
- **Update Rate:** $100\,\text{Hz}$
- **Noise Characteristics:**
  - Accelerometer noise density: $400\,\mu g/\sqrt{\text{Hz}}$
  - Gyroscope noise density: $0.005\,^\circ/\text{s}/\sqrt{\text{Hz}}$

### 4.4 Wheel Odometry & Skid-Steer Controller (`nav_msgs/msg/Odometry`)
- **Controller Type:** Differential / Skid-Steer Velocity Drive OmniGraph Node
- **ROS 2 Topic:** `/odom` (with TF broadcast `odom` $\to$ `base_footprint`)
- **Input Command:** `/cmd_vel` (`geometry_msgs/msg/Twist`)
- **Wheel Base:** $0.32\,\text{m}$ (front-to-rear)
- **Track Width:** $0.35\,\text{m}$ (left-to-right wheel separation)
- **Wheel Radius:** $0.065\,\text{m}$ (130mm diameter lugged wheels)

### 4.5 Environmental & Safety Telemetry (Custom Isaac ROS Nodes)
- **Oxygen Telemetry:** `/sensor/o2_level` (`std_msgs/msg/Float32`) — normal air $= 20.9\%$; simulated pockets drop below $19.5\%$ to trigger warnings.
- **Coal Dust Telemetry:** `/sensor/dust_density` (`std_msgs/msg/Float32`) — normal $< 0.1\,\text{mg/m}^3$; dust-cloud zones spike to $0.45\,\text{mg/m}^3$.
- **Water Sump Warning:** `/sensor/water_detected` (`std_msgs/msg/Bool`) — triggered when bumper contacts simulated fluid meshes.
- **Battery SoC:** `/battery_state` (`sensor_msgs/msg/BatteryState`) — simulated discharge profile based on real-time motor current draw.

---

## 5. Subterranean Mine World Design (Isaac Sim Environment)

To test the rover rigorously, construct a simulated underground mine level with the following procedural or CAD-modeled zones:

```text
[ Surface Staging Area ] 
       │ (Entry Portal / Shaft)
       ▼
[ Main Haulage Drift ]  <─── Nominal lighting, wide clearances, packed floor
       │
       ├───► [ 90° Bedrock Pillar Bends ] <─── RF Signal Blindspot Test Zone (Comms-Loss Trigger)
       │
       ├───► [ Unpaved Rubble Sector ]    <─── 45° rockfall obstacles, loose boulders (20-150mm)
       │
       ├───► [ Zero-Visibility Chamber ] <─── Simulated coal dust / smoke fog; tests thermal & depth filters
       │
       └───► [ Deep Mine Rescue Stope ]   <─── Low oxygen zone (<19.5% O2), simulated human survivors (heat signatures)
```

### Environmental Assets to Include:
1. **Rough Rock Tunnel Mesh:** $3.0\,\text{m}$ wide $\times 2.4\,\text{m}$ high archway with bumpy displacement maps representing jagged coal seams.
2. **Timber & Steel Arch Supports:** Regular $2\,\text{m}$ spaced roof supports for LiDAR ray obstruction and SLAM feature extraction.
3. **Obstacles:** Random rock fragments ($5\,\text{cm}$ to $25\,\text{cm}$ boulders) to evaluate wheel suspension travel and climbing ability.
4. **Lighting Conditions:** Global ambient intensity set to `0.0` (complete pitch darkness). All visible light must originate from the rover's headlights or miner cap-lamps.
5. **Survivor Models:** Posed human mannequins placed at tunnel ends with distinct thermal emissive textures for edge AI validation.

---

## 6. Software Architecture & ROS 2 Integration

```mermaid
flowchart TD
    subgraph Isaac_Sim["NVIDIA Isaac Sim (Omniverse + Newton/PhysX)"]
        Physics["Rigid Body Dynamics (6-Wheel / Tracks)"]
        RTX_Lidar["RTX 2D LiDAR (/scan)"]
        Stereo_Cam["Binocular Cameras (/camera/...)"]
        IMU_Node["PhysX IMU (/imu/data)"]
        Spotlights["RTX Dynamic Headlights"]
    end

    subgraph ROS2_Bridge["ROS 2 Humble Middleware Bridge"]
        CmdVel["/cmd_vel"]
        OdomTF["/odom & TF Transforms"]
        ScanTopic["/scan"]
        CamTopic["/camera/left/image_raw"]
        ImuTopic["/imu/data"]
        EnvTopics["/sensor/o2_level, dust_density"]
    end

    subgraph Autonomy_Stack["M.I.N.E.R.S. Autonomy Stack (Simulated SBC + AI HAT)"]
        Nav2["Nav2 Navigation (Path Planning & Recovery)"]
        SLAM["Cartographer / Isaac ROS NvBlox (Mapping)"]
        YOLO["YOLOv8 Edge AI (Survivor & Hazard Detection)"]
        Watchdog["Safety Watchdog (<350ms Heartbeat)"]
        Rollback["Deterministic Reverse-Rollback Controller"]
    end

    Physics --> OdomTF
    RTX_Lidar --> ScanTopic
    Stereo_Cam --> CamTopic
    IMU_Node --> ImuTopic
    CmdVel --> Physics

    ScanTopic --> SLAM
    ImuTopic --> SLAM
    OdomTF --> SLAM
    SLAM --> Nav2
    Nav2 --> CmdVel

    CamTopic --> YOLO
    YOLO --> Nav2

    ROS2_Bridge -. Heartbeat Drop .-> Watchdog
    Watchdog --> Rollback
    Rollback --> CmdVel
```

---

## 7. Step-by-Step Simulation Execution Plan (Prompt Guide for New Chat)

When you launch your new Antigravity session dedicated to NVIDIA Isaac Sim, feed the following prompt instructions step by step:

### Phase 1: URDF / USD Model Scaffolding
- **Task:** Convert the rover CAD geometry (`cad design .jpeg` chassis assembly) into an articulated USD robot file inside Isaac Sim.
- **Action:** Configure revolute joints for all 6 wheels, specify mass ($18.5\,\text{kg}$) and friction tensors, and attach the pan/tilt camera head and sensor frames.

### Phase 2: Sensor Instrumentation & OmniGraph
- **Task:** Attach RTX LiDAR, binocular camera pair, and IMU primitives to their corresponding URDF links.
- **Action:** Build OmniGraph nodes (`ROS2 Context`, `Isaac Create Render Product`, `ROS2 Camera Helper`, `ROS2 LaserScan Helper`) publishing to standard ROS 2 Humble topics.

### Phase 3: Subterranean Environment & Lighting
- **Task:** Create the underground mine tunnel USD stage.
- **Action:** Set zero ambient illumination, configure two high-intensity cone spotlights on the rover ($4500\,\text{lumens}$, $60^\circ$ cone angle), scatter boulders on the ground, and build a $90^\circ$ blind corridor.

### Phase 4: Teleoperation & Nav2 SLAM Verification
- **Task:** Drive the rover via teleop keyboard and build an underground 2D occupancy grid map using Cartographer.
- **Action:** Test navigation across $20^\circ$ slopes and verify that wheel slip in coal dust is compensated by IMU/Odom EKF fusion.

### Phase 5: AI Survivor Detection & Emergency Fail-Safe (FMEA)
- **Task:** Run simulated YOLOv8 person detection on the `/camera/left/image_raw` feed.
- **Action:** Simulate an RF communication dropout (stop publishing `/cmd_vel` or heartbeat for $>350\,\text{ms}$). Verify that the rover halts immediately and initiates the automated reverse-rollback trajectory to restore communication.

---

## 8. Quick Reference Topic & Action Cheat Sheet

```bash
# Verify active ROS 2 topics from Isaac Sim
ros2 topic list

# Key Rover Topics:
# /cmd_vel                  [geometry_msgs/msg/Twist]       <- Velocity commands
# /odom                     [nav_msgs/msg/Odometry]         <- Wheel odometry
# /scan                     [sensor_msgs/msg/LaserScan]     <- 2D LiDAR pointcloud
# /imu/data                 [sensor_msgs/msg/Imu]           <- 6-Axis IMU
# /camera/left/image_raw    [sensor_msgs/msg/Image]         <- Left camera feed
# /camera/right/image_raw   [sensor_msgs/msg/Image]         <- Right camera feed
# /camera/depth/image_raw   [sensor_msgs/msg/Image]         <- Stereo disparity depth
# /camera/gimbal/cmd        [geometry_msgs/msg/Vector3]     <- Pan/Tilt gimbal command
# /sensor/o2_level          [std_msgs/msg/Float32]          <- O2 volume %
# /sensor/dust_density      [std_msgs/msg/Float32]          <- PM dust concentration
# /sensor/water_detected    [std_msgs/msg/Bool]             <- Sump water warning
# /safety/heartbeat         [std_msgs/msg/Header]           <- Operator link heartbeat (<350ms)

# Launch Teleoperation in terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
