# M.I.N.E.R.S. Subterranean Search & Rescue Rover
## Technical Evaluation, Feature Gap Analysis & Simulation Improvement Roadmap
**Document Reference:** `MINERS-ENG-GAP-2026-V3`  
**Team ID:** `VK26-IITH-SM-0236`  
**Target Environment:** NVIDIA Isaac Lab 3.0.0 + Newton GPU Multi-Body Physics | Raspberry Pi 5 & Hailo-8 AI HAT+  
**Date:** November 2026  

---

## 1. Executive Evaluation of Current State

The M.I.N.E.R.S. project has established an exceptionally strong engineering foundation across Phases 1 through 6: 
- **Kinematic & Dynamic Fidelity:** NASA JPL OSR rocker-bogie differential constraints with 15 rigid bodies, 20 DOFs, and high-traction contact friction ($\mu = 2.2$) resolved at 200 Hz on CUDA via the Newton Physics Engine.
- **Zero-Scrub 4WS Steering:** Tangential point-turn geometry reducing body roll to $< 0.95^\circ$ during in-place rotation.
- **Bi-Directional HIL Architecture:** UDP telemetry/command bridge (ports 9870/9871) with a 350 ms safety watchdog and abstract hardware layer (HAL) ensuring 100% code parity between digital twin and physical hardware.
- **Edge Neural Accelerator Integration:** Hailo-8 (26 TOPS) HEF inference pipeline operating on PCIe Gen 3.

To elevate this platform from a laboratory proof-of-concept to an **industry-grade, competition-winning subterranean search-and-rescue robot** (benchmarked against DARPA Subterranean Challenge and DGMS Indian Mine Safety Regulations), key physical phenomena, sensory degeneracies, and environmental constraints must be incorporated.

---

## 2. Priority 1: Immediate Enhancements to Complete Phase 7 (Multi-Chamber Simulation)

### 1.1 Degenerate Tunnel SLAM & 90° Blind Junction Navigation
* **Current Status:** Single straight drift with box obstacles; LiDAR raycasting works against parallel sidewalls.
* **The Failure Mode:** In long, featureless underground drifts, 2D LiDAR suffers from the **geometric corridor degeneracy problem**: laser returns against smooth parallel walls are invariant to longitudinal translation along the $X$-axis. Without salient structural features or wheel odometry fusion, standard ICP/Hector SLAM drifts severely.
* **Feature to Include:**
  1. **Tight-Coupled EKF / Multi-Sensor Fusion:** Fuse wheel encoder ticks (1200 ticks/rev), 6-axis IMU yaw rate integration, and 2D/3D LiDAR scan matching.
  2. **Corner Feature Extraction Node:** Detect the specific opening geometry of the upcoming $90^\circ$ crosscut junction 3 meters ahead, switching from "Corridor-Centering Mode" to "Junction Pivot Mode".
  3. **30m Multi-Chamber Branching USD Maze:** Construct the complete 3-branch USD environment:
     - Chamber A: Main entry drift (12m length, $3.2\text{ m}$ width).
     - Chamber B: $90^\circ$ blind right-hand turn into an unlit coal seam ($10\text{ m}$ length, uneven floor).
     - Chamber C: Irregular collapsed chamber with roof-fall rubble and structural timber debris.

### 1.2 Zero-Lux Headless RTX Lighting & Volumetric Dust Scattering
* **Current Status:** Camera synthetic generator operates under nominal visual clarity.
* **The Failure Mode:** Underground mines have **0.0 Lux ambient light**. The only illumination comes from the rover's onboard LED array. More critically, rockfalls and moving wheels suspend dense airborne coal and rock dust particles ($PM_{10}$ and $PM_{2.5}$). Standard optical cameras experience intense **backscatter glare** when high-intensity LED headlights reflect off airborne dust clouds, blinding neural vision models.
* **Feature to Include:**
  1. **Omniverse RTX Dual Spotlight Rig:** Mount two cone spotlights on the rover's camera mast (color temp 5500K, luminous flux 2500 lumens, $60^\circ$ cone angle).
  2. **Volumetric Dust Fog Attenuation:** Enable RTX volumetric scattering in Isaac Sim with exponential height fog ($\text{extinction coefficient} = 0.15\text{ m}^{-1}$) to evaluate if Hailo-8 detection algorithms degrade under low-visibility conditions.
  3. **Camera Lens Dirt / Vignette Shader:** Introduce a dynamic post-process lens shader that accumulates dust spatter over time.

---

## 3. Priority 2: Traction, Terramechanics & Rough Terrain Locomotion

### 2.1 Wheel Slip Ratio Estimation & Anti-Slip Traction Control (TCS)
* **Current Status:** Constant wheel ground friction ($\mu = 2.20$ or $1.40$) without dynamic slip monitoring.
* **The Physical Reality:** Subterranean floors feature standing water puddles ($\mu = 0.3$), loose coal slurry ($\mu = 0.4$), slick shale bedrock, and loose crushed gravel ($\mu = 0.6$). If one side of the 6WD rover hits wet mud while ascending a $15^\circ$ slope, standard open-loop velocity control spins the slipping wheels, causing rapid trenching and loss of heading.
* **Feature to Include:**
  1. **Wheel Slip Ratio Observer:** Continuously calculate slip ratio $s_i$ for each wheel $i$:
     $$s_i = \frac{\omega_i \cdot r - v_x}{\max(\omega_i \cdot r, v_x)}$$
     where $\omega_i$ is wheel rotational velocity, $r = 0.075\text{ m}$ is wheel radius, and $v_x$ is ground-truth chassis speed from IMU accelerometer integration.
  2. **Active Torque Redistribution (Electronic Traction Control):** If wheel slip $s_i > 0.25$ (25% slip), throttle back PWM drive to that specific motor driver channel and transfer torque to wheels with high normal load measured across the rocker-bogie joints.
  3. **High-Centering & Tip-Over Protection Daemon:** If chassis pitch $|\theta| > 25^\circ$ or chassis roll $|\phi| > 20^\circ$, immediately stop linear advance and execute an autonomous 4WS backup maneuver.

### 2.2 Rocker-Bogie Joint Strain & Terrain Roughness Metric
* **Feature to Include:** Monitor the pitch deflection angle $\Delta \theta_{\text{rocker}} = \theta_{\text{left}} - \theta_{\text{right}}$ of the differential bar in real time. Use this differential angle to calculate a **Terrain Roughness Index (TRI)**. When traversing jagged rubble, the mission manager automatically caps maximum speed from $1.2\text{ m/s}$ down to $0.3\text{ m/s}$ to preserve camera stability.

---

## 4. Priority 3: Hazardous Atmosphere & Chemical Dispersion Modeling

### 4.1 3D Gas Stratification & Dispersion Modeling
* **Current Status:** Simple scalar triggers for gas zones.
* **The Physical Reality:** Mine gases follow distinct aerodynamic and buoyancy behaviors:
  - **Methane ($CH_4$):** Relative gas density $\approx 0.55$ (significantly lighter than air). Accumulates in high roof cavities, arches, and unventilated ceiling pockets. Highly explosive between **5.0% and 15.0% by volume** (Lower Explosive Limit / LEL).
  - **Carbon Monoxide ($CO$):** Relative density $\approx 0.97$. Highly toxic, product of incomplete coal combustion / smoldering fires.
  - **Carbon Dioxide ($CO_2$) & Hydrogen Sulfide ($H_2S$):** Heavy gases ($>1.19$). Pool along mine drift floors, sumps, and dips.
* **Feature to Include:**
  1. **Vertical Multi-Sensor Height Probes:** Simulate gas concentration as a 3D gradient $C(x, y, z)$ rather than a 2D floor circle.
  2. **Atmospheric Hazard Heatmap in SLAM:** Integrate gas readings into the 2D occupancy grid, overlaying a color-coded **Explosive & Toxic Gas Layer** (Green = Safe, Amber = Warning $>0.75\%$ $CH_4$, Red = Evacuate $\ge 1.0\%$ $CH_4$).
  3. **ATEX / MSHA Autonomous Retreat Trigger:** Under Indian and US mining law, electrical rovers without explosion-proof pressurized enclosures must cease operation when methane exceeds $1.0\%$. Implement an automated **Emergency Abort & Reverse Out** mission state that immediately locks all motors into reverse along the exact historical path.

---

## 5. Priority 4: Edge AI HAT+ (Hailo-8) Expansion & Thermal Throttling

### 5.1 Multi-Class Disaster Reconnaissance Neural Model
* **Current Status:** Single-class survivor detection test (89.0% confidence).
* **Feature to Include:** Expand the YOLOv8 INT8 compiled `.hef` model on Hailo-8 to detect a comprehensive 6-class disaster taxonomy:
  1. `trapped_survivor` (Human forms, crawling, recumbent, partially occluded under debris).
  2. `personal_protective_gear` (Mining hardhats with reflective decals, cap lamps, high-visibility rescue vests).
  3. `structural_defect` (Cracked timber support props, buckled steel arches, fractured roof plates).
  4. `hazard_signage` (High Voltage, Explosives Magazine, Refuge Chamber directional markers).
  5. `fire_smoke` (Smoldering hot spots, combustion plumes).
  6. `impassable_rockfall` (Debris piles taller than $0.35\text{ m}$ exceeding rover climb limits).

### 5.2 Real-Time Hardware Throttling & Power Budget Verification
* **Current Status:** Functional verification of inference runtime.
* **Feature to Include (Physical & HIL Stress Test):**
  1. **Pi 5 Thermal Throttling Guard:** Implement a background daemon reading `/sys/class/thermal/thermal_zone0/temp`. If CPU temperature exceeds $75^\circ\text{C}$, dynamically scale NPU camera inference rate from 30 FPS down to 15 FPS to prevent Pi 5 frequency downclocking ($2.4\text{ GHz} \rightarrow 1.5\text{ GHz}$).
  2. **Hailo-8 PCIe Link Health Monitor:** Monitor PCIe uncorrectable error counts and latency during sustained 1-hour HIL stress runs.
  3. **Battery State-of-Charge (SoC) / Voltage Sag Compensator:** Simulate battery internal resistance ($R_{int} \approx 0.05\,\Omega$). Under simultaneous 6WD stall torque and full NPU draw ($\sim 18\text{ A}$ surge), verify that voltage on the 5V buck converter feeding the Pi 5 never dips below $4.75\text{ V}$.

---

## 6. Priority 5: Subterranean Mesh Radio Shadowing & Comms Tether

### 6.1 Radio Frequency (RF) Shadowing & Breadcrumb Dropper
* **The Subterranean Problem:** High-frequency radio signals ($2.4\text{ GHz}$ / $5.8\text{ GHz}$ Wi-Fi) cannot penetrate solid coal or rock pillars. A rover navigating into a $90^\circ$ crosscut loses signal within 10 to 15 meters due to severe diffraction loss ($\sim 25\text{ dB}$ per turn).
* **Feature to Include in Simulation:**
  1. **Path-Loss Signal Attenuation Model:** Compute simulated Received Signal Strength Indicator (RSSI) based on Euclidean distance and rock line-of-sight occlusions:
     $$RSSI(d) = RSSI_0 - 10\,n \log_{10}(d) - \sum \alpha_{\text{rock\_corner}}$$
  2. **Comms Loss Autonomous Return-to-Comms:** When RSSI drops below $-82\text{ dBm}$, rover pauses exploration, logs the node location, and executes an autonomous reverse path until signal is re-established.
  3. **Virtual Breadcrumb Relay Nodes:** Simulate the deployment of wireless mesh relay pucks dropped from the rear chassis every 20 meters or at each blind corner.

---

## 7. Comparative Feature Matrix & Implementation Roadmap

| Feature Area | Existing Implementation | Proposed Upgrade | Expected Impact | Priority |
|---|---|---|---|---|
| **Physics & Drive** | 4WS + 6WD, $\mu=2.2$ on flat/box terrain | Dynamic Wheel Slip Ratio Observer + Terramechanics Traction Control (TCS) | Prevents wheel spinning in mud/gravel; preserves steering authority on steep inclines | **HIGH** |
| **Chassis Stability** | Roll/Pitch $<0.95^\circ$ during point-turns | Differential Bar Angle Monitoring $\rightarrow$ Terrain Roughness Index (TRI) | Automatic velocity throttling over rough rubble; active anti-toppling guard | **MEDIUM** |
| **Perception (Visual)** | Synthetic RGB frames under nominal light | Zero-Lux RTX Spotlights + Volumetric Airborne Coal Dust Fog Scattering | Tests Hailo-8 NPU resilience against real-world mine backscatter & low-light | **HIGH** |
| **Perception (Thermal)** | None (RGB Only) | Simulated Radiometric LWIR Thermal Sensor (8-14 $\mu m$) | Enables victim and fire detection through dense smoke where optical cameras fail | **MEDIUM** |
| **Atmospheric Sensors** | 2D circle triggers for gas zones | 3D Buoyancy Stratification ($CH_4$ at roof, $CO_2$ at floor) + ATEX Auto-Retreat | Regulatory compliance with DGMS/MSHA mine safety; protects robot from explosive ignition | **HIGH** |
| **Localization & Mapping** | 2D LiDAR raycaster + EKF odometry | Multi-Sensor Fusion (Encoders + IMU + Scan Match) + 90° Crosscut Detector | Solves geometric degeneracy in smooth corridors; drift-free $90^\circ$ turns | **HIGH** |
| **Edge AI (Hailo-8)** | Single-class victim detection (YOLOv8s) | 6-Class Disaster Taxonomy (Victims, PPE, Cracks, Signs, Smoke, Rubble) | Full mission reconnaissance capability beyond simple victim finding | **HIGH** |
| **Compute & Power** | Nominal software execution | Dynamic Thermal/Power Throttle Daemon (CPU temp & PCIe monitor) | Eliminates field freeze-ups and battery brownout crashes | **HIGH** |
| **Communications** | Direct UDP sockets | RF Shadowing Attenuation Model + Comms Loss Backtracking | Realistic mission telemetry behavior around subterranean rock pillars | **MEDIUM** |
| **Phase 8 Deployment** | Code in `raspberry_pi/` package | One-click `setup_pi.sh` bundle + systemd auto-start + wiring validation test | Frictionless transition to physical rover hardware | **HIGH** |

---

## 8. Concrete Action Plan for Implementation

```mermaid
gantt
    title M.I.N.E.R.S. Remaining Engineering Execution Timeline
    dateFormat  YYYY-MM-DD
    section Phase 7 Completion
    30m Multi-Chamber Branching Maze USD Build :active, a1, 2026-11-25, 3d
    Zero-Lux RTX Spotlights & Dust Fog Shader  :a2, after a1, 2d
    3D Methane/CO Gas Plume Stratification    :a3, after a2, 2d
    section Advanced Features
    Slip Ratio Observer & Dynamic TCS        :b1, 2026-11-28, 3d
    6-Class Hailo-8 HEF Neural Model Upgrade  :b2, 2026-11-30, 3d
    Pi 5 Thermal & Voltage Sag Guard Daemon  :b3, 2026-12-02, 2d
    section Phase 8 Hardware Bring-Up
    Production setup_pi.sh & systemd Suite   :c1, 2026-12-04, 2d
    Physical GPIO / BTS7960 Driver Checklist :c2, after c1, 2d
    Full Integrated HIL Final Demo Sign-Off   :c3, after c2, 1d
```

### Immediate Next Steps:
1. **Extend [lidar.py](file:///e:/miners/rover_simulation/source/miners/sensors/lidar.py) & [world.py](file:///e:/miners/rover_simulation/source/miners/world/world.py):** Add the $90^\circ$ right-turn crosscut junction and branching chamber boundaries to the analytical raycaster and collision mesh.
2. **Deploy the Slip Ratio Monitor in [slam_node.py](file:///e:/miners/rover_simulation/source/miners/raspberry_pi/slam_node.py):** Compare linear encoder delta against IMU forward acceleration to compute instant wheel slip percentage.
3. **Generate the Automated Physical Bring-Up Bundle (`setup_pi.sh`):** Prepare the Raspberry Pi 5 system configuration, PCIe Gen 3 activation, and systemd service scripts ready for hardware transfer.
