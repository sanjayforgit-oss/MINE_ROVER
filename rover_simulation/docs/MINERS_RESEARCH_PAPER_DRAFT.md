# M.I.N.E.R.S.: A GPU-Accelerated Hardware-in-the-Loop Digital Twin and Domain-Randomized Traction Framework for Subterranean Mine Rescue Rovers

**Team / Authors:** Team `VK26-IITH-SM-0236`  
**Theme:** Sustainable Mining — Worker Health, Safety & Environmental Hazard Tracking  
**Target Venue Style:** IEEE Robotics & Automation Letters (RA-L) / ICRA / IROS Format  

---

## Abstract

Subterranean mine disasters present extreme hazards—including explosive methane ($CH_4$) pockets, oxygen deficiency ($O_2 < 19.5\%$), zero-lux coal-dust atmospheres, flooded sumps, and collapsed rockfall terrain—that prevent immediate human entry. This paper presents **M.I.N.E.R.S.** (*Mobile Intelligent Navigation & Emergency Rescue System*), a 1:1 physics-accurate Hardware-in-the-Loop (HIL) digital twin and edge-AI autonomy framework for a 6-Wheel Drive (6WD), 4-Wheel Steering (4WS) NASA Open Source Rover (OSR) Rocker-Bogie platform. Built on **NVIDIA Newton (`1.6.1`)** and **MuJoCo-Warp (`3.12.0`)**, the simulator runs rigid-body contact dynamics at 200 Hz on CUDA while streaming asynchronous UDP telemetry to a hardware-agnostic **Raspberry Pi 5 + Hailo-8 AI HAT+** autonomy stack operating at 50 Hz. To bridge the sim-to-real gap across unpredictable mine substrates, we introduce a domain-randomized Proximal Policy Optimization (PPO) traction and slip-estimation policy (`54.4 KB` ONNX) trained across parallel GPU worlds, alongside a 4WS "Snake Method" stair-climbing controller, a slip-gated 2D SLAM odometry freeze, and a LiDAR-safe telescopic gas-profiling mast. Experimental validation demonstrates zero-scrub 4WS point turns (`0.94°` max roll), autonomous traversal of 40 m arched mine galleries and 45 cm staircases, 9/9 HIL compliance criteria, and consistent RL policy convergence over 500,000 steps. Finally, we document key simulation bottlenecks, numerical failures, and engineering lessons learned to guide future subterranean robotics research.

**Index Terms—** Subterranean Robotics, Digital Twin, Hardware-in-the-Loop (HIL), Rocker-Bogie, Reinforcement Learning, 2D SLAM, Mine Rescue.

---

## I. Introduction

Following underground coal or metalliferous mine collapses, first responders face severe risks from secondary roof falls, toxic carbon monoxide ($CO$), buoyant methane ($CH_4$) accumulations near tunnel crowns, and dense asphyxiant carbon dioxide ($CO_2$) settling along mine floors. Deploying autonomous mobile robots ahead of human rescue teams reduces responder exposure while mapping unknown, GPS-denied galleries and locating trapped miners.

However, validating subterranean rescue robots solely on physical hardware is slow, costly, and hazardous. Existing general-purpose simulators often suffer from two limitations: (1) high-poly cave meshes cause wheel snagging and LiDAR ray leakage, and (2) heavy monolithic simulation suites require substantial workstation overhead that slows down reinforcement learning (RL) data collection.

To address these challenges, we developed the **M.I.N.E.R.S.** digital twin and autonomy stack. Our primary contributions are:
1. **Decoupled GPU HIL Digital Twin:** A 200 Hz CUDA-accelerated Newton/MuJoCo-Warp simulation of a 15-body, 20-DOF 6WD/4WS Rocker-Bogie rover coupled via UDP (`9870`/`9871`) and a 350 ms safety watchdog to a production-ready `raspberry_pi/` autonomy stack using a unified Hardware Abstraction Layer (`BaseHardwareAdapter`).
2. **4WS Zero-Scrub Turning & Snake Stair-Climbing:** Kinematic corner-steering alignment reducing in-place body roll to $0.94^\circ$, paired with 4× $45^\circ$ downward ultrasonic ground sensors and a `STAIR_SNAKE_CLIMB` (`±30°` counter-steer) controller for $9.0\text{ cm}$ step negotiation.
3. **Slip-Hardened Perception & LiDAR-Safe Gas Stratification:** A zero-lux/dust stereo camera model (`IMX219-83`), a slip-triggered SLAM encoder freeze (`S_global > 0.70` for `> 0.35 s`), and a 3D-printable 3-stage telescopic sensor mast with automated SLAM grid pausing (`slam.mapping_paused`) to sample floor-to-roof gas gradients without corrupting 2D maps.
4. **Domain-Randomized Edge RL Traction Policy:** A multi-world GPU PPO controller trained across randomized chassis scales, wheel geometries, motor torques, and 5 subterranean substrates ($\mu \in [0.22, 2.20]$), exported as a `54.4 KB` ONNX model for 50 Hz Raspberry Pi 5 execution.

---

## II. System Architecture & HIL Digital Twin

The M.I.N.E.R.S. architecture cleanly separates physical simulation (`source/miners/`) from onboard autonomy (`raspberry_pi/`), ensuring **zero autonomy code changes** when transitioning from simulation to physical hardware.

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

### A. Mechanical & Actuator Specifications
Derived from the NASA JPL Open Source Rover (`source/miners/robot/rover_config.py`), the digital twin models:
- **Chassis & Mass:** $425\text{ mm} \times 285\text{ mm} \times 93\text{ mm}$ aluminum frame; total mass $27.0\text{ kg}$; ground clearance $105\text{ mm}$.
- **Wheelbase & Track:** $541.6\text{ mm}$ wheelbase ($691.6\text{ mm}$ overall length) and $545.8\text{ mm}$ mid-track ($645.8\text{ mm}$ overall width).
- **Drivetrain & Steering:** 6 cleated wheels ($150\text{ mm}$ diameter, $100\text{ mm}$ width, $\mu = 2.20$) driven by closed-loop PD velocity controllers ($24.0\text{ N}\cdot\text{m}$ stall torque), plus 4 corner steering servos ($15.0\text{ N}\cdot\text{m}$, software-bounded to $\pm 42^\circ$).
- **Passive Suspension:** Left and right rocker-bogie linkages coupled by a top transverse differential crossbeam ($\theta_{\text{left}} = -\theta_{\text{right}}$) with low-friction pivot damping ($c = 0.05\text{ N}\cdot\text{m}\cdot\text{s/rad}$).

---

## III. Methodology

### A. 4WS Zero-Scrub Point-Turn & Snake Stair-Climbing
In conventional 6WD skid-steering, turning in place drags corner tires laterally, inducing rocker-arm twist and chassis roll. During in-place rotation (`v = 0.0 m/s`), our controller (`skid_controller.py`) aligns the 4 corner steering servos tangentially to concentric turning circles (nominal $\pm 40.0^\circ$ bounded within $\pm 42^\circ$) while counter-rotating left and right wheels.

For vertical obstacles ($9.0\text{ cm}$ steps / $45\text{ cm}$ staircases), 4× $45^\circ$ downward ultrasonic sensors (`front_left_ground_45`, `front_right_ground_45`, `rear_left_ground_45`, `rear_right_ground_45` in `ultrasonic.py`) detect approaching risers and confirm rear-wheel clearance. When engaged, `STAIR_SNAKE_CLIMB` oscillates corner steering in a $\pm 30^\circ$ S-wave while driving all 6 wheels forward at $0.65\text{ m/s}$ ($8.67\text{ rad/s}$).

### B. Slip-Resistant 2D SLAM & Zero-Lux Perception
In muddy or flooded mine sumps, wheel spin causes encoder odometry to overestimate forward travel. In `slam_node.py`, a global slip observer fuses wheel velocities with IMU yaw and visual/RL slip probability (`rl_p_slip`). Whenever global slip exceeds $S_{\text{global}} > 0.70$ for $> 0.35\text{ s}$, encoder integration freezes (`encoder_frozen = True`), preventing map smearing. Visual perception (`stereo_camera.py`) models `0.0 Lux` ambient darkness and particulate dust attenuation for the `IMX219-83` stereo pair (`0.40–2.80 m` depth range).

### C. LiDAR-Safe Telescopic Gas Stratification Protocol
Mine gases stratify by density: light $CH_4$ pools near the roof, $CO$ diffuses at mid-drift height, and heavy $CO_2$ settles near the floor. Extending a vertical sensor mast directly through the horizontal 360° LiDAR scan plane ($z = 0.088\text{ m}$) would introduce phantom obstacle walls into the occupancy grid.

We resolve this via coupled mechanical and software design:
1. **Mechanical Stowage:** The 3-stage printable telescopic mast (`3d_print_models/telescopic_sensor_mast/`) retracts to $< 85\text{ mm}$ above the rear deck, remaining below the LiDAR beam plane during navigation.
2. **Active SLAM Pause (`telescopic_gas_profiler.py`):** During profiling waypoints, `TelescopicGasProfiler` halts the rover, sets `slam.mapping_paused = True`, extends $+260\text{ mm}$ to sample Floor, Mid, and Roof strata ($CH_4$, $CO$, $CO_2$, $O_2$), retracts below the LiDAR plane, and resumes 360° SLAM mapping.

### D. Domain-Randomized RL Traction Controller
To generalize across varied rover builds and mine terrains, `DomainRandomizedTractionEnv` (`source/miners/rl/traction_env.py`) vectorizes parallel worlds on CUDA using `SolverMuJoCo` and trains a PPO policy (`scripts/train_traction_rl.py`) with simultaneous slip prediction.

| Randomized Parameter | Range / Distribution | Purpose |
|---|---|---|
| **Chassis Body Scale** | $0.80\times\text{–}1.25\times$ | Generalize across payload & frame tolerances |
| **Wheel Radius / Width** | $52\text{–}92\text{ mm}$ / $55\text{–}115\text{ mm}$ | Adapt to tread wear and wheel variants |
| **Motor Speed / Torque** | $7.5\text{–}17.5\text{ rad/s}$ / $12\text{–}32\text{ N}\cdot\text{m}$ | Handle battery voltage sag & motor variance |
| **Terrain Substrates (5)** | Mud, Slurry, Gravel, Rock Steps, Ruts ($\mu = 0.22\text{–}2.20$) | Learn optimal torque modulation & slip estimation |

---

## IV. Experimental Setup & Simulation Framework

### A. Physics Engine Selection & Hardware Scalability
Rather than requiring full Omniverse Isaac Sim workstations, we decoupled the runtime onto standalone **NVIDIA Newton (`1.6.1`) + MuJoCo-Warp (`3.12.0`) + PyTorch (`2.11.0+cu130`)**. This enables execution across heterogeneous hardware by scaling `--num-envs`:
- **Development Laptop (RTX 5050, 8 GB VRAM):** `12` parallel envs (headless) or `6` envs (`NewtonGL` live viewer); single-body drop benchmark verified at `104.0 Hz`.
- **Lab Workstation 1 (RTX 3060, 12 GB VRAM):** `24` parallel envs with `last.pt` / `best.pt` checkpointing.
- **Lab Workstation 2 (RTX 3080):** `64` parallel envs for full `5,000,000`-step convergence.

### B. Benchmark Scenarios
1. **40m Authentic Subterranean Gallery (`real_mesh`):** Constructed from DARPA Subterranean Challenge `.obj` assets (`real_subterranean_mine_40m.obj`) with 4 slalom obstacles (`5.5 m`, `11.5 m`, `18.0 m`, `22.0 m`).
2. **Multi-Chamber 90° Blind Crosscut (`test_multi_chamber_junction.py`):** Branching junctions requiring autonomous pivot and survivor localization.
3. **45 cm Staircase Climb (`staircase`):** Five `9.0 cm` steps testing 4WS Snake Climb and ultrasonic clearance.
4. **HIL Fault & Watchdog Suite (`test_end_to_end_hil.py`):** 9 formal criteria (A–I) including UDP severance fail-safe testing.

---

## V. Experimental Results & Quantitative Evaluation

### A. HIL & Autonomous Navigation Performance

| Benchmark / Test | Key Measured Metrics | Outcome |
|---|---|---|
| **HIL Compliance Suite (Criteria A–I)** | 360-ray UDP @ 5.5 Hz; 100 Hz IMU; Hailo-8 survivor det. (`89.0%`); Watchdog stop `< 350 ms` | **9/9 PASS** |
| **4WS Zero-Scrub Maneuver (`test_dof_maneuver.py`)** | Max Roll: **`0.94°`** (limit `< 6.0°`); Max Pitch: **`1.41°`**; Bounded steer: `42.0°` | **PASS** |
| **40m Arched Mine Slalom (`simulate_hil_rover.py`)** | Avoided all 4 obstacles; reached survivor standoff `Pos=(25.70, 0.04, 0.22) m` at `T = 86.7 s` | **PASS** |
| **Multi-Chamber 90° Crosscut** | Chamber C straight traversal (`|Y| <= 0.45 m`, survivor `x = 21.01 m`); Chamber B `-90°` pivot (`y = -1.75 m`) | **PASS** |
| **Telescopic Mast & SLAM Pause (`test_telescopic_profiler.py`)** | Retracted H: `139.0 mm` → Extended H: `399.0 mm` (`260.0 mm` stroke); $CH_4$ floor `0.02%` → roof `1.85%`; $CO_2$ floor `1850 ppm` → roof `650 ppm` | **PASS** |

### B. RL Traction Policy Training Convergence (Lab RTX 3060, 500k Steps)
Training logs (`simulation_tasklog.docx`) from `24` parallel environments on the RTX 3060 up to ~500,000 steps confirm steady policy and auxiliary slip-estimator learning:
- **Mean Episode Reward:** Increased from **`+0.096`** to **`+0.366`** (peak **`+0.716`**).
- **Mean Wheel Slip Ratio:** Decreased from **`0.583`** to **`0.557`**.
- **Auxiliary Slip Prediction MSE:** Converged from **`0.1517`** down to **`0.0828`**.
- **Edge Deployment Footprint:** Exported `traction_policy.onnx` at **`54.4 KB`** (`< 100 KB` budget for 50 Hz Raspberry Pi 5 inference).

---

## VI. Discussion & Engineering Lessons Learned

A key contribution of simulation-driven robotics research is documenting where physics engines, sensors, and vectorization pipelines fail—and how those failures are resolved:

1. **Triangle-Mesh Contact Snagging & Ray Leakage (Simulation Fidelity):**
   - *Failure:* Driving directly on raw high-poly DARPA SubT `.obj` tunnel meshes caused wheel-polygon snagging, while tiny polygon seam gaps leaked 2D LiDAR rays.
   - *Resolution:* Decouple visual geometry (`shape_collision_group = 0`) from physics boundaries (`y = ±3.15 m` smooth walls), and slice 3D tunnels into 2D analytical wall segments (`real_mine_wall_segments.npy`) for leak-free raycasting.
2. **Vectorized Physics Homogeneity Constraints (`SolverMuJoCo`):**
   - *Failure:* Randomizing obstacle counts across parallel RL environments triggered `ValueError: SolverMuJoCo requires homogeneous worlds`, and short corner keys raised `KeyError: 'lf'`.
   - *Resolution:* Enforce fixed tensor/shape counts (`12` procedural terrain shapes per world) regardless of terrain type, and maintain explicit joint-name mappings (`wheel_lf`, `steer_lf`, etc.).
3. **Skid-Steer vs. 4WS Articulation Coupling:**
   - *Failure:* Early pure skid-steer turns twisted the passive Rocker-Bogie arms and lifted wheels; high initial pivot damping prevented natural rock conformity.
   - *Resolution:* Lower passive pivot damping (`0.05 N·m·s/rad`) and enforce 4WS tangential corner alignment with `v = 0` during point turns.
4. **Decoupling from Monolithic Simulators for Lab Portability:**
   - *Failure:* Lab GPUs (RTX 3060/3080) lacked full Omniverse Isaac Sim installations and hit `No module named pip` environment issues.
   - *Resolution:* Architecting on standalone **Newton + MuJoCo-Warp + PyTorch** eliminated multi-gigabyte Omniverse dependencies while preserving 100% CUDA acceleration and cross-GPU `last.pt` checkpoint portability.
5. **CAD Mesh Boolean Fragility:**
   - *Failure:* Generating hollow 3D-printable bushings and telescopic sleeves via `trimesh` boolean difference failed (`KeyError: Trimesh`) when external boolean backends were absent.
   - *Resolution:* Construct hollow profiles analytically (`trimesh.creation.annulus` and multi-slab wall concatenation) to guarantee watertight, slicer-ready STLs without external CAD kernels.

---

## VII. Conclusion & Future Work

**M.I.N.E.R.S.** demonstrates that a decoupled, CUDA-accelerated Newton/MuJoCo-Warp digital twin can rigorously validate mechanical suspension, 4WS/Snake locomotion, zero-lux perception, LiDAR-safe vertical gas profiling, and edge-ready RL traction policies prior to physical mine deployment. Future work will complete the full `5,000,000`-step RL training run on the RTX 3080 workstation, 3D-print and assemble the Rocker-Bogie and telescopic mast STLs, and conduct physical underground bring-up on the Raspberry Pi 5 + Hailo-8 AI HAT+ hardware platform.
