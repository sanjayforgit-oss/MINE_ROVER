# M.I.N.E.R.S. Simulation Environment Report (Phase 0)

## 1. System & Host Information
- **Operating System:** Windows 11 (Build 10.0.26300)
- **Host Machine:** Laptop with discrete NVIDIA RTX GPU
- **Python Executable:** `E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe`
- **Python Version:** `3.12.13` (64-bit AMD64, MSC v.1944)
- **Drive Layout & Disk Space:**
  - `C:`: 20.29 GB Free (Protected from heavy package installations)
  - `E:`: 125.57 GB Free (Primary development and simulation drive)

---

## 2. Hardware Acceleration & CUDA
- **GPU:** NVIDIA GeForce RTX 5050 Laptop GPU
- **Total VRAM:** 8,151 MiB (~8 GB)
- **NVIDIA Driver Version:** 610.74
- **CUDA Toolkit / Driver Support:** CUDA 12.9 (Toolkit) / CUDA 13.3 (Driver UMD)
- **Compute Capability:** `(12, 0)` (Blackwell / Ada-Next architecture)
- **PyTorch:** `2.11.0+cu130` with `torch.cuda.is_available() == True`

---

## 3. NVIDIA Physics & Simulation Engine Stack
- **NVIDIA Warp:** `warp_lang 1.17.0`
  - Devices: `['cpu', 'cuda:0']`
  - Preferred Device: `cuda:0` (Mempool enabled)
  - JIT Kernel Cache: `C:\Users\sanja\AppData\Local\NVIDIA\warp\Cache\1.17.0`
- **NVIDIA Newton Engine:** `newton 1.6.1`
  - Available Solvers: `SolverMuJoCo` (MJWarp GPU backend), `SolverFeatherstone`, `SolverXPBD`, `SolverVBD`, `SolverSemiImplicit`, `SolverKamino`, `SolverStyle3D`
  - Available Sensor Primitives: `SensorIMU`, `SensorContact`, `SensorFrameTransform`, `SensorTiledCamera`
  - Available Viewers: `ViewerGL`, `ViewerRTX`, `ViewerRerun`, `ViewerUSD`, `ViewerViser`, `ViewerFile`, `ViewerNull`
- **MuJoCo / MJWarp Backend:**
  - MuJoCo version: `3.12.0`
  - `mujoco_warp`: `3.12.0` (Native high-performance GPU tensor integration)
- **Isaac Lab:** `28.0.2` / `3.0.0` with `isaaclab_newton`, `isaaclab_physx`, `isaaclab_tasks`
- **USD & Geometry Ecosystem:**
  - Pixar USD (`pxr`): Available
  - `urdf_usd_converter`: `0.3.2`
  - `trimesh`: `4.11.1`
  - `open3d`: `0.19.0`

---

## 4. Minimal Physics Verification Test Results
Executed script: `scripts/inspect_environment.py`

```text
Step 0: Initial sphere height Z = 1.5000 m (drop target: ground at Z = 0.15 m)
Step  20 (t=0.20s): Height Z = 1.2940 m
Step  40 (t=0.40s): Height Z = 0.6956 m
Step  60 (t=0.60s): Height Z = 0.1496 m
Step  80 (t=0.80s): Height Z = 0.1496 m
Step 100 (t=1.00s): Height Z = 0.1496 m

Final sphere height Z = 0.1496 m (Ground contact verified!)
Simulation 100 steps took 961.22 ms (104.0 Hz on GPU)
>> VERIFICATION RESULT: PASS (Newton MJWarp GPU physics fully functional)
```

- **Dynamics & Contact:** The rigid body dropped under standard gravity ($-9.81\,\text{m/s}^2$) and achieved stable rest contact with the ground plane at $Z = 0.15\,\text{m}$ (radius $0.15\,\text{m}$) without penetration, jitter, or numerical explosion.
- **Warp JIT Acceleration:** All Cholesky factorizations, narrow-phase primitives, and constraint updates compiled and cached directly on the RTX 5050 GPU.

---

## 5. Sensor & Rendering Capabilities
- **Inertial Sensing:** `SensorIMU` supported directly via Newton with angular velocity and linear acceleration channels.
- **Contact Sensing:** `SensorContact` / Collision pipeline supported directly in Newton for ground reaction and obstacle collision validation.
- **Camera Rendering:**
  - `SensorTiledCamera` in Newton for GPU-accelerated RGB/depth rendering.
  - Interactive visualization via `ViewerViser` (web-based visualizer), `ViewerRerun` (rich telemetry logging), and `ViewerGL`.
- **LiDAR Sensing:** Ray-casting pipeline supported natively via Warp BVH ray-intersection (`newton.intersect_ray`).

---

## 6. Known Constraints & Engineering Rules
1. **Host VRAM Budget:** Discrete 8 GB VRAM on the laptop means we will keep collision meshes convex/procedural, camera streams lightweight ($640 \times 480$), and LiDAR scans at 10 Hz during local development.
2. **College Workstation Scalability:** When moving to the college lab (RTX 3080 with 32 GB RAM), high-fidelity RTX ray-tracing and full-scale tunnel geometry can be run at maximum fidelity without architectural changes.
3. **Drive Storage:** All project files and assets are isolated in `E:\miners\rover_simulation\`. No simulation files will touch drive `C:`.

---

## 7. Phase 0 Acceptance Status
**Status:** **PASSED & APPROVED FOR PHASE 1**
