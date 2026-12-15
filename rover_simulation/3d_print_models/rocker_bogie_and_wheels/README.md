# M.I.N.E.R.S. 3D Printable Rocker-Bogie & Wheels Kit

This directory contains the authentic, 3D-printable millimeter-scaled STL models for the **6WD / 4WS Rocker-Bogie Suspension System**, all body and axle attachments, and high-traction wheels for the M.I.N.E.R.S. subterranean rescue rover.

All `.stl` files in this folder are pre-scaled in **millimeters (mm)** (1:1 physical scale) so they can be dropped directly into 3D printing slicers (**Bambu Studio, PrusaSlicer, Cura, OrcaSlicer, Creality Print**).

---

## 1. Parts Catalog & Print Quantities

| File Name | Description | Qty | Size (X × Y × Z mm) | Recommended Material |
| :--- | :--- | :---: | :--- | :--- |
| `01_rocker_arm_left.stl` | Left Main Rocker Arm | 1 | `430.4 × 96.0 × 137.4` | PETG / ABS / ASA (4+ walls, 35% infill) |
| `02_rocker_arm_right.stl` | Right Main Rocker Arm | 1 | `430.4 × 96.0 × 137.4` | PETG / ABS / ASA (4+ walls, 35% infill) |
| `03_bogie_arm_left.stl` | Left Bogie Arm | 1 | `295.4 × 107.4 × 183.3` | PETG / ABS / ASA (4+ walls, 35% infill) |
| `04_bogie_arm_right.stl` | Right Bogie Arm | 1 | `295.4 × 107.4 × 183.3` | PETG / ABS / ASA (4+ walls, 35% infill) |
| `05_front_left_steering_knuckle.stl` | Front-Left Corner Steering Servo Knuckle | 1 | `41.2 × 97.2 × 158.1` | PETG / Nylon / Tough PLA (40% infill) |
| `06_front_right_steering_knuckle.stl`| Front-Right Corner Steering Servo Knuckle | 1 | `41.2 × 97.2 × 158.1` | PETG / Nylon / Tough PLA (40% infill) |
| `07_back_left_steering_knuckle.stl` | Rear-Left Corner Steering Servo Knuckle | 1 | `41.2 × 97.2 × 158.1` | PETG / Nylon / Tough PLA (40% infill) |
| `08_back_right_steering_knuckle.stl`| Rear-Right Corner Steering Servo Knuckle | 1 | `41.2 × 97.2 × 158.1` | PETG / Nylon / Tough PLA (40% infill) |
| `09_differential_crossbeam.stl` | Top Differential Crossbeam | 1 | `90.0 × 332.0 × 30.0` | PETG / ABS / Aluminum (50% infill) |
| `10_turnbuckle_linkage.stl` | Differential Pushrod Turnbuckle | 2 | `80.0 × 13.6 × 10.5` | PETG / Nylon / M4-M5 Steel tie-rod |
| `11_high_traction_wheel_treaded.stl` | NASA High-Traction Cleated Tire | 6 | `124.0 × 124.0 × 101.4` | TPU 95A (Flexible) or Tough PLA |
| `12_wheel_rim_core.stl` | Wheel Hub / Gearmotor Drive Core | 6 | `124.0 × 124.0 × 100.0` | PETG / PLA+ (25% gyroid infill) |
| `13_rocker_bogie_pivot_bearing_bushing.stl` | Pivot Flange Bushing / Collar (M12) | 4 | `32.0 × 32.0 × 15.0` | PETG / Delrin / Nylon |

---

## 2. Assembly & Attachment Architecture

### A. Rocker-to-Body Attachment
1. **Chassis Pivot:** Left and right rockers mount to the central chassis at `x = +71.0 mm`, `y = ±155.0 mm`, `z = +11.8 mm` via an M12 shoulder bolt through two `13_rocker_bogie_pivot_bearing_bushing.stl` collars with standard 608 or 6901 ball bearings.
2. **Top Differential Linkage:** The top differential beam (`09_differential_crossbeam.stl`) pivots centrally on top of the chassis. Two turnbuckles (`10_turnbuckle_linkage.stl`) link each side rocker to opposite ends of the differential crossbeam. When one rocker pivots UP over an obstacle, the differential beam forces the opposite rocker DOWN to maintain all 6 wheels in ground contact.

### B. Rocker-to-Bogie Attachment
- The bogie arm (`03_bogie_arm_left.stl` / `04_bogie_arm_right.stl`) connects to the rear fork of the rocker arm at `Δx = -181.0 mm`, `Δy = ±25.0 mm`, `Δz = -62.0 mm`.
- Articulation uses an M10 or M12 bearing pin, allowing `±45°` free passive pitch rotation over rocks, ruts, and steps.

### C. Wheels & Steering Knuckles Attachment
- **4 Corner Wheels (FL, FR, RL, RR):** Mount to the active steering knuckles (`05`–`08`). High-torque digital servos attach vertically to the knuckle top to steer `±40°`, while 12V planetary gearmotors mount horizontally through the knuckle hub into the wheel drive core (`12_wheel_rim_core.stl`).
- **2 Middle Wheels (ML, MR):** Mount directly to the bogie arm center axle with a planetary gearmotor.
- **Treaded Tire:** `11_high_traction_wheel_treaded.stl` slides onto `12_wheel_rim_core.stl` (or print combined).

---

## 3. How to View the 3D Models

### Option 1: Desktop 3D Window (Open3D)
Run this command in your PowerShell terminal to view the full assembled Rocker-Bogie suspension and wheels:
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py
```
*(Controls: Left Drag to Orbit, Right Drag to Pan, Scroll to Zoom, Press 'W' for Wireframe, 'Q' to Exit)*

### Option 2: View in Web Browser (Zero installation)
Open the Three.js interactive 3D viewer directly:
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py --browser
```
Or double-click `view_rocker_bogie_3d.html` inside this directory to view it in Chrome / Edge.

### Option 3: Inspect an Individual Printable Part
```powershell
# View wheel
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py --part wheel

# View main rocker arm
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py --part rocker_left

# View bogie arm
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py --part bogie_left

# View steering knuckle
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py --part knuckle_fl
```
