# M.I.N.E.R.S. Rover (~10.7 kg) — PrePoMax FEA Setup & Rock/Step Impact Guide

> **Note:** PrePoMax (`prepomax.fs.um.si`) is a free, open-source Windows GUI built on **CalculiX (`ccx`)**. Because it is a desktop GUI application and is not installed on this PC yet, download the PrePoMax `.zip`, extract it, and load the `.step` files below.

---

## 1. Ready-to-Import `.step` Files (Units: `mm`)
1. **Reinforced C-Steering Knuckle (4WS):** `e:\miners\rover_simulation\3d_print_models\steel_frame_body\c_steering_knuckle_reinforced.step`
2. **Front Servo Saddle (`7.5° UP`):** `e:\miners\rover_simulation\3d_print_models\steel_frame_body\servo_saddle_front_7p5deg.step`
3. **Rear Servo Saddle (`12.8° DOWN`):** `e:\miners\rover_simulation\3d_print_models\steel_frame_body\servo_saddle_rear_12p8deg.step`
4. **Mid-Bogie Fixed Motor Plate:** `e:\miners\rover_simulation\3d_print_models\steel_frame_body\motor_nut_mount_plate.step`

---

## 2. Material Definitions & Wall Thicknesses

| Component | Material | Young's Modulus `E` | Poisson `ν` | Yield Limit `σ_y` (Safe Target) | Thickness / Geometry |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **3D-Printed Brackets (`PETG`, `5–6` walls, `60%` infill)** | Plain `PETG` | `2,100 MPa` | `0.38` | `45 MPa` XY / **`24 MPa` Z-layer** *(keep `< 16 MPa`)* | Saddle walls `4 mm`, C-Knuckle spine `12 mm` + ribs, Motor flange `8 mm` |
| **Alternative (`PLA+`, `5–6` walls, `60%` infill)** | `PLA+` | `3,500 MPa` | `0.36` | `60 MPa` XY / **`28 MPa` Z-layer** *(softens >55°C)* | Same |
| **Rocker/Bogie & Frame Rods** | Mild Steel (`13×13 mm`) | `200,000 MPa` | `0.30` | `250 MPa` | `13×13 mm` hollow square tube (`1.2 mm` wall) |
| **Gusset Plates (`DXF`)** | Mild Steel | `200,000 MPa` | `0.30` | `250 MPa` | `3.0 mm` flat boomerang plates |
| **Kingpin & Pivot Bolts** | Steel (`M8`, `M5`, `M4`) | `200,000 MPa` | `0.30` | `400–640 MPa` | `M8` kingpin/pivots, `M5` gussets, `M4` rod clamps |

---

## 3. Joint & Contact Definitions (In PrePoMax)

- **13×13 mm Steel Rod ↔ Servo Saddle Socket:** `Bonded` (or `Tie` contact at the `2× M4` clamp bolt faces + anti-crush sleeve).
- **Boomerang Gusset Plates ↔ Rocker/Bogie Rods:** `Bonded` (`Tie`) at the `4×–5× M5` bolt locations.
- **KFL08 / 608ZZ Bearing ↔ Pivot Shaft (`M8`):** `Rigid Body / Coupling` with **1 rotational DOF (Revolute)** around the pivot axis.
- **25T Horn (`Top Arm`) & `608ZZ` (`Bottom Arm`) on C-Knuckle:** Fixed (`U1=U2=U3=0`) for static/impact corner sub-assembly test, or `Revolute` around vertical Z kingpin for full-rover test.

---

## 4. Measured Peak Rock/Step-Climbing Loads (from `simulate_steel_rod_rover.py`, `10.70 kg` Rover)

From our `NewtonGL` physics run (`scripts/simulate_steel_rod_rover.py --headless --duration 12`):
- **Rover Mass:** `10.70 kg` (`105 N` total weight)
- **Avg Speed:** `0.69 m/s` (`0.84 m/s` peak)
- **Peak Drive Torque (`REES52`):** `2.75 N·m` → `2.75 / 0.075 m = 36.7 N` horizontal wheel push
- **Peak Steering Torque (`MG996R`):** `1.08 N·m`

**Apply these worst-case forces to the `Ø12.5 mm` motor collar bore on `c_steering_knuckle_reinforced.step`:**
1. **Load Case A — Normal Step Climb:** `Fz = +35 N` (upward), `Fx = -37 N` (head-on step push), `Fy = +10 N` (lateral).
2. **Load Case B — Hard Rock Drop (3× Impact):** `Fz = +65 N` (upward), `Fx = -55 N` (rock impact), `Fy = +20 N` (side hit), plus **`1.08 N·m`** steering torque on the top `25T` horn.
3. **Pass Criterion:** Keep 99th-percentile Von Mises stress **below `16 MPa`** (`SF ≥ 1.5×` against `24 MPa` PETG Z-layer adhesion).
