# M.I.N.E.R.S. Rover — Complete Terminal Commands Reference

All PowerShell commands below assume your working directory is `e:\miners\rover_simulation`:
```powershell
cd e:\miners\rover_simulation
```

> **Python Environment:** All Isaac/Newton/Open3D commands use:
> `E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe`

---

## 1. Rover Physics & Navigation Simulations (`NewtonGL`)

### A. Steel-Rod Rocker-Bogie Physics & Motor Feasibility Simulation
Tests the `20×20 mm` steel-rod rocker-bogie (`425 g/m`), `608ZZ` pivot bearings, `REES52 12V 150RPM` motor torque/mass, `MG996R` steering servos, battery (`1.5 kg`), and step climbing:
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_steel_rod_rover.py --duration 20
```
- **Headless (no window):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_steel_rod_rover.py --headless --duration 16
  ```
- **Joint-Lock Verification (verify a bearing/joint actually moves by locking it):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_steel_rod_rover.py --lock-joint rocker_L --duration 12
  ```

### B. Staircase Climbing Simulation
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env staircase --auto-branch chamber_c --duration 60 --no-dashboard
```

### C. Normal Obstacle Avoidance & Mine Tunnel Navigation
- **Real Mine Mesh (`real_mesh`) with 2D LiDAR Dashboard:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env real_mesh --auto-branch chamber_c --duration 120 --dashboard
  ```
- **Singareni Gallery Walkthrough (`singareni`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env singareni --auto-branch chamber_c --duration 120 --dashboard
  ```
- **Synthetic Obstacle Course (`synthetic`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env synthetic --auto-branch chamber_c --duration 120 --dashboard
  ```
- **Clear-Path Test (no box obstacles):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env synthetic --clear-path --duration 60
  ```
- **5-Step Forward / Point-Turn Maneuver Test:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --maneuver-test --duration 45
  ```
- **Manual Interactive Game Mode (`WSAD` = Front, `Arrows` = Back, `F/B` = Middle):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env real_mesh --manual --6ws --duration 120
  ```

### D. RL Traction Policy + LiDAR SLAM Comparison Demo
Runs the rover over mud/slip zones, steps, and potholes while comparing RL-rectified SLAM vs. raw encoder drift:
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_rl_map_demo.py --duration 90 --sim-speed 2.5
```
- **Headless:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_rl_map_demo.py --headless --duration 90
  ```

### E. Basic Rover, Rock Climb & Sensor Verification Tests
- **Basic Rover Drive (`forward` / `turn` / `idle`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_rover.py --visualizer newton_gl --drive forward --duration 60
  ```
- **Rock Climb Test:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/test_rock_climb.py
  ```
- **General Rover Physics Test:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/test_rover.py
  ```
- **Verify Sensor Payload (LiDAR + Ultrasonic + Camera):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/verify_sensor_payload.py
  ```

---

## 2. RL Traction Model Training (`PPO` -> `traction_policy.onnx`)

- **Laptop (RTX 5050 8 GB) — Live `NewtonGL` (6 envs):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --visualizer newton_gl --total-steps 500000 --save-interval 2
  ```
- **Laptop — Fast Headless (12 envs):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --num-envs 12 --total-steps 1000000 --save-interval 5
  ```
- **Lab PC (RTX 3060 12 GB — 24 envs):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --num-envs 24 --total-steps 5000000 --save-interval 10
  ```
- **Lab PC (RTX 3080 — 48 envs):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --num-envs 48 --total-steps 5000000 --save-interval 10
  ```
- **Resume Training from `last.pt`:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --num-envs 24 --total-steps 5000000 --save-interval 10 --resume checkpoints/rl_traction/last.pt
  ```

---

## 3. Interactive Browser 3D Viewers & Exploded Views

### A. Entire Rocker-Bogie System Exploded View (Offline 3D Dashboard)
Shows the complete bilateral suspension (steel body frame, top differential crossbar, turnbuckles, L/R rockers & bogies, `608ZZ` pivot bearings, 4× `MG996R` servos, L-knuckles, 6× bulkhead-nut plates, 6× `12V 150RPM` motors, hex nuts, and 6× `150 mm` wheels) with a `0%–100%` Assemble/Explode slider:
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\steel_frame_body\view_full_rocker_bogie_exploded.html"
```

### B. Single Corner Assembly Exploded View (Servo + Knuckle + Bulkhead-Nut Plate + Motor + Wheel)
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\steel_frame_body\view_exploded_assembly.html"
```

### C. Zero-Weld Bolted Bearing & Steel-Rod Joint Exploded View
Shows how to mount a `608ZZ` / `KFL08` bearing without welding and how to bolt angled `20×20 mm` hollow steel rods together using boomerang gusset plates + `M5` nuts & bolts:
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\steel_frame_body\view_bolted_joint_exploded.html"
```

### D. Front & Back 4WS Servo-to-Rod Attachment (Exploded + Full Rover)
Shows how the Bolt-On Saddle Bracket clamps onto the sloped `20×20 mm` rocker/bogie rod (`2× M5` bolts + anti-crush sleeves), carries vertical loads on a bottom `KFL08` bearing, and mounts the `MG996R` servo on top:
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\steel_frame_body\view_servo_rod_attachment.html"
```

### C. Telescopic Gas Sensor Mast Interactive Viewer
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\telescopic_sensor_mast\view_telescopic_mast_3d.html"
```
Or via Python launcher:
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_telescopic_mast_3d.py --browser
```

### D. Original Rocker-Bogie & Steel Body HTML Viewers
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\rocker_bogie_and_wheels\view_rocker_bogie_3d.html"
```
```powershell
Start-Process "e:\miners\rover_simulation\3d_print_models\steel_frame_body\view_steel_body_3d.html"
```

---

## 4. 3D CAD Model Viewers (`Open3D` / `Isaac` / `Forma`)

### A. Entire Rover Models
- **Original Rover in Isaac / Open3D Script:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rover.py
  ```
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rover_3d.py
  ```
- **Complete Assembled Rover STL (`miners_rover_complete_assembly.stl`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" -c "import open3d as o3d; m = o3d.io.read_triangle_mesh(r'e:\miners\rover_simulation\3d_print_models\complete_rover\miners_rover_complete_assembly.stl'); m.compute_vertex_normals(); o3d.visualization.draw_geometries([m], window_name='M.I.N.E.R.S. Complete Rover', width=1280, height=800)"
  ```
- **Full Rover with Telescopic Mast (`full_miners_rover_with_telescopic_mast.glb`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_telescopic_mast_3d.py --rover
  ```

### B. Steel-Rod Frame & Redesigned Rocker-Bogie Models (`Open3D`)
- **Steel-Rod Frame Only (Weld Guide):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" -c "import open3d as o3d; m = o3d.io.read_triangle_mesh(r'e:\miners\rover_simulation\3d_print_models\steel_frame_body\rover_steel_frame_only.glb', enable_post_processing=True); m.compute_vertex_normals(); o3d.visualization.draw_geometries([m], window_name='Steel Rod Frame Only', width=1280, height=800)"
  ```
- **Complete Steel Body + Sheet Panels:**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" -c "import open3d as o3d; m = o3d.io.read_triangle_mesh(r'e:\miners\rover_simulation\3d_print_models\steel_frame_body\rover_steel_body_complete.glb', enable_post_processing=True); m.compute_vertex_normals(); o3d.visualization.draw_geometries([m], window_name='Steel Body Complete', width=1280, height=800)"
  ```
- **Steel-Rod Rocker-Bogie Full Assembly (`rover_steel_rocker_bogie.glb`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" -c "import open3d as o3d; m = o3d.io.read_triangle_mesh(r'e:\miners\rover_simulation\3d_print_models\steel_frame_body\rover_steel_rocker_bogie.glb', enable_post_processing=True); m.compute_vertex_normals(); o3d.visualization.draw_geometries([m], window_name='M.I.N.E.R.S. Steel-Rod Rocker-Bogie', width=1280, height=800)"
  ```
- **Flat Bulkhead-Nut Motor Mount Plate (`motor_nut_mount_plate.glb`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" -c "import open3d as o3d; m = o3d.io.read_triangle_mesh(r'e:\miners\rover_simulation\3d_print_models\steel_frame_body\motor_nut_mount_plate.glb', enable_post_processing=True); m.compute_vertex_normals(); o3d.visualization.draw_geometries([m], window_name='Bulkhead-Nut Motor Mount Plate', width=1280, height=800)"
  ```
- **Original 3D-Printable Rocker-Bogie Suspension (`rocker_bogie_suspension_assembly.glb`):**
  ```powershell
  & "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/view_rocker_bogie_3d.py
  ```

### C. Forma CAD Evaluation & Quad Previews
Re-evaluate and render any `.forma` model (strict watertight check + `.glb` / `.stl` / `_quad.png`):
```powershell
forma eval e:\miners\rover_simulation\3d_print_models\steel_frame_body\motor_nut_mount_plate.forma --strict --scene
```
```powershell
forma eval e:\miners\rover_simulation\3d_print_models\steel_frame_body\rover_steel_rocker_bogie.forma --strict --scene
```
