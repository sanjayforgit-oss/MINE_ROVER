# M.I.N.E.R.S. RL Training & Simulation Commands

Quick-reference terminal commands for **Laptop (RTX 5050 8 GB)**, **Lab PC 1 (RTX 3060 12 GB)**, and **Lab PC 2 (RTX 3080)**.

---

## 1. Laptop (RTX 5050 — 8 GB VRAM)

**Watch RL Training Live in `NewtonGL` (6 parallel rovers):**
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --visualizer newton_gl --total-steps 500000 --save-interval 2
```

**Fast Headless Training on Laptop (12 parallel rovers):**
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --num-envs 12 --total-steps 1000000 --save-interval 5
```

**Resume on Laptop from `last.pt`:**
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/train_traction_rl.py --num-envs 12 --total-steps 1000000 --save-interval 5 --resume checkpoints/rl_traction/last.pt
```

**Run Staircase Rover Simulation in `NewtonGL`:**
```powershell
& "E:\orzo\zuko-isaac-lab\IsaacLab\.venv\Scripts\python.exe" scripts/simulate_hil_rover.py --visualizer newton_gl --env staircase --auto chamber_c --duration 60.0 --no-dashboard
```

---

## 2. Lab PC 1 (RTX 3060 — 12 GB VRAM)

*(Replace `python` with your `.venv\Scripts\python.exe` path if needed. Press `Ctrl+C` anytime to pause & save `last.pt`.)*

**Start Fresh Training (24 parallel rovers):**
```powershell
python scripts/train_traction_rl.py --num-envs 24 --total-steps 5000000 --save-interval 10
```

**Resume Training on RTX 3060:**
```powershell
python scripts/train_traction_rl.py --num-envs 24 --total-steps 5000000 --save-interval 10 --resume checkpoints/rl_traction/last.pt
```

---

## 3. Lab PC 2 (RTX 3080)

**Start Fresh Training (64 parallel rovers):**
```powershell
python scripts/train_traction_rl.py --num-envs 64 --total-steps 5000000 --save-interval 10
```

**Continue Training from RTX 3060's `last.pt`:**
*(Copy `checkpoints/rl_traction/last.pt` and `training_metrics.csv` from the 3060 PC, then run:)*
```powershell
python scripts/train_traction_rl.py --num-envs 64 --total-steps 5000000 --save-interval 10 --resume checkpoints/rl_traction/last.pt
```

---

## 4. Post-Training Validation & Files to Copy Back

**Verify Trained Policy on Staircase:**
```powershell
python scripts/simulate_hil_rover.py --env staircase --auto chamber_c --duration 60.0 --fast --no-dashboard
```

**Files to copy back to Laptop / Raspberry Pi 5 when done:**
- `raspberry_pi/miners_ai/models/traction_policy.onnx`
- `raspberry_pi/miners_ai/models/traction_policy.npz`
- `checkpoints/rl_traction/best.pt`
- `checkpoints/rl_traction/training_metrics.csv`
