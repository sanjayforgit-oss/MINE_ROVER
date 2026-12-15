"""
M.I.N.E.R.S. Model 1 Training Script (Hailo-8 26 TOPS Compatible YOLOv8s)
========================================================================
Trains a unified 4-class YOLOv8s model (miner_person, safety_helmet,
safety_vest, safety_boots) on CUDA GPU with:
  - Automatic checkpoint saving every epoch
  - Automatic resume from last.pt if training was stopped/interrupted
  - Detailed terminal time logging (wall-clock, epoch duration, ETA) & metrics
  - Automatic ONNX (opset=11) export ready for Hailo Dataflow Compiler (.hef)

Usage on Lab System (C:/Users/admin/Documents/miners):
    python train_model1_yolo.py --base-dir "C:/Users/admin/Documents/miners"
"""

import argparse
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path

import torch
from ultralytics import YOLO


def format_duration(seconds: float) -> str:
    seconds = max(0, int(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return f"{h:02d}:{m:02d}:{s:02d}"


def main():
    parser = argparse.ArgumentParser(description="Train M.I.N.E.R.S. Model 1 YOLOv8s with auto-resume and time/metric logs")
    parser.add_argument("--base-dir", type=str, default=r"C:\Users\SUPER USER\Documents\miners", help="Root miners folder")
    parser.add_argument("--data", type=str, default="", help="Path to miners_model1.yaml")
    parser.add_argument("--epochs", type=int, default=80, help="Total training epochs")
    parser.add_argument("--batch", type=int, default=16, help="Batch size (16 or 32 for 8GB+ VRAM)")
    parser.add_argument("--imgsz", type=int, default=640, help="Input resolution (640x640 recommended for Hailo-8)")
    parser.add_argument("--workers", type=int, default=4, help="DataLoader worker threads")
    parser.add_argument("--weights", type=str, default="yolov8s.pt", help="Initial weights (.pt) to train or fine-tune from")
    parser.add_argument("--lr0", type=float, default=0.01, help="Initial learning rate (0.01 for fresh, 0.002 for fine-tuning)")
    parser.add_argument("--run-name", type=str, default="miners_model1_yolov8s", help="Experiment run name")
    parser.add_argument("--allow-cpu", action="store_true", help="Allow CPU fallback if CUDA is unavailable")
    args = parser.parse_args()

    base_dir = Path(args.base_dir)
    data_yaml = Path(args.data) if args.data else (base_dir / "datasets" / "miners_model1_unified" / "miners_model1.yaml")
    project_dir = base_dir / "runs" / "detect"

    if not data_yaml.exists():
        print(f"[ERROR] Dataset YAML not found: {data_yaml}")
        print("        Run prepare_model1_dataset.py first!")
        sys.exit(1)

    # 1. Verify CUDA GPU Availability
    cuda_ok = torch.cuda.is_available()
    print("=" * 72)
    print(f" M.I.N.E.R.S. MODEL 1 TRAINING (YOLOv8s -> Hailo-8 26 TOPS Ready)")
    print("=" * 72)
    print(f" Start Time  : {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    print(f" PyTorch     : {torch.__version__}")
    if cuda_ok:
        gpu_name = torch.cuda.get_device_name(0)
        vram_gb = torch.cuda.get_device_properties(0).total_memory / (1024 ** 3)
        print(f" GPU Device  : {gpu_name} ({vram_gb:.1f} GB VRAM) [CUDA ENABLED]")
        device = 0
    else:
        print(" GPU Device  : NONE (CPU-only PyTorch detected!)")
        if not args.allow_cpu:
            print("\n[ERROR] CUDA is not available. Install CUDA PyTorch first:")
            print("        pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124")
            print("        Or pass --allow-cpu to force CPU training (very slow).")
            sys.exit(1)
        device = "cpu"

    # 2. Check for Existing Checkpoint (Auto-Resume)
    last_ckpt = project_dir / args.run_name / "weights" / "last.pt"
    resuming = False
    if last_ckpt.exists():
        print(f" Checkpoint  : FOUND {last_ckpt}")
        print(" Action      : RESUMING training from last saved epoch!")
        model = YOLO(str(last_ckpt))
        resuming = True
    else:
        print(f" Checkpoint  : None found. Starting training from {args.weights} (lr0={args.lr0})")
        model = YOLO(args.weights)
    print("=" * 72 + "\n")

    # 3. Register Custom Time & Metrics Terminal Callbacks
    train_start_wall = time.time()
    epoch_start_wall = [time.time()]

    def on_train_epoch_start(trainer):
        epoch_start_wall[0] = time.time()
        now_str = datetime.now().strftime("%H:%M:%S")
        print(f"\n[{now_str}] >>> Starting Epoch {trainer.epoch + 1}/{trainer.epochs} ...")

    def on_fit_epoch_end(trainer):
        now = time.time()
        epoch_dur = now - epoch_start_wall[0]
        total_elapsed = now - train_start_wall
        epochs_done = trainer.epoch + 1
        epochs_left = max(0, trainer.epochs - epochs_done)

        # Estimate remaining time based on current session speed
        avg_epoch_sec = total_elapsed / max(1, epochs_done - getattr(trainer, "start_epoch", 0))
        eta_sec = avg_epoch_sec * epochs_left
        eta_clock = (datetime.now() + timedelta(seconds=eta_sec)).strftime("%H:%M:%S")

        # Extract losses & validation metrics
        loss_items = trainer.label_loss_items(trainer.tloss, prefix="train") if trainer.tloss is not None else {}
        metrics = trainer.metrics or {}

        box_l = loss_items.get("train/box_loss", 0.0)
        cls_l = loss_items.get("train/cls_loss", 0.0)
        dfl_l = loss_items.get("train/dfl_loss", 0.0)

        prec = metrics.get("metrics/precision(B)", 0.0)
        rec = metrics.get("metrics/recall(B)", 0.0)
        map50 = metrics.get("metrics/mAP50(B)", 0.0)
        map5095 = metrics.get("metrics/mAP50-95(B)", 0.0)

        now_str = datetime.now().strftime("%H:%M:%S")
        print(
            f"[{now_str}] EPOCH {epochs_done}/{trainer.epochs} DONE | "
            f"EpochTime: {format_duration(epoch_dur)} | Elapsed: {format_duration(total_elapsed)} | "
            f"ETA: {format_duration(eta_sec)} (Finish ~{eta_clock})"
        )
        print(
            f"           Losses  -> box: {box_l:.4f} | cls: {cls_l:.4f} | dfl: {dfl_l:.4f}\n"
            f"           Metrics -> Precision: {prec:.4f} | Recall: {rec:.4f} | "
            f"mAP50: {map50:.4f} | mAP50-95: {map5095:.4f} | Saved: last.pt"
        )

    model.add_callback("on_train_epoch_start", on_train_epoch_start)
    model.add_callback("on_fit_epoch_end", on_fit_epoch_end)

    # 4. Run Training (with save_period=1 and low-light/mine augmentations)
    if resuming:
        model.train(resume=True)
    else:
        model.train(
            data=str(data_yaml),
            epochs=args.epochs,
            imgsz=args.imgsz,
            batch=args.batch,
            device=device,
            workers=args.workers,
            project=str(project_dir),
            name=args.run_name,
            exist_ok=True,
            save=True,
            save_period=1,      # Save checkpoint every epoch for safe resume
            amp=True,           # Mixed precision for fast RTX training
            patience=20,        # Early stopping if no improvement for 20 epochs
            lr0=args.lr0,
            # Low-light / underground mine camera augmentations:
            hsv_h=0.015,
            hsv_s=0.5,
            hsv_v=0.5,          # Brightness variation for dark tunnels & LED glare
            degrees=10.0,
            scale=0.5,
            fliplr=0.5,
            mosaic=1.0,
        )

    # 5. Evaluate on Held-Out Test Split & Export for Hailo-8 (26 TOPS)
    best_pt = project_dir / args.run_name / "weights" / "best.pt"
    if best_pt.exists():
        print("\n" + "=" * 72)
        print(f" TRAINING COMPLETE! Loading Best Weights: {best_pt}")
        print("=" * 72)
        best_model = YOLO(str(best_pt))

        print("\n[EVAL] Running validation on held-out TEST split...")
        best_model.val(data=str(data_yaml), split="test", imgsz=args.imgsz, device=device)

        print("\n[EXPORT] Exporting ONNX (opset=11, 640x640) for Hailo-8 AI HAT+ (26 TOPS)...")
        onnx_path = best_model.export(format="onnx", imgsz=args.imgsz, opset=11, simplify=True)
        print(f"[DONE] PyTorch Model (for RTX/PC) : {best_pt}")
        print(f"[DONE] ONNX Model (for Hailo DFC) : {onnx_path}")
    else:
        print(f"[WARN] Could not find best.pt at {best_pt}")


if __name__ == "__main__":
    main()
