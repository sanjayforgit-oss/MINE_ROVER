"""
M.I.N.E.R.S. Model 1 Evaluation & 10-Image Side-by-Side Visual Report
=====================================================================
1. Evaluates best.pt on the held-out TEST split (Precision, Recall, mAP50, mAP50-95).
2. Picks 10 test images, runs inference, and builds side-by-side Input vs. Prediction
   comparison images + an interactive HTML report.
3. Opens the HTML report in the default browser on the local screen.
"""

import argparse
import os
import random
import webbrowser
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO


def make_side_by_side(orig_bgr: np.ndarray, pred_bgr: np.ndarray, title: str) -> np.ndarray:
    h, w = 480, 640
    left = cv2.resize(orig_bgr, (w, h))
    right = cv2.resize(pred_bgr, (w, h))

    # Add header bars
    bar_h = 36
    bar_left = np.zeros((bar_h, w, 3), dtype=np.uint8)
    bar_right = np.zeros((bar_h, w, 3), dtype=np.uint8)
    bar_left[:] = (30, 41, 59)
    bar_right[:] = (15, 60, 45)

    cv2.putText(bar_left, f"INPUT: {title[:42]}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (226, 232, 240), 1, cv2.LINE_AA)
    cv2.putText(bar_right, "MODEL 1 PREDICTION (YOLOv8s)", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (110, 231, 183), 1, cv2.LINE_AA)

    left_full = np.vstack([bar_left, left])
    right_full = np.vstack([bar_right, right])
    divider = np.full((h + bar_h, 6, 3), (56, 189, 248), dtype=np.uint8)
    return np.hstack([left_full, divider, right_full])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-dir", type=str, default=r"C:\Users\SUPER USER\Documents\miners")
    parser.add_argument("--num-images", type=int, default=10)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    base_dir = Path(args.base_dir)
    weights = base_dir / "runs" / "detect" / "miners_model1_yolov8s" / "weights" / "best.pt"
    data_yaml = base_dir / "datasets" / "miners_model1_unified" / "miners_model1.yaml"
    test_img_dir = base_dir / "datasets" / "miners_model1_unified" / "test" / "images"
    out_dir = base_dir / "runs" / "detect" / "miners_model1_yolov8s" / "test_preview_10"
    out_dir.mkdir(parents=True, exist_ok=True)

    device = 0 if torch.cuda.is_available() else "cpu"
    model = YOLO(str(weights))

    print("\n=== RUNNING TEST SPLIT EVALUATION ===")
    metrics = model.val(data=str(data_yaml), split="test", imgsz=640, device=device, verbose=True)

    overall_p = float(metrics.box.mp)
    overall_r = float(metrics.box.mr)
    overall_map50 = float(metrics.box.map50)
    overall_map = float(metrics.box.map)

    print("\n" + "=" * 65)
    print(" TEST SPLIT METRICS SUMMARY")
    print("=" * 65)
    print(f" Overall Precision : {overall_p:.4f} ({overall_p*100:.2f}%)")
    print(f" Overall Recall    : {overall_r:.4f} ({overall_r*100:.2f}%)")
    print(f" Overall mAP@50    : {overall_map50:.4f} ({overall_map50*100:.2f}%)")
    print(f" Overall mAP@50-95 : {overall_map:.4f} ({overall_map*100:.2f}%)")
    print("=" * 65)

    # Pick 10 diverse test images (mix of robo and dslmf)
    all_imgs = sorted([p for p in test_img_dir.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png"}])
    dslmf_imgs = [p for p in all_imgs if "dslmf" in p.name.lower()]
    robo_imgs = [p for p in all_imgs if "robo" in p.name.lower()]

    random.seed(42)
    chosen = []
    if dslmf_imgs:
        chosen.extend(random.sample(dslmf_imgs, min(5, len(dslmf_imgs))))
    if robo_imgs:
        chosen.extend(random.sample(robo_imgs, min(args.num_images - len(chosen), len(robo_imgs))))
    if len(chosen) < args.num_images:
        rem = [p for p in all_imgs if p not in chosen]
        chosen.extend(random.sample(rem, min(args.num_images - len(chosen), len(rem))))

    cards_html = []
    for idx, img_path in enumerate(chosen, 1):
        orig = cv2.imread(str(img_path))
        results = model.predict(source=orig, imgsz=640, conf=0.35, device=device, verbose=False)
        pred_img = results[0].plot()

        det_labels = []
        for box in results[0].boxes:
            cid = int(box.cls[0])
            conf = float(box.conf[0])
            cname = model.names[cid]
            det_labels.append(f"{cname} ({conf*100:.0f}%)")

        sbs = make_side_by_side(orig, pred_img, img_path.name)
        out_img_name = f"sample_{idx:02d}.jpg"
        cv2.imwrite(str(out_dir / out_img_name), sbs)

        det_str = ", ".join(det_labels) if det_labels else "No detections above 35%"
        cards_html.append(
            f"""
            <div class="card">
              <div class="card-title">#{idx}: {img_path.name} &mdash; <span>{det_str}</span></div>
              <img src="{out_img_name}" alt="Sample {idx}">
            </div>
            """
        )

    # Per-class table rows
    per_class_rows = []
    for i, cname in model.names.items():
        try:
            p_i, r_i, ap50_i, ap_i = metrics.box.class_result(i)
            per_class_rows.append(
                f"<tr><td>{i}: {cname}</td><td>{p_i*100:.1f}%</td><td>{r_i*100:.1f}%</td>"
                f"<td><b>{ap50_i*100:.1f}%</b></td><td>{ap_i*100:.1f}%</td></tr>"
            )
        except Exception:
            pass

    html_path = out_dir / "report.html"
    html_content = f"""<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<title>M.I.N.E.R.S. Model 1 Test Evaluation (10 Samples)</title>
<style>
  body {{ font-family: Segoe UI, Arial, sans-serif; background: #0f172a; color: #f8fafc; margin: 24px; }}
  h1 {{ color: #38bdf8; margin-bottom: 4px; }}
  .sub {{ color: #94a3b8; margin-bottom: 20px; }}
  .metrics {{ display: flex; gap: 16px; margin-bottom: 20px; flex-wrap: wrap; }}
  .kpi {{ background: #1e293b; border: 1px solid #334155; border-radius: 8px; padding: 14px 20px; min-width: 160px; }}
  .kpi .val {{ font-size: 26px; font-weight: bold; color: #10b981; }}
  .kpi .lbl {{ font-size: 12px; color: #94a3b8; text-transform: uppercase; }}
  table {{ border-collapse: collapse; width: 100%; max-width: 800px; background: #1e293b; margin-bottom: 28px; }}
  th, td {{ border: 1px solid #334155; padding: 10px 14px; text-align: left; }}
  th {{ background: #0f172a; color: #38bdf8; }}
  .card {{ background: #1e293b; border: 1px solid #334155; border-radius: 8px; padding: 12px; margin-bottom: 20px; }}
  .card-title {{ font-weight: bold; margin-bottom: 8px; color: #e2e8f0; }}
  .card-title span {{ color: #34d399; font-weight: normal; }}
  .card img {{ width: 100%; max-width: 1286px; border-radius: 4px; display: block; }}
</style>
</head>
<body>
  <h1>M.I.N.E.R.S. Model 1 (YOLOv8s) &mdash; Test Evaluation &amp; 10-Image Visual Check</h1>
  <div class="sub">Held-out Test Split (672 images) | Weights: best.pt</div>
  <div class="metrics">
    <div class="kpi"><div class="lbl">mAP@50</div><div class="val">{overall_map50*100:.2f}%</div></div>
    <div class="kpi"><div class="lbl">mAP@50-95</div><div class="val">{overall_map*100:.2f}%</div></div>
    <div class="kpi"><div class="lbl">Precision</div><div class="val">{overall_p*100:.2f}%</div></div>
    <div class="kpi"><div class="lbl">Recall</div><div class="val">{overall_r*100:.2f}%</div></div>
  </div>
  <table>
    <tr><th>Class</th><th>Precision</th><th>Recall</th><th>mAP@50</th><th>mAP@50-95</th></tr>
    {''.join(per_class_rows)}
  </table>
  <h2>10 Test Images: Input (Left) vs. Predicted Output (Right)</h2>
  {''.join(cards_html)}
</body>
</html>
"""
    html_path.write_text(html_content, encoding="utf-8")
    print(f"\n[REPORT SAVED] {html_path}")

    if not args.no_browser:
        webbrowser.open(html_path.as_uri())


if __name__ == "__main__":
    main()
