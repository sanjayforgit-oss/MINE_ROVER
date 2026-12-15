"""
M.I.N.E.R.S. Visual Confusion Matrix Sorter
===========================================
Runs Model 1 (best.pt) on the TEST split and saves annotated images into
folders named `<true_label>-<predicted_label>` (e.g. `background-miner_person`,
`background-safety_helmet`, `miner_person-background`, `correct_matches`)
so you can manually inspect whether "background" false positives are actually
unlabeled real miners/helmets or genuine errors.

Color Legend on Saved Images:
  - GREEN boxes : Ground-Truth labels from dataset (.txt)
  - RED boxes   : Unmatched Model Predictions (counted as True=background)
  - BLUE boxes  : Matched Model Predictions (True Positive)
"""

import argparse
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO


def xywhn_to_xyxy(xc, yc, w, h, img_w, img_h):
    x1 = (xc - w / 2.0) * img_w
    y1 = (yc - h / 2.0) * img_h
    x2 = (xc + w / 2.0) * img_w
    y2 = (yc + h / 2.0) * img_h
    return [x1, y1, x2, y2]


def compute_iou(boxA, boxB):
    xA = max(boxA[0], boxB[0])
    yA = max(boxA[1], boxB[1])
    xB = min(boxA[2], boxB[2])
    yB = min(boxA[3], boxB[3])
    interW = max(0.0, xB - xA)
    interH = max(0.0, yB - yA)
    inter = interW * interH
    if inter <= 0:
        return 0.0
    areaA = max(0.0, boxA[2] - boxA[0]) * max(0.0, boxA[3] - boxA[1])
    areaB = max(0.0, boxB[2] - boxB[0]) * max(0.0, boxB[3] - boxB[1])
    return inter / (areaA + areaB - inter + 1e-6)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-dir", type=str, default=r"C:\Users\SUPER USER\Documents\miners")
    parser.add_argument("--conf", type=float, default=0.35, help="Prediction confidence threshold")
    parser.add_argument("--iou", type=float, default=0.45, help="IoU threshold for matching GT vs Pred")
    args = parser.parse_args()

    base_dir = Path(args.base_dir)
    weights = base_dir / "runs" / "detect" / "miners_model1_v2_finetune" / "weights" / "best.pt"
    test_img_dir = base_dir / "datasets" / "miners_model1_v2" / "test" / "images"
    test_lbl_dir = base_dir / "datasets" / "miners_model1_v2" / "test" / "labels"
    out_root = base_dir / "runs" / "detect" / "v2_confusion_visual_review"
    out_root.mkdir(parents=True, exist_ok=True)

    device = 0 if torch.cuda.is_available() else "cpu"
    model = YOLO(str(weights))
    names = model.names

    imgs = sorted([p for p in test_img_dir.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png"}])
    folder_counts = Counter()

    print(f"Processing {len(imgs)} test images (conf={args.conf}, iou={args.iou})...")
    for idx, img_path in enumerate(imgs, 1):
        img = cv2.imread(str(img_path))
        if img is None:
            continue
        ih, iw = img.shape[:2]

        # Load Ground Truth boxes
        lbl_path = test_lbl_dir / f"{img_path.stem}.txt"
        gt_boxes = []  # (cls_id, [x1, y1, x2, y2])
        if lbl_path.exists():
            for ln in lbl_path.read_text(encoding="utf-8", errors="ignore").splitlines():
                parts = ln.strip().split()
                if len(parts) >= 5:
                    cid = int(float(parts[0]))
                    xc, yc, w, h = map(float, parts[1:5])
                    gt_boxes.append((cid, xywhn_to_xyxy(xc, yc, w, h, iw, ih)))

        # Run Model Prediction
        res = model.predict(source=img, imgsz=640, conf=args.conf, device=device, verbose=False)[0]
        pred_boxes = []
        for box in res.boxes:
            cid = int(box.cls[0])
            conf = float(box.conf[0])
            xyxy = box.xyxy[0].cpu().numpy().tolist()
            pred_boxes.append((cid, conf, xyxy))

        # Match predictions to GT
        gt_matched = [False] * len(gt_boxes)
        pred_matched_cls = [None] * len(pred_boxes)  # None = unmatched (True=background), else matched GT cls

        for pi, (pcid, pconf, pbox) in enumerate(pred_boxes):
            best_iou = 0.0
            best_gi = -1
            for gi, (gcid, gbox) in enumerate(gt_boxes):
                if gt_matched[gi]:
                    continue
                iou = compute_iou(pbox, gbox)
                if iou >= args.iou and iou > best_iou:
                    best_iou = iou
                    best_gi = gi
            if best_gi >= 0:
                gt_matched[best_gi] = True
                pred_matched_cls[pi] = gt_boxes[best_gi][0]

        # Determine which confusion categories occurred in this image
        target_folders = set()
        vis = img.copy()

        # Draw GT boxes (GREEN = matched, ORANGE = missed)
        for gi, (gcid, gbox) in enumerate(gt_boxes):
            x1, y1, x2, y2 = map(int, gbox)
            if gt_matched[gi]:
                cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 200, 0), 2)
            else:
                cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 165, 255), 2)
                cv2.putText(vis, f"MISSED:{names[gcid]}", (x1, max(15, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 165, 255), 1)
                target_folders.add(f"{names[gcid]}-background")

        # Draw Pred boxes (BLUE = matched, RED = True=background or mismatch)
        for pi, (pcid, pconf, pbox) in enumerate(pred_boxes):
            x1, y1, x2, y2 = map(int, pbox)
            m_cls = pred_matched_cls[pi]
            if m_cls is None:
                # Unmatched prediction -> True=background, Pred=pcid
                cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(vis, f"PRED:{names[pcid]} {pconf:.2f}", (x1, max(15, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
                target_folders.add(f"background-{names[pcid]}")
            elif m_cls != pcid:
                cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(vis, f"MISMATCH:{names[m_cls]}->{names[pcid]}", (x1, max(15, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
                target_folders.add(f"{names[m_cls]}-{names[pcid]}")
            else:
                cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 180, 0), 2)
                cv2.putText(vis, f"{names[pcid]} {pconf:.2f}", (x1, max(15, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 180, 0), 1)

        if not target_folders:
            target_folders.add("correct_matches")

        for folder in target_folders:
            fdir = out_root / folder
            fdir.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(fdir / f"{img_path.stem}.jpg"), vis)
            folder_counts[folder] += 1

        if idx % 250 == 0 or idx == len(imgs):
            print(f"  Processed {idx}/{len(imgs)} images...")

    print("\n" + "=" * 65)
    print(" VISUAL CONFUSION REVIEW FOLDERS CREATED")
    print("=" * 65)
    print(f" Root Folder: {out_root}")
    for folder, cnt in sorted(folder_counts.items()):
        print(f"   {folder:<35s} : {cnt} images")
    print("=" * 65)


if __name__ == "__main__":
    main()
