"""
M.I.N.E.R.S. Model 1 Dataset Preprocessor & Merger
==================================================
Merges DsLMF+ (underground coal mine dataset) and Roboflow Mining Safety PPE
dataset into a unified 4-class YOLOv8 dataset ready for training.

Unified Classes (Strictly 0..3):
    0: miner_person
    1: safety_helmet
    2: safety_vest
    3: safety_boots

Usage on Lab System (C:/Users/admin/Documents/miners):
    python prepare_model1_dataset.py --base-dir "C:/Users/admin/Documents/miners"
"""

import argparse
import os
import random
import shutil
from pathlib import Path
from collections import Counter
import yaml

UNIFIED_CLASSES = {
    0: "miner_person",
    1: "safety_helmet",
    2: "safety_vest",
    3: "safety_boots",
}

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}

# Flexible keyword mapping from source class names to unified IDs (0..3)
# Any class not matching these (e.g. large coal, hydraulic support, towline) is dropped.
CLASS_KEYWORDS = {
    0: ["person", "personnel", "miner", "worker", "human", "man", "people", "body"],
    1: ["helmet", "hardhat", "hard-hat", "hard_hat", "cap"],
    2: ["vest", "jacket", "reflective", "high-vis", "hi-vis"],
    3: ["boot", "boots", "shoe", "shoes", "footwear"],
}

# Known fallback mapping for DsLMF+ if no yaml/classes.txt is present
# DsLMF+ standard: 0: coal_miner/personnel, 1: hydraulic_support, 2: large_coal,
#                 3: towline, 4: miner_behavior, 5: safety_helmet
# Note: Some DsLMF+ releases order classes slightly differently; always prefer data.yaml/classes.txt if found.
DEFAULT_DSLMF_MAP = {
    0: 0,  # mine personnel -> miner_person
    4: 0,  # miners' behavior (person bounding box) -> miner_person
    5: 1,  # mine safety helmet -> safety_helmet
}


def map_class_name_to_id(name: str):
    """Maps a source class name string to unified class ID (0..3) or None to drop."""
    low = name.strip().lower()
    # Ignore negative classes like "no-helmet", "no-vest" if present
    if low.startswith("no-") or low.startswith("no_") or "without" in low:
        return None
    for uid, keywords in CLASS_KEYWORDS.items():
        if any(kw in low for kw in keywords):
            return uid
    return None


def load_source_class_map(dataset_dir: Path, is_dslmf: bool = False):
    """Reads data.yaml or classes.txt from a dataset directory and builds {src_id: unified_id}."""
    yaml_candidates = list(dataset_dir.rglob("data.yaml")) + list(dataset_dir.rglob("dataset.yaml"))
    for ypath in yaml_candidates:
        try:
            with open(ypath, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
            names = data.get("names")
            mapping = {}
            if isinstance(names, list):
                for idx, n in enumerate(names):
                    uid = map_class_name_to_id(str(n))
                    if uid is not None:
                        mapping[idx] = uid
            elif isinstance(names, dict):
                for idx, n in names.items():
                    uid = map_class_name_to_id(str(n))
                    if uid is not None:
                        mapping[int(idx)] = uid
            if mapping:
                print(f"[INFO] Loaded class map from {ypath}: {mapping}")
                return mapping
        except Exception as e:
            print(f"[WARN] Could not parse {ypath}: {e}")

    txt_candidates = list(dataset_dir.rglob("classes.txt"))
    for tpath in txt_candidates:
        try:
            lines = [ln.strip() for ln in tpath.read_text(encoding="utf-8").splitlines() if ln.strip()]
            mapping = {}
            for idx, n in enumerate(lines):
                uid = map_class_name_to_id(n)
                if uid is not None:
                    mapping[idx] = uid
            if mapping:
                print(f"[INFO] Loaded class map from {tpath}: {mapping}")
                return mapping
        except Exception as e:
            print(f"[WARN] Could not parse {tpath}: {e}")

    if is_dslmf:
        print(f"[WARN] No data.yaml/classes.txt found in {dataset_dir}. Using DEFAULT_DSLMF_MAP: {DEFAULT_DSLMF_MAP}")
        return DEFAULT_DSLMF_MAP

    raise RuntimeError(f"Could not find data.yaml or classes.txt in {dataset_dir} to map class IDs!")


def find_image_label_pairs(dataset_dir: Path):
    """Recursively pairs image files with their corresponding YOLO .txt label files."""
    pairs = []
    # Build lookup of all .txt files by stem (and parent-aware relative path)
    all_images = [p for p in dataset_dir.rglob("*") if p.suffix.lower() in IMAGE_EXTS]

    for img_path in all_images:
        # Standard YOLO layout: .../images/xxx.jpg -> .../labels/xxx.txt
        parts = list(img_path.parts)
        lbl_path = None
        if "images" in parts:
            idx = len(parts) - 1 - parts[::-1].index("images")
            lbl_parts = parts[:idx] + ["labels"] + parts[idx + 1 :]
            cand = Path(*lbl_parts).with_suffix(".txt")
            if cand.exists():
                lbl_path = cand
        if lbl_path is None:
            # Same-folder layout: xxx.jpg alongside xxx.txt
            cand = img_path.with_suffix(".txt")
            if cand.exists():
                lbl_path = cand
        if lbl_path is not None:
            pairs.append((img_path, lbl_path))
    return pairs


def sanitize_and_remap_label(lbl_path: Path, class_map: dict):
    """Filters, remaps, and validates YOLO bounding boxes. Returns list of clean label lines."""
    clean_lines = []
    try:
        raw_lines = lbl_path.read_text(encoding="utf-8", errors="ignore").splitlines()
    except Exception:
        return []

    for line in raw_lines:
        parts = line.strip().split()
        if len(parts) < 5:
            continue
        try:
            src_cls = int(float(parts[0]))
            if src_cls not in class_map:
                continue
            uid = class_map[src_cls]
            xc, yc, w, h = map(float, parts[1:5])

            # Clip coordinates to [0, 1] and reject degenerate boxes
            x1 = max(0.0, min(1.0, xc - w / 2.0))
            y1 = max(0.0, min(1.0, yc - h / 2.0))
            x2 = max(0.0, min(1.0, xc + w / 2.0))
            y2 = max(0.0, min(1.0, yc + h / 2.0))

            nw = x2 - x1
            nh = y2 - y1
            if nw <= 0.005 or nh <= 0.005:
                continue

            nxc = (x1 + x2) / 2.0
            nyc = (y1 + y2) / 2.0
            clean_lines.append(f"{uid} {nxc:.6f} {nyc:.6f} {nw:.6f} {nh:.6f}")
        except ValueError:
            continue

    return clean_lines


def auto_detect_dataset_dirs(base_dir: Path):
    """Finds DsLMF and all Roboflow/Human folders inside base_dir."""
    dslmf_dir = None
    roboflow_dirs = []
    for sub in base_dir.iterdir():
        if not sub.is_dir():
            continue
        name = sub.name.lower()
        if "dslmf" in name:
            # Prefer data2023_yolo inside DsLMF_raw if present
            yolo_sub = list(sub.rglob("data2023_yolo"))
            dslmf_dir = yolo_sub[0] if yolo_sub else sub
        elif (
            name == "dataset"
            or "roboflow" in name
            or "mining-safety" in name
            or "ppe" in name
            or "safety" in name
            or "human" in name
            or "person" in name
        ):
            roboflow_dirs.append(sub)
    return dslmf_dir, roboflow_dirs


def collect_dslmf_category_samples(dslmf_yolo_dir: Path, max_per_cat: int, max_bg: int = 1200):
    """
    Handles DsLMF+ data2023_yolo layout where each category is its own subfolder
    using class ID 0 internally. Also samples pure negative/background images
    from hydraulic_support_guard_plate and large_coal (with empty .txt labels).
    """
    samples = []
    category_targets = [
        ("coal_miner", 0),          # -> miner_person (0)
        ("miner_behavior", 0),      # -> miner_person (0)
        ("mine_safety_helmet", 1),  # -> safety_helmet (1)
    ]
    for folder_prefix, target_uid in category_targets:
        matched_dirs = [d for d in dslmf_yolo_dir.iterdir() if d.is_dir() and folder_prefix in d.name.lower()]
        for cdir in matched_dirs:
            pairs = find_image_label_pairs(cdir)
            random.shuffle(pairs)
            cat_valid = []
            cat_map = {0: target_uid}
            for img_p, lbl_p in pairs:
                lines = sanitize_and_remap_label(lbl_p, cat_map)
                if lines:
                    cat_valid.append((f"dslmf_{target_uid}", img_p, lines))
                    if len(cat_valid) >= max_per_cat:
                        break
            print(f"      DsLMF category '{cdir.name}': sampled {len(cat_valid)} images -> class {target_uid} ({UNIFIED_CLASSES[target_uid]})")
            samples.extend(cat_valid)

    # Pure Background / Negative Examples (hydraulic support & large coal with 0 labels)
    if max_bg > 0:
        bg_dirs = [
            d for d in dslmf_yolo_dir.iterdir()
            if d.is_dir() and ("hydraulic_support" in d.name.lower() or "large_coal" in d.name.lower())
        ]
        bg_imgs = []
        for bdir in bg_dirs:
            bg_imgs.extend([p for p in bdir.rglob("*") if p.suffix.lower() in IMAGE_EXTS])
        random.shuffle(bg_imgs)
        chosen_bg = bg_imgs[:max_bg]
        for img_p in chosen_bg:
            samples.append(("dslmf_bg", img_p, []))  # Empty label list = pure background!
        print(f"      DsLMF background (hydraulic_support + large_coal): sampled {len(chosen_bg)} pure negative images (0 boxes)")

    return samples


def main():
    parser = argparse.ArgumentParser(description="Preprocess & Merge DsLMF+ and Roboflow datasets for M.I.N.E.R.S. Model 1")
    parser.add_argument("--base-dir", type=str, default=r"C:\Users\SUPER USER\Documents\miners", help="Root miners folder")
    parser.add_argument("--dslmf-dir", type=str, default="", help="Optional explicit path to DsLMF+ folder")
    parser.add_argument("--roboflow-dir", type=str, default="", help="Optional explicit path to Roboflow folder")
    parser.add_argument("--out-dir", type=str, default="", help="Output unified dataset directory")
    parser.add_argument("--max-dslmf", type=int, default=6000, help="Max images to sample from DsLMF+ positive classes")
    parser.add_argument("--max-bg", type=int, default=1200, help="Max pure background images from hydraulic_support + large_coal")
    parser.add_argument("--seed", type=int, default=42, help="Random seed for reproducible splits")
    args = parser.parse_args()

    random.seed(args.seed)
    base_dir = Path(args.base_dir)
    out_dir = Path(args.out_dir) if args.out_dir else (base_dir / "datasets" / "miners_model1_unified")

    auto_dslmf, auto_robos = auto_detect_dataset_dirs(base_dir)
    dslmf_dir = Path(args.dslmf_dir) if args.dslmf_dir else auto_dslmf
    robo_dirs = [Path(args.roboflow_dir)] if args.roboflow_dir else auto_robos

    if not dslmf_dir and not robo_dirs:
        raise FileNotFoundError(
            f"No DsLMF or Roboflow dataset folders found inside {base_dir}. "
            "Pass --dslmf-dir and/or --roboflow-dir explicitly."
        )

    processed_samples = []  # List of (source_tag, img_path, clean_label_lines)

    # 1. Process all Roboflow Datasets (PPE + Mine Underground Person + 7k Humans)
    for r_idx, robo_dir in enumerate(robo_dirs):
        if robo_dir.exists():
            print(f"\n[1] Scanning Roboflow dataset: {robo_dir}")
            robo_map = load_source_class_map(robo_dir, is_dslmf=False)
            robo_pairs = find_image_label_pairs(robo_dir)
            valid_robo = []
            for img_p, lbl_p in robo_pairs:
                lines = sanitize_and_remap_label(lbl_p, robo_map)
                if lines:
                    valid_robo.append((f"robo{r_idx}", img_p, lines))
            print(f"    Found {len(robo_pairs)} pairs -> {len(valid_robo)} valid images with classes 0..3.")
            processed_samples.extend(valid_robo)

    # 2. Process DsLMF+ Dataset (Positive classes 0..1 + Pure Background negative images)
    if dslmf_dir and dslmf_dir.exists():
        print(f"\n[2] Scanning DsLMF+ dataset: {dslmf_dir}")
        if (dslmf_dir / "coal_miner_data2023_yolo").exists() or any("coal_miner" in d.name.lower() for d in dslmf_dir.iterdir() if d.is_dir()):
            valid_dslmf = collect_dslmf_category_samples(dslmf_dir, max_per_cat=args.max_dslmf // 3, max_bg=args.max_bg)
        else:
            dslmf_map = load_source_class_map(dslmf_dir, is_dslmf=True)
            dslmf_pairs = find_image_label_pairs(dslmf_dir)
            random.shuffle(dslmf_pairs)
            valid_dslmf = []
            for img_p, lbl_p in dslmf_pairs:
                lines = sanitize_and_remap_label(lbl_p, dslmf_map)
                if lines:
                    valid_dslmf.append(("dslmf", img_p, lines))
                    if len(valid_dslmf) >= args.max_dslmf:
                        break
            print(f"    Sampled {len(valid_dslmf)} valid underground images (capped at {args.max_dslmf}) with classes 0..3.")
        processed_samples.extend(valid_dslmf)

    if not processed_samples:
        raise RuntimeError("Zero valid labeled images remained after filtering! Check class mappings.")

    # 3. Shuffle & Split (80% train, 15% val, 5% test)
    random.shuffle(processed_samples)
    total = len(processed_samples)
    n_train = int(total * 0.80)
    n_val = int(total * 0.15)
    splits = {
        "train": processed_samples[:n_train],
        "val": processed_samples[n_train : n_train + n_val],
        "test": processed_samples[n_train + n_val :],
    }

    if out_dir.exists():
        print(f"\n[INFO] Cleaning existing output folder: {out_dir}")
        shutil.rmtree(out_dir)

    stats = {s: Counter() for s in splits}
    for split_name, items in splits.items():
        img_out = out_dir / split_name / "images"
        lbl_out = out_dir / split_name / "labels"
        img_out.mkdir(parents=True, exist_ok=True)
        lbl_out.mkdir(parents=True, exist_ok=True)

        for idx, (tag, img_p, lines) in enumerate(items):
            new_stem = f"{tag}_{idx:06d}_{img_p.stem}"
            dst_img = img_out / f"{new_stem}{img_p.suffix.lower()}"
            dst_lbl = lbl_out / f"{new_stem}.txt"
            shutil.copy2(img_p, dst_img)
            dst_lbl.write_text("\n".join(lines) + "\n", encoding="utf-8")
            for ln in lines:
                cid = int(ln.split()[0])
                stats[split_name][cid] += 1

    # 4. Write data.yaml
    yaml_path = out_dir / "miners_model1.yaml"
    yaml_content = {
        "path": str(out_dir.resolve()),
        "train": "train/images",
        "val": "val/images",
        "test": "test/images",
        "nc": len(UNIFIED_CLASSES),
        "names": UNIFIED_CLASSES,
    }
    with open(yaml_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(yaml_content, f, sort_keys=False)

    print("\n" + "=" * 65)
    print(" DATASET PREPROCESSING COMPLETE")
    print("=" * 65)
    print(f" Output Directory : {out_dir}")
    print(f" YOLO Config YAML : {yaml_path}")
    print(f" Total Images     : {total} (Train={len(splits['train'])}, Val={len(splits['val'])}, Test={len(splits['test'])})")
    print("-" * 65)
    for split_name in ["train", "val", "test"]:
        counts_str = ", ".join(f"{UNIFIED_CLASSES[c]}={stats[split_name][c]}" for c in sorted(UNIFIED_CLASSES))
        print(f" {split_name.upper():5s} boxes: {counts_str}")
    print("=" * 65)


if __name__ == "__main__":
    main()
