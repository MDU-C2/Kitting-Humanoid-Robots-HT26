#!/usr/bin/env python3
"""Train YOLO26-seg or YOLOv8-seg (nano, small, medium) on KARIS v11, the same dataset and split as the RF-DETR
models, then evaluate each best.pt on the test split.

Based on Gustav's tools/model_training/train_yolo.py (main branch): his augmentation, adapted to
the Eskilstuna PC (dataset ~/dataset/KARIS.v11i.yolo26, runs in ~/runs/<family>_seg_<size>).
Run with the karis_yolo environment (Ultralytics + the RF-DETR env's PyTorch for the RTX 5090):

    ~/karis_yolo/bin/python train_yolo.py                         # YOLO26 n, s, m one after another
    ~/karis_yolo/bin/python train_yolo.py --family yolov8         # YOLOv8 n, s, m
    ~/karis_yolo/bin/python train_yolo.py --sizes s               # only small
"""
import argparse
import json
import time
from pathlib import Path

import yaml
from ultralytics import YOLO

HOME = Path.home()
DATASET = HOME / "dataset" / "KARIS.v11i.yolo26"     # Roboflow KARIS v11, YOLO export (same images as the COCO export)
RUNS = HOME / "runs"

# training (same as the RF-DETR runs where it makes sense)
EPOCHS = 50
PATIENCE = 20            # early stopping, like RF-DETR
IMAGE_SIZE = 640
BATCH = 16               # = RF-DETR's effective batch (4 x grad. accumulation 4)
WORKERS = 8
SEED = 0
COS_LR = True
CLOSE_MOSAIC = 10        # mosaic off for the last 10 epochs

# Gustav's augmentation (tools/model_training/train_yolo.py)
AUG = dict(hsv_h=0.015, hsv_s=0.4, hsv_v=0.3,
           degrees=15.0, translate=0.15, scale=0.3, perspective=0.0005,
           fliplr=0.2, flipud=0.2,
           mosaic=1.0, mixup=0.0, copy_paste=0.3)


def data_yaml():
    """A data.yaml with absolute paths (Roboflow's '../train/images' depends on the working dir)."""
    src = yaml.safe_load(open(DATASET / "data.yaml"))
    out = RUNS / "yolo26_data_v11.yaml"
    out.parent.mkdir(parents=True, exist_ok=True)
    yaml.safe_dump({"path": str(DATASET), "train": "train/images", "val": "valid/images",
                    "test": "test/images", "nc": src["nc"], "names": src["names"]},
                   open(out, "w"), sort_keys=False, allow_unicode=True)
    return out


def train_one(family, size, data):
    name = f"{family}_seg_{size}"
    print(f"\n=== {name}: {family}{size}-seg.pt, {EPOCHS} epochs, {IMAGE_SIZE} px, batch {BATCH}", flush=True)
    t0 = time.time()
    model = YOLO(f"{family}{size}-seg.pt")                # COCO-pretrained
    res = model.train(data=str(data), epochs=EPOCHS, patience=PATIENCE, imgsz=IMAGE_SIZE, batch=BATCH,
                      device=0, workers=WORKERS, seed=SEED, deterministic=True, cos_lr=COS_LR,
                      close_mosaic=CLOSE_MOSAIC, project=str(RUNS), name=name, exist_ok=False, **AUG)
    minutes = (time.time() - t0) / 60
    save_dir = Path(res.save_dir)
    # test split with the best epoch
    best = YOLO(str(save_dir / "weights" / "best.pt"))
    m = best.val(data=str(data), split="test", imgsz=IMAGE_SIZE, batch=8, device=0, conf=0.001,
                 project=str(RUNS), name=f"{name}_test", exist_ok=False, plots=True)
    names = m.names
    summary = {
        "model": f"{family}{size}-seg", "run_dir": str(save_dir), "train_minutes": round(minutes, 1),
        "epochs": EPOCHS, "imgsz": IMAGE_SIZE, "batch": BATCH, "seed": SEED, "augmentation": AUG,
        "parameters": sum(p.numel() for p in best.model.parameters()),
        "test": {"mask_map50": float(m.seg.map50), "mask_map50_95": float(m.seg.map),
                 "box_map50": float(m.box.map50), "box_map50_95": float(m.box.map),
                 "mask_precision": float(m.seg.mp), "mask_recall": float(m.seg.mr),
                 "mask_map50_95_per_class": {names[int(c)]: float(m.seg.maps[int(c)]) for c in m.seg.ap_class_index}},
    }
    json.dump(summary, open(save_dir / "summary.json", "w"), indent=1)
    print(f"=== {name} done in {minutes:.1f} min: test mask mAP50 {m.seg.map50:.3f}, mAP50-95 {m.seg.map:.3f}"
          f" (Ultralytics val; the COCO evaluation for the report is evaluate.py)", flush=True)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--family", default="yolo26", choices=["yolo26", "yolov8"])
    ap.add_argument("--sizes", default="n,s,m")
    args = ap.parse_args()
    data = data_yaml()
    out = [train_one(args.family, s.strip(), data) for s in args.sizes.split(",")]
    json.dump(out, open(RUNS / f"{args.family}_summary.json", "w"), indent=1)
    print("\nALL DONE:", RUNS / f"{args.family}_summary.json", flush=True)


if __name__ == "__main__":
    main()
