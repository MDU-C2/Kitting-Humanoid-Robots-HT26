#!/usr/bin/env python3
"""Report item 2, step 1 for YOLO: Ultralytics predictions on the test set, saved in the same .npz
format as predict.py (RF-DETR), for evaluate.py.

Settings as the pipeline's YoloDetector (detectors.py): agnostic NMS, IoU 0.6, full-resolution
masks (retina_masks), the model's trained image size; low threshold (0.01) for the COCO evaluation.

    ~/karis_yolo/bin/python predict_yolo.py --coco <test>/_annotations.coco.json --models a.pt b.pt --out preds/
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--coco", required=True)
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--threshold", type=float, default=0.01)
    ap.add_argument("--iou", type=float, default=0.6)
    args = ap.parse_args()
    coco = json.load(open(args.coco))
    img_dir = Path(args.coco).parent
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    for mp in args.models:
        mp = Path(mp)
        model = YOLO(str(mp))
        names = [model.names[i] for i in range(len(model.names))]
        imgsz = int(model.ckpt.get("train_args", {}).get("imgsz", 640)) if getattr(model, "ckpt", None) else 640
        print(f"{mp.name}: classes {names}, imgsz {imgsz}", flush=True)
        rec = {k: [] for k in ("image_id", "class_id", "score", "box")}
        masks, shapes = [], {}
        t0 = time.time()
        for im in coco["images"]:
            bgr = cv2.imread(str(img_dir / im["file_name"]))
            assert bgr.shape[:2] == (im["height"], im["width"]), im["file_name"]
            r = model.predict(bgr, imgsz=imgsz, conf=args.threshold, iou=args.iou, agnostic_nms=True,
                              retina_masks=True, max_det=300, device=0, verbose=False)[0]
            shapes[im["id"]] = (im["height"], im["width"])
            if r.boxes is None or len(r.boxes) == 0:
                continue
            m = r.masks.data.cpu().numpy() > 0.5
            for i in range(len(r.boxes)):
                rec["image_id"].append(im["id"])
                rec["class_id"].append(int(r.boxes.cls[i]))
                rec["score"].append(float(r.boxes.conf[i]))
                rec["box"].append(r.boxes.xyxy[i].cpu().numpy().astype(float))
                masks.append(np.packbits(m[i]))
        np.savez_compressed(out / f"pred_{mp.stem}.npz",
                            image_id=np.array(rec["image_id"]), class_id=np.array(rec["class_id"]),
                            score=np.array(rec["score"]), box=np.array(rec["box"]).reshape(-1, 4),
                            masks=np.array(masks, dtype=object), names=np.array(names, dtype=object),
                            shapes=np.array([[k, *v] for k, v in shapes.items()]))
        print(f"  {len(rec['score'])} detections on {len(coco['images'])} images in {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
