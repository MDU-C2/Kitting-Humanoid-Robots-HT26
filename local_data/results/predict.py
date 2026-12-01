#!/usr/bin/env python3
"""Report item 2, step 1: RF-DETR predictions on the test set, saved for the COCO evaluation.

Loads each model exactly like the pipeline's helper (rfdetr_server.load_model) and runs
model.predict on every test image (RGB, full size) with a low threshold (default 0.01, so the
COCO evaluation sees the whole precision-recall curve). Saves per model one .npz with, per
detection: image id, class id (raw, as the model gives it), score, box, and the mask (bit-packed).

Run with the RF-DETR Python (in the perception container: /opt/rfdetr-venv/bin/python):
    python predict.py --coco <test>/_annotations.coco.json --models a.pth b.pth --out preds/
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--coco", required=True)
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--threshold", type=float, default=0.01)
    ap.add_argument("--server", required=True, help="path of rfdetr_server.py (for load_model)")
    args = ap.parse_args()
    sys.path.insert(0, str(Path(args.server).parent))
    from rfdetr_server import class_name_list, load_model

    coco = json.load(open(args.coco))
    img_dir = Path(args.coco).parent
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for mp in args.models:
        mp = Path(mp)
        model = load_model(mp)
        names = class_name_list(model)
        print(f"{mp.name}: {type(model).__name__}, class names {names}", flush=True)
        rec = {k: [] for k in ("image_id", "class_id", "score", "box")}
        masks, shapes = [], {}
        t0 = time.time()
        for im in coco["images"]:
            img = Image.open(img_dir / im["file_name"]).convert("RGB")
            assert img.size == (im["width"], im["height"]), im["file_name"]
            d = model.predict(img, threshold=args.threshold)
            n = 0 if d.xyxy is None else len(d.xyxy)
            shapes[im["id"]] = (im["height"], im["width"])
            for i in range(n):
                rec["image_id"].append(im["id"])
                rec["class_id"].append(int(d.class_id[i]))
                rec["score"].append(float(d.confidence[i]))
                rec["box"].append(np.asarray(d.xyxy[i], float))
                masks.append(np.packbits(np.asarray(d.mask[i], bool)))
        np.savez_compressed(out / f"pred_{mp.stem}.npz",
                            image_id=np.array(rec["image_id"]), class_id=np.array(rec["class_id"]),
                            score=np.array(rec["score"]), box=np.array(rec["box"]).reshape(-1, 4),
                            masks=np.array(masks, dtype=object), names=np.array(names, dtype=object),
                            shapes=np.array([[k, *v] for k, v in shapes.items()]))
        print(f"  {len(rec['score'])} detections on {len(coco['images'])} images in {time.time() - t0:.0f} s "
              f"(class ids seen: {sorted(set(rec['class_id']))})", flush=True)


if __name__ == "__main__":
    main()
