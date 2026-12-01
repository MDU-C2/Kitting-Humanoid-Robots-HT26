#!/usr/bin/env python3
"""Report item 2, step 2: COCO mask (and box) evaluation of the saved predictions (pycocotools).

Per model: mask and box mAP50 / mAP50-95 (standard COCOeval, up to 100 detections per image),
mask AP50-95 per class, the same per image subset (head-camera frames 640x480 vs phone photos),
and precision / recall at the pipeline's confidence (0.5) with mask IoU >= 0.5, one-to-one
matching per class and image (highest score first).

    python evaluate.py --coco <test>/_annotations.coco.json --preds preds/ --out results/
Needs numpy and pycocotools only.
"""
import argparse
import copy
import csv
import json
from pathlib import Path

import numpy as np
from pycocotools import mask as mask_utils
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval


def load_preds(path, cat_ids_by_name, gt_names):
    npz = np.load(path, allow_pickle=True)
    z = {k: npz[k] for k in npz.files}        # read every array ONCE (npz[k] re-reads it each time)
    names = list(z["names"])
    shapes = {int(r[0]): (int(r[1]), int(r[2])) for r in z["shapes"]}
    # model class id = index in the model's name list (checked by hand on a test image: id 0 lies on
    # 'Ihalig bojd kvadrat', id 6 on 'bricka'), then the COCO category by name. Ids without a name
    # (an unused 8th output, always below score 0.06) are dropped.
    def to_cat(cid):
        return cat_ids_by_name.get(names[cid]) if 0 <= cid < len(names) else None

    res, unmapped = [], 0
    for i in range(len(z["score"])):
        cat = to_cat(int(z["class_id"][i]))
        if cat is None:
            unmapped += 1
            continue
        h, w = shapes[int(z["image_id"][i])]
        m = np.unpackbits(z["masks"][i], count=h * w).reshape(h, w)
        rle = mask_utils.encode(np.asfortranarray(m))
        rle["counts"] = rle["counts"].decode()
        x1, y1, x2, y2 = (float(v) for v in z["box"][i])
        res.append({"image_id": int(z["image_id"][i]), "category_id": cat, "score": float(z["score"][i]),
                    "segmentation": rle, "bbox": [x1, y1, x2 - x1, y2 - y1]})
    return res, names, unmapped


def coco_eval(gt, res, iou_type, img_ids=None, cat_ids=None):
    dt = gt.loadRes(copy.deepcopy(res)) if res else None
    ev = COCOeval(gt, dt, iou_type)
    if img_ids is not None:
        ev.params.imgIds = img_ids
    if cat_ids is not None:
        ev.params.catIds = cat_ids
    ev.evaluate(); ev.accumulate()
    import contextlib, io
    with contextlib.redirect_stdout(io.StringIO()):
        ev.summarize()
    return ev


def per_class_ap(ev, cat_ids):
    """AP50-95 and AP50 per category from an accumulated COCOeval (area all, maxDets 100)."""
    p = ev.eval["precision"]                      # [T, R, K, A, M]
    out = {}
    for k, cid in enumerate(ev.params.catIds):
        pr = p[:, :, k, 0, -1]
        ap = float(np.mean(pr[pr > -1])) if np.any(pr > -1) else float("nan")
        pr50 = p[0, :, k, 0, -1]
        ap50 = float(np.mean(pr50[pr50 > -1])) if np.any(pr50 > -1) else float("nan")
        out[cid] = (ap, ap50)
    return out


def prec_rec(gt, res, conf, img_ids):
    """Precision / recall at score >= conf, mask IoU >= 0.5, greedy one-to-one per image+class."""
    tp = fp = fn = 0
    for iid in img_ids:
        anns = gt.loadAnns(gt.getAnnIds(imgIds=[iid], iscrowd=False))
        dets = [r for r in res if r["image_id"] == iid and r["score"] >= conf]
        for cid in {a["category_id"] for a in anns} | {d["category_id"] for d in dets}:
            g = [gt.annToRLE(a) for a in anns if a["category_id"] == cid]
            d = sorted([r for r in dets if r["category_id"] == cid], key=lambda r: -r["score"])
            if not d:
                fn += len(g)
                continue
            if not g:
                fp += len(d)
                continue
            ious = mask_utils.iou([r["segmentation"] for r in d], g, [0] * len(g))   # [n_det, n_gt]
            used = set()
            for k in range(len(d)):
                cand = [(ious[k, j], j) for j in range(len(g)) if j not in used]
                best, bj = max(cand) if cand else (0.0, -1)
                if best >= 0.5:
                    used.add(bj); tp += 1
                else:
                    fp += 1
            fn += len(g) - len(used)
    return tp / max(tp + fp, 1), tp / max(tp + fn, 1), tp, fp, fn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--coco", required=True)
    ap.add_argument("--preds", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--conf", type=float, default=0.5)
    args = ap.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    gt = COCO(args.coco)
    cats = [c for c in gt.loadCats(gt.getCatIds()) if gt.getAnnIds(catIds=[c["id"]])]
    cat_ids = [c["id"] for c in cats]
    by_name = {c["name"]: c["id"] for c in cats}
    imgs = gt.loadImgs(gt.getImgIds())
    subsets = {"all": [i["id"] for i in imgs],
               "camera_640x480": [i["id"] for i in imgs if (i["width"], i["height"]) == (640, 480)],
               "phone_photos": [i["id"] for i in imgs if (i["width"], i["height"]) != (640, 480)]}
    print("subsets:", {k: len(v) for k, v in subsets.items()}, "| classes:", [c["name"] for c in cats])
    summary, rows = {}, []
    for f in sorted(Path(args.preds).glob("pred_*.npz")):
        model = f.stem[5:]
        print(f"[{model}] loading predictions ...", flush=True)
        res, names, unmapped = load_preds(f, by_name, [c["name"] for c in cats])
        print(f"[{model}] {len(res)} detections ({unmapped} with an id outside the name list dropped); evaluating ...", flush=True)
        s = {"n_detections": len(res), "unmapped_detections": unmapped}
        for sub, ids in subsets.items():
            em = coco_eval(gt, res, "segm", ids, cat_ids)
            eb = coco_eval(gt, res, "bbox", ids, cat_ids)
            pc = per_class_ap(em, cat_ids)
            p, r, tp, fp, fn = prec_rec(gt, res, args.conf, ids)
            s[sub] = {"n_images": len(ids), "mask_map50_95": float(em.stats[0]), "mask_map50": float(em.stats[1]),
                      "box_map50_95": float(eb.stats[0]), "box_map50": float(eb.stats[1]),
                      f"precision@{args.conf}": p, f"recall@{args.conf}": r, "tp": tp, "fp": fp, "fn": fn,
                      "mask_ap50_95_per_class": {gt.loadCats([c])[0]["name"]: pc[c][0] for c in cat_ids},
                      "mask_ap50_per_class": {gt.loadCats([c])[0]["name"]: pc[c][1] for c in cat_ids}}
            for c in cat_ids:
                rows.append({"model": model, "subset": sub, "class": gt.loadCats([c])[0]["name"],
                             "mask_ap50_95": pc[c][0], "mask_ap50": pc[c][1],
                             "n_gt": len(gt.getAnnIds(imgIds=ids, catIds=[c], iscrowd=False))})
            print(f"{model:22s} {sub:15s} n={len(ids):2d}  mask mAP50 {em.stats[1]:.3f}  mAP50-95 {em.stats[0]:.3f} | "
                  f"box mAP50 {eb.stats[1]:.3f}  mAP50-95 {eb.stats[0]:.3f} | P {p:.3f} R {r:.3f} @conf {args.conf}", flush=True)
        summary[model] = s
    json.dump(summary, open(out / "accuracy_summary.json", "w"), indent=1)
    with open(out / "accuracy_per_class.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print(f"written: {out}/accuracy_summary.json, accuracy_per_class.csv")


if __name__ == "__main__":
    main()
