#!/usr/bin/env python3
"""Report item 1: detector latency per model, measured through the pipeline's own path.

Per frame (one image, batch 1), exactly what the pose estimator calls (vision.detect):
  inference  = the model's pre-processing + forward pass + its own post-processing (NMS); for
               RF-DETR the helper process measures model.predict between torch.cuda.synchronize()
               calls (infer_ms); for YOLO the sum of Ultralytics' synchronised pre/inference/post
  round trip = for RF-DETR: the rest of the helper call (socket, image and mask transfer)
  cleaning   = vision.clean_mask over all detections of the frame (open/close, largest region,
               hole filling) + the resize / min-area / ROI checks around it
  total      = the whole vision.detect() call, as the pose estimator sees it
Peak GPU memory: the RF-DETR helper is its own process, so it is sampled with nvidia-smi
(total used minus the idle baseline before the model was loaded; includes the CUDA context).

Run in the perception container (rfdetr helper on port 5602 must not be running):
    python3 latency.py --images <dir with 640x480 .jpg> --models a.pth b.pth --out results/
"""
import argparse
import csv
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from karis_perception import detectors, vision


def gpu_used_mb():
    out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu",
                          "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout
    mem, util = out.strip().splitlines()[0].split(",")
    return float(mem), float(util)


class GpuSampler:
    def __init__(self, period=0.1):
        self.period, self.samples, self.stop_ev = period, [], threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self.stop_ev.is_set():
            try:
                self.samples.append((time.time(),) + gpu_used_mb())
            except Exception:
                pass
            time.sleep(self.period)

    def __enter__(self):
        self.th.start()
        return self

    def __exit__(self, *a):
        self.stop_ev.set()
        self.th.join()


def stats(v):
    v = np.asarray(v, float)
    return {"mean": float(v.mean()), "std": float(v.std(ddof=1)), "p95": float(np.percentile(v, 95)),
            "median": float(np.median(v)), "min": float(v.min()), "max": float(v.max()), "n": int(v.size)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", required=True)
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--conf", type=float, default=0.5)
    ap.add_argument("--warmup", type=int, default=20)
    ap.add_argument("--reps", type=int, default=4)
    ap.add_argument("--min_mask_area", type=int, default=100)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    imgs = sorted(Path(args.images).glob("*.jpg"))
    frames = [(p.name, cv2.imread(str(p))) for p in imgs]
    frames = [(n, f) for n, f in frames if f is not None and f.shape[:2] == (480, 640)]
    print(f"{len(frames)} images at 640x480, {args.reps} repetitions -> {len(frames) * args.reps} timed frames; "
          f"confidence {args.conf}, {args.warmup} warm-up runs", flush=True)
    vision.CONFIDENCE = args.conf
    vision.MIN_MASK_AREA_PX = args.min_mask_area      # as perception.yaml (min_mask_area_px)

    # time clean_mask inside vision.detect
    clean_acc = [0.0]
    orig_clean = vision.clean_mask

    def timed_clean(*a, **kw):
        t = time.perf_counter()
        r = orig_clean(*a, **kw)
        clean_acc[0] += (time.perf_counter() - t) * 1000
        return r
    vision.clean_mask = timed_clean

    summary = {}
    for mpath in args.models:
        mpath = Path(mpath)
        name = mpath.stem
        time.sleep(3)
        base_mem, base_util = gpu_used_mb()
        print(f"\n=== {name}: idle GPU {base_mem:.0f} MB, {base_util:.0f} %", flush=True)
        with GpuSampler() as gs:
            t_load = time.perf_counter()
            model = detectors.load_detector(mpath)
            load_s = time.perf_counter() - t_load
            for i in range(args.warmup):
                vision.detect(model, frames[i % len(frames)][1], {})
            rows = []
            t_run = time.time()
            for rep in range(args.reps):
                for img_name, img in frames:
                    tm = {}
                    clean_acc[0] = 0.0
                    t0 = time.perf_counter()
                    dets = vision.detect(model, img, tm)
                    total = (time.perf_counter() - t0) * 1000
                    if tm.get("det_pre_ms") is not None:      # YOLO (in-process): pre + forward + post
                        inf = (tm["det_pre_ms"] or 0) + (tm.get("det_inf_ms") or 0) + (tm.get("det_post_ms") or 0)
                        rtt = 0.0
                    else:                                      # RF-DETR: helper's model.predict; rest = socket
                        inf, rtt = tm.get("det_inf_ms"), tm.get("det_post_ms")
                    rows.append({"model": name, "image": img_name, "rep": rep, "n_dets": len(dets),
                                 "infer_ms": inf, "roundtrip_ms": rtt,
                                 "clean_ms": clean_acc[0],
                                 "other_ms": total - (inf or 0) - (rtt or 0) - clean_acc[0],
                                 "total_ms": total})
            t_end = time.time()
            if hasattr(model, "close"):
                model.close()
        run = [s for s in gs.samples if t_run <= s[0] <= t_end]
        peak = max(s[1] for s in gs.samples) - base_mem
        with open(out / f"latency_{name}.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        s = {k: stats([r[k] for r in rows]) for k in ("infer_ms", "roundtrip_ms", "clean_ms", "total_ms")
             if all(r[k] is not None for r in rows)}
        s["fps"] = 1000 / s["total_ms"]["mean"]
        s["peak_gpu_mb_above_idle"] = peak
        s["idle_gpu_mb"] = base_mem
        s["gpu_util_during_run_mean"] = float(np.mean([x[2] for x in run])) if run else None
        s["load_s"] = load_s
        s["dets_per_frame_mean"] = float(np.mean([r["n_dets"] for r in rows]))
        summary[name] = s
        print(f"  inference {s['infer_ms']['mean']:.2f} ± {s['infer_ms']['std']:.2f} ms (p95 {s['infer_ms']['p95']:.2f}), "
              f"round trip {s['roundtrip_ms']['mean']:.2f}, cleaning {s['clean_ms']['mean']:.2f}, "
              f"total {s['total_ms']['mean']:.2f} ± {s['total_ms']['std']:.2f} (p95 {s['total_ms']['p95']:.2f}) "
              f"-> {s['fps']:.1f} FPS; peak GPU +{peak:.0f} MB; {s['dets_per_frame_mean']:.1f} detections/frame",
              flush=True)
    settings = {"conf": args.conf, "min_mask_area_px": args.min_mask_area, "warmup": args.warmup, "reps": args.reps, "n_images": len(frames),
                "image_size": "640x480", "models": [str(m) for m in args.models]}
    json.dump({"settings": settings, "results": summary}, open(out / "latency_summary.json", "w"), indent=1)
    print(f"\nwritten: {out}/latency_*.csv, latency_summary.json")


if __name__ == "__main__":
    sys.exit(main())
