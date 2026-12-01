# Perception results for the half-time report

Status 2026-12-01. Measured on the **RTX 5090 workstation in Eskilstuna** with the **three RF-DETR
segmentation models trained on 2026-11-11** (nano, small, medium). YOLO is left out: no YOLO model
has been trained on the same dataset (see "Corrections").

Raw data: [`raw/`](raw/). Scripts: [`latency.py`](latency.py), [`predict.py`](predict.py),
[`evaluate.py`](evaluate.py), [`pipeline_timing.sh`](pipeline_timing.sh).

## Models, dataset, training

- **Dataset:** Roboflow KARIS v11, 7 classes, 568 train / 164 valid / 81 test (70/20/10).
  Only **51 of the 81 test images are 640 × 480** (head-camera size); 30 are phone photos
  (21 at 3024 × 4032, 9 at 4032 × 3024).
- **Training** (identical for all three, `~/train_rf_detr.py` on the PC, details in
  [`raw/params_and_training.json`](raw/params_and_training.json)): 50 epochs (early stopping on,
  never triggered), batch 4 × gradient accumulation 4 = 16, 624 px, AdamW lr 1e-4 (backbone 1.5e-4,
  layer decay 0.8), cosine, no warm-up, gradient clip 0.1, EMA 0.993, multi-scale, COCO-pretrained
  seg weights, seed 0, one RTX 5090. Saved model: best epoch by validation mAP.

| Model | Training time | Best validation mask mAP50-95 |
|---|---|---|
| RF-DETR seg nano | 30.5 min | 0.851 (epoch 48) |
| RF-DETR seg small | 31.5 min | 0.848 (epoch 48) |
| RF-DETR seg medium | 35.3 min | 0.845 (epoch 43) |

**Parameters** (counted from the models):

| Family | nano | small | medium |
|---|---|---|---|
| RF-DETR-seg | 34.06 M | 34.06 M | 35.94 M |
| YOLOv8-seg | 3.26 M | 11.79 M | 27.24 M* |
| YOLO26-seg | 3.06 M | 11.44 M | 26.98 M* |

\* From the Ultralytics architecture definition with 7 classes; never trained.

All three RF-DETR models use the DINOv2-small backbone at 624 px with 12 px patches. They differ in
attention windows (nano 1, small and medium 2 × 2), decoder layers (4, 4, 5) and queries
(100, 100, 200). Nano and small therefore have exactly the same parameters.

## Table A — Detector latency (item 1)

| Model | Inference (ms) mean ± std | Inference p95 (ms) | Mask cleaning (ms) | Total per frame (ms) mean ± std | Total p95 (ms) | FPS | Peak GPU memory (GB) |
|---|---|---|---|---|---|---|---|
| RF-DETR seg nano | 13.98 ± 0.31 | 14.51 | 1.18 | 27.41 ± 1.61 | 29.94 | 36.5 | 1.00 |
| RF-DETR seg small | 10.58 ± 0.26 | 11.03 | 1.17 | 23.89 ± 1.55 | 26.31 | 41.9 | 0.98 |
| RF-DETR seg medium | 11.12 ± 0.30 | 11.59 | 1.17 | 24.32 ± 1.65 | 27.02 | 41.1 | 1.02 |

**Settings:**
- **Input:** the 51 test images at 640 × 480, ×4 = 204 timed frames per model, after 20 warm-up runs, batch 1.
- **Detector settings:** confidence 0.5, min mask area 100 px, RF-DETR input 624 px.
- **Measured through the pipeline's own path** (`vision.detect` → RF-DETR helper process).
- **Inference** is the helper's `model.predict`, between `torch.cuda.synchronize()` calls.
- **Total** is the whole `vision.detect` call.
- **Peak memory** is `nvidia-smi` above the idle baseline, CUDA context included, because the helper is a separate process.
- **Data:** [`raw/latency/`](raw/latency/) (per-frame CSV and summary).
- **The GPU was otherwise idle.**

**Where a frame goes (small):**

| Part | ms |
|---|---|
| Inference | 10.6 |
| Socket round trip to the helper | 1.9 |
| Mask cleaning | 1.2 |
| Decoding the helper's ~16 full-image masks in the perception | ~10.3 |

## Accuracy (item 2)

COCO evaluation with `pycocotools` 2.0.11 on full-resolution masks, all 81 test images, up to 100
detections per image (score ≥ 0.01).
- **Precision and recall:** at confidence 0.5, mask IoU ≥ 0.5, one-to-one matching per image and class.
- **Class mapping:** the model's class id is the index in its name list, checked by hand on a test image.
- **Dropped:** a nameless 8th output (id 7, always below score 0.06).

| Model | Precision | Recall | Mask mAP50 | Mask mAP50-95 | Box mAP50 | Box mAP50-95 |
|---|---|---|---|---|---|---|
| RF-DETR seg nano | 0.994 | 0.986 | 0.990 | 0.890 | 0.990 | 0.914 |
| RF-DETR seg small | 0.993 | 0.986 | 0.990 | 0.892 | 0.990 | 0.912 |
| RF-DETR seg medium | 0.995 | 0.988 | 0.990 | 0.892 | 0.990 | 0.913 |

### Table B — Mask AP50-95 per class (all 81 test images)

| Model | Bent tube | Round nut | Chamfer block | Tube slot | Nut slot | Block slot | Tray |
|---|---|---|---|---|---|---|---|
| RF-DETR seg nano | 0.908 | 0.900 | 0.963 | 0.784 | 0.815 | 0.861 | 0.998 |
| RF-DETR seg small | 0.909 | 0.896 | 0.959 | 0.794 | 0.825 | 0.861 | 0.998 |
| RF-DETR seg medium | 0.908 | 0.904 | 0.953 | 0.794 | 0.825 | 0.861 | 0.999 |
| Labelled instances | 177 | 102 | 71 | 461 | 91 | 48 | 60 |

Class names in the data: bent tube = Ihalig bojd kvadrat, round nut = Rund mutter, chamfer block =
Ratblock Chamfer, the slots = their "HOLE" classes, tray = bricka.

**Subsets** (mask mAP50 / mAP50-95):

| Model | Head-camera images, 640 × 480 (51) | Phone photos (30) |
|---|---|---|
| RF-DETR seg nano | 0.992 / 0.884 | 0.998 / 0.932 |
| RF-DETR seg small | 0.991 / 0.886 | 0.998 / 0.937 |
| RF-DETR seg medium | 0.991 / 0.885 | 1.000 / 0.944 |

The phone-photo subset has very few slot instances (e.g. 3 block slots), so its per-class values
(in [`raw/accuracy/`](raw/accuracy/)) are not reliable.

## Table C — Pipeline timing per segmentation model (item 3)

| Model | Tracking/part (ms) mean (median) | Detector per detection frame (ms) | Drift check/part | Registration/part (s) | Frame, tracking only (ms) mean (median) | Frames processed per second |
|---|---|---|---|---|---|---|
| RF-DETR seg nano | 17.7 (11.6) | 29.2 | not timed | 0.251 | 107.7 (72.4) | 7.9 |
| RF-DETR seg small | 17.9 (11.7) | 25.8 | not timed | 0.258 | 108.3 (72.4) | 7.8 |
| RF-DETR seg medium | 17.7 (11.6) | 26.4 | not timed | 0.244 | 107.4 (72.4) | 7.9 |
| nano, control run | 18.1 (11.7) | 29.1 | not timed | 0.255 | 110.0 (72.9) | 7.3 |

**Settings:**
- **Input:** the full pose estimator on the recorded `test_video.reindexed.bag` at 15 fps (like the head camera), on an isolated ROS domain.
- **Helper:** the Isaac FoundationPose helper with all three part classes, warmed up beforehand.
- **Perception:** confidence 0.5, detector every 5th frame.
- **Run length:** 3 min per model, ~1,500 frames each, with about 6 parts in view.

**How to read it:**
- **"Frames processed per second"** is the mean of the perception's status lines. Each processed frame updates every tracked part, so it is also the pose updates per second per part.
- **The tracking rate** from the median tracking-only frame is 13.8 frames/s.
- **The drift check** (mesh render vs mask IoU) is not timed by the pipeline, so its cell is empty.
- **The whole detection frame** isn't reported separately; only the detector's share is.

Logs: [`raw/pipeline_timing/`](raw/pipeline_timing/).

## Conclusions

1. **RF-DETR small has the best trade-off.** It is the fastest of the three (10.6 ms inference) and
   as accurate as the others: mask mAP50-95 differs by at most 0.002, and per class by at most 0.010.
2. **Nano is the slowest (+3.4 ms), not the fastest.** At 624 px its single attention window covers
   all 52 × 52 = 2,704 patches (about 4× the attention cost of small's four 26 × 26 windows), and
   otherwise it is the same network as small. Nano is designed for about 312 px.
3. **FoundationPose sets the pipeline speed, not segmentation.** All three models give ~7.9 processed
   frames/s: the detector runs every 5th frame, while tracking takes ~18 ms per part for about 6 parts.
4. **The slots are the weak classes** (0.78–0.86), not the parts (0.90–0.96) or the tray (0.998).
   Detection is near-perfect (mAP50 0.99); the losses are at the mask edges of small, thin slots,
   the tube slots most.
5. **Head-camera images score lower than phone photos** (0.885 vs 0.937). The head-camera number is
   the one that matters for the robot.
6. **Registration takes about 0.25 s per part.** The report's old processing-time table (1.3–1.5 s
   per part, YOLO26 small) comes from another setup and should be replaced.
7. **Half of a detector frame is not inference:** ~10 ms per frame goes to decoding masks, and
   the helper runs RF-DETR without its inference optimisation ("Model is not optimized for
   inference"). Both are easy places to speed up.

## Corrections to the report and the brief

- **The test set:** "81 test images at 640 × 480" is not right; only 51 are 640 × 480.
- **The RF-DETR row in the report** (P 0.997, R 0.987, mAP50 0.996, mAP50-95 0.884) is not these
  models. The new small reaches mask mAP50-95 0.892 (COCO) / 0.867 (old `eval_test.json`).
- **The old `eval_test.json`** files from the training script use `supervision`'s
  MeanAveragePrecision. Its mask mAP50-95 (0.867) is lower than the standard COCO evaluation's
  (0.890–0.892); box mAP50-95 agrees exactly. Use the COCO values above.
- **The YOLO26 parameter counts** in the report (2.6 M / 10.3 M) are the detection-only sizes;
  the segmentation models have **3.06 M / 11.44 M**.
- **The existing YOLO results** come from models with **6 classes**, trained on an older dataset
  version (KARIS v8, `tools/model_training/train_yolo.py` on `main`). They used a different test
  set and cannot be compared directly with these RF-DETR results.
- **Class ids:** RF-DETR has a nameless 8th output (id 7, score < 0.06). The pipeline's automatic
  class shift (`RFDETR_CLASS_OFFSET = "auto"`) would misread classes if the confidence were set
  below ~0.06.

## Not done yet

- **Item 4, pose stability:** static parts and tray, robot camera. Tools ready: [`tools/record_jitter.py`](tools/record_jitter.py)
  (σ x/y/z and rotation of the published poses) and [`tools/average_jitter.py`](tools/average_jitter.py)
  (effect of averaging over N poses).
- **Item 5, registration correctness and drift:** needs someone at the robot.
- **Item 6, accuracy against hand-measured positions:** needs someone at the robot.
- **YOLO on KARIS v11:** only if YOLO should be in the comparison. It needs an environment with
  Ultralytics and a PyTorch that supports the 5090 on the PC.

## Reproducibility

- **Code measured:** `vision.py`, `detectors.py` and `rfdetr_server.py` on the PC are identical to commit `1b7f387` (branch `perception-pipeline`).
- **Weights:** `rfdetr_seg_{nano,small,medium}.pth` = `~/runs/rfdetr_seg_*/checkpoint_best_total.pth` on the PC (md5 in [`raw/params_and_training.json`](raw/params_and_training.json)).
- **RF-DETR environment:** rfdetr 1.12.1, supervision 0.32.0, PyTorch 2.14.1 (the pipeline's `/opt/rfdetr-venv`).
- **Evaluation:** `pycocotools` 2.0.11, numpy 2.5.5.

**Files in [`raw/`](raw/):**

| Folder or file | Contents |
|---|---|
| `latency/` | per-frame CSV + summary JSON (Table A) |
| `accuracy/` | `accuracy_summary.json` (all values incl. AP50 per class, TP/FP/FN), `accuracy_per_class.csv` |
| `preds/` | raw predictions (bit-packed masks, ~17 MB; **not in git**, on the laptop and the PC only) |
| `test_gt/` | the test labels |
| `pipeline_timing/` | full log per model + `run.log` |
| `params_and_training.json` | parameter counts, training settings and times |

**Tools in [`tools/`](tools/):** `record_jitter.py` and `average_jitter.py` (pose stability, run in the
perception container), `test_average.py` (offline test of the pose averaging in `pose_average.py`).
