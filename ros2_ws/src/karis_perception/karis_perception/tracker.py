"""Per-frame pose tracking of all parts: detection, FoundationPose registration and tracking.

Parts are tracked from their previous pose every frame. Every REDETECT_EVERY frames the
detector runs: new parts are registered, parts whose silhouette IoU drops below
REREGISTER_IOU are registered again, and parts missed LOST_AFTER times are dropped.
Classes without a mesh (tray slots) only get a centre point. With a tray estimator
(tray_pose.TrayEstimator) the tray gets its pose from its plane, outline and slots, and the slots
on it get the tray's orientation.
"""
from __future__ import annotations

import concurrent.futures
import csv
import time
from collections import deque

import cv2
import numpy as np

from karis_perception import vision

# ------------------------------------------------------------ settings
TRACK_ITERATIONS = 1      # refinement iterations per tracked frame
REDETECT_EVERY = 5        # run the detector every N processed frames (1 = every frame)
REREGISTER_IOU = 0.2      # re-register a track if its silhouette IoU drops below this
                          # (hollow parts give ~0.4 even when correct)
LOST_AFTER = 3            # drop a track not seen in this many detections in a row
MATCH_PX = 40             # max distance [px] between a track and a detection to match
DRIFT_PX = 120            # unmatched detection this close to an unmatched track: same part, re-register
MAX_REGISTER_PER_DETECT = None   # registrations per detection frame after the first (None = all)
PARALLEL_CLASSES = False  # track parts of different classes at the same time (one thread per class);
                          # parts of one class always go one after another (they share an estimator)
HISTORY_FRAMES = 10_000  # frames of timing kept for the summary and timing.csv (older are dropped)
HISTORY_POSES = 30_000    # pose rows (one per part per frame) kept for the summary and poses.csv


def project(K, p):
    return np.array([K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]])


def track_pixel(trk, ests, K):
    """Pixel of the part's bounding-box centre at its current pose."""
    e = ests[trk["cls_name"]]
    c = (trk["pose"] @ e["from_origin"])[:3, 3]
    return project(K, c) if c[2] > 0 else np.array([-1e6, -1e6])


def rot_angle_deg(Ra, Rb):
    c = (np.trace(Ra @ Rb.T) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def draw_frame(rgb, tracks, slots, ests, K, fpu, info, tray=None, poses=None):
    """poses: track id -> pose to draw instead of the tracker's own (e.g. the averaged ones)."""
    poses = poses or {}
    vis = rgb.copy()
    if tray is not None and tray.pose is not None:
        vis = tray.draw(vis, K, vision.class_color(tray.cls_id or 0))
    for trk in tracks.values():
        e = ests[trk["cls_name"]]
        color = vision.class_color(trk["cls_id"])
        center_pose = poses.get(trk["id"], trk["pose"]) @ e["from_origin"]
        vis = fpu.draw_posed_3d_box(K, img=vis, ob_in_cam=center_pose, bbox=e["bbox"])
        vis = fpu.draw_xyz_axis(vis, ob_in_cam=center_pose, scale=0.6 * e["extent"], K=K,
                                thickness=2, transparency=0, is_input_rgb=True)
        u, v = track_pixel(trk, ests, K)
        cv2.putText(vis, trk["id"], (int(u) - 30, int(v) - int(0.5 * e["extent"] * K[0, 0]
                    / max(center_pose[2, 3], 1e-3)) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
    for s in slots:
        if s["centre"] is None:
            continue
        u, v = project(K, s["centre"])
        cv2.drawMarker(vis, (int(u), int(v)), vision.class_color(s["cls_id"]),
                       cv2.MARKER_CROSS, 10, 2)

    h = vis.shape[0]
    panel = np.full((h, 360, 3), 30, np.uint8)
    # info["T_base"]: 4x4 base_frame <- camera from TF (None = no robot model running)
    T_base, base = info.get("T_base"), info.get("base_frame") or "base"
    # Additional calibration transformation for visualization
    T_cal = info.get("T_cal")
    cal_name = info.get("cal_name") or "newcal"
    lines = [(f"frame {info['frame']}  t={info['t']:.2f}s", (255, 255, 255)),
             (f"{info['mode']}  {info['ms']:.0f} ms", (255, 255, 255))]
    if info.get("base_frame"):
        lines.append((f"{base}: " + ("from TF" if T_base is not None else "no TF (robot model not running)"),
                      (150, 255, 150) if T_base is not None else (255, 180, 80)))
    if info.get("pose_note"):
        lines.append((info["pose_note"], (255, 255, 160)))
    lines.append(("", None))
    rows = [(trk["id"], trk["cls_id"], poses.get(trk["id"], trk["pose"]), "") for trk in tracks.values()]
    if tray is not None and tray.pose is not None:
        how = (f"{tray.n_matched} slots matched" if tray.method == "slots" else "outline only, no layout")
        rows.insert(0, (f"{tray.cls_name}_1", tray.cls_id or 0, tray.pose, f"  ({how})"))
    for tid, cid, P, note in rows:
        t = P[:3, 3]
        r = vision.rot_to_rpy_deg(P[:3, :3])
        lines.append((tid + note, vision.class_color(cid)))
        lines.append((f"  cam xyz {t[0]:+.3f} {t[1]:+.3f} {t[2]:+.3f} m", (220, 220, 220)))
        lines.append((f"  cam rpy {r[0]:+.0f} {r[1]:+.0f} {r[2]:+.0f} deg", (220, 220, 220)))
        if T_base is not None:
            pb = T_base @ P
            tb, rb = pb[:3, 3], vision.rot_to_rpy_deg(pb[:3, :3])
            lines.append((f"  {base[:6]} xyz {tb[0]:+.3f} {tb[1]:+.3f} {tb[2]:+.3f} m", (150, 255, 150)))
            lines.append((f"  {base[:6]} rpy {rb[0]:+.0f} {rb[1]:+.0f} {rb[2]:+.0f} deg", (150, 255, 150)))
                # Additional calibration comparison
        if T_cal is not None:
            pc = T_cal @ P

            tc = pc[:3, 3]
            rc = vision.rot_to_rpy_deg(pc[:3, :3])

            lines.append((
                f"  {cal_name[:6]} xyz {tc[0]:+.3f} {tc[1]:+.3f} {tc[2]:+.3f} m",
                (255, 160, 255)
            ))

            lines.append((
                f"  {cal_name[:6]} rpy {rc[0]:+.0f} {rc[1]:+.0f} {rc[2]:+.0f} deg",
                (255, 160, 255)
            ))
    y = 20
    for text, col in lines:
        if y > h - 8:
            break
        if text:
            cv2.putText(panel, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv2.LINE_AA)
        y += 16
    return np.hstack([vis, panel])


class PoseTracker:
    """Detection + registration + tracking of every part, one frame at a time."""

    def __init__(self, model, ests, fpu, glctx, K, max_register=None, check=None, tray=None):
        """check(entry, pose, K, depth, mask, fpu, glctx) -> (iou, depth_err, mask); default
        isaac_backend.silhouette_check. tray: a tray_pose.TrayEstimator, or None (then the tray,
        if it has a mesh, goes through FoundationPose like the parts)."""
        self.model, self.ests, self.fpu, self.glctx, self.K = model, ests, fpu, glctx, K
        self.tray = tray
        if check is None:
            from karis_perception.isaac_backend import silhouette_check as check
        self.check = check
        self.max_register = max_register if max_register is not None else MAX_REGISTER_PER_DETECT
        for e in ests.values():           # box centre frame <- CAD frame, used every frame
            e.setdefault("from_origin", np.linalg.inv(e["to_origin"]))
        # bounded: the node runs for hours
        self.reg_times, self.det_times = deque(maxlen=HISTORY_FRAMES), deque(maxlen=HISTORY_FRAMES)
        self.track_times = deque(maxlen=HISTORY_POSES)
        self.pose_rows, self.time_rows = deque(maxlen=HISTORY_POSES), deque(maxlen=HISTORY_FRAMES)
        self.n_reregistered, self.n_dropped, self.n_new = 0, 0, 0
        self._pool = None         # threads for PARALLEL_CLASSES, made when first needed
        self.reset()

    def reset(self):
        """Forget all parts; the next frame detects and registers from scratch."""
        self.tracks, self.slots, self.counters = {}, [], {}
        self.last_dets = []       # detector output of the last detection frame (masks view)
        self.k = 0
        self.pending = False      # registrations left for the next frame
        if getattr(self, "tray", None) is not None:
            self.tray.pose, self.tray.matched_px, self.tray.slots, self.tray.missed = None, [], [], 0

    def _register(self, trk, det, depth, rgb):
        est = self.ests[trk["cls_name"]]["est"]
        vision.cuda_sync()
        t0 = time.perf_counter()
        pose = est.register(K=self.K, rgb=rgb, depth=depth, ob_mask=det["mask"],
                            iteration=vision.REG_ITERATIONS)
        vision.cuda_sync()
        ms = (time.perf_counter() - t0) * 1000
        self.reg_times.append(ms)
        trk["pose"] = np.asarray(pose, np.float64).reshape(4, 4)
        trk["state"] = est.pose_last.clone()
        trk["mode"] = "register"
        trk["conf"] = det.get("conf")
        trk["iou"] = None
        return ms

    def _on_tray(self, dets):
        """ids of the HOLE detections the tray estimator used (their centre lies on the tray)."""
        if self.tray is None or self.tray.pose is None or self.tray.last is None:
            return set()
        trays = [d for d in dets if d["cls_name"] == self.tray.cls_name]
        if not trays:
            return set()
        m = max(trays, key=lambda d: np.count_nonzero(d["mask"]))["mask"]
        return {id(d) for d in dets if " HOLE" in d["cls_name"]
                and m[int(round(d["center_px"][1])), int(round(d["center_px"][0]))]}

    def _closest(self, det, track_ids, max_px):
        """Nearest track of the same class among track_ids, within max_px."""
        c = np.array(det["center_px"])
        best, best_d = None, max_px
        for tid in track_ids:
            trk = self.tracks[tid]
            if trk["cls_name"] != det["cls_name"]:
                continue
            d = np.linalg.norm(track_pixel(trk, self.ests, self.K) - c)
            if d < best_d:
                best, best_d = tid, d
        return best

    def _new_track(self, det, depth, rgb):
        n = self.counters.get(det["cls_name"], 0) + 1
        self.counters[det["cls_name"]] = n
        tid = f"{det['cls_name']}_{n}"
        trk = {"id": tid, "cls_name": det["cls_name"], "cls_id": det["cls_id"], "missed": 0}
        ms = self._register(trk, det, depth, rgb)
        self.tracks[tid] = trk
        return ms

    def _track(self, trks, rgb, depth):
        """Track these parts one after another from their previous pose -> ms per part."""
        times = []
        for trk in trks:
            est = self.ests[trk["cls_name"]]["est"]
            est.pose_last = trk["state"]
            vision.cuda_sync()
            t0 = time.perf_counter()
            pose = est.track_one(rgb=rgb, depth=depth, K=self.K, iteration=TRACK_ITERATIONS)
            vision.cuda_sync()
            times.append((time.perf_counter() - t0) * 1000)
            trk["pose"] = np.asarray(pose, np.float64).reshape(4, 4)
            trk["state"] = est.pose_last.clone()
            trk["mode"] = "track"
        return times

    def _track_all(self, rgb, depth):
        """Track every part -> (ms per part, ms for all of them together)."""
        by_class = {}
        for trk in self.tracks.values():
            by_class.setdefault(trk["cls_name"], []).append(trk)
        if not PARALLEL_CLASSES or len(by_class) < 2:
            times = self._track(list(self.tracks.values()), rgb, depth)
            return times, sum(times)
        # one thread per class; the estimator (and its Isaac node) of a class is used by one thread
        if self._pool is None:
            self._pool = concurrent.futures.ThreadPoolExecutor(
                max_workers=max(2, len(self.ests)), thread_name_prefix="karis_track")
        t0 = time.perf_counter()
        jobs = [self._pool.submit(self._track, trks, rgb, depth) for trks in by_class.values()]
        concurrent.futures.wait(jobs)
        wall = (time.perf_counter() - t0) * 1000
        return [ms for job in jobs for ms in job.result()], wall

    def step(self, bgr, depth, frame_no, t_rec, force_detect=False):
        """Process one frame. Returns the timing dict (with 'mode')."""
        K, ests = self.K, self.ests
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        tm = {"frame": frame_no, "time_s": round(t_rec, 3), "det_ms": 0.0, "n_register": 0,
              "register_ms": 0.0, "n_track": 0, "track_ms": 0.0}

        # 1. track existing parts from their previous pose
        times, tm["track_ms"] = self._track_all(rgb, depth)
        self.track_times.extend(times)
        tm["n_track"] = len(times)

        # 2. detection frame: find new parts, check / repair existing tracks
        detect_now = force_detect or self.pending or self.k % REDETECT_EVERY == 0
        if detect_now:
            first = not self.tracks
            vision.cuda_sync()
            t0 = time.perf_counter()
            dets = vision.detect(self.model, bgr, depth=depth)
            vision.cuda_sync()
            tm["det_ms"] = (time.perf_counter() - t0) * 1000
            self.last_dets = dets
            self.det_times.append(tm["det_ms"])
            if self.tray is not None:
                t1 = time.perf_counter()
                self.tray.update(dets, depth, K)
                tm["tray_ms"] = (time.perf_counter() - t1) * 1000

            self.slots = []
            unmatched = set(self.tracks)
            new_dets, matched = [], []
            on_tray = self._on_tray(dets)
            for det in dets:
                if self.tray is not None and (det["cls_name"] == self.tray.cls_name
                                              or id(det) in on_tray):
                    continue          # the tray and its holes: from the tray estimator
                if det["cls_name"] not in ests:
                    self.slots.append({"cls_name": det["cls_name"], "cls_id": det["cls_id"],
                                       "conf": det.get("conf"),
                                       "centre": vision.centre_from_depth(det["mask"], depth, K)})
                    continue
                if np.count_nonzero(det["mask"] & (depth > 0)) < vision.MIN_VALID_DEPTH_PX:
                    continue
                best = self._closest(det, unmatched, MATCH_PX)
                if best is None:
                    new_dets.append(det)
                else:
                    unmatched.discard(best)
                    matched.append((best, det))

            # registrations: drifted and lost tracks first, then new parts
            todo = []
            for det in new_dets:
                drifted = self._closest(det, unmatched, DRIFT_PX)
                if drifted is not None:
                    unmatched.discard(drifted)
                    self.tracks[drifted]["missed"] = 0
                    todo.append((drifted, det))
                else:
                    todo.append((None, det))
            for tid, det in matched:
                trk = self.tracks[tid]
                trk["missed"] = 0
                trk["conf"] = det.get("conf")
                iou, _, _ = self.check(ests[trk["cls_name"]], trk["pose"], K, depth,
                                             det["mask"], self.fpu, self.glctx)
                trk["iou"] = iou
                if iou is not None and iou < REREGISTER_IOU:
                    todo.insert(0, (tid, det))
            todo.sort(key=lambda x: x[0] is None)

            limit = self.max_register if (self.max_register and not first) else len(todo)
            for tid, det in todo[:limit]:
                if tid is None:
                    tm["register_ms"] += self._new_track(det, depth, rgb)
                    self.n_new += 1
                else:
                    tm["register_ms"] += self._register(self.tracks[tid], det, depth, rgb)
                    self.n_reregistered += 1
                tm["n_register"] += 1
            self.pending = len(todo) > limit

            for tid in list(unmatched):
                self.tracks[tid]["missed"] += 1
                if self.tracks[tid]["missed"] >= LOST_AFTER:
                    del self.tracks[tid]
                    self.n_dropped += 1
        self.k += 1

        tm["frame_ms"] = tm["det_ms"] + tm["register_ms"] + tm["track_ms"]
        tm["mode"] = ("detect+register" if tm["n_register"] else
                      "detect+track" if detect_now else "track")
        self.time_rows.append(tm)

        for trk in self.tracks.values():
            P = trk["pose"]
            r = vision.rot_to_rpy_deg(P[:3, :3])
            q = vision.rot_to_quat_xyzw(P[:3, :3])
            self.pose_rows.append({
                "frame": frame_no, "time_s": round(t_rec, 3), "object_id": trk["id"],
                "class": trk["cls_name"], "mode": trk["mode"],
                "x_m": round(P[0, 3], 4), "y_m": round(P[1, 3], 4), "z_m": round(P[2, 3], 4),
                "roll_deg": round(r[0], 1), "pitch_deg": round(r[1], 1), "yaw_deg": round(r[2], 1),
                "qx": round(q[0], 5), "qy": round(q[1], 5), "qz": round(q[2], 5), "qw": round(q[3], 5),
                "_R": P[:3, :3].copy()})
        if self.tray is not None and self.tray.pose is not None:
            for oid, typ, mode, P in ([(f"{self.tray.cls_name}_1", self.tray.cls_name,
                                        self.tray.method, self.tray.pose)]
                                      + [(s["id"], s["type"], s["state"],
                                          s["pose"]) for s in self.tray.slots]):
                r = vision.rot_to_rpy_deg(P[:3, :3])
                q = vision.rot_to_quat_xyzw(P[:3, :3])
                row = {"frame": frame_no, "time_s": round(t_rec, 3), "object_id": oid, "class": typ,
                       "mode": mode, "x_m": round(P[0, 3], 4), "y_m": round(P[1, 3], 4),
                       "z_m": round(P[2, 3], 4), "roll_deg": round(r[0], 1), "pitch_deg": round(r[1], 1),
                       "yaw_deg": round(r[2], 1), "qx": round(q[0], 5), "qy": round(q[1], 5),
                       "qz": round(q[2], 5), "qw": round(q[3], 5)}
                if oid == f"{self.tray.cls_name}_1":
                    row["_R"] = P[:3, :3].copy()      # jitter summary: the tray only
                self.pose_rows.append(row)
        if detect_now:
            for i, s in enumerate(self.slots):
                if s["centre"] is not None:
                    self.pose_rows.append({
                        "frame": frame_no, "time_s": round(t_rec, 3),
                        "object_id": f"{s['cls_name']}_{i + 1}", "class": s["cls_name"],
                        "mode": "centre", "x_m": round(s["centre"][0], 4),
                        "y_m": round(s["centre"][1], 4), "z_m": round(s["centre"][2], 4)})
        return tm

    def draw(self, bgr, info, poses=None):
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        vis = draw_frame(rgb, self.tracks, self.slots, self.ests, self.K, self.fpu, info, self.tray, poses)
        return cv2.cvtColor(vis, cv2.COLOR_RGB2BGR)

    def save_csv(self, out_dir):
        p_fields = ["frame", "time_s", "object_id", "class", "mode", "x_m", "y_m", "z_m",
                    "roll_deg", "pitch_deg", "yaw_deg", "qx", "qy", "qz", "qw"]
        with open(out_dir / "poses.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=p_fields, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.pose_rows)
        t_fields = ["frame", "time_s", "mode", "det_ms", "n_register", "register_ms",
                    "n_track", "track_ms", "frame_ms"]
        with open(out_dir / "timing.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=t_fields, extrasaction="ignore")
            w.writeheader()
            for r in self.time_rows:
                w.writerow({k: (round(v, 1) if isinstance(v, float) and k != "time_s" else v)
                            for k, v in r.items()})

    def print_summary(self):
        def stat(vals):
            vals = [v for v in vals if v]
            return (f"mean {np.mean(vals):7.1f}  median {np.median(vals):7.1f}  "
                    f"min {np.min(vals):7.1f}  max {np.max(vals):7.1f}") if vals else "-"

        rows = self.time_rows
        track_frames = [r["frame_ms"] for r in rows if r["mode"] == "track"]
        last = "the last " if len(rows) == rows.maxlen else ""
        print(f"\nTiming over {last}{len(rows)} frames (ms, GPU-synchronised):")
        print(f"  Detector per detection frame {stat(self.det_times)}")
        print(f"  Register per object          {stat(self.reg_times)}   "
              f"({len(self.reg_times)} registrations)")
        print(f"  Track per object             {stat(self.track_times)}"
              + ("   (classes in parallel: these overlap)" if PARALLEL_CLASSES else ""))
        print(f"  Frame, tracking only         {stat(track_frames)}")
        print(f"  Frame, all                   {stat([r['frame_ms'] for r in rows])}")
        if track_frames:
            n_parts = np.median([r["n_track"] for r in rows if r["mode"] == "track"])
            print(f"  -> tracking rate: {1000 / np.median(track_frames):.1f} frames/s "
                  f"with {n_parts:.0f} parts")
        print(f"  Registrations: {self.n_new} new parts, {self.n_reregistered} re-registered "
              f"(lost or drifted); dropped {self.n_dropped} tracks")

        print("\nPose jitter per track (spread over all its frames; only meaningful if the "
              "camera and the part did not move):")
        print(f"  {'track':<26s} {'frames':>6s} {'pos std x/y/z [mm]':>22s} {'rot RMS [deg]':>14s}")
        by_track = {}
        for r in self.pose_rows:
            if "_R" in r:
                by_track.setdefault(r["object_id"], []).append(r)
        for tid, rs in by_track.items():
            xyz = np.array([[r["x_m"], r["y_m"], r["z_m"]] for r in rs]) * 1000
            Rs = [r["_R"] for r in rs]
            Rref = Rs[len(Rs) // 2]
            rot = np.sqrt(np.mean([rot_angle_deg(R, Rref) ** 2 for R in Rs]))
            sd = xyz.std(0)
            print(f"  {tid:<26s} {len(rs):>6d} {sd[0]:7.1f}{sd[1]:7.1f}{sd[2]:7.1f}     {rot:9.1f}")
