#!/usr/bin/env python3
"""FoundationPose jitter of a part that does not move.

Records /karis/object_poses for --seconds while the perception plays still photos
(player:=$KARIS_DIR/data, each photo a still camera view for player_still_s seconds), then reports
per still view how much the pose of each tracked part of --cls moves around its mean:
position (box centre) in mm, orientation in degrees, and frame-to-frame steps.

Run inside the perception container (source $KARIS_WS/karis_ros_env.sh first):
    python3 experiments/jitter/record_jitter.py --seconds 200 --cls "Ratblock Chamfer"
"""
import argparse
import time

import numpy as np
import rclpy
from karis_interfaces.msg import ObjectPoseArray
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=200.0)
ap.add_argument("--cls", default="Ratblock Chamfer")
ap.add_argument("--skip", type=float, default=5.0, help="s ignored after each new still view (registration)")
ap.add_argument("--jump_m", type=float, default=0.03, help="a jump this large = a new still view")
args = ap.parse_args()

rows = []   # (t, object_id, p[3], q[4], mode, fit_iou)


class Rec(Node):
    def __init__(self):
        super().__init__("karis_jitter_rec")
        self.create_subscription(ObjectPoseArray, "/karis/object_poses", self.cb, 10)

    def cb(self, m):
        t = time.monotonic()
        for o in m.objects:
            if o.class_name != args.cls or o.mode not in ("track", "register"):
                continue
            b = o.box_pose
            rows.append((t, o.object_id, np.array([b.position.x, b.position.y, b.position.z]),
                         np.array([b.orientation.x, b.orientation.y, b.orientation.z, b.orientation.w]),
                         o.mode, o.fit_iou))


rclpy.init()
n = Rec()
t_end = time.monotonic() + args.seconds
print(f"recording {args.cls} for {args.seconds:.0f} s ...", flush=True)
while time.monotonic() < t_end:
    rclpy.spin_once(n, timeout_sec=0.2)
n.destroy_node()
rclpy.shutdown()
print(f"{len(rows)} poses")

# split per object id into still views: a new view starts at a large jump or a long gap
by_id = {}
for r in rows:
    by_id.setdefault(r[1], []).append(r)
segments = []
for oid, rs in by_id.items():
    cur = [rs[0]]
    for a, b in zip(rs, rs[1:]):
        if np.linalg.norm(b[2] - a[2]) > args.jump_m or b[0] - a[0] > 3.0:
            segments.append((oid, cur))
            cur = []
        cur.append(b)
    segments.append((oid, cur))

all_p, all_a, all_dp, all_da = [], [], [], []
print(f"\n{'view':>4} {'object':<22} {'n':>4} {'dist m':>6} | pos dev mm: {'std':>5} {'p95':>5} {'max':>5}"
      f" | rot dev deg: {'std':>5} {'p95':>5} {'max':>5} | step: {'mm':>5} {'deg':>5} | iou")
for i, (oid, seg) in enumerate(segments):
    t0 = seg[0][0]
    seg = [r for r in seg if r[0] - t0 >= args.skip and r[4] == "track"]
    if len(seg) < 10:
        continue
    P = np.array([r[2] for r in seg])
    Q = R.from_quat(np.array([r[3] for r in seg]))
    mean_rot = Q.mean()
    dev_p = np.linalg.norm(P - P.mean(0), axis=1) * 1000
    dev_a = np.degrees((mean_rot.inv() * Q).magnitude())
    step_p = np.linalg.norm(np.diff(P, axis=0), axis=1) * 1000
    step_a = np.degrees((Q[:-1].inv() * Q[1:]).magnitude())
    iou = np.mean([r[5] for r in seg if r[5] >= 0] or [-1])
    print(f"{i:>4} {oid:<22} {len(seg):>4} {np.linalg.norm(P.mean(0)):>6.2f} |            "
          f"{dev_p.std():>5.2f} {np.percentile(dev_p, 95):>5.2f} {dev_p.max():>5.2f} |             "
          f"{dev_a.std():>5.2f} {np.percentile(dev_a, 95):>5.2f} {dev_a.max():>5.2f} |       "
          f"{np.median(step_p):>5.2f} {np.median(step_a):>5.2f} | {iou:.2f}")
    print(f"     per axis (camera frame) std mm: x {P[:, 0].std()*1000:.2f}  y {P[:, 1].std()*1000:.2f}"
          f"  z (depth) {P[:, 2].std()*1000:.2f}")
    all_p.append(dev_p); all_a.append(dev_a); all_dp.append(step_p); all_da.append(step_a)

if all_p:
    p, a = np.concatenate(all_p), np.concatenate(all_a)
    dp, da = np.concatenate(all_dp), np.concatenate(all_da)
    print(f"\nALL: distance from the mean pose: position median {np.median(p):.2f} mm, p95 {np.percentile(p, 95):.2f} mm, "
          f"max {p.max():.2f} mm; rotation median {np.median(a):.2f} deg, p95 {np.percentile(a, 95):.2f} deg, max {a.max():.2f} deg")
    print(f"     frame to frame: median {np.median(dp):.2f} mm / {np.median(da):.2f} deg, p95 "
          f"{np.percentile(dp, 95):.2f} mm / {np.percentile(da, 95):.2f} deg")
else:
    print("no still view with enough tracked poses")
