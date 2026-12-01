#!/usr/bin/env python3
"""How much does averaging the last N poses reduce FoundationPose jitter on a still part?

Records /karis/object_poses for --seconds, then for each N: the moving average of the last N
tracked poses (position: mean of the box centres, orientation: rotation mean) compared with the
mean pose over the whole recording. Also an exponential moving average (EMA) for a few alphas.
The delay is how long the average lags behind when the part moves (about half the window).

Run inside the perception container, e.g. piped from another computer:
    ssh pc "docker exec -i karis_perception bash -c 'source \\$KARIS_WS/karis_ros_env.sh; python3 - --cls \\"Ratblock Chamfer\\"'" < average_jitter.py
"""
import argparse
import time

import numpy as np
import rclpy
from karis_interfaces.msg import ObjectPoseArray
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=60.0)
ap.add_argument("--cls", default="Ratblock Chamfer")
ap.add_argument("--windows", default="1,3,5,10,20,30")
ap.add_argument("--alphas", default="0.5,0.3,0.2,0.1")
args = ap.parse_args()

rows = {}   # object_id -> list of (t, p, q)


class Rec(Node):
    def __init__(self):
        super().__init__("karis_average_rec")
        self.create_subscription(ObjectPoseArray, "/karis/object_poses", self.cb, 10)

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for o in m.objects:
            if o.class_name == args.cls and o.mode == "track":
                b = o.box_pose
                rows.setdefault(o.object_id, []).append(
                    (t, np.array([b.position.x, b.position.y, b.position.z]),
                     np.array([b.orientation.x, b.orientation.y, b.orientation.z, b.orientation.w])))


rclpy.init()
n = Rec()
t_end = time.monotonic() + args.seconds
print(f"recording {args.cls} for {args.seconds:.0f} s ...", flush=True)
while time.monotonic() < t_end:
    rclpy.spin_once(n, timeout_sec=0.2)
n.destroy_node()
rclpy.shutdown()
if not rows:
    raise SystemExit(f"no tracked {args.cls}")
oid, rs = max(rows.items(), key=lambda kv: len(kv[1]))
T = np.array([r[0] for r in rs])
P = np.array([r[1] for r in rs])
Q = R.from_quat(np.array([r[2] for r in rs]))
rate = (len(T) - 1) / (T[-1] - T[0])
p_ref, q_ref = P.mean(0), Q.mean()
print(f"{oid}: {len(T)} poses, {rate:.1f} poses/s, distance {np.linalg.norm(p_ref):.2f} m\n")


def report(label, Pa, Qa, delay_s):
    dp = np.linalg.norm(Pa - p_ref, axis=1) * 1000
    da = np.degrees((q_ref.inv() * Qa).magnitude())
    print(f"{label:<14} delay ~{delay_s*1000:4.0f} ms | position mm: median {np.median(dp):4.2f}  p95 {np.percentile(dp, 95):4.2f}"
          f"  max {dp.max():4.2f} | rotation deg: median {np.median(da):4.2f}  p95 {np.percentile(da, 95):4.2f}  max {da.max():4.2f}")


for w in [int(x) for x in args.windows.split(",")]:
    if w > len(T) // 3:
        continue
    Pa = np.array([P[i - w + 1:i + 1].mean(0) for i in range(w - 1, len(T))])
    Qa = R.concatenate([Q[i - w + 1:i + 1].mean() for i in range(w - 1, len(T))])
    report(f"last {w:>2} poses", Pa, Qa, (w - 1) / 2 / rate)

for a in [float(x) for x in args.alphas.split(",")]:
    pe, qe = P[0].copy(), Q[0]
    Pa, Qs = [], []
    for i in range(len(T)):
        pe = (1 - a) * pe + a * P[i]
        qe = R.from_rotvec(np.zeros(3)) * qe if i == 0 else qe * R.from_rotvec(a * (qe.inv() * Q[i]).as_rotvec())
        Pa.append(pe.copy()); Qs.append(qe)
    skip = int(3 / a)   # let it settle
    report(f"EMA alpha {a:.1f}", np.array(Pa[skip:]), R.concatenate(Qs[skip:]), (1 - a) / a / rate)
