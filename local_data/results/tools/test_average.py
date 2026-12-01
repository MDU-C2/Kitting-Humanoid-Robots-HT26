#!/usr/bin/env python3
"""Test PoseAverager on recorded poses.

record (in the perception container; JSON on stdout):
    python3 - record --seconds 60 > poses.json          (piped in over ssh)
analyze (anywhere with numpy):
    python3 test_average.py analyze poses.json

analyze reports, per tracked part: the jitter of the raw and the averaged pose around the mean
of the whole (still) recording, and the response to an added movement (a 2 cm jump, a 10 deg turn,
and a slow 1 cm/s slide) built on top of the recorded jitter.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def record(seconds):
    import time
    import rclpy
    from karis_interfaces.msg import ObjectPoseArray
    from rclpy.node import Node
    out = []

    def mat(p):
        q, t = p.orientation, p.position
        x, y, z, w = q.x, q.y, q.z, q.w
        R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        return [R[0] + [t.x], R[1] + [t.y], R[2] + [t.z], [0, 0, 0, 1]]

    class Rec(Node):
        def __init__(self):
            super().__init__("karis_average_test_rec")
            self.create_subscription(ObjectPoseArray, "/karis/object_poses", self.cb, 10)

        def cb(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            for o in m.objects:
                if o.has_orientation and o.mode in ("track", "register") and o.fit_iou >= 0:
                    out.append({"t": t, "id": o.object_id, "mode": o.mode, "T": mat(o.pose)})

    rclpy.init()
    n = Rec()
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.2)
    print(json.dumps(out))


def analyze(path):
    sys.path.insert(0, HERE)
    from pose_average import PoseAverager, axis_deg, mean_rotation, rot_deg
    SYM = {"rund_mutter": 2}      # CAD z = the nut's axis
    rows = json.load(open(path))
    ids = sorted({r["id"] for r in rows})
    for oid in ids:
        rs = [r for r in rows if r["id"] == oid]
        if len(rs) < 50:
            continue
        T = np.array([r["t"] for r in rs])
        Ps = [np.array(r["T"]) for r in rs]
        modes = [r["mode"] for r in rs]
        rate = (len(T) - 1) / (T[-1] - T[0])
        ref = np.eye(4)
        ref[:3, 3] = np.mean([P[:3, 3] for P in Ps], 0)
        ref[:3, :3] = mean_rotation([P[:3, :3] for P in Ps])
        if oid.startswith("rund_mutter"):          # symmetric: reference axis = mean of the z axes
            from pose_average import frame_from_axis
            ref[:3, :3] = frame_from_axis(np.mean([P[:3, 2] for P in Ps], 0), Ps[0][:3, 0], 2)

        def stats(seq):
            dp = np.array([np.linalg.norm(P[:3, 3] - ref[:3, 3]) for P in seq]) * 1000
            da = np.array([_cmp(ref[:3, :3], P[:3, :3]) for P in seq])
            return (f"position p50 {np.median(dp):.2f} p95 {np.percentile(dp, 95):.2f} max {dp.max():.2f} mm | "
                    f"rotation p50 {np.median(da):.2f} p95 {np.percentile(da, 95):.2f} max {da.max():.2f} deg")

        sym = next((v for k, v in SYM.items() if oid.startswith(k)), None)
        if sym is not None:      # symmetric: compare the axis only
            rot_deg_ = rot_deg
            globals()["_cmp"] = lambda Ra, Rb: axis_deg(Ra[:, sym], Rb[:, sym])
        else:
            globals()["_cmp"] = rot_deg
        av = PoseAverager()
        out = [av.update(oid, P, m, sym_axis=sym) for P, m in zip(Ps, modes)]
        print(f"\n{oid}: {len(rs)} poses, {rate:.1f}/s, {sum(m != 'track' for m in modes)} registrations")
        print(f"  raw      : {stats(Ps[10:])}")
        print(f"  averaged : {stats(out[10:])}   (window resets: {av.resets})")
        spin = [np.degrees(np.arctan2(A[1, 0], A[0, 0])) for A in out[10:]]
        if sym is not None:
            print(f"  (symmetric around CAD {'xyz'[sym]}: rotation = axis direction only; "
                  f"output spin around it: p95 step {np.percentile(np.abs(np.diff(spin)), 95):.2f} deg)")


        # movement tests on top of the recorded jitter (the second half of the recording)
        base = Ps[len(Ps) // 2:]
        n = len(base)

        def run(offsets, label):
            av2 = PoseAverager()
            errs, lag = [], []
            for i, (P, D) in enumerate(zip(base, offsets)):
                Q = D @ P
                A = av2.update("x", Q, sym_axis=sym)
                truth = D @ ref
                errs.append((np.linalg.norm(A[:3, 3] - truth[:3, 3]) * 1000, _cmp(A[:3, :3], truth[:3, :3])))
                lag.append(av2.window("x"))
            e = np.array(errs)
            return e, lag, av2.resets

        k = n // 2
        # 1. a 2 cm jump
        D_jump = [np.eye(4) if i < k else _shift(0.02, 0, 0) for i in range(n)]
        e, lag, rs_ = run(D_jump, "jump")
        print(f"  2 cm jump : error 1 frame after {e[k, 0]:.1f} mm, 3 after {e[k+2, 0]:.1f} mm, "
              f"10 after {e[k+9, 0]:.2f} mm (window restarts at the jump: {lag[k]} pose)")
        # 2. a 10 deg turn
        D_turn = [np.eye(4) if i < k else _turn(10) for i in range(n)]
        e, lag, rs_ = run(D_turn, "turn")
        print(f"  10 deg turn: error 1 frame after {e[k, 1]:.1f} deg, 3 after {e[k+2, 1]:.1f} deg, "
              f"10 after {e[k+9, 1]:.2f} deg")
        # 3. a slow slide, 1 cm/s for 3 s, then still
        v = 0.01 / rate
        D_slide = [_shift(min(max(i - k, 0), int(3 * rate)) * v, 0, 0) for i in range(n)]
        e, lag, rs_ = run(D_slide, "slide")
        during = e[k:k + int(3 * rate), 0]
        print(f"  1 cm/s slide: lag while sliding median {np.median(during):.1f} max {during.max():.1f} mm "
              f"(raw jitter included), {rs_} resets; 1 s after it stops {e[min(k + int(4 * rate), n - 1), 0]:.2f} mm")


def _shift(x, y, z):
    D = np.eye(4)
    D[:3, 3] = [x, y, z]
    return D


def _turn(deg):
    a = np.radians(deg)
    D = np.eye(4)
    D[:3, :3] = [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    return D


if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(float(sys.argv[sys.argv.index("--seconds") + 1]) if "--seconds" in sys.argv else 60.0)
    else:
        analyze(sys.argv[2])
