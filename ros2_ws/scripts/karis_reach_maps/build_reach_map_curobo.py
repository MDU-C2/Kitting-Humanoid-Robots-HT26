"""KARIS_REACH_V1 map builder: fine reachability map (2 cm, 5 deg) with cuRobo v2 IK
(offline, GPU; no robot, no ROS). Runs in the g1_curobo_v2 container on the
Eskilstuna PC (needs /workspace/scripts g1_joints.py + g1_planner.py and the
validated config), e.g.
  source /workspace/env.sh; python build_reach_map_curobo.py right /tmp/fine_right.csv
then on any PC:
  python3 karis_reach.py compact /tmp/fine_right.csv karis_reach_maps/ratblock_right.csv
Rebuild when the grasp offsets (test4 DEFAULT_PICK_OFFSETS_M) or the URDF change.

Same grasp geometry, grid and acceptance rule as reach_map.py (MoveIt/KDL):
pre-grasp wrist pose from test4.py, IK at grasp height AND 10 cm above,
self-collision checked, >= 0.05 rad from every URDF joint limit.
Other arm at 2_arm_ready, waist/legs 0 (same as the planner's offline setup).
Usage: python build_reach_map_curobo.py ARM OUT.csv
"""
import csv
import math
import sys
import xml.etree.ElementTree as ET

import torch

sys.path.insert(0, '/workspace/scripts')
from g1_joints import ARM_READY, arm_joints  # noqa: E402
from g1_planner import G1ArmPlanner  # noqa: E402
from curobo.types import GoalToolPose  # noqa: E402

ARM, OUT = sys.argv[1], sys.argv[2]
OFFS = {'right': (0.245, -0.032, 0.088), 'left': (0.233, 0.0225, 0.085)}
BASE_Q = {'right': (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)),
          'left': (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))}
TABLE_Z = -0.03
URDF = '/workspace/assets/g1_description/urdf/g1_29dof_with_inspire_hand_ftp.urdf'
LIM = {}
for j in ET.parse(URDF).getroot().iter('joint'):
    lim = j.find('limit')
    if lim is not None and j.get('name') in arm_joints(ARM):
        LIM[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))

P = G1ArmPlanner(ARM, locked=ARM_READY, warmup=False, num_ik_seeds=64)
ik = P.planner.ik_solver
names = P.joint_names
start = P._state({n: ARM_READY[n] for n in names})


def quat_xyzw(theta):
    half = math.radians(theta) / 2.0
    c, t = math.cos(half), math.sin(half)
    x, y, z, w = BASE_Q[ARM]
    return (c*x - t*y, t*x + c*y, c*z + t*w, c*w - t*z)


def solve(xyz, q):
    x, y, z, w = q
    goal = GoalToolPose(
        tool_frames=[P.tool],
        position=torch.tensor([[[[list(xyz)]]]], device='cuda', dtype=torch.float32),
        quaternion=torch.tensor([[[[[w, x, y, z]]]]], device='cuda', dtype=torch.float32))
    res = ik.solve_pose(goal, current_state=start, return_seeds=16)
    ok = res.success.reshape(-1).detach().cpu()
    jn = list(res.js_solution.joint_names)
    full = res.js_solution.position.reshape(-1, len(jn)).detach().cpu()
    sol = full[:, [jn.index(n) for n in names]]
    best = None
    for k in range(min(len(ok), sol.shape[0])):
        if not bool(ok[k]):
            continue
        m = min(min(float(sol[k, i]) - LIM[n][0], LIM[n][1] - float(sol[k, i]))
                for i, n in enumerate(names))
        if best is None or m > best:
            best = m
    return best


back, side, height = OFFS[ARM]
xs = [round(0.24 + 0.02 * i, 2) for i in range(17)]     # 0.24 .. 0.56
ys = [round(-0.32 + 0.02 * i, 2) for i in range(33)]    # -0.32 .. 0.32
with open(OUT, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['arm', 'x', 'y', 'theta', 'ok_grasp', 'ok_above', 'margin'])
    for x in xs:
        for y in ys:
            for th in range(-180, 180, 5):
                a = math.radians(th)
                wx = x - back*math.cos(a) - side*math.sin(a)
                wy = y - back*math.sin(a) + side*math.cos(a)
                q = quat_xyzw(th)
                m1 = solve((wx, wy, TABLE_Z + height), q)
                ok1 = m1 is not None and m1 >= 0.05
                m2 = solve((wx, wy, TABLE_Z + height + 0.10), q) if ok1 else None
                ok2 = m2 is not None and m2 >= 0.05
                m = min(v for v in (m1, m2) if v is not None) if (m1 is not None) else -1
                w.writerow([ARM, x, y, th, int(ok1), int(ok2), round(m, 3)])
        f.flush()
        print('done x', x, flush=True)
