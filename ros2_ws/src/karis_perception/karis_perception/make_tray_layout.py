"""Tray slot layout from the tray CAD (cutoutboard.stl, same model as assets/CAD/cutoutboard.usdc)
instead of saving it from the camera.

    ros2 run karis_perception make_tray_layout                # -> $KARIS_DIR/tray_layout.yaml (what perception uses)
    ros2 run karis_perception make_tray_layout --out <file>   # elsewhere, e.g. to compare first

Run it in the perception container. The tray estimator (tray_pose.py) fits the tray to this layout.

Tray frame (the same as a layout saved with /karis/save_tray_layout): origin = centre of the top
surface, z up out of the plate, x along the long side towards the row of 8 slits, y = z cross x.
CAD axes (STL, metres): x = short side, y = thickness, z = long side. Measured on the real tray:
tray x = -CAD z, tray y = -CAD x (a 180 degree turn), which matches within ~2 mm.

Holes are typed by their size; holes of other sizes are left out (listed when run).
"""
import argparse
import os
from pathlib import Path

import numpy as np
import trimesh
import yaml



def default_stl():
    """The installed copy of the tray CAD (share/karis_perception/meshes), else the source folder."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("karis_perception")) / "meshes" / "cutoutboard.stl"
        if p.exists():
            return p
    except Exception:
        pass
    return Path(__file__).resolve().parents[1] / "meshes" / "cutoutboard.stl"

# (type, short side, long side) in mm, matched within TOL_MM
HOLE_TYPES = [("Ihalig bojd kvadrat", 14.0, 42.0),
              ("Rund mutter", 22.0, 22.0),
              ("Ratblock Chamfer", 22.0, 54.0)]
TOL_MM = 1.5


def main():
    kd = Path(os.environ.get("KARIS_DIR", "."))
    ap = argparse.ArgumentParser(description="Tray slot layout (tray_layout.yaml) from the tray CAD.")
    ap.add_argument("--stl", default=str(default_stl()))
    ap.add_argument("--scale", type=float, default=1000.0, help="STL units -> mm (1000: metres)")
    ap.add_argument("--out", default=str(kd / "tray_layout.yaml"))
    a = ap.parse_args()

    m = trimesh.load(a.stl, force="mesh")
    m.apply_scale(a.scale)
    lo, hi = m.bounds
    sec = m.section(plane_origin=[0, (lo[1] + hi[1]) / 2, 0], plane_normal=[0, 1, 0])
    loops = [np.asarray(d)[:, [0, 2]] for d in sec.discrete]          # (CAD x, CAD z) in mm
    ext = [l.max(0) - l.min(0) for l in loops]
    oi = int(np.argmax([e[0] * e[1] for e in ext]))
    centre = (loops[oi].max(0) + loops[oi].min(0)) / 2
    plate = ext[oi]                                                    # (short, long) mm
    print(f"plate {plate[1]:.1f} x {plate[0]:.1f} x {hi[1] - lo[1]:.1f} mm, {len(loops) - 1} holes")

    slots, skipped = [], []
    for i, l in enumerate(loops):
        if i == oi:
            continue
        c = (l.max(0) + l.min(0)) / 2 - centre
        size = sorted(ext[i])                                          # (short, long)
        x, y = -c[1], -c[0]                                            # tray frame, mm
        typ = next((t for t, s, L in HOLE_TYPES
                    if abs(size[0] - s) < TOL_MM and abs(size[1] - L) < TOL_MM), None)
        if typ is None:
            skipped.append((x, y, size))
            continue
        slots.append((typ, x, y, size))
    # numbering per type: as seen with x up and y left, top row first, then left to right
    slots.sort(key=lambda s: (s[0], -round(s[1], 1), -s[2]))
    counts = {}
    for typ, x, y, size in slots:
        counts[typ] = counts.get(typ, 0) + 1
        print(f"  {typ} hole {counts[typ]:<3d} x {x:7.1f}  y {y:7.1f} mm   ({size[0]:.0f} x {size[1]:.0f} mm)")
    for x, y, size in skipped:
        print(f"  (left out: hole {size[0]:.0f} x {size[1]:.0f} mm at x {x:.1f}, y {y:.1f}: no detector class)")

    rows = [{"type": t, "x": round(float(x) / 1000, 4), "y": round(float(y) / 1000, 4)}
            for t, x, y, _ in slots]
    Path(a.out).write_text(
        "# Tray slot layout from the tray CAD (ros2 run karis_perception make_tray_layout,\n"
        f"# {Path(a.stl).name}). Tray frame: origin = centre of the top surface, z up, x along the\n"
        "# long side towards the row of 8 slits, y = z cross x; metres.\n"
        + yaml.safe_dump({"class": "bricka", "source": f"CAD {Path(a.stl).name}",
                          "size": [round(float(plate[1]) / 1000, 4), round(float(plate[0]) / 1000, 4)],
                          "slots": rows}, sort_keys=False, allow_unicode=True))
    print(f"\nwrote {len(rows)} slots to {a.out}")


if __name__ == "__main__":
    main()
