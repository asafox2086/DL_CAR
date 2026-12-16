"""Offline, unscaled registration. All input and residual lengths are millimetres."""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np

HEADER = "arm_x_mm,arm_y_mm,arm_z_mm,base_x_mm,base_y_mm,base_z_mm".split(",")


def fit(arm, base):
    x, y = np.asarray(arm, dtype=float), np.asarray(base, dtype=float)
    if x.ndim != 2 or x.shape != y.shape or x.shape[1] != 3 or len(x) < 3:
        raise ValueError("Expect at least three paired 3D points")
    if not (np.isfinite(x).all() and np.isfinite(y).all()):
        raise ValueError("Every coordinate must be finite")
    a, b = x.mean(0), y.mean(0)
    xx, yy = x-a, y-b
    for points in (xx, yy):
        sv = np.linalg.svd(points, compute_uv=False)
        if sv[0] <= 1e-10 or sv[1] <= sv[0]*1e-6:
            raise ValueError("Coincident or nearly collinear landmarks")
    u, s, vt = np.linalg.svd(xx.T @ yy)
    if s[1] <= s[0]*1e-12:
        raise ValueError("Degenerate correspondences")
    sign = 1 if np.linalg.det(vt.T @ u.T) > 0 else -1
    r = vt.T @ np.diag([1, 1, sign]) @ u.T
    t = b - r @ a
    distances = np.linalg.norm(x @ r.T + t - y, axis=1)
    # URDF fixed-axis roll, pitch, yaw: Rz(yaw) Ry(pitch) Rx(roll).
    cp = math.hypot(r[0, 0], r[1, 0])
    pitch = math.atan2(-r[2, 0], cp)
    if cp > 1e-10:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return dict(purpose="offline draft", equation="base_link_mm = R @ arm_mm + xyz_mm",
                count=len(x), xyz_mm=t.tolist(), xyz_m=(t/1000).tolist(),
                rpy_rad=[roll, pitch, yaw], R=r.tolist(),
                residual_mm=distances.tolist(), rms_mm=float(np.sqrt(np.mean(distances**2))),
                max_mm=float(distances.max()), worst_row_1based=int(distances.argmax())+1)


def read_points(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rd = csv.reader(stream)
        if next(rd, []) != HEADER:
            raise ValueError("Required header: " + ",".join(HEADER))
        rows = []
        for i, fields in enumerate(rd, 2):
            if len(fields) != 6:
                raise ValueError(f"Expected six coordinates at line {i}")
            rows.append(list(map(float, fields)))
    if not rows:
        raise ValueError("No point pairs")
    data = np.array(rows)
    return fit(data[:, :3], data[:, 3:])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("csv", type=Path)
    args = cli.parse_args()
    try:
        with np.errstate(all="raise"):
            print(json.dumps(read_points(args.csv), indent=2, allow_nan=False))
    except (ValueError, OSError, ArithmeticError, np.linalg.LinAlgError, csv.Error) as exc:
        cli.error(str(exc))
