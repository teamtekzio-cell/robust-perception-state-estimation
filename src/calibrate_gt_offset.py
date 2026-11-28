"""
calibrate_gt_offset.py - Find where Gazebo's model point sits relative to the robot's
turning centre, using a spin-on-the-spot run (Session 10).

While spinning in place:   p_model(t) = c + R(theta(t)) @ b
  c = turning centre (fixed), b = offset of the model point in the robot's own frame.
Both are found with linear least squares and b is saved for analyze_ros_run.py.

Usage:  python src/calibrate_gt_offset.py experiments/results/session10_run3.csv
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "experiments" / "configs" / "gt_offset.json"


def main(csv_path):
    d = pd.read_csv(csv_path)
    th = d.gt_theta.to_numpy()
    c, s = np.cos(th), np.sin(th)
    n = len(d)

    # Unknowns [cx, cy, bx, by]; two equations (x and y) per row
    A = np.zeros((2 * n, 4))
    z = np.zeros(2 * n)
    A[0::2, 0] = 1; A[0::2, 2] = c; A[0::2, 3] = -s; z[0::2] = d.gt_x
    A[1::2, 1] = 1; A[1::2, 2] = s; A[1::2, 3] = c;  z[1::2] = d.gt_y
    sol, *_ = np.linalg.lstsq(A, z, rcond=None)
    cx, cy, bx, by = sol
    resid = z - A @ sol
    rms_mm = 1000 * np.sqrt(np.mean(resid ** 2))
    turned = np.degrees(np.ptp(np.unwrap(th)))

    print(f"Rows: {n} | robot turned {turned:.0f} deg in total")
    print(f"Turning centre (world): x={cx:.4f} m, y={cy:.4f} m")
    print(f"Offset b (robot frame): bx={bx*100:.2f} cm, by={by*100:.2f} cm, "
          f"size={np.hypot(bx, by)*100:.2f} cm")
    print(f"Fit residual (RMS): {rms_mm:.2f} mm")

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"bx": bx, "by": by, "residual_rms_mm": rms_mm,
                               "source": Path(csv_path).name}, indent=2))
    print(f"Saved {OUT}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Usage: python src/calibrate_gt_offset.py <spin_run.csv>")
    main(sys.argv[1])