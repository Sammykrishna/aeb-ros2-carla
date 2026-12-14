import csv
import math
import sys
from pathlib import Path

import numpy as np

from latency_analysis import read_bag
from aeb_controller.state_machine import BRAKING, AebParams, AebStateMachine, lead_range_m, path_curvature_1pm
from aeb_controller.tracking import RangeTracker

SCENES = ["CURVE_stop_40", "CURVE_stop_50", "FP_curve_left", "FP_curve_right"]
SCALES = [0.0, 0.75, 0.8, 0.85, 0.9, 0.95, 1.0, 1.05, 1.1, 1.15, 1.2, 1.25]


def load(bag_dir: Path) -> dict:
    bag = read_bag(str(next(bag_dir.iterdir())))
    return dict(
        objects=[(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                  np.array([[d.bbox.center.position.x, d.bbox.center.position.y] for d in m.detections]).reshape(-1, 2))
                 for t, m in bag["/aeb/objects_3d"]],
        odom=[(t, math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), m.twist.twist.angular.z)
              for t, m in bag["/ego/odom"]],
        ticks=np.array([t for t, _ in bag["/aeb/brake_cmd"]]),
        gap=(np.array([t for t, _ in bag["/ground_truth/gap"]]), np.array([m.data for _, m in bag["/ground_truth/gap"]])))


def first_brake_gap_m(run: dict, scale: float) -> float | None:
    tracker, sm = RangeTracker(), AebStateMachine(AebParams())
    i, j, speed_mps, yaw_rps = 0, 0, 0.0, 0.0
    for now_s in run["ticks"]:
        while j < len(run["odom"]) and run["odom"][j][0] <= now_s:
            _, speed_mps, yaw_rps = run["odom"][j]
            j += 1
        while i < len(run["objects"]) and run["objects"][i][0] <= now_s:
            _, stamp_s, pts_xy_m = run["objects"][i]
            range_m = lead_range_m(pts_xy_m, curvature_1pm=scale * path_curvature_1pm(yaw_rps, speed_mps))
            if range_m is not None:
                tracker.update(stamp_s, range_m)
            i += 1
        estimate = tracker.estimate(now_s)
        range_m, closing_mps, accel_mps2 = estimate if estimate else (None, 0.0, 0.0)
        state, brake, _, _ = sm.step(now_s, speed_mps, range_m, closing_mps, float(np.clip(accel_mps2, 0.0, 10.0)))
        if state in BRAKING and brake > 0:
            return float(np.interp(now_s, *run["gap"]))
    return None


if __name__ == "__main__":
    bags = Path(sys.argv[1] if len(sys.argv) > 1 else "bags_path")
    rows = []
    for scene in SCENES:
        for bag in sorted(bags.glob(f"{scene}-*"), key=lambda p: int(p.name.rsplit("-", 1)[1])):
            run = load(bag)
            rows.append((scene, int(bag.name.rsplit("-", 1)[1]), *(first_brake_gap_m(run, s) for s in SCALES)))
    with open("benchmarks/path_replay.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["scene", "seed"] + [f"first_brake_m_scale_{s}" for s in SCALES])
        writer.writerows([(a, b, *(None if v is None else round(v, 2) for v in vals)) for a, b, *vals in rows])
    ref_k = SCALES.index(1.0)
    print("scale   " + "  ".join(f"{name:>16s}" for name in SCENES))
    for k, scale in enumerate(SCALES):
        cells = []
        for scene in SCENES:
            sub = [r for r in rows if r[0] == scene]
            gaps = np.array([r[2 + k] if r[2 + k] is not None else np.nan for r in sub])
            ref = np.array([r[2 + ref_k] if r[2 + ref_k] is not None else np.nan for r in sub])
            if scene.startswith("FP"):
                cells.append(f"false brakes {int((~np.isnan(gaps)).sum()):2d}")
            else:
                shift = np.nanmax(np.abs(gaps - ref)) if not np.isnan(gaps).all() else float("nan")
                cells.append(f"no brake {int(np.isnan(gaps).sum()):2d}, shift {shift:4.1f}")
        print(f"{scale:5.2f}   " + "  ".join(f"{c:>16s}" for c in cells))
