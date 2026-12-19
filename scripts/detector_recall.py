import csv
import math
from pathlib import Path

import numpy as np

from latency_analysis import read_bag

BIN_M = 5.0
EDGES = np.arange(0.0, 85.0, BIN_M)
GROUPS = {
    "car_clear_50": [("../bags_weather", "CCRs_50_flat")],
    "car_fog": [("../bags_weather", "CCRs_50_flat_fog")],
    "car_night": [("../bags_weather", "CCRs_50_flat_night")],
    "car_rain": [("../bags_weather", "CCRs_50_flat_rain")],
    "car_low_sun": [("../bags_weather", "CCRs_50_flat_low_sun")],
    "child_clear_20": [("../bags_ped", "PED_cross_20")],
    "child_clear_30": [("../bags_ped", "PED_cross_30")],
    "child_clear_40": [("../bags_ped", "PED_cross_40")],
    "child_clear_60": [("../bags_ped", "PED_cross_60")],
    "child_fog_30": [("../bags_weather", "PED_cross_30_fog")],
    "child_night_30": [("../bags_weather", "PED_cross_30_night")],
    "child_rain_30": [("../bags_weather", "PED_cross_30_rain")],
    "child_low_sun_30": [("../bags_weather", "PED_cross_30_low_sun")],
}
EMPTY = {"empty_clear": "FP_none_flat", "empty_fog": "FP_none_flat_fog", "empty_night": "FP_none_flat_night",
         "empty_rain": "FP_none_flat_rain", "empty_low_sun": "FP_none_flat_low_sun"}
SPEED_KMH = {"child_clear_20": 20, "child_clear_30": 30, "child_clear_40": 40, "child_clear_60": 60,
             "car_clear_50": 50}


def r_need_m(kmh: float) -> float:
    v = kmh / 3.6
    return v * v / (2 * 4.05) + 0.6 * v + 3.0


def frames(bag_dir: Path) -> np.ndarray:
    # one row per camera frame: true gap, 2d box count, fused object count
    bag = read_bag(str(next(bag_dir.iterdir())))
    gt_t = np.array([t for t, _ in bag["/ground_truth/gap"]])
    gap_m = np.array([m.data for _, m in bag["/ground_truth/gap"]])
    rows = []
    for (_, d2), (_, d3) in zip(bag["/aeb/detections_2d"], bag["/aeb/objects_3d"]):
        stamp_s = d2.header.stamp.sec + d2.header.stamp.nanosec * 1e-9
        i = int(np.argmin(np.abs(gt_t - stamp_s)))
        if abs(gt_t[i] - stamp_s) < 0.06:
            rows.append((gap_m[i], len(d2.detections), len(d3.detections)))
    return np.array(rows).reshape(-1, 3)


def binned(rows: np.ndarray) -> list[tuple[float, int, float, float]]:
    out = []
    for lo in EDGES[:-1]:
        in_bin = rows[(rows[:, 0] >= lo) & (rows[:, 0] < lo + BIN_M)]
        if len(in_bin):
            out.append((lo, len(in_bin), float((in_bin[:, 1] > 0).mean()), float((in_bin[:, 2] > 0).mean())))
    return out


if __name__ == "__main__":
    out_rows = []
    for name, srcs in GROUPS.items():
        rows = np.vstack([frames(b) for root, scene in srcs for b in sorted(Path(root).glob(f"{scene}-*"))])
        rows = rows[rows[:, 0] > 0.0]
        table = binned(rows)
        need = r_need_m(SPEED_KMH[name]) if name in SPEED_KMH else None
        print(f"\n{name}" + (f"   r_need {need:.1f} m" if need else ""))
        print("  gap bin    frames   2d box   fused")
        for lo, n, rec2d, rec3d in table:
            flag = "  <- needed" if need is not None and need - BIN_M < lo + 0.01 and lo < need + 10 and lo + BIN_M > need else ""
            print(f"  {lo:3.0f}-{lo + BIN_M:3.0f} m  {n:6d}   {rec2d:5.2f}   {rec3d:5.2f}{flag}")
            out_rows.append((name, lo, n, rec2d, rec3d))
    print("\nempty road, frames with any detection")
    for name, scene in EMPTY.items():
        allrows = np.vstack([frames(b) for b in sorted(Path("../bags_weather").glob(f"{scene}-*"))])
        print(f"  {name:14s} {len(allrows):5d} frames, 2d {np.mean(allrows[:, 1] > 0) * 100:.2f} %, fused {np.mean(allrows[:, 2] > 0) * 100:.2f} %")
    with open("../benchmarks/detector_recall.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["group", "gap_lo_m", "frames", "recall_2d", "recall_fused"])
        w.writerows([(g, lo, n, f"{a:.3f}", f"{b:.3f}") for g, lo, n, a, b in out_rows])
