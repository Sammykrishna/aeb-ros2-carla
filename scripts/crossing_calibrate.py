import itertools
import math
from pathlib import Path

import numpy as np

from latency_analysis import read_bag
from aeb_controller.state_machine import crossing_range_m
from aeb_controller.tracking import ObjectTracks

STILL = [("../bags_ground_cov", s) for s in ("FP_ped_side", "FP_between_cars")] + [("../bags_ground", "FP_adjacent_flat")]
QUIET = [("../bags_ground_cov", s) for s in ("FP_ped_side", "FP_between_cars", "FP_cutin_faster")] + \
        [("../bags_ground", s) for s in ("FP_none_flat", "FP_adjacent_flat", "FP_follow_flat")]
CROSSING = [("../bags_ground_cov", s) for s in ("PED_cross_30", "PED_cross_40", "PED_cross_60")]
SPANS_S, SPEEDS_MPS, SAMPLES = [0.2, 0.3], [0.5, 0.7], [3, 4, 6]
CHILD_MPS = 5 / 3.6


def load(bag_dir: Path) -> dict:
    bag = read_bag(str(next(bag_dir.iterdir())))
    return dict(
        objects=[(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                  np.array([[d.bbox.center.position.x, d.bbox.center.position.y] for d in m.detections]).reshape(-1, 2))
                 for t, m in bag["/aeb/objects_3d"]],
        odom=[(t, math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)) for t, m in bag["/ego/odom"]],
        ticks=np.array([t for t, _ in bag["/aeb/brake_cmd"]]))


def replay(run: dict, span_s: float, min_speed_mps: float, max_range_m: float = np.inf, samples: int = 6) -> list[tuple[float, float, np.ndarray]]:
    tracks = ObjectTracks(min_span_s=span_s, min_samples=samples)
    out, i, j, speed_mps = [], 0, 0, 0.0
    for now_s in run["ticks"]:
        while j < len(run["odom"]) and run["odom"][j][0] <= now_s:
            speed_mps, j = run["odom"][j][1], j + 1
        while i < len(run["objects"]) and run["objects"][i][0] <= now_s:
            tracks.update(run["objects"][i][1], run["objects"][i][2])
            i += 1
        est = tracks.estimates(now_s)
        threat = crossing_range_m(est, speed_mps, min_lateral_speed_mps=min_speed_mps,
                                  near_range_m=max_range_m, max_range_m=max_range_m)
        out.append((now_s, threat[0] if threat else float("nan"), est))
    return out


def x_max_m(still: list[dict], span_s: float, min_speed_mps: float, samples: int, bin_m: float = 5.0) -> float:
    rows = np.vstack([est for run in still for _, _, est in replay(run, span_s, min_speed_mps, samples=samples) if len(est)])
    edges = np.arange(10.0, 80.0 + bin_m, bin_m)
    for lo, hi in zip(edges[:-1], edges[1:]):
        in_bin = np.abs(rows[(rows[:, 0] >= lo) & (rows[:, 0] < hi), 3])
        if len(in_bin) and np.percentile(in_bin, 99) >= min_speed_mps:
            return float(lo)
    return float(edges[-1])


if __name__ == "__main__":
    still = [load(b) for root, scene in STILL for b in sorted(Path(root).glob(f"{scene}-*"))]
    quiet = [load(b) for root, scene in QUIET for b in sorted(Path(root).glob(f"{scene}-*"))]
    crossing = {scene: [load(b) for b in sorted(Path(root).glob(f"{scene}-*"))] for root, scene in CROSSING}
    print(f"{len(still)} still recordings, {len(quiet)} quiet recordings; child true lateral speed {CHILD_MPS:.2f} m/s")
    print("span samples speed  x_max  quiet runs flagged | per crossing scene: first threat range (runs with none), median child lateral speed in the first 0.5 s")
    for span_s, samples, speed in itertools.product(SPANS_S, SAMPLES, SPEEDS_MPS):
        x_max = x_max_m(still, span_s, speed, samples)
        flagged = sum(any(not math.isnan(r) for _, r, _ in replay(run, span_s, speed, x_max, samples)) for run in quiet)
        cells = []
        for scene, runs in crossing.items():
            firsts, speeds = [], []
            for run in runs:
                log = replay(run, span_s, speed, x_max, samples)
                hit = [r for _, r, _ in log if not math.isnan(r)]
                firsts.append(hit[0] if hit else float("nan"))
                valid = [(t, est) for t, _, est in log if len(est)]
                speeds.append(np.median([abs(e[np.argmin(e[:, 0]), 3]) for t, e in valid if t - valid[0][0] <= 0.5]))
            cells.append(f"{np.nanmedian(firsts):5.1f} m ({int(np.isnan(firsts).sum())}), {np.median(speeds):.2f} m/s")
        print(f"{span_s:4.1f}  {samples:4d}   {speed:4.1f}  {x_max:4.0f}   {flagged:3d} of {len(quiet)}      | " + "  |  ".join(cells))
