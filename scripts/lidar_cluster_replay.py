import math
import sys
from collections import deque
from pathlib import Path

import numpy as np
from sensor_msgs_py import point_cloud2

from latency_analysis import read_bag
from aeb_controller.state_machine import path_curvature_1pm, path_offset_m
from aeb_fusion.lidar_only import cluster_objects, fit_ground, object_points, to_current_frame

BUMPER_M = 2.5
BIN_M = 5.0
TARGETS = {"car_clear_50": "CCRs_50_flat", "car_fog_50": "CCRs_50_flat_fog", "car_night_50": "CCRs_50_flat_night",
           "child_30": "PED_cross_30", "child_40": "PED_cross_40", "child_20": "PED_cross_20", "child_60": "PED_cross_60"}
QUIET = ["FP_ped_side", "FP_between_cars", "FP_adjacent_flat", "FP_curve_left", "FP_none_flat_night"]


def load_bag(bag_dir: Path) -> list[dict]:
    bag = read_bag(str(next(bag_dir.iterdir())))
    gt_t = np.array([t for t, _ in bag["/ground_truth/gap"]])
    gap = np.array([m.data for _, m in bag["/ground_truth/gap"]])
    lat = np.array([m.data for _, m in bag["/ground_truth/lateral_offset"]])
    odom_t = np.array([t for t, _ in bag["/ego/odom"]])
    odom = [(math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), m.twist.twist.angular.z) for _, m in bag["/ego/odom"]]
    ground, frames = (-1.8, 0.0), []
    for _, cloud in bag["/ego/lidar/points"]:
        stamp_s = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
        pts = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        ground = fit_ground(pts) or ground
        i, j = int(np.argmin(np.abs(gt_t - stamp_s))), int(np.argmin(np.abs(odom_t - stamp_s)))
        frames.append(dict(stamp=stamp_s, obj=object_points(pts, ground), gap=gap[i], lat=-lat[i], speed=odom[j][0], yaw=odom[j][1]))
    return frames


def replay(frames: list[dict], pool_frames: int = 8, **cluster_kw) -> list[dict]:
    pool, out = deque(maxlen=pool_frames), []
    for f in frames:
        pool.append((f["stamp"], f["obj"]))
        pooled = [to_current_frame(p, f["speed"], f["yaw"], f["stamp"] - ts) for ts, p in pool]
        ids = np.concatenate([np.full(len(p), i) for i, p in enumerate(pooled)])
        clusters = cluster_objects(np.vstack(pooled), ids, len(pooled) - 1, **cluster_kw)
        clusters[:, 0] -= BUMPER_M
        out.append(dict(f, clusters=clusters))
    return out


def target_hits(frames: list[dict]) -> list[tuple[float, bool]]:
    hits = []
    for f in frames:
        if f["gap"] <= 0:
            continue
        c = f["clusters"]
        hit = bool(len(c) and np.any((np.abs(c[:, 0] - f["gap"]) < 1.5) & (np.abs(c[:, 1] - f["lat"]) < 1.0)))
        hits.append((f["gap"], hit))
    return hits


def in_path_frames(frames: list[dict]) -> int:
    n = 0
    for f in frames:
        c = f["clusters"]
        if len(c) and np.any((c[:, 0] > 0) & (path_offset_m(c[:, :2], path_curvature_1pm(f["yaw"], f["speed"])) < 1.5)):
            n += 1
    return n


def recall_table(scene: str, seeds: list[int], cache: dict, **kw) -> np.ndarray:
    hits = []
    for seed in seeds:
        path = Path(f"../bags_lidar/{scene}-{seed}")
        if path.exists():
            cache.setdefault(path, load_bag(path))
            hits += target_hits(replay(cache[path], **kw))
    return np.array(hits, dtype=float)


def bin_rate(hits: np.ndarray, lo: float, hi: float) -> float:
    m = hits[(hits[:, 0] >= lo) & (hits[:, 0] < hi)]
    return float(m[:, 1].mean()) if len(m) else float("nan")


if __name__ == "__main__":
    seeds, cache, csv_rows = [int(s) for s in sys.argv[1:]], {}, []
    for name, scene in TARGETS.items():
        hits = recall_table(scene, seeds, cache)
        if not len(hits):
            continue
        cells = [f"{lo:.0f}-{lo + BIN_M:.0f}:{bin_rate(hits, lo, lo + BIN_M):.2f}" for lo in np.arange(10.0, 60.0, BIN_M)]
        print(f"{name:13s} seeds {seeds} ({len(hits)} frames)  " + "  ".join(cells))
        csv_rows += [(name, lo, f"{bin_rate(hits, lo, lo + BIN_M):.3f}") for lo in np.arange(5.0, 60.0, BIN_M)]
    with open("../benchmarks/lidar_cluster_recall.csv", "w") as f:
        f.write("group,gap_lo_m,recall_lidar_clusters\n")
        f.writelines(f"{g},{lo:.0f},{r}\n" for g, lo, r in csv_rows)
    print("\nquiet scenes, frames with a cluster inside the path corridor / frames, per seed")
    for scene in QUIET:
        cells = []
        for s in seeds:
            b = Path(f"../bags_lidar/{scene}-{s}")
            if b.exists():
                cache.setdefault(b, load_bag(b))
                fr = replay(cache[b])
                cells.append(f"seed {s}: {in_path_frames(fr)}/{len(fr)}")
        print(f"  {scene:20s} " + "   ".join(cells))
