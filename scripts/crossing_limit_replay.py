"""How sure of its sideways speed a far object has to be before it counts as crossing."""
import sys
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import lidar_cluster_replay
from latency_analysis import read_bag, stamp_s
from perfect_range_replay import first_brake_s, objects_today, xy_m
from aeb_controller.state_machine import crossing_range_m, drop_matched_clusters, path_curvature_1pm, path_lateral_m
from aeb_controller.tracking import ObjectTracks

ROOT = Path(__file__).resolve().parent.parent
SIGMAS = [2.0, 3.0, 4.0, 5.0, 6.0]
QUIET = [("bags_ground_cov", "FP_*"), ("bags_ground", "FP_*"), ("bags_path", "FP_*"), ("bags_lidar", "FP_*")]


def replayed_clusters(bag_dir: Path) -> dict[float, np.ndarray]:
    frames = lidar_cluster_replay.replay(lidar_cluster_replay.load_bag(bag_dir))
    return {round(f["stamp"], 3): f["clusters"][:, :2] for f in frames}


def far_crossings(bag_dir: Path) -> list[int]:
    # ticks with a crossing between 30 and 40 m, for every setting
    bag = read_bag(str(next(bag_dir.iterdir())))
    clusters = replayed_clusters(bag_dir) if bag_dir.parent.name == "bags_lidar" else {}
    objects, odom, tracks = bag["/aeb/objects_3d"], bag["/ego/odom"], ObjectTracks()
    i, j, speed_mps, yaw_rate_rps, ticks = 0, 0, 0.0, 0.0, np.zeros(len(SIGMAS), int)
    for now_s, _ in bag["/aeb/brake_cmd"]:
        while j < len(odom) and odom[j][0] <= now_s:
            twist, j = odom[j][1].twist.twist, j + 1
            speed_mps, yaw_rate_rps = float(np.hypot(twist.linear.x, twist.linear.y)), twist.angular.z
        while i < len(objects) and objects[i][0] <= now_s:
            msg, i = objects[i][1], i + 1
            pts_m = xy_m(msg)
            cluster = clusters.get(round(stamp_s(msg), 3), np.empty((0, 2)))
            pts_m = np.vstack([pts_m, drop_matched_clusters(cluster, pts_m)])
            lat_m = path_lateral_m(pts_m, path_curvature_1pm(yaw_rate_rps, speed_mps))
            tracks.update(stamp_s(msg), np.c_[pts_m[:, 0], lat_m])
        est = tracks.estimates(now_s)
        far = est[est[:, 0] >= 30.0]
        ticks += [crossing_range_m(far, speed_mps, far_lateral_sigmas=k) is not None for k in SIGMAS]
    return ticks.tolist()


def child_brake_gaps(seed: int) -> list[float]:
    bag = read_bag(str(next((ROOT / f"bags_fb2/PED_cross_60-{seed}").iterdir())))
    gt_s, gap_m = np.array([(t, m.data) for t, m in bag["/ground_truth/gap"]]).T
    brakes_s = [first_brake_s(bag, objects_today(bag), partial(crossing_range_m, far_lateral_sigmas=k)) for k in SIGMAS]
    return [np.nan if t is None else float(np.interp(t, gt_s, gap_m)) for t in brakes_s]


if __name__ == "__main__":
    odd = sys.argv[1] == "check"
    bags = [b for root, pattern in QUIET for b in sorted((ROOT / root).glob(pattern)) if int(b.name.rsplit("-", 1)[1]) % 2 == odd]
    with Pool(6) as pool:
        ticks = np.array(pool.map(far_crossings, bags))
        gaps_m = np.array(pool.map(child_brake_gaps, range(20, 30)))
    print("sigmas", SIGMAS)
    print(f"quiet recordings with a far crossing, of {len(bags)}:", (ticks > 0).sum(axis=0).tolist())
    for bag_dir, row in zip(bags, ticks):
        if row.any():
            print(f"  {bag_dir.parent.name}/{bag_dir.name}", row.tolist())
    print("child at 60 km/h, median first brake gap in m:", np.round(np.median(gaps_m, axis=0), 1).tolist())
