"""First brake in recorded runs with new points matched to the last seen or to the predicted position of a track."""
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import perfect_range_replay
from crossing_limit_replay import replayed_clusters
from latency_analysis import read_bag, stamp_s
from perfect_range_replay import first_brake_s, objects_today, xy_m
from aeb_controller.state_machine import crossing_range_m, drop_matched_clusters
from aeb_controller.tracking import ObjectTracks

ROOT = Path(__file__).resolve().parent.parent
RUNS = [("bags_limit", "*"), ("bags_fb2", "*"), ("bags_lidar", "CUTIN_near-*"), ("bags_lidar", "FP_*")]


class LastSeenTracks(ObjectTracks):
    def _expected(self, tr: dict, t_s: float) -> tuple[float, float, float]:
        return tr["x"][-1], tr["lat"][-1], self.gate_m


def objects_of(bag_dir: Path, bag: dict) -> list[tuple[float, float, np.ndarray]]:
    if "/aeb/objects_lidar" in bag:
        return objects_today(bag)
    clusters, out = replayed_clusters(bag_dir), []
    for t_s, msg in bag["/aeb/objects_3d"]:
        camera = xy_m(msg)
        cluster = clusters.get(round(stamp_s(msg), 3), np.empty((0, 2)))
        out.append((t_s, stamp_s(msg), np.vstack([camera, drop_matched_clusters(cluster, camera)])))
    return out


def first_brakes_m(bag_dir: Path) -> list[float]:
    # nan is no brake, and a brake in a scene without a target reads 0
    bag = read_bag(str(next(bag_dir.iterdir())))
    gt = np.array([(t, m.data) for t, m in bag.get("/ground_truth/gap", [])]).reshape(-1, 2)
    objects, gaps_m = objects_of(bag_dir, bag), []
    for tracks in (LastSeenTracks, ObjectTracks):
        perfect_range_replay.ObjectTracks = tracks
        brake_s = first_brake_s(bag, objects, partial(crossing_range_m))
        gaps_m.append(np.nan if brake_s is None else float(np.interp(brake_s, *gt.T)) if len(gt) else 0.0)
    return gaps_m


if __name__ == "__main__":
    bags = [b for root, pattern in RUNS for b in sorted((ROOT / root).glob(pattern))]
    with Pool(6) as pool:
        gaps_m = np.array(pool.map(first_brakes_m, bags))
    names = np.array([f"{b.parent.name}/{b.name.rsplit('-', 1)[0]}" for b in bags])
    print("last seen, predicted | runs that brake | median first brake gap | runs that brake over 2 m later")
    for name in dict.fromkeys(names):
        sub, seeds = gaps_m[names == name], [b.name.rsplit("-", 1)[1] for b, n in zip(bags, names) if n == name]
        medians = [round(float(np.nanmedian(c)), 1) if not np.isnan(c).all() else None for c in sub.T]
        late = {s: np.round(g, 1).tolist() for s, g in zip(seeds, sub) if g[0] - g[1] > 2.0 or np.isnan(g).sum() == 1}
        print(f"{name:32s} {(~np.isnan(sub)).sum(axis=0).tolist()}  {medians}  {late or ''}")
