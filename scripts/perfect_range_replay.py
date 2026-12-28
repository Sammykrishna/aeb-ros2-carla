"""Where the controller first brakes for the child with today's objects, and with the true position instead."""
import json
from collections.abc import Callable
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import yaml

from latency_analysis import read_bag, stamp_s
from aeb_controller.state_machine import (AebParams, AebStateMachine, crossing_range_m, drop_matched_clusters,
                                          lead_range_m, path_curvature_1pm, path_lateral_m)
from aeb_controller.tracking import ObjectTracks, RangeTracker

ROOT = Path(__file__).resolve().parent.parent
SCENES = ["PED_cross_20", "PED_cross_30", "PED_cross_40", "PED_cross_60"]
CASES = [("today", 30.0), ("perfect", 30.0), ("today", 40.0), ("perfect", 60.0)]
PIPELINE_S = 0.02
YAML = yaml.safe_load((ROOT / "src/aeb_bringup/config/aeb_params.yaml").read_text())["aeb_controller"]["ros__parameters"]
PARAMS = AebParams(**{k: v for k, v in YAML.items() if k in AebParams.__dataclass_fields__})


def xy_m(msg) -> np.ndarray:
    return np.array([[d.bbox.center.position.x, d.bbox.center.position.y] for d in msg.detections]).reshape(-1, 2)


def objects_today(bag: dict) -> list[tuple[float, float, np.ndarray]]:
    clusters = {round(stamp_s(m), 3): xy_m(m) for _, m in bag["/aeb/objects_lidar"]}
    out = []
    for t_s, msg in bag["/aeb/objects_3d"]:
        camera = xy_m(msg)
        cluster = clusters.get(round(stamp_s(msg), 3), np.empty((0, 2)))
        out.append((t_s, stamp_s(msg), np.vstack([camera, drop_matched_clusters(cluster, camera)])))
    return out


def objects_perfect(bag: dict) -> list[tuple[float, float, np.ndarray]]:
    lateral = [-m.data for _, m in bag["/ground_truth/lateral_offset"]]
    return [(t_s + PIPELINE_S, t_s, np.array([[m.data, lat]]) if 0 < m.data < 60 else np.empty((0, 2)))
            for (t_s, m), lat in zip(bag["/ground_truth/gap"], lateral)]


def first_brake_s(bag: dict, objects: list[tuple[float, float, np.ndarray]],
                  crossing_of: Callable[[np.ndarray, float], tuple[float, float] | None]) -> float | None:
    tracker, tracks, sm = RangeTracker(stale_s=0.3), ObjectTracks(), AebStateMachine(PARAMS)
    odom, i, j, speed_mps, yaw_rate_rps = bag["/ego/odom"], 0, 0, 0.0, 0.0
    for now_s, _ in bag["/aeb/brake_cmd"]:
        while j < len(odom) and odom[j][0] <= now_s:
            twist, j = odom[j][1].twist.twist, j + 1
            speed_mps, yaw_rate_rps = float(np.hypot(twist.linear.x, twist.linear.y)), twist.angular.z
        while i < len(objects) and objects[i][0] <= now_s:
            (_, meas_s, pts_m), i = objects[i], i + 1
            curvature_1pm = path_curvature_1pm(yaw_rate_rps, speed_mps)
            tracks.update(meas_s, np.c_[pts_m[:, 0], path_lateral_m(pts_m, curvature_1pm)])
            if (lead_m := lead_range_m(pts_m, curvature_1pm=curvature_1pm)) is not None:
                tracker.update(meas_s, lead_m)
        range_m, closing_mps, accel_mps2 = tracker.estimate(now_s) or (None, 0.0, 0.0)
        crossing = crossing_of(tracks.estimates(now_s), speed_mps)
        if crossing and (range_m is None or crossing[0] < range_m):
            range_m, closing_mps, accel_mps2 = *crossing, 0.0
        if sm.step(now_s, speed_mps, range_m, closing_mps, float(np.clip(accel_mps2, 0.0, 10.0)))[1] > 0:
            return now_s
    return None


def one_run(scene_seed: tuple[str, int]) -> tuple[str, list[float]]:
    scene, seed = scene_seed
    bag = read_bag(str(next((ROOT / f"bags_fb2/{scene}-{seed}").iterdir())))
    gt_s, gap_m = np.array([(t, m.data) for t, m in bag["/ground_truth/gap"]]).T
    recorded = json.loads((ROOT / f"regression_runs_fb2_ped/{scene}/{seed}.json").read_text())["first_brake_gap_m"]
    sources = {"today": objects_today(bag), "perfect": objects_perfect(bag)}
    brakes_s = [first_brake_s(bag, sources[source], partial(crossing_range_m, near_range_m=limit_m, max_range_m=limit_m,
                                                          far_lateral_sigmas=0.0)) for source, limit_m in CASES]
    return scene, [recorded] + [np.nan if t is None else float(np.interp(t, gt_s, gap_m)) for t in brakes_s]


if __name__ == "__main__":
    with Pool(6) as pool:
        rows = pool.map(one_run, [(scene, seed) for scene in SCENES for seed in range(20, 30)])
    print("median first brake gap in m over 10 runs: recorded | " + " | ".join(f"{s}, limit {m:.0f} m" for s, m in CASES))
    for scene in SCENES:
        gaps_m = np.array([gaps for name, gaps in rows if name == scene])
        print(f"{scene}  " + "  ".join(f"{v:5.1f}" for v in np.nanmedian(gaps_m, axis=0)))
