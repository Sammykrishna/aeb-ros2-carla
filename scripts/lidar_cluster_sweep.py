import itertools
from pathlib import Path

import numpy as np

from lidar_cluster_replay import QUIET, TARGETS, bin_rate, in_path_frames, load_bag, recall_table, replay

SEEDS = [0, 1]
cache: dict = {}
print("pool min_pts min_frames cell | car 35-45 | child30 15-20 20-25 25-30 | child40 20-25 25-30 30-35 | quiet in-path frames")
for pool, pts, frames, cell in itertools.product([6, 8, 10, 12], [2, 3], [2, 3], [0.3]):
    kw = dict(pool_frames=pool, min_points=pts, min_frames=frames, cell_m=cell)
    car = recall_table(TARGETS["car_clear_50"], SEEDS, cache, **kw) if False else recall_table("CCRs_50_flat", SEEDS, cache, **kw)
    c30 = recall_table("PED_cross_30", SEEDS, cache, **kw)
    c40 = recall_table("PED_cross_40", SEEDS, cache, **kw)
    quiet = 0
    for scene in QUIET:
        for s in SEEDS:
            b = Path(f"../bags_lidar/{scene}-{s}")
            cache.setdefault(b, load_bag(b))
            quiet += in_path_frames(replay(cache[b], **kw))
    print(f"{pool:4d} {pts:7d} {frames:10d} {cell:4.1f} | {np.nanmean([bin_rate(car, 35, 40), bin_rate(car, 40, 45)]):.2f} | "
          f"{bin_rate(c30, 15, 20):.2f} {bin_rate(c30, 20, 25):.2f} {bin_rate(c30, 25, 30):.2f} | "
          f"{bin_rate(c40, 20, 25):.2f} {bin_rate(c40, 25, 30):.2f} {bin_rate(c40, 30, 35):.2f} | {quiet}", flush=True)
