import csv
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

from latency_analysis import load_run, replay
from aeb_controller.state_machine import AebParams

BAGS, RUNS = Path("bags_ground"), Path("regression_runs_ground")
# upper edge of the gap where a perfectly measured controller first brakes
BAND_HI_M = {"CCRs_40_flat": 28.7, "CCRs_50_flat": 42.5, "CCRb_50_d2_flat": 28.9}
SCENES = ["CCRs_20_flat", "CCRs_30_flat", "CCRs_40_flat", "CCRs_50_flat", "CCRm_50_20_flat", "CCRb_50_d2_flat"]


def first_brake_gap_m(run: dict, params: AebParams) -> float | None:
    log = replay(run, params)
    braked = np.flatnonzero(log["brake"] > 0)
    if not braked.size:
        return None
    t_gap, gap = run["gap"]
    return float(np.interp(log["t"][braked[0]], t_gap, gap))


rows = []
for scene in SCENES:
    for bag in sorted(BAGS.glob(f"{scene}-*"), key=lambda p: int(p.name.rsplit("-", 1)[1])):
        seed = int(bag.name.rsplit("-", 1)[1])
        recorded = json.loads((RUNS / scene / f"{seed}.json").read_text())["first_brake_gap_m"] if (RUNS / scene / f"{seed}.json").exists() else None
        run = load_run(str(next(bag.iterdir())))
        off, on = (first_brake_gap_m(run, replace(AebParams(), young_track_s=s)) for s in (0.0, AebParams().young_track_s))
        rows.append((scene, seed, recorded, off, on))

with open("benchmarks/young_track_replay.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["scene", "seed", "recorded_m", "cap_off_m", "cap_on_m"])
    writer.writerows([(s, k, *(None if v is None else round(v, 2) for v in vals)) for s, k, *vals in rows])

for scene in SCENES:
    sub = [r for r in rows if r[0] == scene]
    off = np.array([r[3] if r[3] is not None else np.nan for r in sub])
    on = np.array([r[4] if r[4] is not None else np.nan for r in sub])
    rec = np.array([r[2] if r[2] is not None else np.nan for r in sub])
    hi = BAND_HI_M.get(scene)
    early = f"early off {int(np.nansum(off > hi))} on {int(np.nansum(on > hi))}" if hi else ""
    print(f"{scene}: n={len(sub)} replay vs recorded max |diff| {np.nanmax(np.abs(off - rec)):.2f} m, "
          f"largest shift from the cap {np.nanmax(np.abs(on - off)):.2f} m, later by up to {np.nanmax(off - on):.2f} m, {early}")
