import csv
import json
from pathlib import Path

# the old map and limit ran seeds 0 to 19 in two folders, the later steps ran seeds 0 to 29
CONFIGS = {"old": ["regression_runs_fix_flat", "regression_runs_fix_flat_new"],
           "pedal_map": ["regression_runs_level_gainonly"],
           "limit_4.05": ["regression_runs_level"],
           "road_cut": ["regression_runs_ground"],
           "young_cap": ["regression_runs_young"]}
SCENES = ["CCRs_20_flat", "CCRs_30_flat", "CCRs_40_flat", "CCRs_50_flat", "CCRb_50_d2_flat"]

rows = []
for config, folders in CONFIGS.items():
    for scene in SCENES:
        for folder in folders:
            for path in sorted(Path(folder, scene).glob("*.json")):
                run = json.loads(path.read_text())
                rows.append((config, scene, run["seed"], run["result"], round(run["first_brake_gap_m"], 2),
                             round(run["min_gap_m"], 2)))
with open("benchmarks/level_first_brakes.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["config", "scene", "seed", "result", "first_brake_gap_m", "min_gap_m"])
    writer.writerows(sorted(rows))
print(len(rows), "runs")
