"""Control runs: drive every scene with nobody listening to the brake and check it does what its name says."""
import argparse
import json
import subprocess
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from aeb_bringup.regression import COVERAGE, carla_up, preload_town

PED_IMPACT_TOL_M = 0.1  # un r152 paragraph 6.6.1
MAX_GRADE_PCT = 1.0  # un r152 paragraph 6.1.1.4


def control_run(name: str, seed: int, out_dir: Path) -> dict:
    path = out_dir / f"{name}-{seed}.json"
    proc = subprocess.run(["ros2", "run", "aeb_bringup", "carla_scenario_node", "--ros-args", "-p", f"scenario:={name}",
                           "-p", f"seed:={seed}", "-p", "wait_for_pipeline:=false", "-p", f"summary_path:={path}"],
                          capture_output=True, text=True, timeout=120)
    if not path.exists():
        return dict(result="ERROR", detail=proc.stderr[-400:])
    return json.loads(path.read_text())


def problems(cfg: dict, run: dict) -> list[str]:
    if run["result"] == "ERROR":
        return [run["detail"].strip().splitlines()[-1]]
    want = "PASS" if cfg.get("false_positive") else "COLLISION"
    found = [] if run["result"] == want else [f"result {run['result']}, wanted {want}"]
    if run["max_grade_pct"] > MAX_GRADE_PCT:
        found.append(f"road slopes {run['max_grade_pct']:.1f} percent")
    if cfg["type"] == "crossing" and run["result"] == "COLLISION" and abs(run["impact_lat_m"]) > PED_IMPACT_TOL_M:
        found.append(f"hit {run['impact_lat_m']:+.2f} m off the centre line")
    if cfg["type"] == "cutin" and want == "COLLISION" and abs(run["end_lat_m"]) > 0.5:
        found.append(f"cut-in car still {run['end_lat_m']:+.2f} m off the ego's line at impact")
    return found


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--scenarios", nargs="+", default=COVERAGE)
    parser.add_argument("--out", default="regression_runs_control")
    args = parser.parse_args()
    if not carla_up():
        sys.exit("no CARLA server on localhost:2000")
    preload_town()
    with open(get_package_share_directory("aeb_bringup") + "/config/scenarios.yaml") as f:
        scenarios = yaml.safe_load(f)
    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    failed = 0
    for name in args.scenarios:
        for seed in range(args.runs):
            run = control_run(name, seed, out_dir)
            found = problems(scenarios[name], run)
            failed += bool(found)
            detail = "" if run["result"] == "ERROR" else \
                (f"grade {run['max_grade_pct']:.1f}%  min gap {run['min_gap_m']:7.2f}  line {run['max_drift_m']:.2f} m  target {run['target_drift_m']:.2f} m"
                 + (f"  hit at {run['impact_lat_m']:+.3f} m" if run["impact_lat_m"] is not None else "")
                 + (f"  walk {run['walk_speed_kmh']:.2f} km/h" if run["walk_speed_kmh"] is not None else "")
                 + (f"  lane change err {run['tracking_err_m']:.2f} m" if run["tracking_err_m"] else ""))
            print(f"{name:20} seed {seed}: {'ok  ' if not found else 'FAIL'} {run['result']:9} {detail} {'; '.join(found)}",
                  flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
