import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from .regression_stats import check_expectations, markdown_report, summarize

# the first ten scenes, on a road that climbs 2.5 to 6 percent. kept to reproduce the old numbers
HILL = ["CCRs_20", "CCRs_30", "CCRs_40", "CCRs_50", "CCRm_50_20", "CCRb_50_d2", "CCRb_50_d6",
             "FP_none", "FP_adjacent", "FP_follow"]
COVERAGE = ["PED_cross_20", "PED_cross_30", "PED_cross_40", "PED_cross_60", "FP_ped_side", "FP_between_cars",
            "CUTIN_far", "CUTIN_near", "FP_cutin_faster", "CURVE_stop_40", "CURVE_stop_50", "FP_curve_left",
            "FP_curve_right"]
# the same ten on level road, which r152 asks for
BASELINE = [name + "_flat" for name in HILL]
# run these with the server at epic quality, with the plain three as the clear weather reference
WEATHER = [name + suffix for name in ("CCRs_50_flat", "PED_cross_30", "FP_none_flat")
           for suffix in ("", "_rain", "_fog", "_night", "_low_sun")]
SETS = dict(baseline=BASELINE, hill=HILL, coverage=COVERAGE, weather=WEATHER)
LAUNCH_TIMEOUT_S = 150


def carla_up(host: str = "localhost", port: int = 2000) -> bool:
    with socket.socket() as sock:
        sock.settimeout(1.0)
        return sock.connect_ex((host, port)) == 0


def preload_town(town: str = "Town04"):
    import carla  # not needed by the stats tests, so only imported when a server is there
    client = carla.Client("localhost", 2000)
    client.set_timeout(120.0)
    if not client.get_world().get_map().name.endswith(town):  # switching maps with yolo on the gpu has crashed the 6 GB card
        client.load_world(town)


def load_expectations() -> dict:
    with open(get_package_share_directory("aeb_bringup") + "/config/regression.yaml") as f:
        return yaml.safe_load(f)


def kill_group(pid: int, sig: int):
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:  # nothing from the launch is left, which is the normal case
        pass


def run_one(name: str, seed: int, out_dir: Path | str, launch_args: list[str] = (), env: dict | None = None,
            bags_dir: str | None = None, keep_lidar: bool = False) -> dict:
    path = Path(out_dir) / name / f"{seed}.json"
    if path.exists():
        return json.loads(path.read_text())
    path.parent.mkdir(parents=True, exist_ok=True)
    record_args = ["record:=false"]
    if bags_dir:
        bag_dir = Path(bags_dir).resolve() / f"{name}-{seed}"
        bag_dir.mkdir(parents=True, exist_ok=True)
        # images and point clouds are left out: the controller only needs what comes after fusion
        record_args = ["record:=true", f"bag_dir:={bag_dir}",
                       "bag_exclude:=camera/image" + ("" if keep_lidar else "|lidar/points")]
    cmd = ["ros2", "launch", "aeb_bringup", "aeb.launch.py", f"scenario:={name}", f"seed:={seed}",
           f"summary_path:={path}", *record_args, *launch_args]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                            env={**os.environ, **(env or {})})
    try:
        out, _ = proc.communicate(timeout=LAUNCH_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        kill_group(proc.pid, signal.SIGINT)
        time.sleep(5)
        kill_group(proc.pid, signal.SIGKILL)
        out, _ = proc.communicate()
    kill_group(proc.pid, signal.SIGKILL)  # nodes outlive a launch that was killed
    if path.exists():
        return json.loads(path.read_text())
    return dict(scenario=name, seed=seed, result="ERROR", detail=out[-600:])


def run_all(scenarios: list[str], runs: int, out_dir: Path | str, seed0: int = 0, retries: int = 1,
            launch_args: list[str] = (), env: dict | None = None, bags_dir: str | None = None,
            keep_lidar: bool = False) -> list[dict]:
    results = []
    for name in scenarios:
        for seed in range(seed0, seed0 + runs):
            if not carla_up():
                sys.exit(f"CARLA stopped answering before {name} seed {seed}; rerun the same command to resume")
            for _ in range(retries + 1):
                result = run_one(name, seed, out_dir, launch_args, env, bags_dir, keep_lidar)
                if result["result"] != "ERROR":
                    break
            print(f"{name:<12} seed {seed:>3}: {result['result']:<11} min gap {result.get('min_gap_m', float('nan')):7.2f} m", flush=True)
            results.append(result)
    return results


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--set", choices=SETS, default="baseline")
    parser.add_argument("--scenarios", nargs="+", help="run these instead of a whole set")
    parser.add_argument("--out", default="regression_runs")
    parser.add_argument("--seed0", type=int, default=0)
    parser.add_argument("--report", default="docs/regression_report.md")
    parser.add_argument("--bags", help="also record a small rosbag of every run under this folder")
    parser.add_argument("--launch-args", nargs="*", default=[], help="extra launch arguments, such as lidar_fallback:=false")
    parser.add_argument("--keep-lidar", action="store_true", help="keep the raw point clouds in the bags, about 70 MB a run")
    args = parser.parse_args()
    if not carla_up():
        sys.exit("no CARLA server on localhost:2000")
    preload_town()

    runs = run_all(args.scenarios or SETS[args.set], args.runs, args.out, args.seed0, launch_args=args.launch_args,
                   bags_dir=args.bags, keep_lidar=args.keep_lidar)
    summary = summarize(runs)
    violations = check_expectations(summary, load_expectations())
    report = markdown_report(summary, violations)
    print("\n" + report)
    Path(args.report).parent.mkdir(parents=True, exist_ok=True)
    Path(args.report).write_text(report + "\n")
    Path(args.out, "summary.json").write_text(json.dumps(dict(summary=summary, violations=violations, runs=runs), indent=1))
    sys.exit(1 if violations else 0)


if __name__ == "__main__":
    main()
