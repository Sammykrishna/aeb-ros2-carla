import glob
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

from aeb_controller.state_machine import BRAKING, AebParams, AebState, AebStateMachine, lead_range_m
from aeb_controller.tracking import RangeTracker

PARAMS = AebParams(min_target_decel_mps2=1.5)


def read_bag(bag_dir: str) -> dict[str, list]:
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_dir, storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    out: dict[str, list] = {}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        out.setdefault(topic, []).append((t_ns * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def series(bag: dict, topic: str) -> tuple[np.ndarray, np.ndarray]:
    rows = bag.get(topic, [])
    return np.array([t for t, _ in rows]), np.array([m.data for _, m in rows])


def stamp_s(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def load_run(bag_dir: str) -> dict:
    bag = read_bag(bag_dir)
    run = dict(
        objects=[(t, stamp_s(m), lead_range_m(np.array([[d.bbox.center.position.x, d.bbox.center.position.y]
                                                         for d in m.detections]).reshape(-1, 2)))
                 for t, m in bag["/aeb/objects_3d"]],
        odom=[(t, math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)) for t, m in bag["/ego/odom"]],
        ticks=series(bag, "/aeb/brake_cmd"), applied=series(bag, "/ground_truth/applied_brake"),
        gap=series(bag, "/ground_truth/gap"), tgt=series(bag, "/ground_truth/target_speed"))
    t_tgt, v_tgt = run["tgt"]
    run["onset_s"] = None
    if v_tgt.size:  # a scene with no target has no speed to watch
        # carla's lead speed has single-frame dips, so only a drop that lasts counts as braking
        low = np.convolve(v_tgt < np.median(v_tgt[:10]) - 0.15, np.ones(4), mode="valid") == 4
        falling = np.flatnonzero(low)
        # the sample before the first clear drop is the tick on which the lead was told to slow down
        run["onset_s"] = float(t_tgt[falling[0] - 1]) if falling.size else None
    return run


def first_time(t_s: np.ndarray, mask: np.ndarray, after_s: float) -> float | None:
    hits = t_s[(t_s >= after_s) & mask]
    return float(hits[0]) if hits.size else None


def replay(run: dict, params: AebParams, window_s: float = 1.0, tracker=None) -> dict[str, np.ndarray]:
    tracker, sm = tracker or RangeTracker(window_s=window_s), AebStateMachine(params)
    objects, odom, i, j, speed_mps = run["objects"], run["odom"], 0, 0, 0.0
    log: dict[str, list] = {k: [] for k in ("t", "closing", "decel", "confirmed", "ratio", "brake", "full")}
    for now_s in run["ticks"][0]:
        while i < len(objects) and objects[i][0] <= now_s:
            if objects[i][2] is not None:
                tracker.update(objects[i][1], objects[i][2])
            i += 1
        while j < len(odom) and odom[j][0] <= now_s:
            speed_mps, j = odom[j][1], j + 1
        estimate = tracker.estimate(now_s)
        range_m, closing, accel = estimate if estimate else (None, 0.0, 0.0)
        decel = float(np.clip(accel, 0.0, 10.0))
        state, brake, _, a_req = sm.step(now_s, speed_mps, range_m, closing, decel)
        for key, value in zip(log, (now_s, closing, decel, sm.target_decel_mps2, a_req / params.max_decel_mps2,
                                    brake if state in BRAKING else 0.0, state == AebState.FULL_BRAKE)):
            log[key].append(value)
    return {k: np.array(v) for k, v in log.items()}


def oracle_brake_s(run: dict, params: AebParams, lead_decel_mps2: float) -> float | None:
    sm = AebStateMachine(params)
    t_gap, gap = run["gap"]
    t_tgt, v_tgt = run["tgt"]
    t_ego, v_ego = np.array([o[0] for o in run["odom"]]), np.array([o[1] for o in run["odom"]])
    for now_s in run["ticks"][0]:
        if now_s < t_gap[0]:
            continue
        speed = float(np.interp(now_s, t_ego, v_ego))
        closing = speed - float(np.interp(now_s, t_tgt, v_tgt))
        decel = lead_decel_mps2 if now_s > run["onset_s"] else 0.0
        state, *_ = sm.step(now_s, speed, float(np.interp(now_s, t_gap, gap)), closing, decel)
        if state in BRAKING:
            return float(now_s)
    return None


def stage_delays(run: dict) -> dict[str, float | None]:
    t0 = run["onset_s"]
    log = replay(run, PARAMS)
    t_cmd, cmd = run["ticks"]
    t_app, app = run["applied"]
    t_ego, v_ego = np.array([o[0] for o in run["odom"]]), np.array([o[1] for o in run["odom"]])
    v0 = float(np.interp(t0, t_ego, v_ego))
    stages = {
        "first frame after onset reaches controller": next((t for t, stamp, r in run["objects"] if stamp > t0 and r is not None), None),
        "closing speed seen (>0.5 m/s)": first_time(log["t"], log["closing"] > 0.5, t0),
        "lead braking seen (raw >=1.5)": first_time(log["t"], log["decel"] >= PARAMS.min_target_decel_mps2, t0),
        "lead braking confirmed": first_time(log["t"], log["confirmed"] > 0, t0),
        "required decel passes partial": first_time(log["t"], log["ratio"] >= PARAMS.partial_ratio, t0),
        "replayed brake command": first_time(log["t"], log["brake"] > 0, t0),
        "recorded brake command": first_time(t_cmd, cmd > 0, t0),
        "brake applied in simulator": first_time(t_app, app > 0, t0),
        "ego slowed by 0.5 m/s": first_time(t_ego, v_ego < v0 - 0.5, t0),
        "oracle (true range and speeds)": oracle_brake_s(run, PARAMS, 6.0),
    }
    return {k: None if v is None else (v - t0) * 1000.0 for k, v in stages.items()}


def ego_response(runs: list[dict]) -> tuple[np.ndarray, np.ndarray]:
    grid_s, drops = np.arange(0.0, 1.55, 0.05), []
    for run in runs:
        t_app, app = run["applied"]
        start = first_time(t_app, app > 0, run["onset_s"])
        t_ego, v_ego = np.array([o[0] for o in run["odom"]]), np.array([o[1] for o in run["odom"]])
        v_start = float(np.interp(start, t_ego, v_ego))
        # stop before the collision, where the speed falls for another reason
        t_hit = t_app[-1] - 0.1
        drops.append(np.where(start + grid_s < t_hit, v_start - np.interp(start + grid_s, t_ego, v_ego), np.nan))
    median = np.nanmedian(np.array(drops), axis=0)
    good = ~np.isnan(median)
    return grid_s[good], np.maximum.accumulate(median[good])


def impact_kmh(run: dict, apply_delay_s: float, response: tuple[np.ndarray, np.ndarray]) -> float:
    t0 = run["onset_s"]
    t_ego = np.array([o[0] for o in run["odom"]])
    v_ego0 = float(np.interp(t0, t_ego, [o[1] for o in run["odom"]]))
    gap = float(np.interp(t0, *run["gap"]))
    v_tgt = float(np.interp(t0, *run["tgt"]))
    grid_s, drop = response
    tail_decel = (drop[-1] - drop[-6]) / (grid_s[-1] - grid_s[-6])
    dt, t = 0.005, 0.0
    while t < 8.0:
        since = t - apply_delay_s
        lost = 0.0 if since <= 0 else float(np.interp(since, grid_s, drop)) + tail_decel * max(since - grid_s[-1], 0.0)
        v_ego = max(v_ego0 - lost, 0.0)
        gap += (v_tgt - v_ego) * dt
        v_tgt = max(v_tgt - 6.0 * dt, 0.0)
        if gap <= 0.0:
            return v_ego * 3.6
        if v_ego == 0.0:
            break
        t += dt
    return 0.0


VARIANTS = {
    "current": ({}, 1.0),
    "confirm braking 0.2 s": ({"target_decel_confirm_s": 0.2}, 1.0),
    "no braking confirmation": ({"target_decel_confirm_s": 0.0}, 1.0),
    "full confirm 0.1 s": ({"full_confirm_s": 0.1}, 1.0),
    "strong decel 3.0": ({"strong_target_decel_mps2": 3.0}, 1.0),
    "tracker window 0.7 s": ({}, 0.7),
    "tracker window 0.5 s": ({}, 0.5),
    "window 0.7 s + confirm 0.2 s": ({"target_decel_confirm_s": 0.2}, 0.7),
}


def main():
    root = Path(sys.argv[1] if len(sys.argv) > 1 else "bags_latency")
    load = lambda name: {int(p.split("-")[-1]): load_run(glob.glob(f"{p}/{name}_2*")[0])
                         for p in sorted(glob.glob(f"{root}/{name}-*[0-9]"))}
    d6, d2, follow = load("CCRb_50_d6"), load("CCRb_50_d2"), load("FP_follow")
    actual = {s: json.loads((root / f"CCRb_50_d6-{s}.json").read_text())["impact_kmh"] for s in d6}

    delays = [stage_delays(r) for r in d6.values()]
    print(f"stage delays after the lead starts braking, {len(d6)} hard braking runs (ms)")
    for key in delays[0]:
        v = [d[key] for d in delays if d[key] is not None]
        print(f"  {key:44} median {np.median(v):6.0f}   range {min(v):5.0f} to {max(v):5.0f}   n={len(v)}")

    response = ego_response(list(d6.values()))
    print("\nego speed lost after the brake reaches the simulator (m/s):",
          {f"{t:.1f}s": round(float(np.interp(t, *response)), 2) for t in (0.1, 0.2, 0.4, 0.8, 1.2) if t <= response[0][-1]})
    applied_s = {s: d["brake applied in simulator"] / 1000 for s, d in zip(d6, delays)}
    errs = [impact_kmh(d6[s], applied_s[s], response) - actual[s] for s in d6]
    print(f"physics model check, predicted minus actual impact: mean {np.mean(errs):.1f} km/h, worst {max(errs, key=abs):.1f}")
    print("\nimpact against brake delay (delay from lead onset to brake applied, median over runs)")
    for ms in (0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000):
        v = [impact_kmh(r, ms / 1000, response) for r in d6.values()]
        print(f"  {ms:4} ms: {np.median(v):5.1f} km/h, avoided {sum(x == 0 for x in v)}/{len(v)}")

    harness_s = np.median([(d["brake applied in simulator"] - d["recorded brake command"]) / 1000 for d in delays])
    print(f"\nmedian delay from brake command to simulator: {harness_s * 1000:.0f} ms")
    print("\nvariant (replayed)              d6 command ms  predicted impact: harness as is / 25 ms   d2 first brake gap   follow false brakes")
    for label, (change, window_s) in VARIANTS.items():
        params = replace(PARAMS, **change)
        cmd_s, now_kmh, fixed_kmh = [], [], []
        for r in d6.values():
            log = replay(r, params, window_s)
            t = first_time(log["t"], log["brake"] > 0, r["onset_s"])
            cmd_s.append(t - r["onset_s"])
            now_kmh.append(impact_kmh(r, cmd_s[-1] + harness_s, response))
            fixed_kmh.append(impact_kmh(r, cmd_s[-1] + 0.025, response))
        d2_gaps, false_brakes = [], 0
        for r in d2.values():
            log = replay(r, params, window_s)
            t = first_time(log["t"], log["brake"] > 0, 0.0)
            d2_gaps.append(float(np.interp(t, *r["gap"])) if t else math.nan)
        for r in follow.values():
            false_brakes += bool((replay(r, params, window_s)["brake"] > 0).any())
        print(f"  {label:30} {np.median(cmd_s) * 1000:6.0f}        {np.median(now_kmh):5.1f} / {np.median(fixed_kmh):5.1f} km/h"
              f"            {np.nanmin(d2_gaps):5.1f} to {np.nanmax(d2_gaps):5.1f} m      {false_brakes}/{len(follow)}")


if __name__ == "__main__":
    main()
