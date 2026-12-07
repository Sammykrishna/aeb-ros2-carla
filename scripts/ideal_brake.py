import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from aeb_bringup.scenario_cfg import jitter_cfg
from aeb_bringup.scene_math import lane_change
from aeb_controller.state_machine import BRAKING, AebParams, AebStateMachine

DT_S = 0.02
PARAMS = AebParams(min_target_decel_mps2=1.5)


def ideal_first_brake(cfg: dict) -> tuple[float, float]:
    sm = AebStateMachine(PARAMS)
    ego_mps, tgt_mps, gap_m, t_s = cfg["ego_kmh"] / 3.6, cfg["target_kmh"] / 3.6, float(cfg["gap_m"]), 0.0
    while t_s < 20.0:
        lead_braking = cfg["type"] == "braking" and t_s > cfg["brake_after_s"] and tgt_mps > 0.0
        decel_mps2 = cfg["target_decel_mps2"] if lead_braking else 0.0
        state, *_ = sm.step(t_s, ego_mps, gap_m, ego_mps - tgt_mps, decel_mps2)
        if state in BRAKING:
            return gap_m, gap_m / (ego_mps - tgt_mps)
        gap_m, tgt_mps, t_s = gap_m + (tgt_mps - ego_mps) * DT_S, max(tgt_mps - decel_mps2 * DT_S, 0.0), t_s + DT_S
    return float("nan"), float("nan")


def ideal_cutin(cfg: dict, brake_delay_s: float = 0.15, corridor_m: float = 1.5) -> float:
    """Closest approach when the controller sees the cutting car perfectly from the moment it enters the corridor."""
    sm = AebStateMachine(PARAMS)
    ego_mps, tgt_mps, gap_m, t_s, moved_s = cfg["ego_kmh"] / 3.6, cfg["target_kmh"] / 3.6, float(cfg["gap_m"]), 0.0, None
    queued = [0.0] * round(brake_delay_s / DT_S)
    while t_s < 20.0 and ego_mps > tgt_mps:
        closing_mps = ego_mps - tgt_mps
        if moved_s is None and gap_m / closing_mps <= cfg["cutin_ttc_s"]:
            moved_s = t_s
        shift_m = lane_change(0.0 if moved_s is None else t_s - moved_s, cfg["lane_change_s"], 3.5)[0]
        seen = 3.5 - shift_m < corridor_m
        _, brake, *_ = sm.step(t_s, ego_mps, gap_m if seen else None, closing_mps if seen else 0.0)
        queued.append(brake)
        applied = queued.pop(0)
        # fitted on level road with scripts/fit_brake_map.py
        decel_mps2 = 0.03 + 4.02 * applied if applied > 0.0 else 0.0
        ego_mps = max(0.0, ego_mps - decel_mps2 * DT_S)
        gap_m, t_s = gap_m - closing_mps * DT_S, t_s + DT_S
        if gap_m <= 0.0:
            return 0.0
    return gap_m


def main():
    with open(get_package_share_directory("aeb_bringup") + "/config/scenarios.yaml") as f:
        scenarios = yaml.safe_load(f)
    print("first brake of a controller with perfect measurements, 200 jittered starts per scenario")
    for name, cfg in scenarios.items():
        if cfg.get("false_positive") or cfg["type"] not in ("stationary", "moving", "braking") or "weather" in cfg:
            continue
        rows = np.array([ideal_first_brake(jitter_cfg(cfg, np.random.default_rng(s))) for s in range(200)])
        print(f"{name:12} gap {rows[:, 0].min():5.1f} to {rows[:, 0].max():5.1f} m   "
              f"time to collision {rows[:, 1].min():5.2f} to {rows[:, 1].max():5.2f} s")


    for name, cfg in scenarios.items():
        if "cutin_ttc_s" not in cfg:
            continue
        gaps_m = np.array([ideal_cutin(jitter_cfg(cfg, np.random.default_rng(s))) for s in range(200)])
        print(f"{name:12} avoidable in {np.mean(gaps_m > 0):4.0%} of starts, median closest approach {np.median(gaps_m):.2f} m")


if __name__ == "__main__":
    main()
