"""Screens tracker candidates on recorded regression runs, using the rules written down in docs/prior_work.md."""
import argparse
import glob
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import numpy as np
import yaml

import latency_analysis as la
from aeb_controller.tracking import RangeTracker

THREATS = ("CCRs_20", "CCRs_30", "CCRs_40", "CCRs_50", "CCRm_50_20", "CCRb_50_d2", "CCRb_50_d6")
NO_THREATS = ("FP_none", "FP_adjacent", "FP_follow")
DROP_FRACTION, DROP_DRAWS = 0.1, 10
COMMAND_TO_BRAKE_S = 0.025


class DualWindow:
    def __init__(self, short_s: float, switch_mps2: float):
        self.short, self.long = RangeTracker(window_s=short_s), RangeTracker()
        self.switch_mps2 = switch_mps2

    def update(self, t_s: float, range_m: float):
        self.short.update(t_s, range_m)
        self.long.update(t_s, range_m)

    def estimate(self, now_s: float) -> tuple[float, float, float] | None:
        short = self.short.estimate(now_s)
        if short is not None and short[2] >= self.switch_mps2:
            return short
        return self.long.estimate(now_s)


class CusumWindow(RangeTracker):
    """Forgets old samples once ranges keep arriving closer than the long fit predicts."""

    def __init__(self, drift: float, threshold: float, sigma_m: float, keep_s: float = 0.7):
        super().__init__()
        self.drift, self.threshold, self.sigma_m, self.keep_s, self.score = drift, threshold, sigma_m, keep_s, 0.0

    def reset(self):
        super().reset()
        self.score = 0.0

    def update(self, t_s: float, range_m: float):
        predicted = self.estimate(t_s)
        super().update(t_s, range_m)
        if predicted is None or len(self.t_s) < 2:
            return
        self.score = max(0.0, self.score + (predicted[0] - range_m) / self.sigma_m - self.drift)
        if self.score > self.threshold:
            self.score = 0.0
            while t_s - self.t_s[0] > self.keep_s:
                self.t_s.popleft()
                self.range_m.popleft()


class ImmTracker:
    """Interacting multiple models over [range, range rate, range acceleration]: constant speed and manoeuvring."""

    def __init__(self, jerk_psd: float, stay: float, sigma_m: float, accel_psd: float = 0.05,
                 stale_s: float = 0.3, jump_m: float = 5.0):
        self.jerk_psd, self.accel_psd, self.var_m2 = jerk_psd, accel_psd, sigma_m ** 2
        self.switching = np.array([[stay, 1 - stay], [1 - stay, stay]])
        self.stale_s, self.jump_m = stale_s, jump_m
        self.t_s: deque[float] = deque()
        self.last_range_m = 0.0

    def reset(self, range_m: float):
        self.t_s.clear()
        self.x = np.tile([range_m, 0.0, 0.0], (2, 1))
        self.p = np.tile(np.diag([self.var_m2, 100.0, 4.0]), (2, 1, 1))
        self.mu = np.array([0.5, 0.5])

    def update(self, t_s: float, range_m: float):
        if not self.t_s or t_s - self.t_s[-1] > self.stale_s or abs(range_m - self.last_range_m) > self.jump_m:
            self.reset(range_m)
        elif t_s <= self.t_s[-1]:
            return
        else:
            self._step(t_s - self.t_s[-1], range_m)
        self.t_s.append(t_s)
        self.last_range_m = range_m

    def _step(self, dt: float, range_m: float):
        prior = self.switching.T @ self.mu
        weight = self.switching * self.mu[:, None] / prior
        x_mixed = weight.T @ self.x
        spread = self.x[:, None, :] - x_mixed[None, :, :]
        p_mixed = np.einsum("ij,ijkl->jkl", weight, self.p[:, None, :, :] + spread[..., :, None] * spread[..., None, :])

        move = np.array([[1.0, dt, dt * dt / 2], [0.0, 1.0, dt], [0.0, 0.0, 1.0]])
        steady = np.array([[1.0, dt, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.0]])
        f = np.stack([steady, move])
        q_steady = self.accel_psd * np.array([[dt ** 3 / 3, dt ** 2 / 2, 0], [dt ** 2 / 2, dt, 0], [0, 0, 0]])
        q_move = self.jerk_psd * np.array([[dt ** 5 / 20, dt ** 4 / 8, dt ** 3 / 6], [dt ** 4 / 8, dt ** 3 / 3, dt ** 2 / 2],
                                           [dt ** 3 / 6, dt ** 2 / 2, dt]])
        x = np.einsum("jkl,jl->jk", f, x_mixed)
        p = f @ p_mixed @ f.transpose(0, 2, 1) + np.stack([q_steady, q_move])

        innov = range_m - x[:, 0]
        var = p[:, 0, 0] + self.var_m2
        gain = p[:, :, 0] / var[:, None]
        self.x = x + gain * innov[:, None]
        self.p = p - gain[:, :, None] * p[:, None, 0, :]
        log_like = -0.5 * (innov ** 2 / var + np.log(var))
        like = prior * np.exp(log_like - log_like.max())
        self.mu = like / like.sum()

    def estimate(self, now_s: float) -> tuple[float, float, float] | None:
        if not self.t_s or now_s - self.t_s[-1] > self.stale_s:
            return None
        span_s = self.t_s[-1] - self.t_s[0]
        if len(self.t_s) < 5 or span_s < 0.2:
            return None
        r, v, a = self.mu @ self.x
        dt = now_s - self.t_s[-1]
        settled = len(self.t_s) >= 10 and span_s >= 0.6  # same warm up as the quadratic fit
        return float(r + v * dt + a * dt * dt / 2), float(-(v + a * dt)), float(-a) if settled else 0.0


def candidates(sigma_m: float) -> dict:
    out = {"current 1.0 s": RangeTracker, "window 0.7 s": partial(RangeTracker, window_s=0.7)}
    for short_s in (0.7, 0.8):
        for switch in (3.0, 4.0, 5.0):
            out[f"dual {short_s} s at {switch:.0f} m/s2"] = partial(DualWindow, short_s, switch)
    for drift in (0.5, 1.0):
        for threshold in (4.0, 8.0):
            out[f"cusum k {drift} h {threshold:.0f}"] = partial(CusumWindow, drift, threshold, sigma_m)
    for jerk in (2.0, 10.0, 50.0):
        for stay in (0.95, 0.99):
            out[f"imm q {jerk:.0f} stay {stay}"] = partial(ImmTracker, jerk, stay, sigma_m)
    return out


def range_noise_m(runs: list[dict]) -> float:
    residuals = []
    for run in runs:
        tracker = RangeTracker()
        for _, stamp, range_m in run["objects"]:
            if range_m is None:
                continue
            predicted = tracker.estimate(stamp)
            if predicted is not None:
                residuals.append(range_m - predicted[0])
            tracker.update(stamp, range_m)
    residuals = np.array(residuals)
    return float(1.4826 * np.median(np.abs(residuals - np.median(residuals))))


def first_command(run: dict, make_tracker) -> dict | None:
    log = la.replay(run, la.PARAMS, tracker=make_tracker())
    t_s = la.first_time(log["t"], log["brake"] > 0, 0.0)
    if t_s is None:
        return None
    gap_m = float(np.interp(t_s, *run["gap"])) if run["gap"][0].size else float("nan")
    ego_mps = float(np.interp(t_s, [o[0] for o in run["odom"]], [o[1] for o in run["odom"]]))
    tgt_mps = float(np.interp(t_s, *run["tgt"])) if run["tgt"][0].size else 0.0
    closing_mps = ego_mps - tgt_mps
    return dict(t_s=t_s, gap_m=gap_m, ttc_s=gap_m / closing_mps if closing_mps > 0 else float("inf"))


def evaluate(job: tuple) -> tuple:
    label, key = job
    run, make_tracker = RUNS[key], CANDIDATES[label]
    full = first_command(run, make_tracker)
    dropped = []
    for draw in range(DROP_DRAWS):
        # seeded by run and draw only, so every candidate loses the same frames
        keep = np.random.default_rng([THREATS.index(key[0]) if key[0] in THREATS else 90 + NO_THREATS.index(key[0]),
                                      key[1], draw]).random(len(run["objects"])) >= DROP_FRACTION
        dropped.append(first_command(dict(run, objects=[o for o, k in zip(run["objects"], keep) if k]), make_tracker))
    return label, key, full, dropped


def too_early(command: dict | None, limits: dict) -> bool:
    if command is None:
        return False
    return (command["ttc_s"] > limits.get("max_first_brake_ttc_s", float("inf"))
            or command["gap_m"] > limits.get("max_first_brake_gap_m", float("inf")))


def main():
    global RUNS, CANDIDATES
    parser = argparse.ArgumentParser()
    parser.add_argument("bags")
    parser.add_argument("--seeds", type=int, nargs=2, default=(0, 30), help="first seed and one past the last")
    parser.add_argument("--only", nargs="+", help="candidate names to evaluate, default all")
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()

    RUNS = {}
    for name in THREATS + NO_THREATS:
        for seed in range(*args.seeds):
            found = sorted(glob.glob(f"{args.bags}/{name}-{seed}/{name}_2*"))
            if found:
                RUNS[name, seed] = la.load_run(found[-1])
    # range noise comes from the steady following scene, whichever seeds are being screened
    sigma_m = range_noise_m([la.load_run(sorted(glob.glob(f"{d}/FP_follow_2*"))[-1])
                             for d in sorted(glob.glob(f"{args.bags}/FP_follow-*"))])
    CANDIDATES = candidates(sigma_m)
    labels = args.only or list(CANDIDATES)
    with open("src/aeb_bringup/config/regression.yaml") as f:
        limits = yaml.safe_load(f)
    counts = {name: sum(k[0] == name for k in RUNS) for name in THREATS + NO_THREATS}
    print(f"{len(RUNS)} recordings, seeds {args.seeds[0]} to {args.seeds[1] - 1}: {counts}")
    print(f"range noise {sigma_m * 100:.1f} cm; {DROP_DRAWS} replays per recording with {DROP_FRACTION:.0%} of frames dropped\n")

    with ProcessPoolExecutor(args.workers) as pool:  # forked workers inherit RUNS and CANDIDATES
        results = {(label, key): (full, dropped)
                   for label, key, full, dropped in pool.map(evaluate, [(l, k) for l in labels for k in RUNS], chunksize=4)}

    d6 = [r for (name, _), r in RUNS.items() if name == "CCRb_50_d6"]
    response = la.ego_response(d6) if d6 else None
    rows = []
    for label in labels:
        early_full, early_drop, fp_full, fp_drop, delays, impacts = [], [], [], [], {"CCRb_50_d2": [], "CCRb_50_d6": []}, []
        for key, run in RUNS.items():
            name = key[0]
            full, dropped = results[label, key]
            if name in NO_THREATS:
                fp_full += [key] if full else []
                fp_drop += [key] * sum(d is not None for d in dropped)
                continue
            early_full += [key] if too_early(full, limits[name]) else []
            early_drop += [key] * sum(too_early(d, limits[name]) for d in dropped)
            if name in delays:
                delay_s = full["t_s"] - run["onset_s"] if full else float("inf")
                delays[name].append(delay_s)
                if name == "CCRb_50_d6":
                    impacts.append(la.impact_kmh(run, delay_s + COMMAND_TO_BRAKE_S, response))
        median_ms = {n: float(np.median(v)) * 1000 if v else float("nan") for n, v in delays.items()}
        rows.append((label, early_full, early_drop, fp_full, fp_drop, median_ms, impacts))

    print(f"{'candidate':24} {'early':>6} {'early, dropped':>15} {'false':>6} {'false, dropped':>15} "
          f"{'d2 command':>11} {'d6 command':>11} {'d6 impact (modelled)':>21}")
    for label, early_full, early_drop, fp_full, fp_drop, median_ms, impacts in rows:
        print(f"{label:24} {len(early_full):6} {len(early_drop):15} {len(fp_full):6} {len(fp_drop):15} "
              f"{median_ms['CCRb_50_d2']:8.0f} ms {median_ms['CCRb_50_d6']:8.0f} ms "
              f"{np.median(impacts) if impacts else float('nan'):16.1f} km/h")
    for label, early_full, early_drop, *_ in rows:
        if early_full or early_drop:
            where = {name: sum(k[0] == name for k in early_full + early_drop) for name in THREATS}
            print(f"  early braking, {label}: " + ", ".join(f"{n} {c}" for n, c in where.items() if c))

    baseline = next((r for r in rows if r[0] == "current 1.0 s"), None)
    if baseline is None:
        return
    passing = [r for r in rows if not (r[1] or r[2]) and not r[3]
               and r[5]["CCRb_50_d2"] <= baseline[5]["CCRb_50_d2"]]
    print("\npass rules 1 to 3:", ", ".join(r[0] for r in passing) or "none")
    for r in sorted(passing, key=lambda r: r[5]["CCRb_50_d6"])[:3]:
        print(f"  rule 4 order: {r[0]}  d6 command {r[5]['CCRb_50_d6']:.0f} ms")

    recorded = []
    for key, run in RUNS.items():
        full = results["current 1.0 s", key][0]
        t_cmd, cmd = run["ticks"]
        sent_s = la.first_time(t_cmd, cmd > 0, 0.0)
        if full and sent_s:
            recorded.append((full["t_s"] - sent_s) * 1000)
    print(f"\nreplay check, replayed minus recorded first command for the current tracker: median {np.median(recorded):.0f} ms, "
          f"range {min(recorded):.0f} to {max(recorded):.0f} ms, n={len(recorded)}")


if __name__ == "__main__":
    main()
