from collections import deque

import numpy as np


class RangeTracker:
    def __init__(self, window_s: float = 1.0, stale_s: float = 0.3, min_samples: int = 5, jump_m: float = 5.0):
        self.window_s, self.stale_s, self.min_samples, self.jump_m = window_s, stale_s, min_samples, jump_m
        self.t_s: deque[float] = deque()
        self.range_m: deque[float] = deque()

    def reset(self):
        self.t_s.clear()
        self.range_m.clear()

    def update(self, t_s: float, range_m: float):
        if self.t_s and (t_s - self.t_s[-1] > self.stale_s or abs(range_m - self.range_m[-1]) > self.jump_m):
            self.reset()
        if self.t_s and t_s <= self.t_s[-1]:
            return
        self.t_s.append(t_s)
        self.range_m.append(range_m)
        while t_s - self.t_s[0] > self.window_s:
            self.t_s.popleft()
            self.range_m.popleft()

    def estimate(self, now_s: float) -> tuple[float, float, float] | None:
        if not self.t_s or now_s - self.t_s[-1] > self.stale_s:
            return None
        t_s = np.array(self.t_s) - self.t_s[-1]
        span_s = -t_s[0]
        if len(t_s) < self.min_samples or span_s < 0.2:
            return None
        # a quadratic fit also gives the closing acceleration, but needs a longer window to stay quiet
        deg = 2 if len(t_s) >= 10 and span_s >= 0.6 else 1
        coef = np.polyfit(t_s, np.array(self.range_m), deg)
        dt_s = now_s - self.t_s[-1]
        range_accel_mps2 = 2.0 * coef[0] if deg == 2 else 0.0
        # extrapolate to now: the measurement is older than the tick by the pipeline latency
        return float(np.polyval(coef, dt_s)), float(-np.polyval(np.polyder(coef), dt_s)), float(-range_accel_mps2)


class ObjectTracks:
    def __init__(self, window_s: float = 1.0, stale_s: float = 0.6, gate_m: float = 2.5, min_samples: int = 4,
                 min_span_s: float = 0.2):
        self.window_s, self.stale_s, self.gate_m = window_s, stale_s, gate_m
        self.min_samples, self.min_span_s = min_samples, min_span_s
        self.tracks: list[dict[str, deque]] = []

    def reset(self):
        self.tracks.clear()

    def update(self, t_s: float, pts_m: np.ndarray):
        self.tracks = [tr for tr in self.tracks if t_s - tr["t"][-1] <= self.stale_s]
        free = [tr for tr in self.tracks if t_s > tr["t"][-1]]
        for x_m, lat_m in pts_m[np.argsort(pts_m[:, 0])] if len(pts_m) else []:
            dist_m = [np.hypot(x_m - tr["x"][-1], lat_m - tr["lat"][-1]) for tr in free]
            if dist_m and min(dist_m) <= self.gate_m:
                track = free.pop(int(np.argmin(dist_m)))
            else:
                track = dict(t=deque(), x=deque(), lat=deque())
                self.tracks.append(track)
            track["t"].append(t_s)
            track["x"].append(float(x_m))
            track["lat"].append(float(lat_m))
            while t_s - track["t"][0] > self.window_s:
                for series in track.values():
                    series.popleft()

    def estimates(self, now_s: float) -> np.ndarray:
        rows = []
        for tr in self.tracks:
            t_s = np.array(tr["t"]) - tr["t"][-1]
            if len(t_s) < self.min_samples or -t_s[0] < self.min_span_s or now_s - tr["t"][-1] > self.stale_s:
                continue
            dt_s = now_s - tr["t"][-1]
            (vx, x0), (vlat, lat0) = np.polyfit(t_s, np.array(tr["x"]), 1), np.polyfit(t_s, np.array(tr["lat"]), 1)
            rows.append((x0 + vx * dt_s, lat0 + vlat * dt_s, vx, vlat))
        return np.array(rows).reshape(-1, 4)
