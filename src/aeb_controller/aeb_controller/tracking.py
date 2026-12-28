from collections import deque

import numpy as np

MIN_LATERAL_NOISE_M = 0.05


def slope_std_error(t_s: np.ndarray, residual: np.ndarray, min_noise: float) -> float:
    noise = max(float(np.sqrt(np.sum(residual ** 2) / max(len(t_s) - 2, 1))), min_noise)
    return noise / float(np.sqrt(np.sum((t_s - t_s.mean()) ** 2)))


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
                 min_span_s: float = 0.2, predicted_gate_m: float = 1.5):
        self.predicted_gate_m = predicted_gate_m
        self.window_s, self.stale_s, self.gate_m = window_s, stale_s, gate_m
        self.min_samples, self.min_span_s = min_samples, min_span_s
        self.tracks: list[dict[str, deque]] = []

    def reset(self):
        self.tracks.clear()

    def update(self, t_s: float, pts_m: np.ndarray):
        self.tracks = [tr for tr in self.tracks if t_s - tr["t"][-1] <= self.stale_s]
        free = [(tr, *self._expected(tr, t_s)) for tr in self.tracks if t_s > tr["t"][-1]]
        for x_m, lat_m in pts_m[np.argsort(pts_m[:, 0])] if len(pts_m) else []:
            dist_m = [np.hypot(x_m - near_x_m, lat_m - near_lat_m) for _, near_x_m, near_lat_m, _ in free]
            inside = [(dist, i) for i, dist in enumerate(dist_m) if dist <= free[i][3]]
            if inside:
                track = free.pop(min(inside)[1])[0]
            else:
                track = dict(t=deque(), x=deque(), lat=deque())
                self.tracks.append(track)
            track["t"].append(t_s)
            track["x"].append(float(x_m))
            track["lat"].append(float(lat_m))
            while t_s - track["t"][0] > self.window_s:
                for series in track.values():
                    series.popleft()

    def _expected(self, tr: dict[str, deque], t_s: float) -> tuple[float, float, float]:
        # where the object should be now and how far off a point may be. a young track has no speed to predict with
        past_s = np.array(tr["t"]) - t_s
        if len(past_s) < self.min_samples or np.ptp(past_s) < self.min_span_s:
            return tr["x"][-1], tr["lat"][-1], self.gate_m
        x_m, lat_m = (float(np.polyfit(past_s, np.array(tr[key]), 1)[1]) for key in ("x", "lat"))
        return x_m, lat_m, self.predicted_gate_m

    def estimates(self, now_s: float) -> np.ndarray:
        rows = []
        for tr in self.tracks:
            t_s = np.array(tr["t"]) - tr["t"][-1]
            if len(t_s) < self.min_samples or -t_s[0] < self.min_span_s or now_s - tr["t"][-1] > self.stale_s:
                continue
            dt_s = now_s - tr["t"][-1]
            lat_m = np.array(tr["lat"])
            (vx, x0), (vlat, lat0) = np.polyfit(t_s, np.array(tr["x"]), 1), np.polyfit(t_s, lat_m, 1)
            vlat_err = slope_std_error(t_s, lat_m - (lat0 + vlat * t_s), MIN_LATERAL_NOISE_M)
            rows.append((x0 + vx * dt_s, lat0 + vlat * dt_s, vx, vlat, vlat_err))
        return np.array(rows).reshape(-1, 5)
