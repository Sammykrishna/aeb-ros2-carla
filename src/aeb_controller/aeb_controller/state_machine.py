from dataclasses import dataclass
from enum import Enum

import numpy as np


class AebState(str, Enum):
    IDLE = "IDLE"
    WARNING = "WARNING"
    PARTIAL_BRAKE = "PARTIAL_BRAKE"
    FULL_BRAKE = "FULL_BRAKE"
    HOLD = "HOLD"


@dataclass
class AebParams:
    max_decel_mps2: float = 4.05
    warn_ratio: float = 0.3
    partial_ratio: float = 0.65
    full_ratio: float = 0.9
    min_partial_brake: float = 0.2
    full_brake: float = 1.0
    brake_gain_mps2: float = 4.02
    brake_offset_mps2: float = 0.03
    partial_decel_margin: float = 1.1
    brake_decay_per_s: float = 0.6
    latency_s: float = 0.2
    margin_m: float = 3.0
    min_target_decel_mps2: float = 1.5
    strong_target_decel_mps2: float = 4.0
    target_decel_confirm_s: float = 0.5
    confirm_s: float = 0.1
    full_confirm_s: float = 0.3
    full_release_s: float = 0.3
    urgent_ratio: float = 1.0
    release_ratio: float = 0.25
    release_s: float = 1.0
    min_closing_speed_mps: float = 0.5
    max_closing_excess_mps: float = 1.0
    young_track_s: float = 0.3
    young_closing_excess_mps: float = 0.0
    min_dwell_s: float = 0.4
    stopped_speed_mps: float = 0.1
    stopped_target_mps: float = 1.0
    hold_time_s: float = 2.0


ESCALATION = [AebState.IDLE, AebState.WARNING, AebState.PARTIAL_BRAKE, AebState.FULL_BRAKE]
FIRST_BRAKING = ESCALATION.index(AebState.PARTIAL_BRAKE)
FULL_BRAKE_IDX = ESCALATION.index(AebState.FULL_BRAKE)
BRAKING = (AebState.PARTIAL_BRAKE, AebState.FULL_BRAKE)


def compute_ttc(range_m: float | None, closing_mps: float, min_closing_mps: float = 0.5) -> float:
    if range_m is None or closing_mps < min_closing_mps:
        return float("inf")
    return max(range_m, 0.0) / closing_mps


def path_curvature_1pm(yaw_rate_rps: float, speed_mps: float, min_speed_mps: float = 2.0) -> float:
    # the ratio means nothing when the car barely moves, so fall back to a straight path
    return yaw_rate_rps / speed_mps if speed_mps >= min_speed_mps else 0.0


def path_lateral_m(pts_xy_m: np.ndarray, curvature_1pm: float) -> np.ndarray:
    # signed distance from the predicted arc, positive to the left
    if curvature_1pm == 0.0:
        return pts_xy_m[:, 1]
    radius_m = 1.0 / curvature_1pm
    return np.sign(radius_m) * (abs(radius_m) - np.hypot(pts_xy_m[:, 0], pts_xy_m[:, 1] - radius_m))


def path_offset_m(pts_xy_m: np.ndarray, curvature_1pm: float) -> np.ndarray:
    return np.abs(path_lateral_m(pts_xy_m, curvature_1pm))


def lead_range_m(pts_xy_m: np.ndarray, half_width_m: float = 1.5, curvature_1pm: float = 0.0) -> float | None:
    on_path = (pts_xy_m[:, 0] > 0.0) & (path_offset_m(pts_xy_m, curvature_1pm) < half_width_m)
    ahead_x_m = pts_xy_m[on_path, 0]
    return float(ahead_x_m.min()) if ahead_x_m.size else None


def drop_matched_clusters(cluster_xy_m: np.ndarray, camera_xy_m: np.ndarray, gate_x_m: float = 2.0,
                          gate_y_m: float = 1.5) -> np.ndarray:
    # a lidar cluster on top of a camera object is the same thing, and the camera one carries the class
    if not len(cluster_xy_m) or not len(camera_xy_m):
        return cluster_xy_m
    near_x = np.abs(cluster_xy_m[:, None, 0] - camera_xy_m[None, :, 0]) < gate_x_m
    near_y = np.abs(cluster_xy_m[:, None, 1] - camera_xy_m[None, :, 1]) < gate_y_m
    return cluster_xy_m[~(near_x & near_y).any(axis=1)]


def crossing_range_m(tracks: np.ndarray, ego_speed_mps: float, half_width_m: float = 1.5,
                     min_lateral_speed_mps: float = 0.5, horizon_s: float = 5.0,
                     near_range_m: float = 30.0, max_range_m: float = 40.0,
                     far_lateral_sigmas: float = 5.0,
                     far_closing_slack_mps: float = 2.0) -> tuple[float, float] | None:
    # tracks are rows of range ahead, lateral offset from the path, their rates and the lateral rate's error. an object that
    # will be on the path when the car reaches it counts, even if it is still beside it. returns the nearest one's range
    # and closing speed
    if not len(tracks):
        return None
    x_m, lat_m, vx_mps, vlat_mps, vlat_err_mps = tracks.T
    closing_mps = np.clip(-vx_mps, 0.0, ego_speed_mps + 1.0)
    arrive_s = x_m / np.maximum(closing_mps, 0.1)
    lat_speed_mps = np.where(np.abs(vlat_mps) >= min_lateral_speed_mps, vlat_mps, 0.0)
    # far away a few lidar points jump around a parked car, and a short line through them can look like walking. hits
    # that slide along a barrier drift inward too, but they run along with the car and what crosses the road does not
    far_crossing = (lat_speed_mps != 0.0) & (np.abs(vlat_mps) >= far_lateral_sigmas * vlat_err_mps) & (
        closing_mps >= ego_speed_mps - far_closing_slack_mps)
    in_range = (x_m < near_range_m) | ((x_m < max_range_m) & far_crossing)
    on_path = (x_m > 0.0) & in_range & (closing_mps > 0.5) & (arrive_s < horizon_s) & (np.abs(lat_m + lat_speed_mps * arrive_s) < half_width_m)
    if not on_path.any():
        return None
    nearest = np.flatnonzero(on_path)[np.argmin(x_m[on_path])]
    return float(x_m[nearest]), float(closing_mps[nearest])


def required_decel_mps2(range_m: float, closing_mps: float, ego_speed_mps: float,
                        target_decel_mps2: float, p: AebParams) -> float:
    # a target cannot close faster than the ego drives, so a bigger estimate is a range glitch
    closing_mps = min(closing_mps, ego_speed_mps + p.max_closing_excess_mps)
    if closing_mps < p.min_closing_speed_mps:
        return 0.0
    eff_range_m = max(range_m - closing_mps * p.latency_s - p.margin_m, 0.1)
    rel_decel_mps2 = closing_mps ** 2 / (2.0 * eff_range_m)
    if target_decel_mps2 < p.min_target_decel_mps2:
        return rel_decel_mps2
    # a braking target keeps rolling until it stops, which buys the ego that extra distance
    target_stop_m = max(ego_speed_mps - closing_mps, 0.0) ** 2 / (2.0 * target_decel_mps2)
    return max(rel_decel_mps2, ego_speed_mps ** 2 / (2.0 * (eff_range_m + target_stop_m)))


class AebStateMachine:
    def __init__(self, params: AebParams | None = None):
        self.p = params or AebParams()
        self.reset()

    def reset(self):
        self.state = AebState.IDLE
        self.since_s = 0.0
        self.hold_until_s = 0.0
        self.brake_cmd = 0.0
        self.target_decel_mps2 = 0.0
        self.decel_since_s: float | None = None
        self.low_since_s: float | None = None
        self.track_since_s: float | None = None
        self.full_low_since_s: float | None = None
        self.wanted_since_s: dict[int, float] = {}
        self.prev_step_s = 0.0

    def _set(self, state: AebState, now_s: float):
        if state != self.state:
            self.state, self.since_s = state, now_s

    def _confirmed_target_decel(self, now_s: float, est_mps2: float) -> float:
        p = self.p
        if est_mps2 < p.min_target_decel_mps2:
            self.decel_since_s = None
            return 0.0
        self.decel_since_s = now_s if self.decel_since_s is None else self.decel_since_s
        # the estimate is noisy enough that a short spike looks like a braking target
        strong = est_mps2 >= p.strong_target_decel_mps2
        return est_mps2 if strong or now_s - self.decel_since_s >= p.target_decel_confirm_s else 0.0

    def _wanted(self, ratio: float) -> AebState:
        p = self.p
        if ratio >= p.full_ratio:
            return AebState.FULL_BRAKE
        if ratio >= p.partial_ratio:
            return AebState.PARTIAL_BRAKE
        return AebState.WARNING if ratio >= p.warn_ratio else AebState.IDLE

    def _debounced(self, now_s: float, wanted: AebState, ratio: float) -> AebState:
        p = self.p
        idx = ESCALATION.index(wanted)
        for level in range(FIRST_BRAKING, len(ESCALATION)):
            if idx >= level:
                self.wanted_since_s.setdefault(level, now_s)
            else:
                self.wanted_since_s.pop(level, None)
        if ratio >= p.urgent_ratio:
            return AebState.FULL_BRAKE
        if idx < FIRST_BRAKING:
            return wanted
        needed_s = {FULL_BRAKE_IDX: p.full_confirm_s}
        held = [level for level, since_s in self.wanted_since_s.items()
                if now_s - since_s >= needed_s.get(level, p.confirm_s) - 1e-9]
        return ESCALATION[max(held)] if held else AebState.WARNING

    def _step_down_from_full(self, now_s: float, ratio: float):
        p = self.p
        if self.state != AebState.FULL_BRAKE or ratio >= p.partial_ratio:
            self.full_low_since_s = None
            return
        self.full_low_since_s = now_s if self.full_low_since_s is None else self.full_low_since_s
        if now_s - self.full_low_since_s >= p.full_release_s:
            self._set(AebState.PARTIAL_BRAKE, now_s)
            self.full_low_since_s = None
            self.wanted_since_s.pop(FULL_BRAKE_IDX, None)

    def _release_if_threat_gone(self, now_s: float, ratio: float, rolling_to_stopped: bool):
        p = self.p
        if ratio >= p.release_ratio or rolling_to_stopped:
            self.low_since_s = None
            return
        self.low_since_s = now_s if self.low_since_s is None else self.low_since_s
        if now_s - self.low_since_s >= p.release_s:
            self._set(AebState.IDLE, now_s)
            self.target_decel_mps2, self.low_since_s = 0.0, None
            self.wanted_since_s.clear()

    def step(self, now_s: float, ego_speed_mps: float, range_m: float | None, closing_mps: float,
             target_decel_mps2: float = 0.0) -> tuple[AebState, float, float, float]:
        p = self.p
        if range_m is None:
            self.track_since_s = None
        elif self.track_since_s is None:
            self.track_since_s = now_s
        # the slope of a young track is the least certain, and a few tenths of a metre of range bias fakes a metre per second
        if self.track_since_s is not None and now_s - self.track_since_s < p.young_track_s:
            closing_mps = min(closing_mps, ego_speed_mps + p.young_closing_excess_mps)
        ttc_s = compute_ttc(range_m, closing_mps, p.min_closing_speed_mps)
        dt_s, self.prev_step_s = now_s - self.prev_step_s, now_s

        if self.state == AebState.HOLD:
            if now_s >= self.hold_until_s:
                self._set(AebState.IDLE, now_s)
            return self.state, p.full_brake, ttc_s, 0.0

        braking = self.state in BRAKING
        if braking and ego_speed_mps <= p.stopped_speed_mps:
            self._set(AebState.HOLD, now_s)
            self.hold_until_s = now_s + p.hold_time_s
            return self.state, p.full_brake, ttc_s, 0.0

        confirmed_mps2 = self._confirmed_target_decel(now_s, target_decel_mps2)
        # our own braking shrinks the measured closing acceleration, so keep the confirmed value from before it started
        self.target_decel_mps2 = max(self.target_decel_mps2, confirmed_mps2) if braking else confirmed_mps2
        a_req_mps2 = 0.0 if range_m is None else required_decel_mps2(
            range_m, closing_mps, ego_speed_mps, self.target_decel_mps2, p)
        ratio = a_req_mps2 / p.max_decel_mps2

        if braking:
            # near standstill the required decel is tiny, but a released car creeps on into a stopped object
            rolling_to_stopped = range_m is not None and ego_speed_mps - closing_mps < p.stopped_target_mps
            self._release_if_threat_gone(now_s, ratio, rolling_to_stopped)
            self._step_down_from_full(now_s, ratio)
            braking = self.state in BRAKING

        target = self._debounced(now_s, self._wanted(ratio), ratio)
        escalating = ESCALATION.index(target) > ESCALATION.index(self.state)
        dwelling = now_s - self.since_s < p.min_dwell_s
        # once braking, only escalate until released or stopped; below that, dwell to stop threshold flicker
        if escalating or (not braking and not dwelling):
            self._set(target, now_s)

        if self.state in BRAKING:
            demand = (p.partial_decel_margin * a_req_mps2 - p.brake_offset_mps2) / p.brake_gain_mps2
            if self.state == AebState.FULL_BRAKE:
                self.brake_cmd = p.full_brake
            else:
                # follow the demand down slowly: a latched peak from a noisy estimate keeps braking harder than needed
                decayed = self.brake_cmd - p.brake_decay_per_s * max(dt_s, 0.0)
                self.brake_cmd = max(float(np.clip(demand, p.min_partial_brake, p.full_brake)), decayed)
        else:
            self.brake_cmd = 0.0
        return self.state, self.brake_cmd, ttc_s, a_req_mps2
