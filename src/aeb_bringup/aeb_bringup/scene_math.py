import math

import numpy as np

# time a carla walker loses while ramping up to walking speed, measured at 5 km/h
WALKER_RAMP_S = 0.3


def lane_change(t_s: float, duration_s: float, shift_m: float) -> tuple[float, float]:
    u = min(max(t_s / duration_s, 0.0), 1.0)
    offset_m = shift_m * 0.5 * (1.0 - math.cos(math.pi * u))
    rate_mps = shift_m * 0.5 * math.pi / duration_s * math.sin(math.pi * u)
    return offset_m, rate_mps


def walker_lead_s(offset_m: float, speed_mps: float) -> float:
    return offset_m / speed_mps + WALKER_RAMP_S


def clearance_m(along_m: float, lat_m: float, front_m: float, back_m: float, half_width_m: float,
                radius_m: float) -> float:
    """Distance from a round target to the car's footprint, both given in the car frame. Zero or less is contact."""
    dx_m = max(along_m - front_m, -back_m - along_m, 0.0)
    dy_m = max(abs(lat_m) - half_width_m, 0.0)
    return math.hypot(dx_m, dy_m) - radius_m


def path_coords(path_xy: np.ndarray, point_xy: np.ndarray) -> tuple[float, float]:
    """Arc length and lateral offset of a point against a polyline, positive to the right in carla's frame."""
    seg = np.diff(path_xy, axis=0)
    seg_len = np.linalg.norm(seg, axis=1)
    rel = point_xy - path_xy[:-1]
    u = np.clip(np.sum(rel * seg, axis=1) / seg_len ** 2, 0.0, 1.0)
    foot = rel - seg * u[:, None]
    i = int(np.argmin(np.linalg.norm(foot, axis=1)))
    tangent = seg[i] / seg_len[i]
    s_m = float(seg_len[:i].sum() + u[i] * seg_len[i])
    return s_m, float(foot[i] @ np.array([-tangent[1], tangent[0]]))


def path_pose(path_xy: np.ndarray, s_m: float, lat_m: float = 0.0) -> tuple[np.ndarray, float]:
    seg = np.diff(path_xy, axis=0)
    seg_len = np.linalg.norm(seg, axis=1)
    arc_m = np.concatenate([[0.0], np.cumsum(seg_len)])
    i = int(np.clip(np.searchsorted(arc_m, s_m, side="right") - 1, 0, len(seg) - 1))
    tangent = seg[i] / seg_len[i]
    xy = path_xy[i] + tangent * (s_m - arc_m[i]) + np.array([-tangent[1], tangent[0]]) * lat_m
    return xy, math.atan2(tangent[1], tangent[0])


def pursuit_curvature(pos_xy: np.ndarray, yaw_rad: float, goal_xy: np.ndarray) -> float:
    delta = goal_xy - pos_xy
    alpha_rad = math.atan2(delta[1], delta[0]) - yaw_rad
    return 2.0 * math.sin(alpha_rad) / float(np.linalg.norm(delta))
