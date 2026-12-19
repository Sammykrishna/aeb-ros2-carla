import cv2
import numpy as np

MAX_SLOPE = 0.12


def fit_ground(pts_lidar: np.ndarray, x_min_m: float = 3.0, x_max_m: float = 45.0, half_width_m: float = 4.0,
               band_m: float = 0.15, iters: int = 3) -> tuple[float, float] | None:
    near = pts_lidar[(pts_lidar[:, 0] > x_min_m) & (pts_lidar[:, 0] < x_max_m) & (np.abs(pts_lidar[:, 1]) < half_width_m)]
    if len(near) < 50:
        return None
    # most points near the car are road, so the low end of the heights is a good start
    z0_m, slope = float(np.percentile(near[:, 2], 10)), 0.0
    for _ in range(iters):
        inlier = np.abs(near[:, 2] - (z0_m + slope * near[:, 0])) < band_m
        if inlier.sum() < 30:
            return None
        slope, z0_m = (float(v) for v in np.polyfit(near[inlier, 0], near[inlier, 2], 1))
    return (z0_m, slope) if abs(slope) < MAX_SLOPE else None


def object_points(pts_lidar: np.ndarray, ground: tuple[float, float], min_height_m: float = 0.25,
                  max_height_m: float = 2.2, x_min_m: float = 2.0, x_max_m: float = 70.0,
                  half_width_m: float = 6.0) -> np.ndarray:
    z0_m, slope = ground
    height_m = pts_lidar[:, 2] - (z0_m + slope * pts_lidar[:, 0])
    keep = ((height_m > min_height_m) & (height_m < max_height_m) & (pts_lidar[:, 0] > x_min_m)
            & (pts_lidar[:, 0] < x_max_m) & (np.abs(pts_lidar[:, 1]) < half_width_m))
    return pts_lidar[keep, :2]


def to_current_frame(pts_xy_m: np.ndarray, speed_mps: float, yaw_rate_rps: float, dt_s: float) -> np.ndarray:
    # the car has moved along its heading and turned since these points were measured
    yaw_rad = yaw_rate_rps * dt_s
    shift_m = speed_mps * dt_s * np.array([np.cos(yaw_rad / 2), np.sin(yaw_rad / 2)])
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    return (pts_xy_m - shift_m) @ np.array([[c, -s], [s, c]])


def cluster_objects(pts_xy_m: np.ndarray, frame_ids: np.ndarray, current_frame: int, cell_m: float = 0.3, x_max_m: float = 70.0,
                    half_width_m: float = 6.0, min_points: int = 3, min_frames: int = 3, max_width_m: float = 4.0,
                    depth_window_m: float = 0.5) -> np.ndarray:
    # rows of range, lateral offset, point count, frame count and width of each cluster, nearest first
    ix = (pts_xy_m[:, 0] / cell_m).astype(int)
    iy = ((pts_xy_m[:, 1] + half_width_m) / cell_m).astype(int)
    nx, ny = int(x_max_m / cell_m) + 1, int(2 * half_width_m / cell_m) + 1
    inside = (pts_xy_m[:, 0] >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    pts_xy_m, frame_ids, ix, iy = pts_xy_m[inside], frame_ids[inside], ix[inside], iy[inside]
    if not len(pts_xy_m):
        return np.empty((0, 5))
    grid = np.zeros((nx, ny), np.uint8)
    grid[ix, iy] = 1
    # a gap of two empty cells still joins, which a child's few returns need
    _, labels = cv2.connectedComponents(cv2.dilate(grid, np.ones((3, 3), np.uint8)), connectivity=8)
    point_label = labels[ix, iy]
    rows = []
    for label in np.unique(point_label):
        members = point_label == label
        if members.sum() < min_points or len(np.unique(frame_ids[members])) < min_frames:
            continue
        width_m = np.ptp(pts_xy_m[members, 1])
        if width_m > max_width_m:
            continue
        # older frames say something is there, only the current one says where: they are corrected for the car's
        # motion and not the target's, so a cluster that lost its current points would drift toward the car
        now = members & (frame_ids == current_frame)
        if not now.any():
            continue
        near_x_m = pts_xy_m[now, 0].min()
        at_front = now & (pts_xy_m[:, 0] < near_x_m + depth_window_m)
        rows.append((near_x_m, np.median(pts_xy_m[at_front, 1]), members.sum(), len(np.unique(frame_ids[members])), width_m))
    return np.array(sorted(rows)).reshape(-1, 5)
