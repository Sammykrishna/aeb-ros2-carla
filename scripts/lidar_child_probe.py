import sys
from pathlib import Path

import numpy as np
from sensor_msgs_py import point_cloud2

from latency_analysis import read_bag
from aeb_fusion.geometry import project_to_image

BUMPER_M = 2.5
CAM_IN_LIDAR_M = np.array([1.5, 0.0, -0.2])
BINS = [(5, 10), (10, 15), (15, 20), (20, 25), (25, 30), (30, 40)]


def frames(bag_dir: Path):
    bag = read_bag(str(next(bag_dir.iterdir())))
    gt_t = np.array([t for t, _ in bag["/ground_truth/gap"]])
    gap = np.array([m.data for _, m in bag["/ground_truth/gap"]])
    lat = np.array([m.data for _, m in bag["/ground_truth/lateral_offset"]])
    K = np.array(bag["/ego/camera/camera_info"][0][1].k).reshape(3, 3)
    dets = bag["/aeb/detections_2d"]
    for t, cloud in bag["/ego/lidar/points"]:
        stamp_s = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
        i = int(np.argmin(np.abs(gt_t - stamp_s)))
        d2 = min(dets, key=lambda d: abs(d[1].header.stamp.sec + d[1].header.stamp.nanosec * 1e-9 - stamp_s))[1]
        yield gap[i], lat[i], point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True), K, d2


if __name__ == "__main__":
    scene, seeds = sys.argv[1], [int(s) for s in sys.argv[2:]]
    rows = []
    for seed in seeds:
        for gap_m, lat_m, pts, K, d2 in frames(Path(f"../bags_lidar/{scene}-{seed}")):
            if gap_m <= 0:
                continue
            x_t = gap_m + BUMPER_M
            near = pts[(np.abs(pts[:, 0] - x_t) < 1.5) & (np.abs(pts[:, 1] + lat_m) < 0.7) & (pts[:, 2] > -1.75)]
            u, v, ok = project_to_image(pts, CAM_IN_LIDAR_M, K)
            box_pts = box_pts_z = 0
            if len(d2.detections):
                d = d2.detections[0]
                cx, cy, w, h = d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y
                in_box = ok & (np.abs(u - cx) < w / 2) & (np.abs(v - cy) < h / 2)
                box_pts, box_pts_z = int(in_box.sum()), int((in_box & (pts[:, 2] > -1.6)).sum())
            rows.append((gap_m, lat_m, len(near), (near[:, 2] > -1.6).sum() if len(near) else 0,
                         len(d2.detections), box_pts, box_pts_z, near[:, 2].min() if len(near) else np.nan,
                         near[:, 2].max() if len(near) else np.nan))
    r = np.array(rows, dtype=float)
    print(f"{scene} seeds {seeds}: {len(r)} frames. child region = within 1.5 m in range and 0.7 m sideways of the true position, above the road.\n"
          f"columns: gap bin | frames | region has >=1, >=2, >=3 points | has >=1 above -1.6 | 2d box present | box >=2 points after z filter | median points in region")
    for lo, hi in BINS:
        m = r[(r[:, 0] >= lo) & (r[:, 0] < hi)]
        if not len(m):
            continue
        has_box = m[:, 4] > 0
        print(f" {lo:2d}-{hi:2d} m {len(m):4d} | {np.mean(m[:, 2] >= 1):.2f} {np.mean(m[:, 2] >= 2):.2f} {np.mean(m[:, 2] >= 3):.2f} | "
              f"{np.mean(m[:, 3] >= 1):.2f} | {np.mean(has_box):.2f} {np.mean(m[has_box, 6] >= 2) if has_box.any() else float('nan'):.2f} | {np.median(m[:, 2]):.0f}")
