import csv
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

from aeb_fusion.geometry import nearest_cluster_xyz, project_to_image

CAM_IN_LIDAR_M, BUMPER_M, MIN_Z_M = np.array([1.5, 0.0, -0.2]), 2.5, -1.6


def read_bag(bag_dir: Path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    k, clouds, dets, gap = None, {}, [], []
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        if topic == "/ego/camera/camera_info" and k is None:
            k = np.array(deserialize_message(raw, types[topic]).k).reshape(3, 3)
        elif topic == "/ego/lidar/points":
            m = deserialize_message(raw, types[topic])
            clouds[(m.header.stamp.sec, m.header.stamp.nanosec)] = point_cloud2.read_points_numpy(m, field_names=("x", "y", "z"), skip_nans=True)
        elif topic == "/aeb/detections_2d":
            dets.append(deserialize_message(raw, types[topic]))
        elif topic == "/ground_truth/gap":
            gap.append((t_ns * 1e-9, deserialize_message(raw, types[topic]).data))
    return k, clouds, dets, np.array(gap)


def fused_range_m(pts: np.ndarray, k: np.ndarray, det_msg, min_z_m: float) -> tuple[float, np.ndarray | None]:
    u_px, v_px, in_front = project_to_image(pts, CAM_IN_LIDAR_M, k)
    best, best_box = np.nan, None
    for det in det_msg.detections:
        box = (det.bbox.center.position.x, det.bbox.center.position.y, det.bbox.size_x, det.bbox.size_y)
        xyz = nearest_cluster_xyz(pts, u_px, v_px, in_front, box, 1.0, 2, min_z_m=min_z_m)
        if xyz is not None and abs(xyz[1]) < 1.5 and (np.isnan(best) or xyz[0] - BUMPER_M < best):
            best, best_box = xyz[0] - BUMPER_M, box
    return best, best_box


def main():
    runs = dict(arg.split("=") for arg in sys.argv[1:])
    rows, box_rows = [], []
    for label, bag_dir in runs.items():
        k, clouds, dets, gap = read_bag(next(Path(bag_dir).iterdir()))
        t0_s = None
        worst_diff_m, worst = 0.0, None
        for det_msg in dets:
            key = (det_msg.header.stamp.sec, det_msg.header.stamp.nanosec)
            if key not in clouds or not det_msg.detections:
                continue
            t_s = key[0] + key[1] * 1e-9
            gap_m = float(gap[gap[:, 0] <= t_s][-1, 1]) if (gap[:, 0] <= t_s).any() else np.nan
            if np.isnan(gap_m) or gap_m > 70:
                continue
            t0_s = t0_s or t_s
            pts = clouds[key]
            all_m, box = fused_range_m(pts, k, det_msg, -np.inf)
            cut_m, _ = fused_range_m(pts, k, det_msg, MIN_Z_M)
            rows.append((label, round(t_s - t0_s, 3), round(gap_m, 2), round(all_m, 2), round(cut_m, 2)))
            # a frame where the cut moves the range beats one it empties, because the side view then shows both surfaces
            if np.isnan(all_m):
                diff_m = 0.0
            elif np.isnan(cut_m):
                diff_m = min(abs(all_m - gap_m), 5.0) * 0.1
            else:
                diff_m = abs(all_m - cut_m)
            diff_m = diff_m if diff_m > 0.05 else 0.0
            if diff_m > worst_diff_m and box is not None:
                worst_diff_m, worst = diff_m, (t_s - t0_s, gap_m, pts, box, k)
        if worst is not None:
            t_s, gap_m, pts, box, k = worst
            u_px, v_px, in_front = project_to_image(pts, CAM_IN_LIDAR_M, k)
            cx, cy, w, h = box
            in_box = in_front & (np.abs(u_px - cx) < w / 2) & (np.abs(v_px - cy) < h / 2)
            box_rows += [(label, round(t_s, 3), round(gap_m, 2), round(x - BUMPER_M, 3), round(z, 3)) for x, z in pts[in_box][:, [0, 2]]]
    with open("benchmarks/ground_replay.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["run", "t_s", "true_gap_m", "range_all_points_m", "range_road_cut_m"])
        writer.writerows(rows)
    with open("benchmarks/ground_box_points.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["run", "t_s", "true_gap_m", "x_from_bumper_m", "z_lidar_m"])
        writer.writerows(box_rows)
    print(len(rows), "frames,", len(box_rows), "box points")


if __name__ == "__main__":
    main()
