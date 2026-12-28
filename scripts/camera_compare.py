"""Drive at a target without braking and run the detector on several camera sizes at the same tick."""
import argparse
import csv
import math
import queue
from pathlib import Path

import carla
import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from ultralytics import YOLO

from aeb_bringup.carla_scenario_node import (DEFAULT_WEATHER, DT_S, LIDAR_ATTRS, WALK_SPEED_MPS, WEATHERS,
                                             attach_sensor, gap_to_target, hold_velocity, lidar_to_pts_ros,
                                             spawn_on_lane, spawn_targets, sync_settings)
from aeb_bringup.scene_math import walker_lead_s
from aeb_fusion.geometry import nearest_cluster_xyz, project_to_image

SIZES = {"960": (960, 540), "1280": (1280, 720), "1600": (1600, 900), "1920": (1920, 1080)}
CAM_TF = carla.Transform(carla.Location(x=1.5, z=1.6))
CAM_IN_LIDAR_M = np.array([1.5, 0.0, -0.2])
MIN_Z_M = -1.6
SCENES = ["PED_cross_30", "PED_cross_40", "PED_cross_60", "CCRs_50_flat", "FP_none_flat"]
ROAD_USERS = [0, 1, 2, 3, 5, 7]
CONF = 0.4
CAMERAS = [*SIZES, "960+crop"]


def boxes_px(model: YOLO, imgs: list[np.ndarray], imgsz: int) -> list[np.ndarray]:
    results = model.predict(imgs, conf=CONF, imgsz=imgsz, classes=ROAD_USERS, device="cuda:0", verbose=False)
    return [r.boxes.xyxy.cpu().numpy() for r in results]


def detect(model: YOLO, name: str, frames: dict[str, np.ndarray]) -> np.ndarray:
    if name != "960+crop":
        return boxes_px(model, [frames[name]], SIZES[name][0])[0]
    full = frames["1920"]
    small = cv2.resize(full, (960, 540), interpolation=cv2.INTER_AREA)
    wide, mid = boxes_px(model, [small, full[270:810, 480:1440]], 960)
    return np.vstack([wide * 2.0, mid + np.array([480, 270, 480, 270])])


def true_box_px(cam_tf: carla.Transform, actor: carla.Actor, w_px: int, h_px: int) -> np.ndarray | None:
    verts = np.array([[v.x, v.y, v.z, 1.0] for v in actor.bounding_box.get_world_vertices(actor.get_transform())])
    fwd, right, up = (np.array(cam_tf.get_inverse_matrix()) @ verts.T)[:3]
    if fwd.min() < 0.5:
        return None
    f_px = w_px / 2  # 90 degree lens
    u_px, v_px = w_px / 2 + f_px * right / fwd, h_px / 2 - f_px * up / fwd
    return np.array([u_px.min(), v_px.min(), u_px.max(), v_px.max()])


def on_target(boxes: np.ndarray, true_px: np.ndarray) -> np.ndarray:
    # box centre inside the true box and a height within a factor of two, since iou is erratic on a 10 px child
    cx, cy = (boxes[:, 0] + boxes[:, 2]) / 2, (boxes[:, 1] + boxes[:, 3]) / 2
    ratio = (boxes[:, 3] - boxes[:, 1]) / (true_px[3] - true_px[1])
    return ((cx > true_px[0]) & (cx < true_px[2]) & (cy > true_px[1]) & (cy < true_px[3])
            & (ratio > 0.5) & (ratio < 2.0))


def fused(boxes: np.ndarray, pts_lidar: np.ndarray, w_px: int, h_px: int, true_x_m: float, min_points: int) -> bool:
    K = np.array([[w_px / 2, 0.0, w_px / 2], [0.0, w_px / 2, h_px / 2], [0.0, 0.0, 1.0]])
    u_px, v_px, in_front = project_to_image(pts_lidar, CAM_IN_LIDAR_M, K)
    for x1, y1, x2, y2 in boxes:
        xyz_m = nearest_cluster_xyz(pts_lidar, u_px, v_px, in_front, ((x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1),
                                    1.0, min_points, min_z_m=MIN_Z_M)
        if xyz_m is not None and abs(xyz_m[0] - true_x_m) < 1.5:
            return True
    return False


def take(q: queue.Queue, frame: int):
    while (data := q.get(timeout=30.0)).frame != frame:
        pass
    return data


def drive(world: carla.World, cfg: dict, weather: str, shift_m: float, out_dir: Path):
    actors: list[carla.Actor] = []
    cfg = dict(cfg, gap_m=cfg["gap_m"] + shift_m) if cfg["gap_m"] else cfg
    try:
        wp = world.get_map().get_waypoint_xodr(*cfg["spawn"])
        ego = spawn_on_lane(world, "vehicle.tesla.model3", wp)
        actors.append(ego)
        targets = spawn_targets(world, ego, wp, cfg, actors, None)
        tgt = targets[0] if targets else None
        tf = ego.get_transform()
        params = dict(DEFAULT_WEATHER, **WEATHERS[weather])
        if weather == "low_sun":
            params["sun_azimuth_angle"] = (tf.rotation.yaw + 180.0) % 360.0
        world.set_weather(carla.WeatherParameters(**params))
        ego.set_light_state(carla.VehicleLightState(carla.VehicleLightState.LowBeam | carla.VehicleLightState.Position)
                            if weather == "night" else carla.VehicleLightState.NONE)
        queues = {}
        for name, (w_px, h_px) in SIZES.items():
            cam = attach_sensor(world, "sensor.camera.rgb",
                                dict(image_size_x=str(w_px), image_size_y=str(h_px), fov="90"), CAM_TF, ego)
            actors.append(cam)
            queues[name] = queue.Queue()
            cam.listen(queues[name].put)
        lidar = attach_sensor(world, "sensor.lidar.ray_cast", LIDAR_ATTRS, carla.Transform(carla.Location(z=1.8)), ego)
        actors.append(lidar)
        queues["lidar"] = queue.Queue()
        lidar.listen(queues["lidar"].put)
        for _ in range(20):  # exposure settles over the first frames after a weather change
            hold_velocity(ego, tf.get_forward_vector(), 0.0)
            frame = world.tick()
            for q in queues.values():
                take(q, frame)

        speed_mps, walking = cfg["ego_kmh"] / 3.6, False
        for tick in range(int(cfg.get("duration_s", 15.0) / DT_S)):
            gap_m, lat_m = gap_to_target(ego, tgt) if tgt else (math.nan, math.nan)
            if tgt and gap_m < 3.0:
                break
            if cfg["type"] == "crossing":
                walking = walking or gap_m / speed_mps <= walker_lead_s(abs(lat_m), WALK_SPEED_MPS)
                if walking:
                    tgt.apply_control(carla.WalkerControl(direction=tf.get_right_vector() * -1.0, speed=WALK_SPEED_MPS))
            elif tgt:
                tgt.apply_control(carla.VehicleControl(hand_brake=True))
            hold_velocity(ego, tf.get_forward_vector(), speed_mps)
            frame = world.tick()
            data = {name: take(q, frame) for name, q in queues.items()}
            gap_m = gap_to_target(ego, tgt)[0] if tgt else math.nan
            if tick % 2:
                continue
            boxes = {n: true_box_px(data[n].transform, tgt, w, h) if tgt else None for n, (w, h) in SIZES.items()}
            if tgt and boxes["1920"] is None:
                continue
            for name, (w_px, h_px) in SIZES.items():
                img = np.frombuffer(data[name].raw_data, np.uint8).reshape(h_px, w_px, 4)[:, :, :3]
                cv2.imwrite(str(out_dir / f"{tick:03d}_{name}.png"), img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
            np.savez(out_dir / f"{tick:03d}.npz", gap_m=gap_m, pts_lidar=lidar_to_pts_ros(data["lidar"].raw_data),
                     **{f"box_{n}": b for n, b in boxes.items() if b is not None})
    finally:
        for actor in reversed(actors):
            if isinstance(actor, carla.Sensor):
                actor.stop()
            actor.destroy()
        world.tick()


def capture(data_dir: Path, scenes: list[str], weathers: list[str], repeats: int):
    with open(get_package_share_directory("aeb_bringup") + "/config/scenarios.yaml") as f:
        scenarios = yaml.safe_load(f)
    client = carla.Client("localhost", 2000)
    client.set_timeout(120.0)
    world = client.get_world()
    if not world.get_map().name.endswith("Town04"):
        world = client.load_world("Town04")
    original = world.get_settings()
    world.apply_settings(sync_settings(world))
    try:
        for weather in weathers:
            for scene in scenes:
                for rep in range(repeats):
                    out_dir = data_dir / f"{scene}-{weather}-{rep}"
                    out_dir.mkdir(parents=True, exist_ok=True)
                    drive(world, scenarios[scene], weather, 0.6 * rep, out_dir)
                    print(f"{out_dir.name}  {len(list(out_dir.glob('*.npz')))} frames", flush=True)
    finally:
        world.apply_settings(original)


def score(data_dir: Path, model: YOLO, out_csv: str):
    with open(out_csv, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["scene", "weather", "rep", "camera", "tick", "gap_m", "hits", "true_h_px", "fused_2pt", "fused_1pt"])
        for run_dir in sorted(data_dir.iterdir()):
            scene, weather, rep = run_dir.name.rsplit("-", 2)
            for npz in sorted(run_dir.glob("*.npz")):
                data = np.load(npz)
                imgs = {n: cv2.imread(str(run_dir / f"{npz.stem}_{n}.png")) for n in SIZES}
                for name in CAMERAS:
                    size = name if name in SIZES else "1920"
                    found = detect(model, name, imgs)
                    if f"box_{size}" not in data:
                        writer.writerow([scene, weather, rep, name, npz.stem, "", len(found), "", "", ""])
                        continue
                    true_px, gap_m = data[f"box_{size}"], float(data["gap_m"])
                    good = found[on_target(found, true_px)]
                    hit = [int(fused(good, data["pts_lidar"], *SIZES[size], gap_m + 2.5, n)) for n in (2, 1)]
                    writer.writerow([scene, weather, rep, name, npz.stem, f"{gap_m:.2f}", len(good),
                                     f"{true_px[3] - true_px[1]:.1f}", *hit])
            print(run_dir.name, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("step", choices=["capture", "score"])  # apart, because 6 GB does not hold epic carla and the detector
    parser.add_argument("--data", type=Path, default=Path("bags_camera"))
    parser.add_argument("--model", default="yolo11s.pt")
    parser.add_argument("--scenes", nargs="+", default=SCENES)
    parser.add_argument("--weathers", nargs="+", default=list(WEATHERS))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--out", default="benchmarks/camera_compare.csv")
    args = parser.parse_args()
    if args.step == "capture":
        capture(args.data, args.scenes, args.weathers, args.repeats)
    else:
        score(args.data, YOLO(args.model), args.out)
    print("all done", flush=True)


if __name__ == "__main__":
    main()
