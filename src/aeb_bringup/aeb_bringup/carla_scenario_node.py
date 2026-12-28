import json
import math
import queue
import time

import carla
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from aeb_common.qos import declare_stream_qos
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Float32, String
from vision_msgs.msg import Detection3DArray

from .scenario_cfg import jitter_cfg
from .scene_math import clearance_m, lane_change, path_coords, path_pose, pursuit_curvature, walker_lead_s

DT_S = 0.05
PHYSICS_SUBSTEPS = 16  # at carla's default 10 ms sub-step physx locks braked wheels below about 20 km/h
MAX_START_MISALIGN_M = 0.3
MAX_DRIFT_M = 0.5
MAX_TARGET_ROLL_DEG = 10.0
ZERO = carla.Vector3D(0.0, 0.0, 0.0)
NO_TARGET_GAP_M = 999.0
STATE_COLORS = {"IDLE": (0, 200, 0), "WARNING": (255, 200, 0), "PARTIAL_BRAKE": (255, 120, 0),
                "FULL_BRAKE": (255, 0, 0), "HOLD": (0, 120, 255)}
FOV_DEG = 90.0
LATE_TICK_S = 1.1 * DT_S
LIDAR_ATTRS = dict(channels="32", range="100", points_per_second="600000",
                   rotation_frequency="20", upper_fov="10", lower_fov="-30")
WALK_SPEED_MPS = 5.0 / 3.6
WALK_SPEED_TOL_KMH = 0.2
MAX_TRACKING_ERR_M = 0.3  # how far a scripted car or the ego on a curve may stray from its line
LOOKAHEAD_M = 8.0
WHEELBASE_M, MAX_STEER_DEG = 2.9, 70.0
# town04's own weather, set on every run so a crashed weather run cannot leak into the next one
DEFAULT_WEATHER = dict(cloudiness=10.0, precipitation=0.0, precipitation_deposits=10.0, wind_intensity=30.0,
                       sun_azimuth_angle=150.0, sun_altitude_angle=60.0, fog_density=40.0, fog_distance=60.0,
                       fog_falloff=2.0, wetness=30.0, scattering_intensity=1.0, mie_scattering_scale=0.03,
                       rayleigh_scattering_scale=0.0331, dust_storm=0.0)
WEATHERS = {"default": {},
            "rain": dict(cloudiness=100.0, precipitation=100.0, precipitation_deposits=80.0, wetness=100.0,
                         wind_intensity=50.0, sun_altitude_angle=45.0),
            "fog": dict(cloudiness=60.0, fog_density=60.0, fog_distance=5.0, fog_falloff=0.2, sun_altitude_angle=45.0),
            "low_sun": dict(cloudiness=5.0, sun_altitude_angle=5.0),
            "night": dict(sun_altitude_angle=-30.0)}


def is_straight(wp: carla.Waypoint, length_m: float, max_yaw_deg: float = 0.5) -> bool:
    cur = wp
    for _ in range(int(length_m // 5)):
        nxt = cur.next(5.0)
        if not nxt:
            return False
        cur = nxt[0]
        dyaw_deg = abs((cur.transform.rotation.yaw - wp.transform.rotation.yaw + 180) % 360 - 180)
        if cur.is_junction or dyaw_deg > max_yaw_deg:
            return False
    return True


def hold_velocity(actor: carla.Actor, direction: carla.Vector3D, speed_mps: float):
    actor.set_target_velocity(direction * speed_mps)
    actor.set_target_angular_velocity(ZERO)


def path_drift_m(loc: carla.Location, origin: carla.Location, direction: carla.Vector3D) -> float:
    return abs((loc.x - origin.x) * direction.y - (loc.y - origin.y) * direction.x)


def target_speed_mps(cfg: dict, t_s: float) -> float:
    speed_mps = cfg["target_kmh"] / 3.6
    if cfg["type"] != "braking":
        return speed_mps
    return max(0.0, speed_mps - cfg["target_decel_mps2"] * max(0.0, t_s - cfg["brake_after_s"]))


def bumper_gap_m(delta_xy_m: np.ndarray, fwd_xy: np.ndarray, ego_front_m: float,
                 tgt_rear_m: float) -> tuple[float, float]:
    fwd_xy = fwd_xy / np.linalg.norm(fwd_xy)
    right_xy = np.array([-fwd_xy[1], fwd_xy[0]])
    return float(delta_xy_m @ fwd_xy) - ego_front_m - tgt_rear_m, float(delta_xy_m @ right_xy)


def gap_to_target(ego: carla.Actor, tgt: carla.Actor) -> tuple[float, float]:
    ego_loc, tgt_loc = ego.get_location(), tgt.get_location()
    fwd = ego.get_transform().get_forward_vector()
    return bumper_gap_m(np.array([tgt_loc.x - ego_loc.x, tgt_loc.y - ego_loc.y]), np.array([fwd.x, fwd.y]),
                        ego.bounding_box.location.x + ego.bounding_box.extent.x,
                        tgt.bounding_box.extent.x - tgt.bounding_box.location.x)


def place_target_ahead(ego: carla.Actor, tgt: carla.Actor, gap_m: float, lateral_m: float = 0.0):
    ego_tf, ego_loc, tgt_loc = ego.get_transform(), ego.get_location(), tgt.get_location()
    fwd, right = ego_tf.get_forward_vector(), ego_tf.get_right_vector()
    dist_m = gap_m + ego.bounding_box.location.x + ego.bounding_box.extent.x \
        + tgt.bounding_box.extent.x - tgt.bounding_box.location.x
    tgt.set_transform(carla.Transform(
        carla.Location(ego_loc.x + fwd.x * dist_m + right.x * lateral_m,
                       ego_loc.y + fwd.y * dist_m + right.y * lateral_m, tgt_loc.z),
        carla.Rotation(pitch=ego_tf.rotation.pitch, yaw=ego_tf.rotation.yaw)))


def lane_path(wp: carla.Waypoint, length_m: float, step_m: float = 1.0) -> np.ndarray:
    points = [wp]
    for _ in range(int(length_m / step_m)):
        points.append(points[-1].next(step_m)[0])
    return np.array([[p.transform.location.x, p.transform.location.y] for p in points])


def xy_of(actor: carla.Actor) -> np.ndarray:
    loc = actor.get_location()
    return np.array([loc.x, loc.y])


def footprint(ego: carla.Actor) -> tuple[float, float, float]:
    bb = ego.bounding_box
    return bb.location.x + bb.extent.x, bb.extent.x - bb.location.x, bb.extent.y


def radius_of(walker: carla.Actor) -> float:
    return max(walker.bounding_box.extent.x, walker.bounding_box.extent.y)


def relative_to_ego(ego: carla.Actor, tgt: carla.Actor, path_xy: np.ndarray | None) -> tuple[float, float]:
    if path_xy is None:
        return gap_to_target(ego, tgt)
    # on a curve a straight line projection is wrong, so measure along the lane
    s_ego_m, lat_ego_m = path_coords(path_xy, xy_of(ego))
    s_tgt_m, lat_tgt_m = path_coords(path_xy, xy_of(tgt))
    gap_m = s_tgt_m - s_ego_m - footprint(ego)[0] - (tgt.bounding_box.extent.x - tgt.bounding_box.location.x)
    return gap_m, lat_tgt_m - lat_ego_m


def spawn_target(world: carla.World, ego: carla.Actor, wp_ego: carla.Waypoint, cfg: dict,
                 actors: list[carla.Actor], path_xy: np.ndarray | None, lateral_m: float) -> carla.Actor:
    tgt = spawn_on_lane(world, cfg.get("target_model", "vehicle.audi.a2"), wp_ego.next(cfg["gap_m"] + 10.0)[0])
    actors.append(tgt)
    world.tick()  # in sync mode a spawned actor reports a zero transform until the first tick
    cmd_gap_m, cmd_lat_m = cfg["gap_m"], lateral_m
    for _ in range(3):  # some bodies settle a few tenths off their placement, so correct by the measured error
        if path_xy is None:
            place_target_ahead(ego, tgt, cmd_gap_m, cmd_lat_m)
        else:
            s_m = path_coords(path_xy, xy_of(ego))[0] + cmd_gap_m + footprint(ego)[0] \
                + tgt.bounding_box.extent.x - tgt.bounding_box.location.x
            xy, yaw_rad = path_pose(path_xy, s_m, cmd_lat_m)
            z_m = world.get_map().get_waypoint(carla.Location(float(xy[0]), float(xy[1]))).transform.location.z
            tgt.set_transform(carla.Transform(carla.Location(float(xy[0]), float(xy[1]), z_m + 0.1),
                                              carla.Rotation(yaw=math.degrees(yaw_rad))))
        world.tick()
        gap_m, lat_m = relative_to_ego(ego, tgt, path_xy)
        if abs(gap_m - cfg["gap_m"]) <= MAX_START_MISALIGN_M and abs(lat_m - lateral_m) <= MAX_START_MISALIGN_M:
            break
        cmd_gap_m, cmd_lat_m = cmd_gap_m + cfg["gap_m"] - gap_m, cmd_lat_m + lateral_m - lat_m
    if abs(gap_m - cfg["gap_m"]) > MAX_START_MISALIGN_M or abs(lat_m - lateral_m) > MAX_START_MISALIGN_M:
        raise RuntimeError(f"bad start geometry: gap {gap_m:.2f} m, lateral offset {lat_m:.2f} m")
    if world.get_map().get_waypoint(tgt.get_location(), project_to_road=False) is None:  # a car on the shoulder tips over
        raise RuntimeError(f"target is not on a driving lane at lateral offset {lat_m:.2f} m")
    if path_xy is None:
        hold_velocity(tgt, ego.get_transform().get_forward_vector(), cfg["target_kmh"] / 3.6)
    return tgt


def spawn_walker(world: carla.World, ego: carla.Actor, cfg: dict, actors: list[carla.Actor]) -> carla.Actor:
    world.tick()  # the ego reports a zero transform until the first tick
    tf = ego.get_transform()
    fwd, right = tf.get_forward_vector(), tf.get_right_vector()
    crossing = cfg["type"] == "crossing"
    bp = world.get_blueprint_library().find(cfg.get("target_model", "walker.pedestrian.0009"))
    front_m, _, half_width_m = footprint(ego)
    # a crossing pedestrian starts to the side, a standing one is a set distance from the car's flank
    lat_m = cfg["walk_offset_m"] if crossing else half_width_m + cfg["side_clearance_m"] + 0.25
    along_m = front_m + cfg["gap_m"] + 0.25
    spot = carla.Location(tf.location.x + fwd.x * along_m + right.x * lat_m,
                          tf.location.y + fwd.y * along_m + right.y * lat_m)
    # the road is not level, so take the height at the spot and not at the car
    spot.z = world.get_map().get_waypoint(spot).transform.location.z + 1.0
    yaw_deg = tf.rotation.yaw - 90.0 if crossing else tf.rotation.yaw
    walker = world.spawn_actor(bp, carla.Transform(spot, carla.Rotation(yaw=yaw_deg)))
    actors.append(walker)
    for _ in range(20):  # let it drop onto the road
        hold_velocity(ego, fwd, 0.0)
        world.tick()
    gap_m, got_lat_m = gap_to_target(ego, walker)
    want_lat_m = cfg["walk_offset_m"] if crossing else half_width_m + cfg["side_clearance_m"] + radius_of(walker)
    if not crossing and abs(got_lat_m - want_lat_m) > 0.1:
        walker.set_location(carla.Location(spot.x + right.x * (want_lat_m - got_lat_m),
                                           spot.y + right.y * (want_lat_m - got_lat_m), walker.get_location().z))
        world.tick()
        gap_m, got_lat_m = gap_to_target(ego, walker)
    if abs(gap_m - cfg["gap_m"]) > MAX_START_MISALIGN_M or abs(got_lat_m - want_lat_m) > 0.1:
        raise RuntimeError(f"bad pedestrian start: gap {gap_m:.2f} m, lateral offset {got_lat_m:.2f} m")
    return walker


def spawn_targets(world: carla.World, ego: carla.Actor, wp_ego: carla.Waypoint, cfg: dict,
                  actors: list[carla.Actor], path_xy: np.ndarray | None) -> list[carla.Actor]:
    if cfg.get("no_target"):
        world.tick()
        return []
    if cfg["type"] in ("crossing", "standing"):
        return [spawn_walker(world, ego, cfg, actors)]
    if "between_gap_m" not in cfg:
        return [spawn_target(world, ego, wp_ego, cfg, actors, path_xy, cfg.get("lateral_offset_m", 0.0))]
    targets = []
    for side in (-1.0, 1.0):
        # the car's width is only known once it exists, so place it one lane over and then close to the spacing
        tgt = spawn_target(world, ego, wp_ego, cfg, actors, path_xy, side * 3.5)
        lat_m = side * (cfg["between_gap_m"] / 2 + tgt.bounding_box.extent.y)
        place_target_ahead(ego, tgt, cfg["gap_m"], lat_m)
        world.tick()
        gap_m, got_lat_m = gap_to_target(ego, tgt)
        place_target_ahead(ego, tgt, 2 * cfg["gap_m"] - gap_m, 2 * lat_m - got_lat_m)
        world.tick()
        gap_m, got_lat_m = gap_to_target(ego, tgt)
        if abs(gap_m - cfg["gap_m"]) > 0.1 or abs(got_lat_m - lat_m) > 0.1:
            raise RuntimeError(f"bad parked pair: gap {gap_m:.2f} m, lateral offset {got_lat_m:.2f} m for {lat_m:.2f} m")
        targets.append(tgt)
    return targets


def drive_on_path(ego: carla.Actor, path_xy: np.ndarray, speed_mps: float | None, brake: float):
    tf = ego.get_transform()
    yaw_rad = math.radians(tf.rotation.yaw)
    goal_xy = path_pose(path_xy, path_coords(path_xy, xy_of(ego))[0] + LOOKAHEAD_M)[0]
    curvature = pursuit_curvature(xy_of(ego), yaw_rad, goal_xy)
    steer = float(np.clip(1.4 * math.degrees(math.atan(WHEELBASE_M * curvature)) / MAX_STEER_DEG, -1.0, 1.0))
    if speed_mps is None:
        ego.apply_control(carla.VehicleControl(brake=brake, steer=steer))
        speed_mps = ego.get_velocity().length()
    else:
        ego.apply_control(carla.VehicleControl(steer=steer))
        ego.set_target_velocity(carla.Vector3D(math.cos(yaw_rad), math.sin(yaw_rad), 0.0) * speed_mps)
    ego.set_target_angular_velocity(carla.Vector3D(0.0, 0.0, math.degrees(speed_mps * curvature)))


def change_lane(tgt: carla.Actor, ref_tf: carla.Transform, origin: carla.Location, since_s: float, shift_m: float,
                duration_s: float, speed_mps: float) -> float:
    fwd, right = ref_tf.get_forward_vector(), ref_tf.get_right_vector()
    moved = tgt.get_location() - origin
    lat_m = moved.x * right.x + moved.y * right.y
    err_m = lane_change(since_s, duration_s, shift_m)[0] - lat_m
    rate_mps = lane_change(since_s + DT_S / 2, duration_s, shift_m)[1] + 5.0 * err_m
    want_yaw_deg = ref_tf.rotation.yaw + math.degrees(math.atan2(rate_mps, speed_mps))
    yaw_err_deg = (want_yaw_deg - tgt.get_transform().rotation.yaw + 180.0) % 360.0 - 180.0
    tgt.set_target_velocity(fwd * speed_mps + right * rate_mps)
    tgt.set_target_angular_velocity(carla.Vector3D(0.0, 0.0, yaw_err_deg / DT_S))
    return abs(err_m)


def draw_view(world: carla.World, ego: carla.Actor, node: "ScenarioNode", gap_m: float):
    tf = ego.get_transform()
    loc, fwd, right = tf.location, tf.get_forward_vector(), tf.get_right_vector()
    world.get_spectator().set_transform(carla.Transform(
        carla.Location(loc.x - fwd.x * 11.0 + right.x * 2.5, loc.y - fwd.y * 11.0 + right.y * 2.5, loc.z + 4.5),
        carla.Rotation(pitch=-14.0, yaw=tf.rotation.yaw - 8.0)))

    color = carla.Color(*STATE_COLORS.get(node.aeb_state, (255, 255, 255)))
    seen = node.perceived_range_m is not None and time.monotonic() - node.perceived_at_s < 0.3
    text = (f"AEB {node.aeb_state}   brake {node.brake:.2f}   need {node.a_req_mps2:.1f} m/s2   "
            f"{ego.get_velocity().length() * 3.6:.0f} km/h   gap {gap_m:.1f} m   "
            f"sees {f'{node.perceived_range_m:.1f} m' if seen else 'nothing'}")
    # anything drawn in front of the ego car shows up in its camera and blinds the detector, so only the label above the roof
    world.debug.draw_string(carla.Location(loc.x, loc.y, loc.z + 3.0), text, color=color, life_time=2 * DT_S)


def lidar_to_pts_ros(raw: bytes) -> np.ndarray:
    pts = np.frombuffer(raw, np.float32).reshape(-1, 4)[:, :3].copy()
    pts[:, 1] *= -1.0  # carla is left-handed (y right), ros is y left
    return pts


def spawn_on_lane(world: carla.World, model: str, wp: carla.Waypoint) -> carla.Actor:
    tf = wp.transform
    tf.location.z += 0.3  # spawning exactly on the road surface collides with it
    return world.spawn_actor(world.get_blueprint_library().find(model), tf)


def attach_sensor(world: carla.World, sensor_id: str, attrs: dict[str, str], tf: carla.Transform,
                  parent: carla.Actor) -> carla.Sensor:
    bp = world.get_blueprint_library().find(sensor_id)
    for key, value in attrs.items():
        bp.set_attribute(key, value)
    return world.spawn_actor(bp, tf, attach_to=parent)


class ScenarioNode(Node):
    def __init__(self):
        super().__init__("carla_scenario")
        self.declare_parameter("scenario", "CCRs_50")
        self.declare_parameter("host", "localhost")
        self.declare_parameter("port", 2000)
        self.declare_parameter("town", "Town04")
        self.declare_parameter("timeout_s", 30.0)
        self.declare_parameter("wait_for_pipeline", True)
        self.declare_parameter("spectator", False)
        self.declare_parameter("end_pause_s", 0.0)
        self.declare_parameter("seed", -1)
        self.declare_parameter("summary_path", "")
        self.declare_parameter("image_width", 960)
        self.name = self.get_parameter("scenario").value
        with open(get_package_share_directory("aeb_bringup") + "/config/scenarios.yaml") as f:
            self.cfg = yaml.safe_load(f)[self.name]
        if self.get_parameter("seed").value >= 0:
            self.cfg = jitter_cfg(self.cfg, np.random.default_rng(self.get_parameter("seed").value))

        self.brake = 0.0
        self.aeb_state: str | None = None
        self.a_req_mps2 = 0.0
        self.perceived_range_m: float | None = None
        self.perceived_at_s = 0.0
        self.probe_stats: dict = {}
        self.frames_sent = 0
        qos = declare_stream_qos(self)
        self.pub_img = self.create_publisher(Image, "/ego/camera/image", qos)
        self.pub_info = self.create_publisher(CameraInfo, "/ego/camera/camera_info", qos)
        self.pub_pcl = self.create_publisher(PointCloud2, "/ego/lidar/points", qos)
        self.pub_odom = self.create_publisher(Odometry, "/ego/odom", qos)
        self.pub_gap = self.create_publisher(Float32, "/ground_truth/gap", 10)
        self.pub_tgt_speed = self.create_publisher(Float32, "/ground_truth/target_speed", 10)
        self.pub_applied = self.create_publisher(Float32, "/ground_truth/applied_brake", 10)
        self.pub_lat = self.create_publisher(Float32, "/ground_truth/lateral_offset", 10)
        self.pub_col = self.create_publisher(Float32, "/ground_truth/collision", 10)
        self.pub_res = self.create_publisher(String, "/scenario/result", 10)
        self.create_subscription(Float32, "/aeb/brake_cmd", self._on_brake, 1)
        self.create_subscription(String, "/probe/latency", self._on_probe, 1)
        self.create_subscription(String, "/aeb/state", self._on_state, 1)
        self.create_subscription(Float32, "/aeb/required_decel", self._on_decel, 1)
        self.create_subscription(Detection3DArray, "/aeb/objects_3d", self._on_objects, qos)

    def _on_brake(self, msg: Float32):
        self.brake = msg.data

    def _on_probe(self, msg: String):
        self.probe_stats = json.loads(msg.data)

    def _on_state(self, msg: String):
        self.aeb_state = msg.data

    def _on_decel(self, msg: Float32):
        self.a_req_mps2 = msg.data

    def _on_objects(self, msg: Detection3DArray):
        ahead_m = [d.bbox.center.position.x for d in msg.detections if d.bbox.center.position.x > 0.0]
        if ahead_m:
            self.perceived_range_m, self.perceived_at_s = min(ahead_m), time.monotonic()

    def wait_for_pipeline(self, timeout_s: float = 90.0):
        consumers = [("/ego/camera/image", "yolo_detector"), ("/ego/lidar/points", "aeb_fusion"),
                     ("/ego/lidar/points", "aeb_lidar_clusters"), ("/ego/odom", "aeb_controller")]
        t_end_s = time.monotonic() + timeout_s
        # the controller only publishes /aeb/state once its lifecycle is active
        while not (self.aeb_state and all(
                any(info.node_name == name for info in self.get_subscriptions_info_by_topic(topic))
                for topic, name in consumers)):
            if time.monotonic() > t_end_s:
                raise TimeoutError("detector, fusion, lidar clusters and active controller not up")
            rclpy.spin_once(self, timeout_sec=0.1)

    def publish_frame(self, img: carla.Image, lidar: carla.LidarMeasurement, ego: carla.Actor,
                      gap_m: float, lat_m: float):
        stamp = self.get_clock().now().to_msg()
        w_px, h_px = img.width, img.height
        img_bgr = np.frombuffer(img.raw_data, np.uint8).reshape(h_px, w_px, 4)[:, :, :3]
        img_msg = Image(height=h_px, width=w_px, encoding="bgr8", step=w_px * 3, data=img_bgr.tobytes())
        img_msg.header.stamp, img_msg.header.frame_id = stamp, "camera"

        fx_px = w_px / (2 * math.tan(math.radians(FOV_DEG) / 2))
        info = CameraInfo(width=w_px, height=h_px,
                          k=[fx_px, 0.0, w_px / 2, 0.0, fx_px, h_px / 2, 0.0, 0.0, 1.0])
        info.header.stamp, info.header.frame_id = stamp, "camera"

        pts_lidar = lidar_to_pts_ros(lidar.raw_data)
        cloud = PointCloud2(height=1, width=len(pts_lidar), is_dense=True, point_step=12,
                            row_step=12 * len(pts_lidar), data=pts_lidar.tobytes(),
                            fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                    for i, n in enumerate("xyz")])
        cloud.header.stamp, cloud.header.frame_id = stamp, "lidar"

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.twist.twist.linear.x = float(ego.get_velocity().length())
        # carla is left handed, so a right turn is a positive yaw rate there
        odom.twist.twist.angular.z = -math.radians(ego.get_angular_velocity().z)

        self.frames_sent += 1
        self.pub_img.publish(img_msg)
        self.pub_info.publish(info)
        self.pub_pcl.publish(cloud)
        self.pub_odom.publish(odom)
        self.pub_gap.publish(Float32(data=gap_m))
        self.pub_lat.publish(Float32(data=lat_m))


def sync_settings(world: carla.World) -> carla.WorldSettings:
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, DT_S
    settings.substepping, settings.max_substeps = True, PHYSICS_SUBSTEPS
    settings.max_substep_delta_time = DT_S / PHYSICS_SUBSTEPS
    return settings


def spin_until(node: Node, deadline_s: float):
    # one spin_once handles one callback, so a single call per tick leaves brake commands queued for several ticks
    if time.monotonic() >= deadline_s:  # running behind, so drain the queue without waiting
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.0)
    while (left_s := deadline_s - time.monotonic()) > 0.0:
        rclpy.spin_once(node, timeout_sec=left_s)


def run(node: ScenarioNode):
    cfg = node.cfg
    if node.get_parameter("wait_for_pipeline").value:
        node.wait_for_pipeline()
    client = carla.Client(node.get_parameter("host").value, node.get_parameter("port").value)
    client.set_timeout(60.0)
    town = node.get_parameter("town").value
    world = client.get_world()
    if not world.get_map().name.endswith(town):  # reloading the already loaded map has crashed the server
        world = client.load_world(town)

    original_settings = world.get_settings()
    world.apply_settings(sync_settings(world))

    actors: list[carla.Actor] = []
    try:
        road_m = cfg.get("road_m", cfg["gap_m"] + 60.0)
        if "spawn" in cfg:
            wp_ego = world.get_map().get_waypoint_xodr(*cfg["spawn"])
        else:
            wp_ego = next(wp for wp in world.get_map().generate_waypoints(20.0)
                          if not wp.is_junction and is_straight(wp, road_m))
        ego = spawn_on_lane(world, "vehicle.tesla.model3", wp_ego)
        actors.append(ego)
        path_xy = lane_path(wp_ego, 150.0) if cfg.get("curve") else None
        if path_xy is not None:
            for _ in range(20):  # a target is placed against the settled ego
                world.tick()
        targets = spawn_targets(world, ego, wp_ego, cfg, actors, path_xy)
        tgt = targets[0] if targets else None
        ref_tf = ego.get_transform()
        ref_dir, ref_origin = ref_tf.get_forward_vector(), ref_tf.location
        weather = cfg.get("weather", "default")
        params = dict(DEFAULT_WEATHER, **WEATHERS[weather])
        if weather == "low_sun":
            # carla's sun azimuth is half a turn from the car's yaw when the sun is straight ahead, checked in frames
            params["sun_azimuth_angle"] = (ref_tf.rotation.yaw + 180.0) % 360.0
        world.set_weather(carla.WeatherParameters(**params))
        ego.set_light_state(carla.VehicleLightState(
            carla.VehicleLightState.LowBeam | carla.VehicleLightState.Position)
            if weather == "night" else carla.VehicleLightState.NONE)
        origins = [target.get_location() for target in targets]
        walker = tgt if cfg["type"] in ("crossing", "standing") else None
        hold_velocity(ego, ref_dir, cfg["ego_kmh"] / 3.6)

        w_px = node.get_parameter("image_width").value
        cam = attach_sensor(world, "sensor.camera.rgb",
                            dict(image_size_x=str(w_px), image_size_y=str(w_px * 9 // 16), fov=str(FOV_DEG)),
                            carla.Transform(carla.Location(x=1.5, z=1.6)), ego)
        lidar = attach_sensor(world, "sensor.lidar.ray_cast", LIDAR_ATTRS,
                              carla.Transform(carla.Location(x=0.0, z=1.8)), ego)
        collision = attach_sensor(world, "sensor.other.collision", {}, carla.Transform(), ego)
        actors += [cam, lidar, collision]
        cam_q, lidar_q, col_q = queue.Queue(), queue.Queue(), queue.Queue()
        cam.listen(cam_q.put)
        lidar.listen(lidar_q.put)
        collision.listen(col_q.put)

        duration_s = cfg.get("duration_s", node.get_parameter("timeout_s").value)
        t_s, hold_s, min_gap_m, max_brake, collided, braking_began = 0.0, 0.0, float("inf"), 0.0, False, False
        first_brake, impact_kmh, prev_speed_kmh, max_drift_m = None, 0.0, 0.0, 0.0
        target_drift_m, target_roll_deg, tracking_err_m = 0.0, 0.0, 0.0
        moved_s: float | None = None  # when the pedestrian started walking or the car started changing lane
        impact_lat_m, walk_track, max_grade_pct = None, [], 0.0
        town_map = world.get_map()
        gap_m, lat_m = relative_to_ego(ego, tgt, path_xy) if tgt is not None else (NO_TARGET_GAP_M, 0.0)
        ticks, late_ticks = 0, 0
        tick_wall_s = time.monotonic()
        while rclpy.ok() and t_s < duration_s and not collided:
            # pace to wall clock so the controller's node-clock ttc matches sim time
            spin_until(node, tick_wall_s + DT_S)
            late_ticks += time.monotonic() - tick_wall_s > LATE_TICK_S
            ticks += 1
            tick_wall_s = time.monotonic()
            braking_began = braking_began or node.brake > 0.0
            applied_brake = float(node.brake) if braking_began else 0.0
            if path_xy is not None:
                drive_on_path(ego, path_xy, None if braking_began else cfg["ego_kmh"] / 3.6, applied_brake)
            elif braking_began:  # after a release the car coasts, re-imposing the scripted speed would undo the braking
                ego.apply_control(carla.VehicleControl(brake=applied_brake))
                ego.set_target_angular_velocity(ZERO)  # the ego has no steering and braking alone has yawed it
            else:
                hold_velocity(ego, ref_dir, cfg["ego_kmh"] / 3.6)

            closing_mps = ego.get_velocity().length() - cfg.get("target_kmh", 0.0) / 3.6
            if cfg["type"] == "crossing":
                # start walking so the pedestrian reaches the centre line as an unbraked car arrives
                # from where the pedestrian is relative to the car now, which includes any drift of the car so far
                lead_s = walker_lead_s(abs(lat_m), WALK_SPEED_MPS)
                # half a tick early on average, rather than a whole tick late at worst
                if moved_s is None and gap_m / max(closing_mps, 0.1) <= lead_s + DT_S / 2:
                    moved_s = t_s
                right = ref_tf.get_right_vector()
                walker.apply_control(carla.WalkerControl(direction=right * -1.0,
                                                         speed=WALK_SPEED_MPS if moved_s is not None else 0.0))
            elif cfg["type"] == "cutin":
                due = t_s >= cfg["cutin_after_s"] if "cutin_after_s" in cfg \
                    else closing_mps > 0.0 and gap_m / closing_mps <= cfg["cutin_ttc_s"]
                if moved_s is None and due:
                    moved_s = t_s
                err_m = change_lane(tgt, ref_tf, origins[0], -DT_S if moved_s is None else t_s - moved_s,
                                    -cfg["lateral_offset_m"], cfg["lane_change_s"], cfg["target_kmh"] / 3.6)
                tracking_err_m = max(tracking_err_m, err_m)
            elif walker is None:
                for car in targets:
                    if cfg["target_kmh"] == 0:
                        car.apply_control(carla.VehicleControl(hand_brake=True))
                    else:
                        hold_velocity(car, ref_dir, target_speed_mps(cfg, t_s))

            world.tick()
            t_s += DT_S

            gap_m, lat_m = relative_to_ego(ego, tgt, path_xy) if tgt is not None else (NO_TARGET_GAP_M, 0.0)
            speed_kmh = ego.get_velocity().length() * 3.6
            road_pitch_deg = town_map.get_waypoint(ego.get_location()).transform.rotation.pitch
            max_grade_pct = max(max_grade_pct, abs(math.tan(math.radians(road_pitch_deg))) * 100.0)
            if walker is not None:
                front_m, back_m, half_width_m = footprint(ego)
                radius_m = radius_of(walker)
                centre_along_m = gap_m + front_m + walker.bounding_box.extent.x - walker.bounding_box.location.x
                near_m = clearance_m(centre_along_m, lat_m, front_m, back_m, half_width_m, radius_m)
                min_gap_m = min(min_gap_m, near_m)
                moved = walker.get_location() - origins[0]
                along_m = moved.x * ref_dir.x + moved.y * ref_dir.y
                if moved_s is not None and gap_m > 0.0:
                    walk_track.append((t_s - moved_s, lat_m, along_m))
                target_drift_m = max(target_drift_m, abs(along_m))
                # carla raises no collision event when a car hits a pedestrian, so contact comes from the geometry
                if near_m <= 0.0:
                    collided, impact_kmh, impact_lat_m = True, prev_speed_kmh, lat_m
                    node.pub_col.publish(Float32(data=0.0))
            else:
                min_gap_m = min(min_gap_m, gap_m)
            max_brake = max(max_brake, node.brake)
            if path_xy is not None:
                max_drift_m = max(max_drift_m, abs(path_coords(path_xy, xy_of(ego))[1]))
            else:
                max_drift_m = max(max_drift_m, path_drift_m(ego.get_location(), ref_origin, ref_dir))
            if tgt is not None and walker is None:
                if cfg["type"] != "cutin":
                    for car, origin in zip(targets, origins):
                        # targets on a curve are parked, on a straight they may move along their line
                        moved_m = car.get_location().distance(origin) if path_xy is not None \
                            else path_drift_m(car.get_location(), origin, ref_dir)
                        target_drift_m = max(target_drift_m, moved_m)
                target_roll_deg = max(target_roll_deg, *(abs(car.get_transform().rotation.roll) for car in targets))
            if node.brake > 0.0 and first_brake is None:
                first_brake = (gap_m, speed_kmh)
            node.publish_frame(cam_q.get(timeout=2), lidar_q.get(timeout=2), ego, gap_m, lat_m)
            node.pub_applied.publish(Float32(data=applied_brake))
            if tgt is not None:
                node.pub_tgt_speed.publish(Float32(data=float(tgt.get_velocity().length())))
            if node.get_parameter("spectator").value:
                draw_view(world, ego, node, gap_m)
            while not col_q.empty():
                event = col_q.get()
                if event.other_actor.id not in [a.id for a in targets]:
                    raise RuntimeError(f"ego hit {event.other_actor.type_id}, not the target")
                impact_kmh = prev_speed_kmh  # the speed on the collision tick is already after the impact
                imp = event.normal_impulse
                node.pub_col.publish(Float32(data=float(math.hypot(imp.x, imp.y, imp.z))))
                collided, impact_lat_m = True, lat_m

            prev_speed_kmh = speed_kmh
            if ego.get_velocity().length() < 0.1 and braking_began:
                hold_s += DT_S
                if hold_s > 1.0:
                    break

        walk_speed_kmh = None
        steady = np.array([row for row in walk_track if row[0] >= 1.0])
        if len(steady) >= 10:
            walk_speed_kmh = float(-np.polyfit(steady[:, 0], steady[:, 1], 1)[0] * 3.6)
        # a scene that did not do what its name says is not evidence either way
        off_line_m = MAX_TRACKING_ERR_M if path_xy is not None else MAX_DRIFT_M
        broken = max_drift_m > off_line_m or target_drift_m > MAX_DRIFT_M or target_roll_deg > MAX_TARGET_ROLL_DEG \
            or tracking_err_m > MAX_TRACKING_ERR_M
        if cfg["type"] == "crossing":
            broken = broken or walk_speed_kmh is None \
                or abs(walk_speed_kmh - WALK_SPEED_MPS * 3.6) > WALK_SPEED_TOL_KMH
        # overlapping the target without a collision event means the geometry is wrong, not that the AEB worked
        if broken:
            result = "INVALID"
        elif cfg.get("false_positive"):
            result = "FALSE_BRAKE" if max_brake > 0.0 else "COLLISION" if collided else "PASS"
        else:
            result = "COLLISION" if collided else "INVALID" if min_gap_m < -0.3 else "PASS"
        node.get_logger().info(f"{node.name}: {result} (t={t_s:.1f}s, min gap {min_gap_m:.2f} m, drift {max_drift_m:.2f} m, "
                               f"target drift {target_drift_m:.2f} m, roll {target_roll_deg:.1f} deg)")
        node.pub_res.publish(String(data=f"{node.name}:{result}:min_gap={min_gap_m:.2f}"))
        summary_path = node.get_parameter("summary_path").value
        for _ in range(10):  # one callback per spin, so drain the queue to pick up the probe's last message
            rclpy.spin_once(node, timeout_sec=0.0)
        if summary_path:
            with open(summary_path, "w") as f:
                json.dump(dict(scenario=node.name, seed=node.get_parameter("seed").value, result=result, min_gap_m=min_gap_m,
                               max_brake=max_brake, max_drift_m=max_drift_m, target_drift_m=target_drift_m,
                               target_roll_deg=target_roll_deg, tracking_err_m=tracking_err_m, impact_lat_m=impact_lat_m,
                               walk_speed_kmh=walk_speed_kmh, moved_s=moved_s, end_lat_m=lat_m, max_grade_pct=max_grade_pct,
                               frames_sent=node.frames_sent, late_tick_pct=100.0 * late_ticks / ticks, **node.probe_stats, duration_s=t_s,
                               impact_kmh=impact_kmh if collided else 0.0,
                               first_brake_gap_m=first_brake[0] if first_brake else None,
                               first_brake_kmh=first_brake[1] if first_brake else None,
                               **{k: cfg[k] for k in ("ego_kmh", "target_kmh", "gap_m", "lateral_offset_m", "target_model",
                                                      "brake_after_s", "false_positive", "weather", "cutin_ttc_s") if k in cfg}), f)
        time.sleep(node.get_parameter("end_pause_s").value)  # the sync-mode window holds the last frame
    finally:
        for actor in reversed(actors):
            if isinstance(actor, carla.Sensor):
                actor.stop()
            actor.destroy()
        world.set_weather(carla.WeatherParameters(**DEFAULT_WEATHER))
        world.apply_settings(original_settings)


def main(args=None):
    rclpy.init(args=args)
    node = ScenarioNode()
    run(node)
    node.destroy_node()
    rclpy.try_shutdown()
