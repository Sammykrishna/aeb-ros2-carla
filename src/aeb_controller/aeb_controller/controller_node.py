import math
from dataclasses import asdict

import numpy as np
import rclpy
from aeb_common.qos import declare_stream_qos
from nav_msgs.msg import Odometry
from rclpy.lifecycle import Node, State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from vision_msgs.msg import Detection3DArray

from .state_machine import (AebParams, AebStateMachine, crossing_range_m, drop_matched_clusters, lead_range_m,
                            path_curvature_1pm, path_lateral_m)
from .tracking import ObjectTracks, RangeTracker

CMD_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
MAX_TARGET_DECEL_MPS2 = 10.0


class AebController(Node):
    def __init__(self):
        super().__init__("aeb_controller")
        for name, default in asdict(AebParams()).items():
            self.declare_parameter(name, default)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("object_timeout_s", 0.3)
        self.declare_parameter("track_window_s", 1.0)
        self.declare_parameter("use_lidar_clusters", True)
        self.declare_parameter("camera_stale_s", 0.15)
        self.stream_qos = declare_stream_qos(self)
        self.ego_speed_mps = 0.0
        self.yaw_rate_rps = 0.0
        self.camera_seen_s = -math.inf
        self.lidar_stamp_s, self.lidar_xy_m = -math.inf, np.empty((0, 2))

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        params = AebParams(**{name: self.get_parameter(name).value for name in asdict(AebParams())})
        self.sm = AebStateMachine(params)
        self.tracker = RangeTracker(window_s=self.get_parameter("track_window_s").value,
                                    stale_s=self.get_parameter("object_timeout_s").value)
        self.objects = ObjectTracks()
        self.pubs = [self.create_lifecycle_publisher(Float32, "/aeb/brake_cmd", CMD_QOS),
                     self.create_lifecycle_publisher(String, "/aeb/state", CMD_QOS),
                     self.create_lifecycle_publisher(Float32, "/aeb/ttc", CMD_QOS),
                     self.create_lifecycle_publisher(Float32, "/aeb/required_decel", CMD_QOS)]
        self.subs = [self.create_subscription(Detection3DArray, "/aeb/objects_3d", self._on_objects, self.stream_qos),
                     self.create_subscription(Detection3DArray, "/aeb/objects_lidar", self._on_lidar, self.stream_qos),
                     self.create_subscription(Odometry, "/ego/odom", self._on_odom, self.stream_qos)]
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.sm.reset()
        self.tracker.reset()
        self.objects.reset()
        self.timer = self.create_timer(1.0 / self.get_parameter("rate_hz").value, self._tick)
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.destroy_timer(self.timer)
        self.pubs[0].publish(Float32(data=0.0))
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        for pub in self.pubs:
            self.destroy_publisher(pub)
        for sub in self.subs:
            self.destroy_subscription(sub)
        return TransitionCallbackReturn.SUCCESS

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry):
        self.ego_speed_mps = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.yaw_rate_rps = msg.twist.twist.angular.z

    def _on_objects(self, msg: Detection3DArray):
        self.camera_seen_s = self._now_s()
        camera_xy_m = np.array([[d.bbox.center.position.x, d.bbox.center.position.y]
                                for d in msg.detections]).reshape(-1, 2)
        stamp_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        pts_xy_m = camera_xy_m
        if self.get_parameter("use_lidar_clusters").value and abs(stamp_s - self.lidar_stamp_s) < 0.06:
            pts_xy_m = np.vstack([camera_xy_m, drop_matched_clusters(self.lidar_xy_m, camera_xy_m)])
        self._ingest(stamp_s, pts_xy_m)

    def _on_lidar(self, msg: Detection3DArray):
        self.lidar_stamp_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.lidar_xy_m = np.array([[d.bbox.center.position.x, d.bbox.center.position.y]
                                    for d in msg.detections]).reshape(-1, 2)
        camera_down = self._now_s() - self.camera_seen_s > self.get_parameter("camera_stale_s").value
        if self.get_parameter("use_lidar_clusters").value and camera_down:
            self._ingest(self.lidar_stamp_s, self.lidar_xy_m)

    def _ingest(self, stamp_s: float, pts_xy_m: np.ndarray):
        curvature_1pm = path_curvature_1pm(self.yaw_rate_rps, self.ego_speed_mps)
        # message time, not arrival time: queueing jitter at 14 m/s closing looks like metres of range noise
        self.objects.update(stamp_s, np.c_[pts_xy_m[:, 0], path_lateral_m(pts_xy_m, curvature_1pm)])
        range_m = lead_range_m(pts_xy_m, curvature_1pm=curvature_1pm)
        if range_m is None:
            return
        self.tracker.update(stamp_s, range_m)

    def _tick(self):
        now_s = self._now_s()
        estimate = self.tracker.estimate(now_s)
        range_m, closing_mps, closing_accel_mps2 = estimate if estimate else (None, 0.0, 0.0)
        crossing = crossing_range_m(self.objects.estimates(now_s), self.ego_speed_mps)
        if crossing and (range_m is None or crossing[0] < range_m):
            range_m, closing_mps, closing_accel_mps2 = *crossing, 0.0
        target_decel_mps2 = float(np.clip(closing_accel_mps2, 0.0, MAX_TARGET_DECEL_MPS2))
        state, brake, ttc_s, a_req_mps2 = self.sm.step(now_s, self.ego_speed_mps, range_m, closing_mps,
                                                       target_decel_mps2)
        brake_pub, state_pub, ttc_pub, decel_pub = self.pubs
        brake_pub.publish(Float32(data=float(brake)))
        state_pub.publish(String(data=state.value))
        ttc_pub.publish(Float32(data=float(min(ttc_s, 99.0))))
        decel_pub.publish(Float32(data=float(a_req_mps2)))


def main(args=None):
    rclpy.init(args=args)
    node = AebController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
