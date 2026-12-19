import math
from collections import deque

import numpy as np
import rclpy
from aeb_common.qos import declare_stream_qos
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .lidar_only import cluster_objects, fit_ground, object_points, to_current_frame


class LidarClusters(Node):
    def __init__(self):
        super().__init__("aeb_lidar_clusters")
        self.declare_parameter("bumper_offset_m", 2.5)
        self.declare_parameter("pool_frames", 8)
        self.declare_parameter("min_points", 3)
        self.declare_parameter("min_frames", 3)
        self.declare_parameter("min_height_m", 0.25)
        self.declare_parameter("max_height_m", 2.2)
        self.declare_parameter("cell_m", 0.3)
        qos = declare_stream_qos(self)
        self.pool: deque[tuple[float, np.ndarray]] = deque(maxlen=self.get_parameter("pool_frames").value)
        self.ground = (-1.8, 0.0)
        self.speed_mps, self.yaw_rate_rps = 0.0, 0.0
        self.pub = self.create_publisher(Detection3DArray, "/aeb/objects_lidar", qos)
        self.create_subscription(Odometry, "/ego/odom", self._on_odom, qos)
        self.create_subscription(PointCloud2, "/ego/lidar/points", self._on_cloud, qos)

    def _on_odom(self, msg: Odometry):
        self.speed_mps = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.yaw_rate_rps = msg.twist.twist.angular.z

    def _on_cloud(self, cloud: PointCloud2):
        stamp_s = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
        pts_lidar = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        # a failed fit keeps the last ground, a bad frame should not blind the pool
        self.ground = fit_ground(pts_lidar) or self.ground
        self.pool.append((stamp_s, object_points(pts_lidar, self.ground, self.get_parameter("min_height_m").value,
                                                 self.get_parameter("max_height_m").value)))

        pooled = [to_current_frame(pts, self.speed_mps, self.yaw_rate_rps, stamp_s - t_s) for t_s, pts in self.pool]
        frame_ids = np.concatenate([np.full(len(pts), i) for i, pts in enumerate(pooled)])
        clusters = cluster_objects(np.vstack(pooled), frame_ids, len(pooled) - 1, self.get_parameter("cell_m").value,
                                   min_points=self.get_parameter("min_points").value,
                                   min_frames=self.get_parameter("min_frames").value)

        out = Detection3DArray(header=cloud.header)
        for x_m, y_m, n_points, _, _ in clusters:
            obj = Detection3D(header=cloud.header)
            obj.bbox.center.position.x = float(x_m - self.get_parameter("bumper_offset_m").value)
            obj.bbox.center.position.y = float(y_m)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = "lidar", float(n_points)
            obj.results.append(hyp)
            out.detections.append(obj)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarClusters()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
