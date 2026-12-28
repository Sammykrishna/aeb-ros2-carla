import numpy as np
import rclpy
from aeb_common.qos import declare_stream_qos
from rclpy.node import Node
from sensor_msgs.msg import Image
from ultralytics import YOLO
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .views import merge_views, to_full_image, wide_and_centre

COCO_ROAD_USERS = {0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}


class YoloDetector(Node):
    def __init__(self):
        super().__init__("yolo_detector")
        self.declare_parameter("model", "yolov8n.pt")
        self.declare_parameter("conf", 0.4)
        self.declare_parameter("device", "cuda:0")
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("centre_crop", False)
        self.declare_parameter("half_precision", False)
        self.declare_parameter("image_topic", "/ego/camera/image")
        self.model = YOLO(self.get_parameter("model").value)
        # the first cuda inference takes ~3 s, so pay for it before subscribing to images
        self._detect(np.zeros((1080, 1920, 3), np.uint8))
        qos = declare_stream_qos(self)
        self.pub = self.create_publisher(Detection2DArray, "/aeb/detections_2d", qos)
        self.create_subscription(Image, self.get_parameter("image_topic").value,
                                 self._on_image, qos)

    def _detect(self, img_bgr: np.ndarray) -> np.ndarray:
        imgsz = self.get_parameter("imgsz").value
        imgs, scales, corners = [img_bgr], [1.0], [(0, 0)]
        if self.get_parameter("centre_crop").value:
            wide, mid, scale, corner = wide_and_centre(img_bgr, imgsz)
            imgs, scales, corners = [wide, mid], [scale, 1.0], [(0, 0), corner]
        results = self.model.predict(imgs, conf=self.get_parameter("conf").value,
                                     device=self.get_parameter("device").value, imgsz=imgsz,
                                     quantize=16 if self.get_parameter("half_precision").value else 32,
                                     classes=list(COCO_ROAD_USERS), verbose=False)
        # rows of x1, y1, x2, y2, score, class in pixels of the full image
        rows = [to_full_image(r.boxes.data.cpu().numpy(), s, c) for r, s, c in zip(results, scales, corners)]
        return rows[0] if len(rows) == 1 else merge_views(*rows)

    def _on_image(self, msg: Image):
        # cv_bridge is built against numpy 1.x and breaks next to the venv's numpy 2
        img_bgr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        rows = self._detect(img_bgr)
        out = Detection2DArray(header=msg.header)
        for x1, y1, x2, y2, score, cls in rows.tolist():
            det = Detection2D(header=msg.header)
            det.bbox.center.position.x, det.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            det.bbox.size_x, det.bbox.size_y = x2 - x1, y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = COCO_ROAD_USERS[int(cls)]
            hyp.hypothesis.score = score
            det.results.append(hyp)
            out.detections.append(det)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
