import argparse
import queue
import threading
import time

import carla
import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String

W_PX, H_PX = 1280, 720
MAX_FRAMES = 700
# behind, a little to the right and above, like the watch mode of the scenario node
CAM_TF = carla.Transform(carla.Location(x=-11.0, y=2.5, z=4.5), carla.Rotation(pitch=-14.0, yaw=-8.0))
STATE_BGR = {"IDLE": (80, 200, 0), "WARNING": (0, 200, 255), "PARTIAL_BRAKE": (0, 130, 255),
             "FULL_BRAKE": (60, 60, 240), "HOLD": (230, 140, 40)}
QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)


class Readout(Node):
    def __init__(self):
        super().__init__("chase_readout")
        self.now = dict(state="IDLE", brake=0.0, need=0.0, speed_kmh=0.0, gap_m=float("nan"))
        self.create_subscription(String, "/aeb/state", lambda m: self.now.update(state=m.data), QOS)
        self.create_subscription(Float32, "/aeb/brake_cmd", lambda m: self.now.update(brake=m.data), QOS)
        self.create_subscription(Float32, "/aeb/required_decel", lambda m: self.now.update(need=m.data), QOS)
        self.create_subscription(Float32, "/ground_truth/gap", lambda m: self.now.update(gap_m=m.data), QOS)
        self.create_subscription(Odometry, "/ego/odom", lambda m: self.now.update(speed_kmh=m.twist.twist.linear.x * 3.6), QOS)


def draw_hud(img_bgr: np.ndarray, title: str, now: dict) -> np.ndarray:
    chip = STATE_BGR.get(now["state"], (200, 200, 200))
    shade = img_bgr.copy()
    cv2.rectangle(shade, (0, 0), (W_PX, 112), (25, 25, 25), -1)
    out = cv2.addWeighted(shade, 0.65, img_bgr, 0.35, 0)
    cv2.rectangle(out, (0, 0), (W_PX, 12), chip, -1)
    cv2.rectangle(out, (24, 62), (60, 98), chip, -1)
    cv2.putText(out, title, (24, 44), cv2.FONT_HERSHEY_SIMPLEX, 1.05, (255, 255, 255), 2, cv2.LINE_AA)
    need = ">10" if now["need"] > 10 else f"{now['need']:.1f}"
    cv2.putText(out, f"AEB {now['state']}   brake {now['brake']:.2f}   needs {need} m/s2", (74, 92),
                cv2.FONT_HERSHEY_SIMPLEX, 0.95, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(out, f"{now['speed_kmh']:.0f} km/h", (W_PX - 300, 44), cv2.FONT_HERSHEY_SIMPLEX, 1.05, (255, 255, 255), 2,
                cv2.LINE_AA)
    gap = "" if np.isnan(now["gap_m"]) or not 0.0 <= now["gap_m"] < 200 else f"{now['gap_m']:.1f} m"
    cv2.putText(out, f"gap {gap}", (W_PX - 300, 92), cv2.FONT_HERSHEY_SIMPLEX, 0.95, (255, 255, 255), 2, cv2.LINE_AA)
    return out


def wait_for_ego(world: carla.World, timeout_s: float) -> carla.Actor:
    t0_s = time.monotonic()
    while time.monotonic() - t0_s < timeout_s:
        cams = [cam for cam in world.get_actors().filter("sensor.camera.rgb") if cam.parent is not None]
        if cams:
            return cams[0].parent
        time.sleep(0.2)
    raise TimeoutError("no ego car appeared")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out")
    parser.add_argument("--title", default="")
    parser.add_argument("--wait", type=float, default=90.0)
    args = parser.parse_args()
    rclpy.init()
    readout = Readout()
    executor = SingleThreadedExecutor()
    executor.add_node(readout)
    threading.Thread(target=executor.spin, daemon=True).start()

    client = carla.Client("localhost", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    ego = wait_for_ego(world, args.wait)
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    for key, value in dict(image_size_x=str(W_PX), image_size_y=str(H_PX), fov="90").items():
        bp.set_attribute(key, value)
    cam = world.spawn_actor(bp, CAM_TF, attach_to=ego)
    frames: queue.Queue = queue.Queue()
    cam.listen(frames.put)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (W_PX, H_PX))
    n = 0
    try:
        while True:
            try:
                img = frames.get(timeout=1.0)
            except queue.Empty:
                break
            # after the run the server free-runs and the orphaned camera keeps streaming
            if not ego.is_alive or n >= MAX_FRAMES:
                break
            bgr = np.frombuffer(img.raw_data, np.uint8).reshape(H_PX, W_PX, 4)[:, :, :3]
            writer.write(draw_hud(bgr, args.title, readout.now))
            n += 1
    finally:
        writer.release()
        cam.stop()
        try:
            cam.destroy()
        except RuntimeError:
            pass
        executor.shutdown()
        rclpy.shutdown()
    print(f"{args.out}: {n} frames")


if __name__ == "__main__":
    main()
