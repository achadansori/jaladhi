"""YOLOv8n on the five cameras: finds boats, bows and buoys and gives their direction and their
angle below the horizon. The work is done in vision.py.

The front camera is looked at 5 times a second, the others 2.5 times, together 15 pictures a
second; the paper measured 29.8 a second for YOLOv8n with TensorRT on a Jetson Nano. When the
computer is slower, the picture that has waited longest goes first and old pictures are skipped.
"""

import time

import cv2
import numpy as np
from jaladhi_msgs.msg import VisionObject, VisionObjects
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image

from .. import vision
from ..ros_util import LATEST, History, from_odometry, listen, run, seconds

COLOURS = {0: (0, 170, 255), 1: (60, 220, 90), 2: (240, 120, 60)}  # blue, green, red order


class Vision(Node):
    def __init__(self):
        super().__init__("vision_node")

        def par(n, v):
            return self.declare_parameter(n, v).value

        path = par("model", "")
        self.net = vision.Detector(
            path, confidence=par("confidence", 0.30), threads=par("threads", 4)
        )
        front, side = par("period_front", 0.2), par("period_side", 0.4)
        self.every = {n: front if n == "front" else side for n in vision.CAMERAS}
        self.own, self.last, self.waiting = History(), dict.fromkeys(vision.CAMERAS, -1e9), {}
        self.out = self.create_publisher(VisionObjects, "/vision/objects", 10)
        self.pictures = {
            n: self.create_publisher(CompressedImage, f"/vision/{n}/compressed", LATEST)
            for n in vision.CAMERAS
        }
        self.attitude = listen(
            "vision_attitude",
            Odometry,
            "/mavros/local_position/odom",
            lambda m: self.own.add(seconds(m.header.stamp), from_odometry(m)),
        )
        for n in vision.CAMERAS:
            self.create_subscription(
                Image,
                f"/jaladhi/camera_{n}",
                lambda m, n=n: self.waiting.__setitem__(n, m),
                LATEST,
            )
        self.create_timer(0.01, self.work, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.count = 0
        self.get_logger().info(f"YOLOv8n ready: {path}")

    def work(self):
        late = [
            (seconds(m.header.stamp) - self.last[n] - self.every[n], n)
            for n, m in list(self.waiting.items())
            if self.own.covers(seconds(m.header.stamp))
        ]
        late = [q for q in late if q[0] > -0.02]
        if not late:
            return
        name = max(late)[1]
        m = self.waiting.pop(name)
        t, t0 = seconds(m.header.stamp), time.perf_counter()
        s = self.own.at(t)
        picture = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[
            :, : 3 * m.width
        ].reshape(m.height, m.width, 3)
        if m.encoding == "rgb8":
            picture = picture[:, :, ::-1]
        picture = np.ascontiguousarray(picture)
        self.last[name] = t
        found = vision.clean(self.net(picture), name)
        gray = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)
        objects, shift = vision.objects(found, name, (s["roll"], s["pitch"], s["yaw"]), gray=gray)
        out = VisionObjects(
            header=m.header,
            camera=name,
            horizon_error=float(shift),
            seconds=time.perf_counter() - t0,
        )
        out.objects = [
            VisionObject(
                **{
                    k: (
                        float(v)
                        if isinstance(v, (float, np.floating))
                        else bool(v)
                        if isinstance(v, (bool, np.bool_))
                        else v
                    )
                    for k, v in q.items()
                },
            )
            for q in objects
        ]
        self.out.publish(out)
        if self.pictures[name].get_subscription_count():
            for c, score, x0, y0, x1, y1 in found:
                p, q = (int(x0), int(y0)), (int(x1), int(y1))
                cv2.rectangle(picture, p, q, COLOURS[c], 1)
                cv2.putText(
                    picture,
                    f"{vision.CLASSES[c]} {score:.2f}",
                    (p[0], max(p[1] - 4, 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.38,
                    COLOURS[c],
                    1,
                    cv2.LINE_AA,
                )
            self.pictures[name].publish(
                CompressedImage(
                    header=m.header,
                    format="jpeg",
                    data=cv2.imencode(
                        ".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 80]
                    )[1].tobytes(),
                )
            )
        self.count += 1


def main():
    run(Vision)
