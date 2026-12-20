"""Runs the YOLOv8n of the vessel on the pictures of the shot "camera".

Writes video/recordings/camera.json, boxes in 1920 x 1080 pixels.
"""

import json
import pathlib
import sys

import cv2

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/jaladhi_control"))
from jaladhi_control import vision  # noqa: E402

film = cv2.VideoCapture(str(ROOT / "video/recordings/camera.mp4"))
see = vision.Detector(ROOT / "ros2_ws/src/jaladhi_control/config/jaladhi_yolov8n.onnx", threads=4)
out = []
while (got := film.read())[0]:
    small = cv2.resize(got[1], (vision.W, vision.H), interpolation=cv2.INTER_AREA)
    out.append(
        [
            [vision.CLASSES[c], round(p, 3), *(round(3 * v, 1) for v in box)]
            for c, p, *box in see(small)
        ]
    )
(ROOT / "video/recordings/camera.json").write_text(json.dumps(out))
print(
    f"{len(out)} pictures, a boat in {sum(any(q[0] == 'boat' for q in b) for b in out)}, "
    f"first {out[0]}, last {out[-1]}"
)
