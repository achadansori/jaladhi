#!/usr/bin/env python3
"""Puts a recorded scenario together as a video: view from behind Jaladhi, map with the tracks, the
five cameras with the boxes of YOLO, and the rule that decides.

    python3 evaluation/run_scenario.py crossing_right --film
    python3 evaluation/make_video.py crossing_right

Writes docs/videos/crossing_right.mp4.
"""

import argparse
import math
import pathlib
import subprocess
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "ros2_ws" / "src" / "jaladhi_gazebo" / "scripts"), str(HERE)]
import scenarios  # noqa: E402
from fast_sim import SIZE  # noqa: E402

# px, px, px, m from the middle of the map to its edge
W, H, STRIP, BAR, MAP, REACH = 1280, 720, 144, 70, 320, 62.0
BLUE = (37, 125, 224)
ORANGE = (244, 114, 48)
GREEN = (0, 184, 148)
WHITE = (255, 255, 255)
INK = (25, 25, 25)
INK2 = (102, 102, 102)
GRID = (222, 226, 230)
SEA = (244, 248, 250)
YELLOW = (255, 214, 51)
# from left to right as one looks around
RING = ("rear_left", "left", "front", "right", "rear_right")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf"
tiny = ImageFont.truetype(FONT % "", 11)
small = ImageFont.truetype(FONT % "", 13)
normal = ImageFont.truetype(FONT % "", 17)
bold = ImageFont.truetype(FONT % "-Bold", 19)


def hull(length, beam, x, y, yaw):
    """Outline with a pointed bow."""
    p = np.array([[0.5, 0], [0.25, 0.5], [-0.5, 0.5], [-0.5, -0.5], [0.25, -0.5]]) * [length, beam]
    c, s = math.cos(yaw), math.sin(yaw)
    return p @ np.array([[c, s], [-s, c]]) + [x, y]


class Map:
    def __init__(self, q, d):
        self.q, self.log, self.craft, self.tracks = q, d["log"], d["crafts"], d["tracks"]
        self.track_t = np.array([k[0] for k in self.tracks])
        self.route = np.array([q["start"][:2], *q["route"]], float)

    def __call__(self, i):
        own = self.log[i]

        def px(p):
            return [
                (
                    (x - own[1]) / REACH * MAP / 2 + MAP / 2,
                    MAP / 2 - (y - own[2]) / REACH * MAP / 2,
                )
                for x, y in np.atleast_2d(p)
            ]

        im = Image.new("RGB", (MAP, MAP), SEA)
        g = ImageDraw.Draw(im)
        for k in range(-4, 5):  # every 25 m
            for a, b in (
                ((25 * k - own[1] % 25, -REACH), (25 * k - own[1] % 25, REACH)),
                ((-REACH, 25 * k - own[2] % 25), (REACH, 25 * k - own[2] % 25)),
            ):
                g.line(px(np.array([a, b]) + own[1:3]), fill=GRID, width=1)
        g.line(px(self.route), fill=INK2, width=1)
        for x, y in px(self.route[1:]):
            g.rectangle((x - 3, y - 3, x + 3, y + 3), fill=INK2)
        lo = max(0, i - 400)
        for k, c in enumerate(self.q["crafts"]):
            if c.get("speed", 0) > 0 and i - lo > 1:
                g.line(px(self.craft[lo:i + 1:4, k, :2]), fill=ORANGE, width=2)
            g.polygon(
                px(hull(*SIZE[c["model"]][:2], *self.craft[i, k, :3])),
                fill=ORANGE if c.get("speed", 0) > 0 else (150, 150, 150),
            )
        if i > 1:
            g.line(px(self.log[:i + 1:4, 1:3]), fill=BLUE, width=2)
        # twice its size, otherwise it can hardly be seen
        g.polygon(px(hull(3.6, 1.9, own[1], own[2], own[3])), fill=BLUE)
        j = int(np.searchsorted(self.track_t, own[0], side="right")) - 1
        if j >= 0:
            for t in self.tracks[j][1]:  # what Jaladhi believes
                (x, y), = px([t[2], t[3]])
                g.line((x - 5, y, x + 5, y), fill=INK, width=1)
                g.line((x, y - 5, x, y + 5), fill=INK, width=1)
        g.rectangle((0, 0, MAP - 1, MAP - 1), outline=INK2)
        g.text((8, 6), "map, 25 m grid", fill=INK2, font=small)
        g.text((8, MAP - 22), "+ position estimated by Jaladhi", fill=INK2, font=small)
        return im


def draw_box(g, kind, box, bow):
    """Box of YOLO with its class; a yellow mark where it has found the bow."""
    x0, y0, x1, y1 = (q * 0.4 for q in box)
    c = ORANGE if kind == "boat" else GREEN
    g.rectangle((x0 - 1, y0 - 1, x1 + 1, y1 + 1), outline=c, width=2)
    w = g.textlength(kind, font=tiny)
    x = min(max(x0 - 1, 0), 256 - w - 6)
    g.rectangle((x, y0 - 15, x + w + 6, y0 - 1), fill=c)
    g.text((x + 3, y0 - 15), kind, fill=WHITE, font=tiny)
    if bow is not None:
        u, w = (x0 + x1) / 2 + bow * (x1 - x0) / 2, g.textlength("bow", font=tiny)
        x = min(max(u - w / 2 - 3, 0), 256 - w - 6)
        g.polygon([(u, y1 + 3), (u - 5, y1 + 11), (u + 5, y1 + 11)], fill=YELLOW)
        g.rectangle((x, y1 + 11, x + w + 6, y1 + 25), fill=YELLOW)
        g.text((x + 3, y1 + 11), "bow", fill=INK, font=tiny)


class Eye:
    """One of the five cameras: shows the pictures that YOLO has looked at, with what it found."""

    def __init__(self, name, path, times, boxes):
        self.name = name
        self.video = cv2.VideoCapture(path)
        self.times = times
        self.boxes = boxes
        self.next = 0
        self.box = 0
        self.view = np.full((STRIP, 256, 3), 90, np.uint8)

    def to(self, t):
        while self.next < len(self.times) and self.times[self.next] <= t:
            ok, im = self.video.read()
            stamp = self.times[self.next]
            self.next += 1
            while self.box < len(self.boxes) and self.boxes[self.box][0] < stamp - 0.01:
                self.box += 1
            if (
                not ok
                or self.box >= len(self.boxes)
                or abs(self.boxes[self.box][0] - stamp) > 0.01
            ):
                continue
            v = Image.fromarray(cv2.cvtColor(im, cv2.COLOR_BGR2RGB))
            g = ImageDraw.Draw(v)
            for kind, _, *box, bow in self.boxes[self.box][2]:
                draw_box(g, kind, box, bow)
            g.text((7, 5), self.name.replace("_", " "), fill=WHITE, font=small)
            g.line((255, 0, 255, STRIP), fill=WHITE)
            self.view = np.asarray(v)


class Caption:
    """Title at the top, and the bar with the rule, the command and the nearest vessel."""

    def __init__(self, q, d, speed):
        self.q, self.log, self.status, self.speed = q, d["log"], d["status"], speed
        self.when = np.array([k[0] for k in d["situation"]], float)
        self.text = [k[1] for k in d["situation"]]

    def command(self, j):
        offset, throttle = self.status[j][1:3]
        side = round(math.degrees(offset))
        if offset == 0:
            way = "follow the route"
        elif side == 0:
            way = "parallel to the route"
        else:
            way = f"{abs(side)}° to the {'left' if side > 0 else 'right'} of the route"
        speeds = {1.0: "", 0.5: ", half speed", 0.0: ", stop"}
        return way + speeds.get(round(float(throttle), 1), ", astern")

    def nearest(self, i, t):
        rooms = [
            (self.log[i, 8 + k], c["name"].replace("_", " "))
            for k, c in enumerate(self.q["crafts"])
            if t >= c.get("start", 0)
        ]
        room, name = min(rooms, default=(math.inf, ""))
        return f"{name} {room:.0f} m away, hull to hull" if room < 150 else ""

    def __call__(self, frame, i, t):
        j = int(np.clip(np.searchsorted(self.when, t, side="right") - 1, 0, len(self.when) - 1))
        what = self.text[j]
        g = ImageDraw.Draw(frame)
        top = H - STRIP - BAR
        g.rectangle((0, top, W, H - STRIP), fill=WHITE)
        g.text((16, top + 9), what[0].upper() + what[1:], fill=INK, font=bold)
        g.text((16, top + 40), f"Command: {self.command(j)}", fill=INK, font=normal)
        for y, line in (
            (top + 11, f"t = {t:.0f} s, {self.speed:g}× real time"),
            (top + 40, self.nearest(i, t)),
        ):
            g.text((W - 16 - g.textlength(line, font=normal), y), line, fill=INK2, font=normal)
        title = self.q["label"]
        g.rectangle((16, 16, 40 + g.textlength(title, font=normal), 48), fill=WHITE)
        g.text((28, 22), title, fill=INK, font=normal)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("--scenario", default="")
    p.add_argument("--speed", type=float, default=2.0, help="times real time")
    p.add_argument("--start", type=float, default=0.0)
    p.add_argument("--end", type=float, default=math.inf)
    p.add_argument("--sample", type=float, help="write only the picture at this time, as PNG")
    o = p.parse_args()
    q = scenarios.SCENARIOS[o.scenario or o.name]
    d = np.load(HERE / "results" / f"gazebo_{o.name}.npz", allow_pickle=True)
    times, files = d["film"]
    draw_map, caption, film = Map(q, d), Caption(q, d, o.speed), cv2.VideoCapture(files["film"])
    ring = [
        Eye(n, files[n], np.array(times[n]), [b for b in d["boxes"] if b[1] == n]) for n in RING
    ]
    out = HERE.parent / "docs" / "videos"
    out.mkdir(parents=True, exist_ok=True)
    pipe = (
        None
        if o.sample is not None
        else subprocess.Popen(
            [
                "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
                f"{W}x{H}", "-r", str(15 * o.speed), "-i", "-", "-r", "30", "-c:v", "libx264",
                "-preset", "slow", "-crf", "28", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                str(out / f"{o.name}.mp4"),
            ],
            stdin=subprocess.PIPE,
        )
    )
    for t in times["film"]:
        ok, im = film.read()
        if not ok or t > o.end:
            break
        for e in ring:
            e.to(t)
        if t < o.start or o.sample is not None and t < o.sample:
            continue
        i = int(np.clip(np.searchsorted(draw_map.log[:, 0], t), 0, len(draw_map.log) - 1))
        frame = Image.new("RGB", (W, H))
        frame.paste(
            Image.fromarray(cv2.cvtColor(im[60:60 + H - STRIP - BAR], cv2.COLOR_BGR2RGB)), (0, 0)
        )
        frame.paste(draw_map(i), (W - MAP - 16, 16))
        for k, e in enumerate(ring):
            frame.paste(Image.fromarray(e.view), (k * 256, H - STRIP))
        caption(frame, i, t)
        if pipe is None:
            frame.save(out / f"{o.name}.png")
            print(out / f"{o.name}.png")
            return
        pipe.stdin.write(np.asarray(frame).tobytes())
    pipe.stdin.close()
    pipe.wait()
    f = out / f"{o.name}.mp4"
    print(f, f"{f.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
