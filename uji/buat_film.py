#!/usr/bin/env python3
"""Puts a recorded scenario together as a video: view from behind Jaladhi, map with the tracks, the
five cameras with the boxes of YOLO, and the rule that decides.

    python3 uji/jalankan_skenario.py silang_kanan --film
    python3 uji/buat_film.py silang_kanan

Writes docs/film/silang_kanan.mp4.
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
import skenario  # noqa: E402
from cepat import SIZE  # noqa: E402

# px, px, px, m from the middle of the map to its edge
W, H, STRIP, BAR, MAP, REACH = 1280, 720, 144, 70, 320, 62.0
BLUE = (37, 125, 224)
ORANGE = (244, 114, 48)
INK = (25, 25, 25)
INK2 = (102, 102, 102)
GRID = (222, 226, 230)
SEA = (244, 248, 250)
YELLOW = (255, 214, 51)
KIND = {"boat": "kapal", "buoy": "pelampung"}
NAMES = {
    "perahu1": "perahu 1", "perahu2": "perahu 2", "tunda": "kapal tunda",
    "tambat": "pelampung tambat", "merah": "pelampung merah", "hijau": "pelampung hijau",
}
# from left to right as one looks around
RING = ("buritan_kiri", "kiri", "depan", "kanan", "buritan_kanan")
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
        self.q, self.log, self.craft, self.tracks = q, d["log"], d["kapal"], d["jejak"]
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
        g.text((8, 6), "peta, kotak 25 m", fill=INK2, font=small)
        g.text((8, MAP - 22), "+ taksiran Jaladhi", fill=INK2, font=small)
        return im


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
            for kind, score, *b, bow in self.boxes[self.box][2]:
                x0, y0, x1, y1 = (q * 0.4 for q in b)
                c = ORANGE if kind == "boat" else (0, 184, 148)
                g.rectangle((x0 - 1, y0 - 1, x1 + 1, y1 + 1), outline=c, width=2)
                name = KIND.get(kind, kind)
                w = g.textlength(name, font=tiny)
                x = min(max(x0 - 1, 0), 256 - w - 6)
                g.rectangle((x, y0 - 15, x + w + 6, y0 - 1), fill=c)
                g.text((x + 3, y0 - 15), name, fill=(255, 255, 255), font=tiny)
                if bow is not None:  # where YOLO has found the bow
                    u, w = (x0 + x1) / 2 + bow * (x1 - x0) / 2, g.textlength("haluan", font=tiny)
                    x = min(max(u - w / 2 - 3, 0), 256 - w - 6)
                    g.polygon([(u, y1 + 3), (u - 5, y1 + 11), (u + 5, y1 + 11)], fill=YELLOW)
                    g.rectangle((x, y1 + 11, x + w + 6, y1 + 25), fill=YELLOW)
                    g.text((x + 3, y1 + 11), "haluan", fill=INK, font=tiny)
            g.text((7, 5), self.name.replace("_", " "), fill=(255, 255, 255), font=small)
            g.line((255, 0, 255, STRIP), fill=(255, 255, 255))
            self.view = np.asarray(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("nama")
    p.add_argument("--skenario", default="")
    p.add_argument("--cepat", type=float, default=2.0, help="times real time")
    p.add_argument("--dari", type=float, default=0.0)
    p.add_argument("--sampai", type=float, default=1e9)
    p.add_argument("--contoh", type=float, help="write only the picture at this time, as PNG")
    o = p.parse_args()
    q = skenario.SCENARIOS[o.skenario or o.nama]
    d = np.load(HERE / "hasil" / f"gazebo_{o.nama}.npz", allow_pickle=True)
    log, situation, status, boxes = d["log"], d["situasi"], d["status"], d["kotak"]
    when, text = np.array([k[0] for k in situation], float), [k[1] for k in situation]
    times, files = d["film"]
    draw_map, film = Map(q, d), cv2.VideoCapture(files["film"])
    ring = [Eye(n, files[n], np.array(times[n]), [b for b in boxes if b[1] == n]) for n in RING]
    out = HERE.parent / "docs" / "film"
    out.mkdir(parents=True, exist_ok=True)
    pipe = (
        None
        if o.contoh is not None
        else subprocess.Popen(
            [
                "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
                f"{W}x{H}", "-r", str(15 * o.cepat), "-i", "-", "-c:v", "libx264", "-preset",
                "medium", "-crf", "25", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                str(out / f"{o.nama}.mp4"),
            ],
            stdin=subprocess.PIPE,
        )
    )
    for t in times["film"]:
        ok, im = film.read()
        if not ok or t > o.sampai:
            break
        for e in ring:
            e.to(t)
        if t < o.dari or o.contoh is not None and t < o.contoh:
            continue
        i = int(np.clip(np.searchsorted(log[:, 0], t), 0, len(log) - 1))
        j = int(np.clip(np.searchsorted(when, t, side="right") - 1, 0, len(when) - 1))
        frame = Image.new("RGB", (W, H))
        frame.paste(
            Image.fromarray(cv2.cvtColor(im[60:60 + H - STRIP - BAR], cv2.COLOR_BGR2RGB)), (0, 0)
        )
        frame.paste(draw_map(i), (W - MAP - 16, 16))
        for k, e in enumerate(ring):
            frame.paste(Image.fromarray(e.view), (k * 256, H - STRIP))
        side, gas = round(math.degrees(status[j][1])), status[j][2]
        act = (
            (
                "ikut rute"
                if status[j][1] == 0
                else "sejajar rute"
                if side == 0
                else f"{abs(side)}° ke {'kiri' if side > 0 else 'kanan'} dari rute"
            )
            + {
                1.0: "", 0.5: ", setengah kecepatan", 0.0: ", berhenti"
            }.get(round(float(gas), 1), ", mundur")
        )
        rooms = [
            (log[i, 8 + k], NAMES.get(c["name"], c["name"]))
            for k, c in enumerate(q["crafts"])
            if t >= c.get("start", 0)
        ]
        near = min(rooms) if rooms else None
        what = text[j] if len(text[j]) < 74 else text[j][:72].rsplit(" ", 1)[0] + " ..."
        g = ImageDraw.Draw(frame)
        top = H - STRIP - BAR
        g.rectangle((0, top, W, H - STRIP), fill=(255, 255, 255))
        g.text((16, top + 9), what[0].upper() + what[1:], fill=INK, font=bold)
        g.text((16, top + 40), f"Perintah: {act}", fill=INK, font=normal)
        for y, line, f in (
            (top + 11, f"t = {t:.0f} s, {o.cepat:g}× waktu nyata", normal),
            (
                top + 40,
                f"jarak lambung ke {near[1]}: {near[0]:.0f} m" if near and near[0] < 150 else "",
                normal,
            ),
        ):
            g.text((W - 16 - g.textlength(line, font=f), y), line, fill=INK2, font=f)
        title = q["label"]
        g.rectangle((16, 16, 16 + g.textlength(title, font=normal) + 24, 48), fill=(255, 255, 255))
        g.text((28, 22), title, fill=INK, font=normal)
        if pipe is None:
            frame.save(out / f"{o.nama}.png")
            print(out / f"{o.nama}.png")
            return
        pipe.stdin.write(np.asarray(frame).tobytes())
    pipe.stdin.close()
    pipe.wait()
    f = out / f"{o.nama}.mp4"
    print(f, f"{f.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
