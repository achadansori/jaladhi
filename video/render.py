"""Draws the video: 1080 x 1920 for a story, the wide picture in the middle, black above and below.

    python3 video/sound.py
    python3 video/render.py                        the whole video, jaladhi_story.mp4
    python3 video/render.py 21.5 25 part.mp4       only these seconds
"""

import multiprocessing as mp
import os
import pathlib
import re
import shutil
import subprocess
import sys
import time

import cairo

import scenes

FPS, WIDE, TALL, BAND, LOUD = 30, 1080, 1920, 608, -14.0
HERE = pathlib.Path(__file__).resolve().parent
COLOUR = (
    f"eq=saturation=1.2:contrast=1.04,scale={WIDE}:{BAND}:flags=lanczos:in_color_matrix=bt709:"
    "in_range=tv:out_color_matrix=bt601:out_range=pc"
)


def unpack():
    """The film from Gazebo as single pictures at the size of the band; done again only for films
    that changed.
    """
    jobs = []
    for f in sorted((HERE / "recordings").glob("*.mp4")):
        d = scenes.STILLS / f.stem
        mark = d / "done"
        if mark.exists() and mark.stat().st_mtime > f.stat().st_mtime:
            continue
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir(parents=True)
        jobs.append(
            (
                mark,
                subprocess.Popen(
                    [
                        "ffmpeg", "-hide_banner", "-loglevel", "error", "-i", f, "-vf", COLOUR,
                        "-pix_fmt", "yuvj444p", "-q:v", "2", d / "%04d.jpg",
                    ]
                ),
            )
        )
    for mark, p in jobs:
        assert p.wait() == 0
        mark.touch()


def surface(t):
    s = cairo.ImageSurface(cairo.FORMAT_RGB24, WIDE, BAND)
    c = cairo.Context(s)
    c.scale(WIDE / scenes.W, BAND / scenes.H)
    scenes.frame(c, t)
    s.flush()
    return s


def picture(n):
    return bytes(surface(n / FPS).get_data())


if __name__ == "__main__":
    unpack()
    a, b = (float(sys.argv[1]), float(sys.argv[2])) if len(sys.argv) > 2 else (0.0, scenes.LENGTH)
    target = HERE / (sys.argv[3] if len(sys.argv) > 3 else "jaladhi_story.mp4")
    t0 = time.time()
    log = subprocess.run(
        [
            "ffmpeg", "-hide_banner", "-nostats", "-i", HERE / "sound.wav", "-af", "ebur128", "-f",
            "null", "-",
        ],
        capture_output=True,
        text=True,
    ).stderr
    gain = LOUD - float(re.findall(r"I:\s+(-[\d.]+) LUFS", log)[-1])
    letterbox = (
        "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p,"
        f"pad={WIDE}:{TALL}:0:{(TALL - BAND) // 2}:black"
    )
    ff = subprocess.Popen(
        [
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
            "-f", "rawvideo", "-pix_fmt", "bgr0", "-s", f"{WIDE}x{BAND}", "-r", str(FPS),
            "-i", "-",
            "-ss", str(a), "-t", str(b - a), "-i", HERE / "sound.wav",
            "-vf", letterbox, "-af", f"volume={gain:.2f}dB,alimiter=limit=0.84:level=false",
            "-c:v", "libx264", "-preset", "slow", "-crf", "17", "-profile:v", "high",
            "-g", str(2 * FPS), "-colorspace", "bt709", "-color_primaries", "bt709",
            "-color_trc", "bt709", "-c:a", "aac", "-b:a", "192k", "-ar", "48000",
            "-movflags", "+faststart", target,
        ],
        stdin=subprocess.PIPE,
    )
    frames = range(round(a * FPS), round(b * FPS))
    # not "fork": Pango keeps a thread that a forked process does not have
    with mp.get_context("spawn").Pool(max(1, os.cpu_count() - 2)) as pool:
        # in portions: pictures that wait for the encoder take 2.6 MB each
        for k in range(0, len(frames), 120):
            for q in pool.imap(picture, frames[k:k + 120], chunksize=3):
                ff.stdin.write(q)
    ff.stdin.close()
    assert ff.wait() == 0
    print(
        f"{target.name}: {len(frames)} pictures, {target.stat().st_size / 1e6:.1f} MB, "
        f"{time.time() - t0:.0f} s"
    )
