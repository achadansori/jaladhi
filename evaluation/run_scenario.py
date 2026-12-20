#!/usr/bin/env python3
"""Runs one scenario in Gazebo with all ROS 2 nodes, steers through the same services as the web
page, and judges the result with the true positions.

    python3 evaluation/run_scenario.py head_on
    python3 evaluation/run_scenario.py survey --gui --film

Writes results/gazebo_<name>.json and results/gazebo_<name>.npz; with --film also the raw videos
that evaluation/make_video.py needs. Needs a sourced workspace.
"""

import argparse
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fast_sim  # noqa: E402
import monte_carlo  # noqa: E402
import scenarios  # noqa: E402
from jaladhi_control import vision  # noqa: E402
from jaladhi_control.frames import to_geodetic, wrap  # noqa: E402
from jaladhi_control.ros_util import from_odometry  # noqa: E402

import rclpy  # noqa: E402
from jaladhi_msgs.msg import NavigationStatus, State, Tracks, VisionObjects  # noqa: E402
from jaladhi_msgs.srv import SendWaypoints, SetMode  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from ros_gz_interfaces.msg import Float32Array  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402


class Film:
    """Records the camera behind Jaladhi and small pictures of its own five cameras, one video
    frame per picture, with the simulated time of each.
    """
    SMALL = (256, 144)

    def __init__(self, name):
        from gz.msgs10.image_pb2 import Image
        from gz.transport13 import Node as Transport
        self.node, self.pipe, self.times, self.files = Transport(), {}, {}, {}
        for key, topic in (
            ("film", "/jaladhi/film"), *((n, f"/jaladhi/camera_{n}") for n in vision.CAMERAS)
        ):
            self.times[key] = []
            self.files[key] = str(
                pathlib.Path(tempfile.gettempdir()) / f"jaladhi_{name}_{key}.mp4"
            )
            self.node.subscribe(Image, topic, lambda m, k=key: self.add(k, m))

    def add(self, key, m):
        data, size = m.data, (m.width, m.height)
        if key != "film":
            data = cv2.resize(
                np.frombuffer(data, np.uint8).reshape(m.height, m.width, 3),
                self.SMALL,
                interpolation=cv2.INTER_AREA,
            ).tobytes()
            size = self.SMALL
        if key not in self.pipe:
            self.pipe[key] = subprocess.Popen(
                [
                    "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                    "-s", f"{size[0]}x{size[1]}", "-r", "15", "-i", "-", "-c:v", "libx264",
                    "-preset", "veryfast", "-crf", "16", "-pix_fmt", "yuv420p", self.files[key],
                ],
                stdin=subprocess.PIPE,
            )
        if self.pipe[key].stdin.closed:
            return
        self.pipe[key].stdin.write(data)
        self.times[key].append(m.header.stamp.sec + m.header.stamp.nsec * 1e-9)

    def close(self):
        for p in self.pipe.values():
            p.stdin.close()
        for p in self.pipe.values():
            p.wait(60)


class Watch(Node):
    def __init__(self):
        super().__init__("run_scenario")
        self.truth, self.traffic, self.status, self.tracks, self.odom = [], [], [], [], []
        self.yolo, self.boxes, self.state = [], [], State(mode="")
        sub = self.create_subscription
        sub(
            Float32Array,
            "/jaladhi/truth",
            lambda m: self.truth.append(tuple(m.data)),
            qos_profile_sensor_data,
        )
        sub(
            Float32Array,
            "/jaladhi/traffic",
            lambda m: self.traffic.append(tuple(m.data)),
            qos_profile_sensor_data,
        )
        sub(NavigationStatus, "/navigation/status", self.on_status, 10)
        sub(
            Tracks,
            "/navigation/tracks",
            lambda m: self.tracks.append(
                (
                    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                    [
                        (k.id, k.kind, k.x, k.y, k.vx, k.vy, k.length, k.sigma, k.rule, k.sensors)
                        for k in m.tracks
                    ],
                )
            ),
            10,
        )
        sub(Odometry, "/mavros/local_position/odom", self.on_odom, 10)
        sub(VisionObjects, "/vision/objects", self.on_yolo, 10)
        sub(State, "/mavros/state", lambda m: setattr(self, "state", m), 10)
        self.mode, self.arm, self.go = (
            self.create_client(SetMode, "/mavros/set_mode"),
            self.create_client(SetBool, "/mavros/cmd/arming"),
            self.create_client(SendWaypoints, "/navigation/send_waypoints"),
        )

    def on_yolo(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.yolo.append((t, m.camera, len(m.objects), m.horizon_error, m.seconds))
        self.boxes.append(
            (
                t,
                m.camera,
                [
                    (o.kind, o.score, *o.box, o.bow_offset if o.bow_seen else None)
                    for o in m.objects
                ],
            )
        )

    def on_odom(self, m):
        s = from_odometry(m)
        self.odom.append(
            (
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                s["x"],
                s["y"],
                s["roll"],
                s["pitch"],
                s["yaw"],
            )
        )

    def on_status(self, m):
        self.status.append(
            (
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                m.active,
                m.offset,
                m.throttle,
                m.cost,
                m.cross_track,
                m.situation,
                m.waypoint,
            )
        )

    def ask(self, client, request, patience=20.0):
        """Calls a service until it says yes."""
        end = time.time() + patience
        while time.time() < end:
            if client.wait_for_service(timeout_sec=2.0):
                f = client.call_async(request)
                rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
                if f.done() and f.result() and f.result().success:
                    return True
            for _ in range(10):
                rclpy.spin_once(self, timeout_sec=0.05)
        return False


def table(w, n):
    """Everything on the time axis of the own true state, in the same columns as fast_sim.Run.log,
    so the same rules can judge it.
    """
    a = np.array(w.truth)
    a = a[np.concatenate([[True], np.diff(a[:, 0]) > 1e-6])]
    b = np.array([q for q in w.traffic if len(q) == len(w.traffic[0])])
    t = a[:, 0]
    s = [(q[0], q[2], q[3], q[4]) for q in w.status] or [(0, 0, 1, 0)]
    s = np.array(s, float)
    i = np.clip(np.searchsorted(s[:, 0], t, side="right") - 1, 0, len(s) - 1)
    craft = np.empty((len(t), n, 4))
    for k in range(n):
        c = b[:, 1 + 9 * k:]
        craft[:, k, 0] = np.interp(t, b[:, 0], c[:, 0])
        craft[:, k, 1] = np.interp(t, b[:, 0], c[:, 1])
        craft[:, k, 2] = np.interp(t, b[:, 0], np.unwrap(c[:, 2]))
        craft[:, k, 3] = np.interp(t, b[:, 0], c[:, 3])
    return t, a, s[i], craft


def judge(q, w, name):
    t, a, s, craft = table(w, len(q["crafts"]))
    keep = slice(None, None, 2)
    t, a, s, craft = t[keep], a[keep], s[keep], craft[keep]
    names = [c["model"] for c in q["crafts"]]
    room = np.array(
        [
            [
                fast_sim.clearance((x, y, yaw), names[k], *craft[i, k, :3])
                if math.hypot(craft[i, k, 0] - x, craft[i, k, 1] - y) < 60
                else math.hypot(craft[i, k, 0] - x, craft[i, k, 1] - y)
                for k in range(len(names))
            ]
            for i, (x, y, yaw) in enumerate(zip(a[:, 1], a[:, 2], a[:, 6]))
        ]
    ).reshape(len(t), len(names))
    log = np.column_stack(
        [t, a[:, 1], a[:, 2], a[:, 6], np.hypot(a[:, 7], a[:, 8]), s[:, 1], s[:, 2], s[:, 3], room]
    )
    out = dict(
        scenario=name,
        label=q["label"],
        sea=q["sea"],
        sim_time=round(float(t[-1]), 1),
        hull_clearance={
            c["name"]: round(float(room[:, k].min()), 2) for k, c in enumerate(q["crafts"])
        },
    )

    class Shown:
        pass

    r = Shown()
    r.log, r.view = log, [(c,) for c in craft]
    out["rules"] = {}
    for k, c in enumerate(q["crafts"]):
        if c.get("speed", 0) > 0:
            role, wrong = monte_carlo.rule(r, k)
            out["rules"][c["name"]] = dict(rule=role, violation=wrong)
    out["waypoint_error"] = [
        round(float(np.hypot(a[:, 1] - x, a[:, 2] - y).min()), 2) for x, y in q["route"]
    ]
    p = np.array([q["start"][:2], *q["route"]], float)
    d = np.full(len(t), np.inf)
    for u, v in zip(p[:-1], p[1:]):
        f = np.clip(
            ((a[:, 1] - u[0]) * (v - u)[0] + (a[:, 2] - u[1]) * (v - u)[1]) / ((v - u) @ (v - u)),
            0,
            1,
        )
        d = np.minimum(
            d, np.hypot(a[:, 1] - u[0] - f * (v - u)[0], a[:, 2] - u[1] - f * (v - u)[1])
        )
    out["max_cross_track"] = round(float(d.max()), 1)
    o = np.array(w.odom)
    if len(o):
        e = np.hypot(
            np.interp(t, o[:, 0], o[:, 1]) - a[:, 1], np.interp(t, o[:, 0], o[:, 2]) - a[:, 2]
        )[t > 3]
        out["position_error_rms"] = round(float(np.sqrt((e ** 2).mean())), 3) if len(e) else None
        f = [
            np.degrees(
                wrap(o[:, 3 + k] - np.interp(o[:, 0], t, np.unwrap(a[:, 4 + k])))
            )[o[:, 0] > 3]
            for k in range(3)
        ]
        out["attitude_error_rms_deg"] = (
            [round(float(np.sqrt((q ** 2).mean())), 2) for q in f]
            if len(f[0])
            else None
        )
    if w.yolo:
        dt = t[-1] - t[0]
        shift = np.array([q[3] for q in w.yolo], float)
        out["yolo"] = dict(
            pictures=len(w.yolo),
            per_second=round(len(w.yolo) / dt, 1),
            ms=round(1000 * float(np.median([q[4] for q in w.yolo])), 1),
            horizon_found=round(float(np.isfinite(shift).mean()), 3),
            horizon_correction_px=(
                round(float(np.nanmedian(np.abs(shift))), 2)
                if np.isfinite(shift).any()
                else None
            ),
        )
    return out, log, craft


def main():
    p = argparse.ArgumentParser()
    p.add_argument("scenario", choices=list(scenarios.SCENARIOS))
    p.add_argument("--gui", action="store_true")
    p.add_argument("--no-avoidance", action="store_true", help="collision avoidance off")
    p.add_argument("--sea", default="")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--limit", type=float, default=0, help="longest simulated time s")
    p.add_argument("--web", action="store_true")
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--name", default="")
    p.add_argument("--domain", type=int, default=77)
    p.add_argument("--film", action="store_true", help="record pictures for make_video.py")
    o = p.parse_args()
    q = dict(scenarios.SCENARIOS[o.scenario])
    q["sea"] = o.sea or q["sea"]
    name = o.name or o.scenario
    path = np.array([q["start"][:2], *q["route"]], float)
    limit = o.limit or 60 + 2.0 * float(np.hypot(*np.diff(path, axis=0).T).sum()) / 1.5
    os.environ.update(
        ROS_DOMAIN_ID=str(o.domain),
        GZ_PARTITION=f"jaladhi{o.domain}",
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
    )
    out = HERE / "results"
    out.mkdir(exist_ok=True)
    log = open(out / f"gazebo_{name}.log", "w")
    sim = subprocess.Popen(
        [
            "ros2",
            "launch",
            "jaladhi_gazebo",
            "simulation.launch.py",
            f"scenario:={o.scenario}",
            f"seed:={o.seed}",
            f"gui:={str(o.gui).lower()}",
            f"web:={str(o.web).lower()}",
            f"avoid:={str(not o.no_avoidance).lower()}",
            f"film:={str(o.film).lower()}",
            f"threads:={o.threads}",
            f"folder:=~/.ros/jaladhi/d{o.domain}",
            *([f"sea:={o.sea}"] if o.sea else []),
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    rclpy.init()
    w = Watch()
    film = Film(name) if o.film else None
    t0 = time.time()
    good, note, rate = False, "", 0.0
    try:
        while time.time() - t0 < 60 and not (w.odom and w.yolo and w.truth) and sim.poll() is None:
            rclpy.spin_once(w, timeout_sec=0.2)
        if not (w.odom and w.yolo and w.truth):
            note = (
                f"simulation not ready: odom {len(w.odom)}, yolo {len(w.yolo)}, truth "
                f"{len(w.truth)}"
            )
        else:
            points = [to_geodetic(x, y) for x, y in q["route"]]
            ok = (
                w.ask(w.mode, SetMode.Request(mode="GUIDED"))
                and w.ask(w.arm, SetBool.Request(data=True))
                and w.ask(
                    w.go,
                    SendWaypoints.Request(
                        latitude=[a for a, _ in points],
                        longitude=[b for _, b in points],
                        speed=float(q.get("speed", 1.5)),
                    ),
                )
            )
            note = "" if ok else "a service refused"
            started, end, guided = False, None, False
            wall = time.time()
            while ok and sim.poll() is None and time.time() - wall < 6 * limit:
                rclpy.spin_once(w, timeout_sec=0.2)
                now = w.truth[-1][0]
                started = started or bool(w.status and w.status[-1][1])
                if started and not w.status[-1][1] and end is None:
                    end, good = now + 4.0, True
                if end and now > end:
                    break
                guided = guided or w.state.mode == "GUIDED"
                if guided and not end and w.state.mode != "GUIDED":
                    note = f"mode changed to {w.state.mode}: {w.state.note}"
                    break
                if now > limit:
                    note = "time limit"
                    break
            rate = (w.truth[-1][0] - w.truth[0][0]) / max(time.time() - t0, 1)
    except (KeyboardInterrupt, ExternalShutdownException):
        note = "stopped"
    finally:
        if sim.poll() is None:
            sim.send_signal(signal.SIGINT)  # launch passes it on to its nodes
            try:
                sim.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGKILL)
                sim.wait(5)
        log.close()
        if film:
            film.close()
    if w.truth and w.traffic and w.status:
        r, a, craft = judge(q, w, name)
        r.update(
            finished=good,
            note=note,
            real_time_factor=round(rate, 2),
            avoidance=not o.no_avoidance,
        )
        (out / f"gazebo_{name}.json").write_text(json.dumps(r, indent=1, ensure_ascii=False))
        np.savez_compressed(
            out / f"gazebo_{name}.npz",
            log=a,
            crafts=craft,
            situation=np.array([(k[0], k[6]) for k in w.status], dtype=object),
            tracks=np.array(w.tracks, dtype=object),
            **(
                dict(
                    status=np.array([(k[0], k[2], k[3]) for k in w.status]),
                    boxes=np.array(w.boxes, dtype=object),
                    film=np.array([film.times, film.files], dtype=object),
                )
                if film
                else {}
            ),
        )
        print(json.dumps(r, ensure_ascii=False), *([note] if note else []))
        last = None
        for k in w.status:
            key = (round(math.degrees(k[2])), round(k[3], 1), k[6])
            if key != last:
                last = key
                print(f"  {k[0]:6.1f} s  offset {key[0]:4d}  throttle {key[1]:4.1f}  {k[6]}")
    else:
        print("FAILED:", note, "- see", log.name)
    w.destroy_node()
    rclpy.try_shutdown()
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
