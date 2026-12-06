"""Web control as in the paper: telemetry, wind, camera with detections, map with waypoints, arming
and mode, plots and CSV. Open http://localhost:8080

Parameter address: 127.0.0.1 serves only this computer (simulation). On the vessel use 0.0.0.0, but
only in its own closed Wi-Fi: the page has no password.
"""

import csv
import io
import math
import pathlib
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from flask import Flask, Response, jsonify, request, send_from_directory
from geometry_msgs.msg import Twist
from jaladhi_msgs.msg import NavigationStatus, State, Tracks, Wind
from jaladhi_msgs.srv import SendWaypoints, SetMode
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, CompressedImage, Range
from std_srvs.srv import SetBool
from werkzeug.serving import make_server

from ..frames import EAST, LAT0, LON0, NORTH, compass, to_geodetic
from ..ros_util import LATEST, from_odometry, seconds
from ..vision import CAMERAS

COLUMNS = (
    "waktu_s", "lintang", "bujur", "x_m", "y_m", "haluan_deg", "kecepatan_m_s", "kedalaman_m",
    "angin_m_s", "arah_angin_deg", "baterai_V", "mode", "situasi",
)


def clean(v):
    """JSON has no NaN."""
    return None if isinstance(v, float) and not math.isfinite(v) else v


class Web(Node):
    def __init__(self):
        super().__init__("web_node")
        self.port, self.address = (
            self.declare_parameter("port", 8080).value,
            self.declare_parameter("address", "127.0.0.1").value,
        )
        # route of the scenario: x, y, x, y ...
        flat = self.declare_parameter("route", [0.0]).value
        self.route = [to_geodetic(x, y) for x, y in zip(flat[::2], flat[1::2])]
        self.lock = threading.Lock()
        self.own = None
        self.t = 0.0
        self.wind = None
        self.depth = None
        self.power = None
        self.state = State()
        self.nav = None
        self.tracks = []
        self.rows, self.next_row = [], 0.0
        self.jpeg, self.fresh, self.viewers, self.feeds = {}, threading.Condition(), {}, {}
        sub = self.create_subscription
        sub(Odometry, "/mavros/local_position/odom", self.on_odom, 10)
        sub(State, "/mavros/state", lambda m: setattr(self, "state", m), 10)
        sub(BatteryState, "/baterai", lambda m: setattr(self, "power", m), 10)
        sub(Wind, "/angin", lambda m: setattr(self, "wind", m), 10)
        sub(Range, "/sonar", lambda m: setattr(self, "depth", m.range), 10)
        sub(NavigationStatus, "/navigasi/status", lambda m: setattr(self, "nav", m), 10)
        sub(Tracks, "/navigasi/jejak", lambda m: setattr(self, "tracks", m.tracks), 10)
        self.sticks = self.create_publisher(Twist, "/remote/web", 10)
        self.mode, self.arm, self.go = (
            self.create_client(SetMode, "/mavros/set_mode"),
            self.create_client(SetBool, "/mavros/cmd/arming"),
            self.create_client(SendWaypoints, "/navigasi/kirim_waypoint"),
        )
        self.create_timer(0.5, self.feed)

    # Data

    def on_odom(self, m):
        self.own, self.t = from_odometry(m), seconds(m.header.stamp)
        if self.t < self.next_row - 5.0:  # the clock went back: a new simulation
            with self.lock:
                self.rows, self.next_row, self.tracks, self.nav = [], 0.0, [], None
        if self.t < self.next_row:
            return
        self.next_row = self.t + 1.0
        s, w = self.own, self.wind
        lat, lon = to_geodetic(s["x"], s["y"])
        row = [
            round(self.t, 1),
            round(lat, 8),
            round(lon, 8),
            round(s["x"], 2),
            round(s["y"], 2),
            round(compass(s["yaw"]), 1),
            round(math.hypot(s["vx"], s["vy"]), 2),
            self.depth and round(self.depth, 2),
            clean(round(w.speed, 2)) if w else None,
            clean(round(w.direction, 1)) if w and math.isfinite(w.direction) else None,
            round(self.power.voltage, 2) if self.power else None,
            self.state.mode,
            self.nav.situation if self.nav else "",
        ]
        with self.lock:
            self.rows.append(row)
            del self.rows[:-36000]  # ten hours

    def feed(self):
        """Asks for the pictures of a camera only while somebody looks at it."""
        now = time.monotonic()
        for n in CAMERAS:
            wanted = now - self.viewers.get(n, -1e9) < 3.0
            if wanted and n not in self.feeds:
                self.feeds[n] = self.create_subscription(
                    CompressedImage,
                    f"/vision/{n}/compressed",
                    lambda m, n=n: self.on_picture(n, m),
                    LATEST,
                )
            elif not wanted and n in self.feeds:
                self.destroy_subscription(self.feeds.pop(n))

    def on_picture(self, name, m):
        with self.fresh:
            self.jpeg[name] = bytes(m.data)
            self.fresh.notify_all()

    def snapshot(self):
        s, n, p, w = self.own, self.nav, self.power, self.wind
        out = dict(
            waktu=round(self.t, 1),
            mode=self.state.mode,
            arm=self.state.armed,
            catatan=self.state.note,
            kapal=None,
            baterai=None,
            angin=None,
            kedalaman=self.depth and round(self.depth, 1),
            navigasi=None,
            jejak=[],
        )
        if s:
            lat, lon = to_geodetic(s["x"], s["y"])
            out["kapal"] = dict(
                lintang=lat,
                bujur=lon,
                x=s["x"],
                y=s["y"],
                yaw=s["yaw"],
                haluan=compass(s["yaw"]),
                kecepatan=math.hypot(s["vx"], s["vy"]),
                oleng=math.degrees(s["roll"]),
                angguk=math.degrees(s["pitch"]),
            )
        if p:
            out["baterai"] = dict(
                volt=round(p.voltage, 2),
                ampere=round(-p.current, 1),
                isi=clean(round(p.percentage, 3)),
            )
        if w:
            out["angin"] = {
                k: clean(round(float(v), 1))
                for k, v in dict(
                    kecepatan=w.speed, arah=w.direction, terasa=w.apparent_speed,
                    sudut=w.apparent_direction,
                ).items()
            }
        if n:
            out["navigasi"] = dict(
                aktif=n.active,
                situasi=n.situation,
                titik=n.waypoint,
                jumlah=n.waypoints,
                jarak=round(n.distance, 1),
                simpangan=round(n.cross_track, 1),
                geser=round(math.degrees(n.offset), 2),
                gas=round(n.throttle, 2),
                rute=[(q.x, q.y) for q in n.route],
                ramalan=[(round(q.x, 1), round(q.y, 1)) for q in n.predicted],
            )
        for k in self.tracks:
            out["jejak"].append(
                {
                    a: clean(round(b, 2)) if isinstance(b, float) else b
                    for a, b in dict(
                        id=k.id, jenis=k.kind, x=k.x, y=k.y, vx=k.vx, vy=k.vy, panjang=k.length,
                        lebar=k.beam, arah=k.heading, galat=k.sigma, terlihat=k.seen,
                        sensor=k.sensors, aturan=k.rule, cpa=k.cpa, tcpa=k.tcpa,
                    ).items()
                }
            )
        return out

    def ask(self, client, q):
        """Calls a service from a thread of the web server."""
        if not client.wait_for_service(timeout_sec=1.0):
            return False, "node belum hidup"
        done = threading.Event()
        f = client.call_async(q)
        f.add_done_callback(lambda _: done.set())
        if not done.wait(3.0) or f.result() is None:
            return False, "tidak ada jawaban"
        return f.result().success, f.result().message


def server(node):
    folder = pathlib.Path(get_package_share_directory("jaladhi_control")) / "web"
    app = Flask("jaladhi")

    def answer(ok, text):
        return jsonify(baik=bool(ok), pesan=text), 200 if ok else 409

    def number(q, key, low, high):
        v = float(q.get(key, 0.0))
        if not low <= v <= high:
            raise ValueError(f"{key} di luar batas {low} sampai {high}")
        return v

    @app.errorhandler(ValueError)
    @app.errorhandler(TypeError)
    def wrong(e):
        return answer(False, str(e))[0], 400

    @app.get("/")
    def page():
        return send_from_directory(folder, "index.html")

    @app.get("/<path:name>")
    def file(name):
        return send_from_directory(folder, name)

    @app.get("/api/info")
    def info():
        return jsonify(
            asal=(LAT0, LON0), meter=(math.radians(NORTH), math.radians(EAST)), rute=node.route
        )

    @app.get("/api/keadaan")
    def state():
        return jsonify(node.snapshot())

    @app.get("/api/riwayat")
    def history():
        since = int(request.args.get("sejak", 0))
        with node.lock:
            return jsonify(kolom=COLUMNS, baris=node.rows[since:], jumlah=len(node.rows))

    @app.get("/api/csv")
    def table():
        f = io.StringIO()
        out = csv.writer(f)
        out.writerow(COLUMNS)
        with node.lock:
            out.writerows(node.rows)
        return Response(
            f.getvalue(),
            mimetype="text/csv",
            headers={"Content-Disposition": "attachment; filename=jaladhi.csv"},
        )

    @app.post("/api/arming")
    def arming():
        return answer(*node.ask(node.arm, SetBool.Request(data=bool(request.get_json()["nyala"]))))

    @app.post("/api/mode")
    def mode():
        return answer(*node.ask(node.mode, SetMode.Request(mode=str(request.get_json()["mode"]))))

    @app.post("/api/waypoint")
    def waypoints():
        q = request.get_json()
        points = [(float(a), float(b)) for a, b in q.get("titik", [])]
        return answer(
            *node.ask(
                node.go,
                SendWaypoints.Request(
                    latitude=[a for a, _ in points],
                    longitude=[b for _, b in points],
                    speed=number(q, "kecepatan", 0, 2),
                ),
            ),
        )

    @app.post("/api/kemudi")
    def sticks():
        q = request.get_json()
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = (
            number(q, k, -1, 1) for k in ("maju", "samping", "belok")
        )
        node.sticks.publish(m)
        return answer(True, "")

    @app.get("/video/<name>")
    def video(name):
        if name not in CAMERAS:
            return answer(False, "kamera tidak ada")[0], 404

        def stream():
            old = None
            while rclpy.ok():
                node.viewers[name] = time.monotonic()
                with node.fresh:
                    node.fresh.wait_for(lambda: node.jpeg.get(name) is not old, timeout=1.0)
                    new = node.jpeg.get(name)
                if new is None or new is old:
                    continue
                old = new
                yield (
                    b"--gambar\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                    % len(new)
                    + new + b"\r\n"
                )

        return Response(stream(), mimetype="multipart/x-mixed-replace; boundary=gambar")

    return app


def main():
    rclpy.init()
    node = Web()
    web = make_server(node.address, node.port, server(node), threaded=True)
    web.daemon_threads = True
    threading.Thread(target=web.serve_forever, daemon=True).start()
    node.get_logger().info(
        "kendali web: "
        f"http://{'localhost' if node.address == '127.0.0.1' else node.address}:{node.port}"
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
