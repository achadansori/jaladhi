"""Reads the lines of the ATmega2560 (NMEA 0183) and gives wind and depth to the other nodes.

The anemometer shows the wind as felt on the moving vessel. With the motion from the autopilot the
true wind follows from it. Parameter port: serial device on the vessel, for example /dev/ttyACM0.
Empty: the lines come from the topic /arduino/serial (simulation).
"""

import math

from jaladhi_msgs.msg import Wind
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import String

from ..frames import compass
from ..nmea import parse
from ..ros_util import from_odometry, run


class Arduino(Node):
    def __init__(self):
        super().__init__("arduino_node")
        self.own, self.bad = None, 0
        self.wind, self.depth = (
            self.create_publisher(Wind, "/wind", 10), self.create_publisher(Range, "/sonar", 10)
        )
        self.create_subscription(Odometry, "/mavros/local_position/odom", self.on_odom, 10)
        port = self.declare_parameter("port", "").value
        if port:
            import serial  # python3-serial, only needed on the vessel
            self.line = serial.Serial(port, 115200, timeout=0)
            self.rest = b""
            self.create_timer(0.05, self.read)
        else:
            self.create_subscription(String, "/arduino/serial", lambda m: self.on_line(m.data), 10)

    def on_odom(self, m):
        self.own = from_odometry(m)

    def read(self):
        self.rest += self.line.read(512)
        *lines, self.rest = self.rest.split(b"\n")
        for q in lines:
            self.on_line(q.decode("ascii", "replace"))

    def on_line(self, line):
        f = parse(line)
        if f is None:
            self.bad += 1
            if self.bad in (1, 10, 100, 1000):
                self.get_logger().warning(
                    f"damaged lines from the Arduino: {self.bad}, last one {line!r}"
                )
            return
        try:
            if f[0] == "WIMWV" and f[5] == "A":
                self.on_wind(float(f[1]), float(f[3]))
            elif f[0] == "SDDPT":
                # Ping2: 25 degrees
                r = Range(
                    radiation_type=Range.ULTRASOUND,
                    field_of_view=math.radians(25),
                    min_range=0.3,
                    max_range=100.0,
                    range=float(f[1]),
                )
                r.header.stamp, r.header.frame_id = self.get_clock().now().to_msg(), "sonar"
                self.depth.publish(r)
        except (ValueError, IndexError):
            self.get_logger().warning(f"line not understood: {line!r}")

    def on_wind(self, angle, speed):
        w = Wind(
            apparent_speed=speed, apparent_direction=angle, speed=float("nan"),
            direction=float("nan"),
        )
        w.header.stamp = self.get_clock().now().to_msg()
        if self.own:
            a = self.own["yaw"] - math.radians(angle) + math.pi  # where the felt wind blows to
            x, y = speed * math.cos(a) + self.own["vx"], speed * math.sin(a) + self.own["vy"]
            w.speed, w.direction = math.hypot(x, y), compass(math.atan2(-y, -x))
        self.wind.publish(w)


def main():
    run(Arduino)
