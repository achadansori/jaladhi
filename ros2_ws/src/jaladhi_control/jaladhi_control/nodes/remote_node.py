"""Radio control FS-i6X with the receiver FS-iA10B: ten channels to the Pixhawk. In the simulation
a USB joystick (/joy) or the pad on the web page moves the sticks.

Joystick as an Xbox pad: left stick sideways motion, right stick turning, triggers or left stick up
and down for speed; A HOLD, B GUIDED, X MANUAL, Start arming, Back disarming.
"""

from geometry_msgs.msg import Twist
from jaladhi_msgs.msg import OverrideRC
from rclpy.node import Node
from sensor_msgs.msg import Joy

from ..ros_util import run

MODES = {0: 1500, 1: 1900, 2: 1100}  # button -> channel 5
START, BACK = 7, 6


class Remote(Node):
    def __init__(self):
        super().__init__("remote_node")
        self.out = self.create_publisher(OverrideRC, "/mavros/rc/in", 10)
        self.mode, self.armed = 0, 0
        # forward, sideways (port), turn (port), -1 to 1
        self.stick, self.seen = (0.0, 0.0, 0.0), None
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.create_subscription(Twist, "/remote/web", self.on_web, 10)
        self.create_timer(0.1, self.send)

    def on_joy(self, m):
        a, b = list(m.axes) + [0.0] * 8, list(m.buttons) + [0] * 12
        self.stick, self.seen = (a[1], a[0], a[3]), self.get_clock().now()
        for k, v in MODES.items():
            if b[k]:
                self.mode = v
        self.armed = 1900 if b[START] else 1100 if b[BACK] else self.armed

    def on_web(self, m):
        self.stick, self.seen = (m.linear.x, m.linear.y, m.angular.z), self.get_clock().now()

    def send(self):
        """Without fresh input nothing is sent, like a radio that is switched off."""
        if self.seen is None or (self.get_clock().now() - self.seen).nanoseconds > 5e8:
            return
        f, s, n = (max(-1.0, min(1.0, q)) for q in self.stick)
        c = [
            round(1500 - 400 * n), 0, round(1500 + 400 * f), round(1500 - 400 * s), self.mode, 0,
            self.armed, 0, 0, 0,
        ]
        m = OverrideRC(channels=c)
        m.header.stamp = self.get_clock().now().to_msg()
        self.out.publish(m)


def main():
    run(Remote)
