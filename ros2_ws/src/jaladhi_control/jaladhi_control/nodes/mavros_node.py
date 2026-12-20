"""Pixhawk 2.4.8 with MAVROS in one node, for the simulation: the names of topics and services are
those of MAVROS, the control loop comes from pixhawk.py.

On the vessel this node is replaced by a Pixhawk with ArduPilot and by MAVROS, which needs a small
adapter for the message types of jaladhi_msgs.

Subscribes: /imu/data_raw, /gnss/fix, /gnss/vel, /compass, /battery, /mavros/rc/override (Jetson),
    /mavros/rc/in (radio)
Publishes: /mavros/state, /mavros/local_position/odom, /mavros/rc/out and, for the ESCs in Gazebo,
    /jaladhi/pwm
"""

import math

from geometry_msgs.msg import TwistStamped
from jaladhi_msgs.msg import OverrideRC, RCOut, State
from jaladhi_msgs.srv import SetMode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Float32Array
from sensor_msgs.msg import BatteryState, Imu, NavSatFix
from std_msgs.msg import Float32
from std_srvs.srv import SetBool

from ..pixhawk import Pixhawk
from ..ros_util import SENSOR, run, seconds, to_odometry, to_stamp


class Autopilot(Node):
    def __init__(self):
        super().__init__("mavros_node")
        self.fcu, self.speed, self.volt = Pixhawk(), (0.0, 0.0, 0.0), None
        self.t, self.count, self.said = None, 0, ""
        self.state, self.odom = (
            self.create_publisher(State, "/mavros/state", 10),
            self.create_publisher(Odometry, "/mavros/local_position/odom", 10),
        )
        self.out, self.esc = (
            self.create_publisher(RCOut, "/mavros/rc/out", 10),
            self.create_publisher(Float32Array, "/jaladhi/pwm", 10),
        )
        sub = self.create_subscription
        sub(TwistStamped, "/gnss/vel", self.on_speed, SENSOR)
        sub(NavSatFix, "/gnss/fix", self.on_fix, SENSOR)
        sub(Float32, "/compass", lambda m: self.fcu.compass(math.radians(90.0 - m.data)), SENSOR)
        sub(BatteryState, "/battery", self.on_battery, 10)
        sub(
            OverrideRC,
            "/mavros/rc/override",
            lambda m: self.t is not None and self.fcu.override(self.t, list(m.channels)),
            10,
        )
        sub(
            OverrideRC,
            "/mavros/rc/in",
            lambda m: self.t is not None and self.fcu.radio(self.t, list(m.channels)),
            10,
        )
        sub(Imu, "/imu/data_raw", self.on_imu, SENSOR)
        self.create_service(SetMode, "/mavros/set_mode", self.on_mode)
        self.create_service(SetBool, "/mavros/cmd/arming", self.on_arm)

    def on_speed(self, m):
        v = m.twist.linear
        self.speed = (v.x, v.y, v.z)

    def on_fix(self, m):
        self.fcu.gnss(m.latitude, m.longitude, m.altitude, self.speed)

    def on_battery(self, m):
        self.volt = m.voltage

    def on_mode(self, q, r):
        r.success, r.message = self.fcu.set_mode(q.mode)
        self.get_logger().info(f"mode {q.mode}: {'ya' if r.success else r.message}")
        return r

    def on_arm(self, q, r):
        r.success, r.message = self.fcu.arm(q.data, self.volt)
        self.get_logger().info(f"arming {q.data}: {'ya' if r.success else r.message}")
        return r

    def on_imu(self, m):
        """The clock of the control loop: 50 times a second."""
        t, w, a = seconds(m.header.stamp), m.angular_velocity, m.linear_acceleration
        dt = 0.02 if self.t is None else min(max(t - self.t, 0.0), 0.1)
        self.t = t
        self.fcu.imu(t, (w.x, w.y, w.z), (a.x, a.y, a.z))
        pwm = [float(q) for q in self.fcu.control(t, dt, self.volt)]
        self.esc.publish(Float32Array(data=pwm))
        self.count += 1
        if self.count % 2 == 0 and self.fcu.ready:
            self.odom.publish(to_odometry(self.fcu.state(), t))
        if self.count % 10 == 0:
            s = State(connected=True, armed=self.fcu.armed, mode=self.fcu.mode, note=self.fcu.note)
            s.header.stamp = to_stamp(t)
            self.state.publish(s)
            o = RCOut(channels=pwm)
            o.header.stamp = s.header.stamp
            self.out.publish(o)
        if self.fcu.note != self.said:
            self.said = self.fcu.note
            self.get_logger().warning(self.said)


def main():
    run(Autopilot)
