"""Only in the simulation: turns the exact values of Gazebo into what the devices of Jaladhi send,
with the errors from their datasheets (devices.py).

On the vessel this node is left out. The drivers of the devices then publish the same topics:

/scan                           RPLIDAR A2M12
/gnss/fix, /gnss/vel, /kompas   HERE3 with RTK (GNSS 8 Hz, compass 10 Hz)
/imu/data_raw                   MPU6000 in the Pixhawk
/baterai                        Blue Robotics power sense module
/arduino/serial                 lines of the ATmega2560: wind and depth (NMEA 0183)
"""

import math

import numpy as np
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from ros_gz_interfaces.msg import Float32Array
from sensor_msgs.msg import BatteryState, Imu, LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Float32, String

from ..devices import Compass, Here3, Mpu6000, Ping2, PowerSense, RplidarA2M12, WindSensors
from ..frames import compass, rotation, to_geodetic
from ..nmea import sentence
from ..pixhawk import Pixhawk
from ..ros_util import SENSOR, run, to_stamp

CELLS = 4


class Devices(Node):
    def __init__(self):
        super().__init__("perangkat_node")
        seed = 10 * self.declare_parameter("seed", 1).value
        self.lidar = RplidarA2M12(seed + 4)
        self.gps = Here3(seed + 2)
        self.mag = Compass(seed + 3)
        self.mpu = Mpu6000(seed + 1)
        self.wind, self.sonar, self.psm = WindSensors(seed + 5), Ping2(seed + 6), PowerSense()
        self.antenna = Pixhawk().antenna
        self.next = dict(gnss=0.0, compass=0.0, wind=0.0, depth=0.0, power=0.0)
        pub = self.create_publisher
        self.scan, self.imu = pub(LaserScan, "/scan", SENSOR), pub(Imu, "/imu/data_raw", SENSOR)
        self.fix = pub(NavSatFix, "/gnss/fix", SENSOR)
        self.vel = pub(TwistStamped, "/gnss/vel", SENSOR)
        self.head = pub(Float32, "/kompas", SENSOR)
        self.serial = pub(String, "/arduino/serial", 10)
        self.power = pub(BatteryState, "/baterai", 10)
        sub = self.create_subscription
        sub(LaserScan, "/jaladhi/lidar_ideal", self.on_scan, SENSOR)
        sub(Imu, "/jaladhi/imu", self.on_imu, SENSOR)
        sub(Float32Array, "/jaladhi/kebenaran", self.on_truth, SENSOR)
        sub(Float32Array, "/jaladhi/angin", self.on_wind, SENSOR)
        sub(Float32Array, "/jaladhi/sonar", self.on_sonar, SENSOR)
        sub(Float32Array, "/jaladhi/daya", self.on_power, SENSOR)

    def due(self, name, every):
        t = self.get_clock().now().nanoseconds * 1e-9
        if t < self.next[name]:
            return False
        self.next[name] = max(self.next[name] + every, t + 0.5 * every)
        return True

    def on_scan(self, m):
        m.header.frame_id = "lidar"
        m.ranges = [float(q) for q in self.lidar(np.asarray(m.ranges))]
        m.range_max = 13.0  # over water the A2M12 shows 12.8 m for 12 m (Table II)
        m.intensities = []
        self.scan.publish(m)

    def on_imu(self, m):
        w, a = m.angular_velocity, m.linear_acceleration
        g, f = self.mpu((w.x, w.y, w.z), (a.x, a.y, a.z), noisy=True)
        w.x, w.y, w.z = (float(q) for q in g)
        a.x, a.y, a.z = (float(q) for q in f)
        m.header.frame_id = "imu"
        m.orientation_covariance[0] = -1.0  # the MPU6000 gives no orientation
        self.imu.publish(m)

    def on_truth(self, m):
        t, x, y, z, roll, pitch, yaw, vx, vy, vz, p, q, r = m.data[:13]
        rot = rotation(roll, pitch, yaw)
        if self.due("gnss", 0.125):
            place, speed = self.gps(
                np.array([x, y, z]) + rot @ self.antenna,
                np.array([vx, vy, vz]) + rot @ np.cross((p, q, r), self.antenna),
            )
            f = NavSatFix()
            f.header.stamp, f.header.frame_id = to_stamp(t), "gnss"
            f.latitude, f.longitude = (float(k) for k in to_geodetic(place[0], place[1]))
            f.altitude = float(place[2])
            f.status.status = NavSatStatus.STATUS_GBAS_FIX
            f.status.service = NavSatStatus.SERVICE_GPS
            f.position_covariance = [0.000625, 0.0, 0.0, 0.0, 0.000625, 0.0, 0.0, 0.0, 0.0014]
            f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            self.fix.publish(f)
            v = TwistStamped()
            v.header = f.header
            v.twist.linear.x, v.twist.linear.y, v.twist.linear.z = (float(k) for k in speed)
            self.vel.publish(v)
        if self.due("compass", 0.1):
            self.head.publish(Float32(data=float(compass(self.mag(yaw)))))

    def on_wind(self, m):
        if self.due("wind", 0.5):
            v, d = self.wind(m.data[0], m.data[1])
            self.serial.publish(
                String(data=sentence("WIMWV", f"{d:.1f}", "R", f"{v:.1f}", "M", "A"))
            )

    def on_sonar(self, m):
        if self.due("depth", 0.5):
            d, sure = self.sonar(m.data[0], m.data[1])
            if math.isfinite(d) and sure > 40:
                self.serial.publish(String(data=sentence("SDDPT", f"{d:.2f}", "0.14")))

    def on_power(self, m):
        if self.due("power", 0.2):
            v, a = self.psm(m.data[0], m.data[1])
            b = BatteryState()
            b.header.stamp = self.get_clock().now().to_msg()
            b.voltage, b.current, b.percentage = float(v), -float(a), float(m.data[2])
            b.design_capacity, b.present = 18.0, True
            b.cell_voltage = [float(v) / CELLS] * CELLS
            self.power.publish(b)


def main():
    run(Devices)
