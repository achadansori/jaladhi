"""Finds objects near the vessel, up to 12 m, in the scans of the RPLIDAR A2M12. The work is done
in lidar.py.
"""

import numpy as np
from jaladhi_msgs.msg import LidarObject, LidarObjects
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from ..lidar import objects
from ..ros_util import SENSOR, History, from_odometry, run, seconds


class Lidar(Node):
    def __init__(self):
        super().__init__("lidar_node")
        self.own = History()
        self.out = self.create_publisher(LidarObjects, "/lidar/objects", 10)
        self.create_subscription(
            Odometry,
            "/mavros/local_position/odom",
            lambda m: self.own.add(seconds(m.header.stamp), from_odometry(m)),
            10,
        )
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR)

    def on_scan(self, m):
        s = self.own.at(seconds(m.header.stamp))
        if s is None:
            return
        r = np.asarray(m.ranges)
        angles = m.angle_min + m.angle_increment * np.arange(len(r))
        out = LidarObjects(header=m.header)
        out.header.frame_id = "local"
        out.objects = [
            LidarObject(**q)
            for q in objects(r, angles, (s["roll"], s["pitch"], s["yaw"]), (s["x"], s["y"]))
        ]
        self.out.publish(out)


def main():
    run(Lidar)
