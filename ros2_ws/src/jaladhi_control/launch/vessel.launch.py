"""The nodes that also run on the vessel. Pixhawk (MAVROS), RPLIDAR, cameras and HERE3 come from
their own drivers there, or from simulation.launch.py.

    ros2 launch jaladhi_control vessel.launch.py arduino:=/dev/ttyACM0
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def get(n):
        return LaunchConfiguration(n).perform(context)

    share = pathlib.Path(get_package_share_directory("jaladhi_control"))
    sim = dict(use_sim_time=get("sim") == "true")

    def numbers(n):
        return [float(q) for q in get(n).split(",") if q] or [0.0]

    def node(name, par=None, **k):
        return Node(
            package="jaladhi_control",
            executable=f"{name}_node",
            name=f"{name}_node",
            output="screen",
            parameters=[{**sim, **(par or {})}],
            **k,
        )

    return [
        node("arduino", dict(port=get("arduino"))),
        node("lidar"),
        node(
            "vision",
            dict(
                model=str(share / "config" / "jaladhi_yolov8n.onnx"), threads=int(get("threads")),
            ),
        ),
        node(
            "navigation",
            dict(
                chart=numbers("chart"),
                cruise_speed=float(get("speed")),
                avoidance=get("avoid") == "true",
            ),
        ),
        node("remote"),
        node(
            "web",
            dict(port=int(get("port")), address=get("address"), route=numbers("route")),
            condition=IfCondition(get("web")),
        ),
    ]


def generate_launch_description():
    def arg(n, v, d):
        return DeclareLaunchArgument(n, default_value=v, description=d)

    return LaunchDescription([
        arg("sim", "false", "true: clock of Gazebo"),
        arg("arduino", "", "serial port of the ATmega2560, empty = from the topic"),
        arg("speed", "1.5", "cruising speed in m/s"),
        arg("avoid", "true", "collision avoidance"),
        arg("chart", "", "platforms from the sea chart: x,y,radius,..."),
        arg("route", "", "route for the button in the web panel: x,y,x,y,..."),
        arg("threads", "4", "processor threads for YOLO"),
        arg("web", "true", "web panel"),
        arg("port", "8080", "port of the web panel"),
        arg("address", "127.0.0.1", "0.0.0.0 = open to the network of the vessel"),
        OpaqueFunction(function=nodes),
    ])
