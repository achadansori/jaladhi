"""The nodes that also run on the vessel. Pixhawk (MAVROS), RPLIDAR, cameras and HERE3 come from
their own drivers there, or from simulasi.launch.py.

    ros2 launch jaladhi_control kapal.launch.py arduino:=/dev/ttyACM0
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
            dict(model=str(share / "config" / "jaladhi_yolov8n.onnx"), threads=int(get("utas"))),
        ),
        node(
            "navigation",
            dict(
                chart=numbers("peta"),
                cruise_speed=float(get("kecepatan")),
                avoidance=get("hindar") == "true",
            ),
        ),
        node("remote"),
        node(
            "web",
            dict(port=int(get("port")), address=get("alamat"), route=numbers("rute")),
            condition=IfCondition(get("web")),
        ),
    ]


def generate_launch_description():
    def arg(n, v, d):
        return DeclareLaunchArgument(n, default_value=v, description=d)

    return LaunchDescription([
        arg("sim", "false", "true: jam dari Gazebo"),
        arg("arduino", "", "port serial ATmega2560, kosong = dari topik"),
        arg("kecepatan", "1.5", "kecepatan jelajah m/s"),
        arg("hindar", "true", "penghindaran tabrakan"),
        arg("peta", "", "anjungan dari peta laut: x,y,jari-jari,..."),
        arg("rute", "", "rute untuk tombol di kendali web: x,y,x,y,..."),
        arg("utas", "4", "jumlah utas prosesor untuk YOLO"),
        arg("web", "true", "kendali web"),
        arg("port", "8080", "port kendali web"),
        arg("alamat", "127.0.0.1", "0.0.0.0 = terbuka untuk jaringan kapal"),
        OpaqueFunction(function=nodes),
    ])
