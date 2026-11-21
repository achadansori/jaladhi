"""Gazebo with one scenario, the bridge, the simulated devices and all nodes of the vessel.

    ros2 launch jaladhi_gazebo simulasi.launch.py skenario:=berhadapan

The scenarios are in scripts/skenario.py. The vessel waits in MANUAL; arm it and send the route on
the web page (http://localhost:8080) or with uji/jalankan_skenario.py.
"""

import pathlib
import shutil
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = pathlib.Path(get_package_share_directory("jaladhi_gazebo"))
LIB = pathlib.Path(get_package_prefix("jaladhi_gazebo")) / "lib" / "jaladhi_gazebo"
# The camera of the Gazebo window goes along behind the vessel. The window needs a few seconds
# until it knows the model, so this is asked more than once.
FOLLOW = """
ask() {
  gz service -s "$1" --reqtype gz.msgs.$2 --reptype gz.msgs.Boolean --timeout 2000 \\
    --req "$3" 2>/dev/null | grep -q true
}
for i in $(seq 40); do ask /gui/follow/offset Vector3d 'x: -5.5, z: 2.6' && break; sleep 1; done
for i in 1 2 3; do ask /gui/follow StringMsg 'data: "jaladhi"'; sleep 3; done
"""


def start(context):
    def get(n):
        return LaunchConfiguration(n).perform(context)

    sys.path.insert(0, str(LIB))
    import buat_dunia
    from skenario import SCENARIOS
    name, seed = get("skenario"), int(get("seed"))
    if name not in SCENARIOS:
        raise RuntimeError(f"skenario '{name}' tidak ada. Pilihan: {', '.join(SCENARIOS)}")
    q = SCENARIOS[name]
    out = pathlib.Path(get("folder")).expanduser() / name
    world = buat_dunia.build(
        out,
        get("laut") or q["sea"],
        q["crafts"],
        start=q["start"],
        seed=seed,
        current=q.get("current", (0.0, 0.0)),
        realtime=float(get("laju")),
        film=get("film") == "true",
    )
    limit = get("memori")
    cap = (
        [
            "systemd-run", "--user", "--scope", "-q", "-p", f"MemoryMax={limit}", "-p",
            "MemorySwapMax=256M", "--",
        ]
        if limit and shutil.which("systemd-run")
        else []
    )
    gui = get("gui") == "true"
    chart = ",".join(f"{c['x']},{c['y']},{c['radius']}" for c in q["chart"])
    route = ",".join(f"{x},{y}" for x, y in q["route"])
    return [
        ExecuteProcess(
            cmd=[
                *cap, "gz", "sim", "-r", "-s", *([] if gui else ["--headless-rendering"]), "-v",
                "2", str(world),
            ],
            output="screen",
        ),
        *(
            [
                ExecuteProcess(cmd=[*cap, "gz", "sim", "-g", "-v", "2"], output="log"),
                ExecuteProcess(cmd=["bash", "-c", FOLLOW], name="kamera_jendela", output="log"),
            ]
            if gui
            else []
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="jembatan",
            output="screen",
            parameters=[
                dict(config_file=str(SHARE / "config" / "jembatan.yaml"), use_sim_time=True)
            ],
        ),
        Node(
            package="jaladhi_control",
            executable="perangkat_node",
            name="perangkat_node",
            output="screen",
            parameters=[dict(use_sim_time=True, seed=seed)],
        ),
        Node(
            package="jaladhi_control",
            executable="mavros_node",
            name="mavros_node",
            output="screen",
            parameters=[dict(use_sim_time=True)],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(
                    pathlib.Path(get_package_share_directory("jaladhi_control")) / "launch"
                    / "kapal.launch.py"
                )
            ),
            launch_arguments=dict(
                sim="true", peta=chart, rute=route, hindar=get("hindar"), web=get("web"),
                utas=get("utas"), port=get("port"),
            ).items(),
        ),
    ]


def generate_launch_description():
    def arg(n, v, d):
        return DeclareLaunchArgument(n, default_value=v, description=d)

    return LaunchDescription(
        [
            arg("skenario", "berhadapan", "nama skenario di scripts/skenario.py"),
            arg(
                "laut",
                "",
                "ganti keadaan laut: datar, selat_tenang, selat_ombak, jawa, jawa_kasar",
            ),
            arg("seed", "1", "angka acak"),
            arg("gui", "true", "jendela Gazebo"),
            arg("web", "true", "kendali web di port 8080"),
            arg("port", "8080", "port kendali web"),
            arg("hindar", "true", "penghindaran tabrakan"),
            arg("laju", "1.0", "laju waktu tertinggi, 1 = waktu nyata"),
            arg("utas", "4", "jumlah utas prosesor untuk YOLO"),
            arg("memori", "4G", "batas memori Gazebo, kosong = tanpa batas"),
            arg("folder", "~/.ros/jaladhi", "tempat berkas dunia"),
            arg(
                "film",
                "false",
                "kamera tambahan di belakang kapal untuk video, topik Gazebo /jaladhi/film",
            ),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(SHARE / "models")),
            SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", str(LIB)),
            OpaqueFunction(function=start),
        ]
    )
