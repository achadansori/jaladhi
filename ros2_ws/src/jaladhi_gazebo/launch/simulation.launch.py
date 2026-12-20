"""Gazebo with one scenario, the bridge, the simulated devices and all nodes of the vessel.

    ros2 launch jaladhi_gazebo simulation.launch.py scenario:=head_on

The scenarios are in scripts/scenarios.py. The vessel waits in MANUAL; arm it and send the route on
the web page (http://localhost:8080) or with evaluation/run_scenario.py.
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
    import make_world
    from scenarios import SCENARIOS
    name, seed = get("scenario"), int(get("seed"))
    if name not in SCENARIOS:
        raise RuntimeError(f"no scenario '{name}'. Choose from: {', '.join(SCENARIOS)}")
    q = SCENARIOS[name]
    out = pathlib.Path(get("folder")).expanduser() / name
    world = make_world.build(
        out,
        get("sea") or q["sea"],
        q["crafts"],
        start=q["start"],
        seed=seed,
        current=q.get("current", (0.0, 0.0)),
        realtime=float(get("rate")),
        film=get("film") == "true",
    )
    limit = get("memory")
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
                ExecuteProcess(cmd=["bash", "-c", FOLLOW], name="window_camera", output="log"),
            ]
            if gui
            else []
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="bridge",
            output="screen",
            parameters=[
                dict(config_file=str(SHARE / "config" / "bridge.yaml"), use_sim_time=True)
            ],
        ),
        Node(
            package="jaladhi_control",
            executable="sim_devices_node",
            name="sim_devices_node",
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
                    / "vessel.launch.py"
                )
            ),
            launch_arguments=dict(
                sim="true", chart=chart, route=route, avoid=get("avoid"), web=get("web"),
                threads=get("threads"), port=get("port"),
            ).items(),
        ),
    ]


def generate_launch_description():
    def arg(n, v, d):
        return DeclareLaunchArgument(n, default_value=v, description=d)

    return LaunchDescription(
        [
            arg("scenario", "head_on", "name of a scenario in scripts/scenarios.py"),
            arg(
                "sea",
                "",
                "other sea state: flat, strait_calm, strait_waves, java, java_rough",
            ),
            arg("seed", "1", "random seed"),
            arg("gui", "true", "Gazebo window"),
            arg("web", "true", "web panel"),
            arg("port", "8080", "port of the web panel"),
            arg("avoid", "true", "collision avoidance"),
            arg("rate", "1.0", "highest simulation speed, 1 = real time"),
            arg("threads", "4", "processor threads for YOLO"),
            arg("memory", "4G", "memory limit of Gazebo, empty = no limit"),
            arg("folder", "~/.ros/jaladhi", "folder for the world files"),
            arg(
                "film",
                "false",
                "extra camera behind the vessel for videos, Gazebo topic /jaladhi/film",
            ),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(SHARE / "models")),
            SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", str(LIB)),
            OpaqueFunction(function=start),
        ]
    )
