"""Runs a world in Gazebo and hands over the pictures of the film camera one by one."""

import os
import pathlib
import queue
import shutil
import subprocess

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def frames(world, n, tag="film", memory="3G"):
    """Yields (time, picture) n times."""
    os.environ["GZ_PARTITION"] = f"jaladhi_{tag}"
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    q, node = queue.Queue(), Node()
    node.subscribe(
        Image,
        "/film",
        lambda m: q.put(
            (
                m.header.stamp.sec + m.header.stamp.nsec * 1e-9,
                np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3),
            )
        ),
    )
    env = {
        **os.environ,
        "GZ_SIM_RESOURCE_PATH": (
            str(ROOT / "ros2_ws/src/jaladhi_gazebo/models") + ":" + str(HERE / "model")
        ),
        "GZ_SIM_SYSTEM_PLUGIN_PATH": (
            f"{ROOT / 'ros2_ws/install/jaladhi_gazebo/lib/jaladhi_gazebo'}:{HERE / 'build'}"
        ),
    }
    cap = (
        [
            "systemd-run", "--user", "--scope", "-q", "-p", f"MemoryMax={memory}", "-p",
            "MemorySwapMax=256M", "--",
        ]
        if shutil.which("systemd-run")
        else []
    )
    with open(pathlib.Path(world).parent / "gz.log", "w") as log:
        p = subprocess.Popen(
            [*cap, "gz", "sim", "-r", "-s", "--headless-rendering", "-v", "2", str(world)],
            stdout=log,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )
        try:
            for k in range(n):
                yield q.get(timeout=60 if k == 0 else 20)
        finally:
            p.terminate()
            try:
                p.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, 9)
                p.wait()
