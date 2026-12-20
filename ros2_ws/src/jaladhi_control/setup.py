from glob import glob

from setuptools import find_packages, setup

NODES = ("sim_devices", "mavros", "arduino", "lidar", "vision", "navigation", "remote", "web")

setup(
    name="jaladhi_control",
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/jaladhi_control"]),
        ("share/jaladhi_control", ["package.xml"]),
        ("share/jaladhi_control/launch", glob("launch/*.py")),
        ("share/jaladhi_control/config", glob("config/*")),
        ("share/jaladhi_control/web", glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Muhammad Achad Ansori",
    maintainer_email="94736530+achadansori@users.noreply.github.com",
    description="Jaladhi ASV: perception, COLREG collision avoidance and web control",
    license="MIT",
    entry_points={
        "console_scripts": [f"{n}_node = jaladhi_control.nodes.{n}_node:main" for n in NODES]
    },
)
