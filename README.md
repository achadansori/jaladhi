# Jaladhi

Jaladhi is an autonomous surface vehicle (ASV) for offshore surveys that keeps clear of other vessels by the COLREG rules. This repository holds its 3D model in FreeCAD, its software in ROS 2 and a simulation in Gazebo, with the sea, the weather and the boats of Indonesian waters.

![Jaladhi gives way to a boat crossing from the right](docs/images/avoidance.gif)

*A boat crosses from the right. Rule 15 says that Jaladhi has to give way, so it turns right and passes behind the boat.*

The project rebuilds [Jaladhi](https://achadansori.com/projects/jaladhi/), a final-year project at Politeknik Elektronika Negeri Surabaya and the successor of [Jalavahana](https://achadansori.com/projects/jalavahana/). The first vessel was 90 cm long and was tested at sea near Gili Ketapang ([paper](paper/jaladhi-ieee-paper.pdf)). This version is larger and also keeps clear of moving vessels, but **it has never been built. All results here come from simulation.**

## The vessel

![Jaladhi in FreeCAD](cad/png/jaladhi.png)

| Part | Specification |
|---|---|
| Hull | catamaran, 180 × 93 cm, 40 kg |
| Propulsion | 4 T200 thrusters at 45°, up to 2.2 m/s |
| Sensing | 5 C920 cameras all around, RPLIDAR A2M12, HERE3 RTK GPS |
| Control | Jetson Nano, Pixhawk 2.4.8, ATmega2560 |
| Survey sensors | Ping2 echosounder, wind speed and wind direction |

The datasheet values, the wiring and the sources are in [docs/hardware.md](docs/hardware.md).

## Running the simulation

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Install the other packages, including Gazebo Harmonic:

```bash
sudo apt install build-essential git ffmpeg libeigen3-dev python3-colcon-common-extensions python3-flask python3-matplotlib python3-opencv python3-pil python3-pytest python3-scipy ros-jazzy-joy ros-jazzy-ros-base ros-jazzy-ros-gz
```

Download the repository (about 100 MB without the older versions) and build it:

```bash
git clone --depth 1 https://github.com/achadansori/jaladhi.git
cd jaladhi/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

Then start one of the scenarios:

```bash
source install/setup.bash
ros2 launch jaladhi_gazebo simulation.launch.py scenario:=crossing_right
```

Open http://localhost:8080 and press **Load scenario route**, **Send waypoints**, **Arm motors** and **Auto**. To steer by hand, choose **Manual** and use the arrow keys.

![Web panel](docs/images/web_panel.jpg)

*The web panel while Jaladhi gives way to a boat from the right. The orange line in front of Jaladhi is its planned path.*

| Scenario | What happens |
|---|---|
| `head_on` | Rule 14, a boat comes from ahead |
| `crossing_right` | Rule 15, a boat crosses from the right |
| `crossing_left_yields` | Rule 17, a boat from the left gives way |
| `crossing_left_stubborn` | Rule 17b, a boat from the left does not give way |
| `overtaking` | Rule 13, Jaladhi overtakes a slow jukung (outrigger canoe) |
| `overtaken` | Rules 13 and 17, a tug overtakes Jaladhi |
| `survey` | survey lines near a platform in busy traffic |
| `paper` | the track from Table IV of the paper, four times larger, with a buoy and a boat at rest |

Some options: `sea:=java` changes the sea state, `avoid:=false` switches the avoidance off, and `gui:=false` runs without the Gazebo window. To list them all, run `ros2 launch jaladhi_gazebo simulation.launch.py --show-args`.

On a laptop with a Ryzen 7 7730U and no separate GPU, the simulation runs at 0.6 to 0.9 times real time without the Gazebo window.

## Results

| Test | Result |
|---|---|
| 8 scenarios in Gazebo with the complete software | all finished, no rule broken, closest moving vessel 13.3 m away |
| 400 random encounters on collision course | 0 collisions; 337 with the avoidance switched off |
| 200 encounters with vessels that turn on the way | 1 collision |
| 120 full surveys with 2 to 4 passing vessels | 0 collisions, all finished |
| YOLOv8n on 72 simulated pictures kept out of the training | mAP50 0.886 |

The details and charts are in [docs/test-results.md](docs/test-results.md). [docs/methods.md](docs/methods.md) explains how each part works.

Videos: [survey](docs/videos/survey.mp4), [crossing from the right](docs/videos/crossing_right.mp4), [a boat from the left that does not give way](docs/videos/crossing_left_stubborn.mp4), [head-on](docs/videos/head_on.mp4), and a [45-second introduction](video/jaladhi_story.mp4). GitHub does not play them in the page; use **View raw** to download them.

## What is where

| Folder | Contents |
|---|---|
| [cad/](cad) | FreeCAD models of Jaladhi and the obstacles, made with Python scripts |
| [analysis/](analysis) | design study: stability, resistance, motion in waves, frame strength |
| [ros2_ws/](ros2_ws) | ROS 2 packages: `jaladhi_control` (the vessel's software), `jaladhi_gazebo` (simulation), `jaladhi_msgs` |
| [arduino/](arduino) | ATmega2560 program for the wind and depth sensors |
| [vision/](vision) | dataset, Google Colab notebook and the YOLOv8n model |
| [evaluation/](evaluation) | Gazebo scenarios, random encounters, camera calibration and their results |
| [video/](video) | introduction video and the sources of its data |
| [docs/](docs) | [methods](docs/methods.md), [hardware](docs/hardware.md), [test results](docs/test-results.md), [rebuilding from scratch](docs/rebuilding.md) |
| [paper/](paper) | paper about the first vessel |

## Limitations

- **Never tested at sea.** The YOLO model has to be trained again with real photos before it goes on a real vessel.
- **Vessels that turn towards Jaladhi at close range** cannot always be avoided.
- **Only daylight and clear weather.** Navigation lights, fog (Rule 19), vessels engaged in fishing and sailing vessels (Rule 18) are not handled yet.
- **The Pixhawk in the simulation is a stand-in**, not ArduPilot. A real vessel needs MAVROS and a small adapter.
- **The web panel has no password.** By default only the computer it runs on can open it.

The full list is in [docs/test-results.md](docs/test-results.md#limitations).

## Contributing

Two things would help most: photos of Indonesian boats at sea for training YOLO again, and a MAVROS adapter so that the software can be tried with ArduPilot. [CONTRIBUTING.md](CONTRIBUTING.md) explains how to test a change and lists more to do.

## Citing

If you use this project in scientific work, please cite the paper:

> M. A. Ansori, A. Irwansyah, N. Tamami, and A. Darmawan, "Unmanned Autonomous Surface Vehicle with LiDAR and Vision Based Collision Avoidance for Offshore Renewable Energy Exploration", Politeknik Elektronika Negeri Surabaya.

## Licence and data sources

The code, the 3D models and the documents in this repository are under the [MIT licence](LICENSE), except for these:

- **Detection model** (`.pt` and `.onnx`): trained with [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics), so its licence applies, AGPL-3.0. Keep this in mind if you want to sell the project or close its code.
- **Paper**: copyright of its authors.
- **Waves and wind in the simulation** (`analysis/data`): [Open-Meteo](https://open-meteo.com/), CC BY 4.0.
- **Wind in the video** (`video/data/gwa.json`): [Global Wind Atlas 4](https://globalwindatlas.info/), CC BY 4.0. The credits are in [video/README.md](video/README.md#credits).
- **Coastline on the map of the web panel** (`coast.json`): © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL.
- **Water depth** (`video/data/gebco_*.npz`): GEBCO Compilation Group (2020), GEBCO 2020 Grid.

The avoidance method follows [Johansen, Cristofaro and Perez (2016)](https://torarnj.folk.ntnu.no/colregs_cams.pdf). The size of the fishing boat comes from an [ITS thesis about the boats of Gili Ketapang](https://repository.its.ac.id/81199/1/04411640000010-Undergraduate_Thesis.pdf).
