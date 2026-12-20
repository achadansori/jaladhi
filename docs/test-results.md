# Test results

All numbers here come from simulation. The raw data is in [evaluation/results/](../evaluation/results), [analysis/results.json](../analysis/results.json) and [vision/model/detection.json](../vision/model/detection.json). The commands that repeat the tests are in [rebuilding.md](rebuilding.md).

## Vessel design

| Property | Result |
|---|---|
| Mass and draught | 40.3 kg, 0.108 m |
| Top speed | 2.16 m/s |
| Range in calm water at 1.0 m/s | 25 km in 6.9 hours (118 W). The electronics battery runs out first, with a load of 31 W (k) |
| Range in calm water at 1.5 m/s | 10 km in 1.9 hours (459 W; up to 747 W against the waves of `java_rough`) |
| Stability | GM 1.53 m; largest righting lever 0.28 m at 14° of heel, gone at 60° |
| Motion in the roughest sea (`java_rough`, 1.08 m waves) | largest roll 15.1°, largest pitch 15.5° |
| Frame | largest stress 35 MPa with a factor of 2; the yield strength is 200 MPa |
| Seas covered | every hour in the Madura Strait and 90 % of the hours in the Java Sea, 2024–2025 |

A (k) marks an estimate, not a datasheet value.

![Stability](images/stability.png)

![Speed, power and endurance](images/speed.png)

![Motion of the vessel in waves](images/vessel_motion.png)

![Sea states](images/sea_states.png)

## YOLOv8n detection

The model was trained in Google Colab (Tesla T4, 100 epochs, 8 minutes) on 504 pictures and tested on 72 pictures from Gazebo worlds that were not used for training.

| Class | Precision | Recall | F1 | mAP50 |
|---|---|---|---|---|
| boat | 0.941 | 0.955 | 0.948 | 0.975 |
| head (bow) | 0.818 | 0.614 | 0.701 | 0.687 |
| buoy | 0.957 | 0.983 | 0.970 | 0.995 |
| average | 0.905 | 0.851 | 0.873 | 0.886 |

The paper reports a precision of 0.989 and an F1 of 0.9945, but for other pictures, so the numbers cannot be compared directly. The `head` class is the weakest because the bow of a distant boat covers only a few pixels. The software uses it as a hint about the heading and never to decide whether there is a vessel.

The distances from the cameras were checked with 6,250 other pictures: they are off by 7–13 % between 8 and 170 m, and only 1 false object got through.

## Scenarios in Gazebo

The complete software runs in ROS 2. Gazebo renders the pictures of the five cameras, YOLOv8n looks for vessels in them, and the commands go all the way to the four thrusters. The other vessels do not avoid anything, except in `crossing_left_yields`.

| Scenario | Smallest distance between hulls | Rule kept | Largest waypoint error |
|---|---|---|---|
| `paper` | 6.4 m, buoy | no moving vessel | 0.50 m; waypoint 2 skipped, closest 14.8 m |
| `head_on` | 16.5 m, boat | yes | 0.53 m |
| `crossing_right` | 17.6 m, boat | yes | 0.59 m |
| `crossing_left_yields` | 21.0 m, boat | yes | 0.54 m |
| `crossing_left_stubborn` | 14.2 m, boat | yes | 0.40 m |
| `overtaking` | 17.1 m, jukung | yes | 0.49 m |
| `overtaken` | 20.5 m, tug | yes | 0.45 m |
| `survey` | 10.6 m, red buoy | 3 of 3 | 0.87 m |

In the `paper` scenario, waypoint 2 is only 0.7 m away from the boat (2.7 m after the track was made four times larger). That is inside the safety distance around the boat, so the waypoint is skipped.

![Tracks in Gazebo](images/gazebo_scenarios.png)

With the avoidance switched off, the distance in the `head_on` scenario is only 0.6 m. The position from the simulated GNSS and Pixhawk is off by 4 cm (RMS, worst case), roll and pitch by 0.17° and the heading by 1.5°. YOLOv8n handles 14 pictures per second on the CPU, about 3 per camera.

Videos from behind the vessel and from its five cameras: [survey](videos/survey.mp4), [crossing from the right](videos/crossing_right.mp4), [a boat from the left that does not give way](videos/crossing_left_stubborn.mp4), [head-on](videos/head_on.mp4).

## Random encounters

Gazebo is too slow for hundreds of runs, so there is a fast simulator, [fast_sim.py](../evaluation/fast_sim.py). The physics and the vessel's software are the same, but YOLO is replaced by a model with the errors measured on the 6,250 calibration pictures above.

**400 encounters** were drawn at random: type of vessel, course, speed, sea state and objects around it. All of them are on collision course, and the other vessels never avoid. This set was not used while the software was being developed.

| | With avoidance | Without |
|---|---|---|
| Collisions | 0 | 337 |
| Safe distance (5 m to moving vessels, 2 m to objects at rest) | 399 | 0 |
| Reached the destination | 400 | 400 |
| COLREG rule kept (cases with one vessel) | 131 of 135 | – |

![Random encounters](images/random_encounters.png)

- The smallest distance was 2.4 m, to a fast boat that was hidden behind another boat until it was about 25 m away.
- A rule was broken four times, always towards a boat from the left and never closer than 7.0 m. In three of these cases the slow movement of the boat could not be seen clearly yet. In the other one, waves pushed Jaladhi off its course for a moment and it then started to avoid too early.

**200 encounters with vessels that turn** by 15° to 75° on the way, sometimes towards Jaladhi: 1 collision, 197 with a safe distance. The collision was with a tug that turned right from 17 m away while Jaladhi was also turning right to avoid it.

**120 full surveys**, each with 3 to 5 lines and 2 to 4 passing vessels: 0 collisions, 119 with a safe distance (the closest was 4.1 m), 120 finished. They took 1.17 times as long as without traffic, at most 1.69 times. Of 856 waypoints, 5 were skipped because an object at rest was in the way; the others were passed within 2.7 m.

## How many cameras are needed

The paper uses one camera looking ahead. Rule 5 asks for a lookout in every direction, and the random encounters show why:

![Number of cameras](images/camera_count.png)

With one camera, a vessel from the side or from astern is first seen by the LiDAR at 12 m. That is too late: the distance stayed safe in only 80 % of 96 encounters. With five cameras it stayed safe in all of the same encounters.

## Limitations

- **Never tested at sea.** The physics, the sensors and the pictures are all computer-made. The YOLO model has to be trained again with real photos before it is used.
- **Vessels that turn towards Jaladhi at close range cannot always be avoided.** This ended in a collision in 1 of the 200 encounters above, and once more in another set whose data was not kept. Both were tugs, one turning by 54° from 17 m away and the other by 75° from 31 m away.
- **A vessel hidden behind another vessel** is only avoided once the two are separate in the picture.
- **Only daylight and clear weather.** Navigation lights at night and restricted visibility (Rule 19) are not handled yet.
- **Rule 18 is not covered.** Vessels engaged in fishing, sailing vessels and vessels that cannot manoeuvre freely are treated like ordinary power-driven vessels.
- **The Pixhawk is a stand-in**, not ArduPilot. A real vessel needs MAVROS and a small adapter, see [methods.md](methods.md#pixhawk).
- **False tracks can appear** when two boats line up exactly at the seam between two cameras. In the Gazebo runs above this happened once within 90 m: for 0.4 seconds at a distance of 85 m, and Jaladhi judged it harmless.
- **The Arduino program** has only been tested on a computer with simulated sensors. It has not been compiled for the ATmega2560 yet.
- **The RPLIDAR A2M12 is an indoor LiDAR**, and five C920 cameras on one USB hub of a Jetson Nano have not been tried.
- **It does not right itself.** Like other catamarans, the vessel stays upside down once it heels beyond 60°. It meets the IMO weather criterion up to 16 m/s of wind with 15° of roll, but not the HSC Code criterion for the area under the GZ curve (0.041 of 0.118 m rad).
- **The web panel has no password.** By default only the computer it runs on can open it. Open it to a network (`address:=0.0.0.0`) only on a closed Wi-Fi that belongs to the vessel.
