# Methods

This document explains how each part works and where its code is. The hardware figures are in [hardware.md](hardware.md) and the test results in [test-results.md](test-results.md).

## From the paper to this version

| Part of the paper | In the paper | Here | Reason |
|---|---|---|---|
| Hull (III-A, Table I) | catamaran 90 × 44.4 cm, 7.4 kg | catamaran 180 × 93 cm, 40.3 kg | waves of up to 1 m in the Madura Strait and the Java Sea |
| Propulsion | 4 brushless motors, Omni-X 45° | same layout, T200 | surge, sway and yaw can still be controlled separately |
| Controllers (III-B, Figure 2) | ATmega2560, Jetson Nano, Pixhawk 2.4.8 | same | |
| LiDAR | A2M12, sector 90–270°, short range | A2M12, 360°, short range | other vessels can come from astern |
| Camera | 1 × C920 looking ahead | 5 × C920 all around | Rule 5: lookout in every direction |
| Detection (III-E) | YOLOv8n, classes boat, head, buoy | same, trained again | |
| ROS nodes (III-C, Figure 3) | remote, vision, lidar, mavros, navigation | same, plus arduino, web and simulated devices | |
| Commands to the Pixhawk | RC override, 10 PWM channels | same | |
| Avoidance (III-D) | new track, then back to the route | simulation of the next 60 seconds with COLREG | moving vessels need rules |
| Web control (IV-F) | Flask, telemetry, video, waypoints, CSV | same, plus a map of the other vessels and their rules | |
| Survey (IV-G) | depth, wind, coral | depth, wind | the water at the new site is about 37 m deep (GEBCO), too deep for a coral camera |

## Vessel and sea

**3D model.** Python scripts draw every part in FreeCAD ([cad/](../cad)): 326 parts in 144 components, none of which overlap. Mass, centre of gravity and inertia are calculated from the model, written to [mass.json](../analysis/mass.json) and used unchanged in Gazebo.

**Physics.** The Gazebo plugin, the design study and the random encounters all use the same C++ file, [dynamics.hpp](../ros2_ws/src/jaladhi_gazebo/include/jaladhi/dynamics.hpp). What the study shows is therefore what runs in Gazebo.

- The hull is divided into slices. Each slice calculates its buoyancy from the wave surface at that place, its added mass, its damping and its side force.
- Resistance in calm water: ITTC-57 friction plus the Michell wave resistance of two hulls.
- The thrust comes from the T200 test table, by PWM and voltage. It drops with forward speed and when the propeller comes close to the surface.
- Coefficients that are not in a datasheet are marked (k) in that file.

**Sea.** Four sea states from hourly Open-Meteo data for 2024–2025 in the Madura Strait and the Java Sea, with a JONSWAP spectrum. A fifth option, `flat`, has no waves and no wind. The depth comes from GEBCO. The JONSWAP peak factor of 3.3 is the common value; no measurement for Indonesian waters was found.

| Name | Significant height | Peak period | Wind |
|---|---|---|---|
| `strait_calm` | 0.14 m | 3.3 s | 3.6 m/s |
| `strait_waves` | 0.44 m | 3.6 s | 8.1 m/s |
| `java` | 0.58 m | 4.7 s | 6.0 m/s |
| `java_rough` | 1.08 m | 5.5 s | 9.0 m/s |

## From the camera to a turn

The whole vessel and its bow are detected as in the paper, but where they are in the picture does not decide the turn. What decides is how that vessel moves and which rule applies:

| Step | Input | Result |
|---|---|---|
| [Vision](#vision) | pictures of five cameras | boxes `boat` (the whole vessel), `head` (its bow) and `buoy` |
| [Tracker](#tracker) | boxes and LiDAR | position, heading and speed of each vessel |
| [COLREG rules](#colreg-rules) | relative bearing, heading and speed | who has to give way |
| [Avoidance](#avoidance) | rules and all tracks | Jaladhi's course and speed for the next second |

## Vision

**Dataset.** 720 pictures from Gazebo (504 for training, 144 for validation and 72 for testing, the same 70/20/10 split as in the paper) with random vessels, buoys, sea, weather and position of the sun. The label boxes are calculated from the 3D models, so nothing is labelled by hand. The training follows the paper: learning rate 0.01, batch size 16, 100 epochs, and only flips, random crops and small rotations as augmentation.

**From a box to bearing and distance** ([vision.py](../ros2_ws/src/jaladhi_control/jaladhi_control/vision.py)). The waterline of a vessel at distance *d* appears below the horizon by atan(0.99 m / *d*). At 50 m, a single pixel already means almost 6 m, so:

1. The horizon is located in the picture to correct the attitude of the vessel.
2. The lower edge of the box is corrected by the YOLO bias measured with [camera_calibration.py](../evaluation/camera_calibration.py).
3. When the camera is tilted, the edge of the box touches a corner of the hull and not its middle. This is corrected too.
4. A hull that is cut off by the edge of the picture gets another correction of 1.5 pixels. The less of it is visible, the less weight it gets.

## Tracker

[tracker.py](../ros2_ws/src/jaladhi_control/jaladhi_control/tracker.py) combines the five cameras and the LiDAR with one extended Kalman filter per vessel. It estimates the position, the velocity, the apparent width and the height of the water at that vessel.

- **Growing width.** If a box grows by 5 % per second, the vessel arrives in 20 seconds, no matter how far away it is. Waves disturb the waterline but not this cue.
- **Turning vessels.** A vessel seen from ahead also gets wider in the picture when it turns, although it is not closer. The apparent width may therefore change by itself, as if the heading wandered by 3° per square root of a second. Without this, a tug that turned at 2.0 m/s was estimated at 4.5 m/s. As soon as the bearing of a vessel departs from its straight track, the filter allows up to 10 times larger changes of velocity, so the new course is known a few seconds earlier.
- **Polar coordinates.** A camera measures an angle and a ratio of distances, so the correction is done in that form. In x and y the filter trusted short distances too easily.
- **Seams between cameras.** A hull that is cut off in two neighbouring pictures is joined: its left side from one camera, its right side from the other. The waterline comes from the wider piece. Without this rule, a sliver of hull at the edge of a picture once made a vessel at 86 m look like it was at 48 m. A vessel that first appears on a seam also becomes one track at once, not one for each piece. Two tracks of the same vessel could get different rules.
- **Glint and foam.** An object with a close waterline but less than 0.4 m wide does not become a track. A false box like that was once joined to a distant vessel.
- **Bow (class `head`).** The place of the bow inside the box shows how far the vessel points to the left or right before its movement can be seen. It does not show whether the vessel comes closer or moves away: the high bow of a jukung is still detected in 69 % of the pictures taken from diagonally behind. That is decided by the movement of the vessel, and as long as it is unclear, the vessel is treated as approaching.
- **LiDAR.** It improves the distance below 12 m. An echo that does not match any track yet still counts as an obstacle.

The paper matches the two sensors before it acts. Here a track from a single sensor is already avoided, as long as it was seen at least 4 times within 0.5 seconds. Beyond 12 m only the cameras can see, and waiting for the LiDAR would be too late.

## COLREG rules

[colreg.py](../ros2_ws/src/jaladhi_control/jaladhi_control/colreg.py) chooses the rule when the risk of collision begins and keeps it until the other vessel is past and clear (Rules 8d and 13d). It looks at the direction of Jaladhi's route, not at its heading at that moment. The rule therefore does not change while Jaladhi avoids something else or returns to its line. A very slow boat is often recognised as moving only once it is abeam. If Jaladhi came from astern of it, Rule 13 stays in force and not Rule 15.

| Situation | Rule | What Jaladhi does |
|---|---|---|
| another vessel comes from ahead, less than 22.5° from the opposite course | 14 | turns right and passes port to port |
| another vessel crosses from the right | 15 | gives way and does not cross ahead of it |
| another vessel crosses from the left | 17 | keeps course and speed |
| the vessel from the left does not give way | 17a(ii), 17b, 17c | avoids it as well once the hulls are almost certain to meet within 26 s, at the latest 18 s before, and not to the left |
| Jaladhi overtakes | 13 | keeps clear and returns to the route once it is far enough ahead |
| Jaladhi is overtaken | 13, 17 | keeps course and speed |

Rule 8b is used as well: course changes of less than 30° are avoided because other vessels can hardly see them. **Rule 18 is not covered.** Vessels engaged in fishing, sailing vessels and vessels that cannot manoeuvre freely are recognised by their shapes and lights, and the model only knows three classes.

## Avoidance

[sbmpc.py](../ros2_ws/src/jaladhi_control/jaladhi_control/sbmpc.py) follows the method of [Johansen, Cristofaro and Perez (2016)](https://torarnj.folk.ntnu.no/colregs_cams.pdf). Every second it simulates 13 course changes (−90° to 90°) at 4 speeds (full, half, stop, astern) for the next 60 seconds. Twelve more options, which are not in the original method, follow the route up to the next waypoint and only turn there. Without them the vessel already avoided objects on the next leg of the route and missed waypoints that were free.

Another seven options are for overtaking slow vessels: move out by 12, 18 or 24 m to the left or right and then run parallel to the route, or run parallel right away from the present position. Without them Jaladhi kept moving away from the route, came back behind the same vessel and started over.

Each option gets a cost for:

- the distance to other hulls, including the uncertainty of their tracks
- breaking the rule that applies
- leaving the route, slowing down and changing its mind

The cheapest option goes to the Pixhawk. If Jaladhi passes a waypoint at a large distance because it is avoiding something, it goes back to it. The course changes are then counted from the direction back to that waypoint, not from the line of the route that leads away from it. A waypoint is skipped if an object at rest is right there, or after it was blocked three times. Skipped waypoints are written to the log and shown on the panel. The distance it aims for to other hulls is 14 m for moving vessels, 6 m for vessels at rest, 4 m for buoys and 10 m for platforms on the chart.

## Pixhawk

[pixhawk.py](../ros2_ws/src/jaladhi_control/jaladhi_control/pixhawk.py) is a stand-in for the simulation, **not ArduPilot**. It has a 13-state EKF for attitude and position, control of turn rate and speed, mixing for four thrusters, and the modes MANUAL, HOLD and GUIDED.

- The switches of the remote control always work, so a person can take over at any time.
- If the commands from the Jetson stop for more than 1 second, the mode changes to HOLD and the vessel keeps its position.
- The motors are switched off below 12.0 V.

| Channel | Meaning | 1100 µs | 1900 µs |
|---|---|---|---|
| 1 | turn rate | 30 °/s to the left | 30 °/s to the right |
| 3 | speed | −2.2 m/s | 2.2 m/s |
| 4 | sideways | 0.5 m/s to the left | 0.5 m/s to the right |
| 5 | mode | MANUAL | GUIDED (middle: HOLD) |
| 7 | arming | off | on |

On a real vessel, a Pixhawk with ArduPilot and MAVROS replaces this node. This software uses the messages `OverrideRC`, `RCOut` and `State` from [jaladhi_msgs](../ros2_ws/src/jaladhi_msgs) and not from `mavros_msgs`, so a small adapter is still needed. The scale of the channels also has to match the ArduPilot parameters.

## ROS 2 nodes

```
cameras ×5 ─► vision ──┐
LiDAR ──────► lidar ───┤
Pixhawk ◄──► mavros ───┼──► navigation ──► RC override ──► mavros ──► ESC ×4
remote ──────► remote ─┘         │
ATmega2560 ─► arduino ──► web ◄──┘
```

| Node | In | Out |
|---|---|---|
| `vision_node` | `/jaladhi/camera_*`, odometry | `/vision/objects` |
| `lidar_node` | `/scan`, odometry | `/lidar/objects` |
| `navigation_node` | `/vision/objects`, `/lidar/objects`, odometry | `/mavros/rc/override`, `/navigation/status`, `/navigation/tracks` |
| `mavros_node` | IMU, GNSS, compass, `/mavros/rc/*` | `/mavros/local_position/odom`, `/mavros/state`, PWM |
| `remote_node` | `/joy`, `/remote/web` | `/mavros/rc/in` |
| `arduino_node` | serial NMEA 0183 | `/wind`, `/sonar` |
| `web_node` | all of the above | web page, commands |
| `sim_devices_node` | exact values from Gazebo | signals with the errors from the datasheets, **only in the simulation** |
