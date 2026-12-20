# Jaladhi hardware

Figures without a mark come from a datasheet or the manufacturer's page; the sources are at the end. **(k)** marks an estimate that does not come from a datasheet. Measure it on the real part before you use it in an important calculation.

The column "In the simulation" shows where the figure is used: in Gazebo, in [devices.py](../ros2_ws/src/jaladhi_control/jaladhi_control/devices.py) or in the vessel's software.

## Perception and navigation

| Part | From the datasheet | In the simulation |
|---|---|---|
| **RPLIDAR A2M12** [1] | 16,000 points/s, 10 turns/s (5–15), step 0.225°, range 0.2–12 m (white object) or 10 m (black object), error 1 % up to 3 m, 2 % up to 5 m, 2.5 % above that [2], 785 nm class 1 laser, UART 256000 baud, 5 V 450–600 mA, 190 g, 0–40 °C | 1,600 beams per turn, 10 Hz. The error above water follows Table II of the paper (12 m reads as 12.8 m), and [lidar.py](../ros2_ws/src/jaladhi_control/jaladhi_control/lidar.py) corrects it |
| **Logitech C920**, 5 pieces [3] | field of view 70.42° × 43.3°, 1080p 30 fps, focal length 3.67 mm, 162 g | 640 × 360 with the same field of view. Every 72° around the mast, 0.99 m above the water |
| **HERE3 RTK** [4] | u-blox M8P-2, 8 Hz, 2.5 m without RTK and 0.025 m with RTK, ICM20948 compass, DroneCAN 1 Mbit/s, 48.8 g | 8 Hz, error of 0.025 m that drifts slowly; compass 10 Hz with 1.5° left after calibration **(k)** |
| **Pixhawk 2.4.8** [5] | MPU6000, 81.5 × 50 × 15.5 mm, 38 g | noise 0.005 °/s/√Hz for the gyroscope and 400 µg/√Hz for the accelerometer **(k)**, 50 Hz. The autopilot is a stand-in, see [methods.md](methods.md#pixhawk) |
| **Jetson Nano** [6] | 472 GFLOPS, 5–10 W, 100 × 80 × 29 mm, 248 g | YOLOv8n is asked for 15 pictures/s. The paper measured 29.8 pictures/s with TensorRT |

## Propulsion and power

| Part | From the datasheet | In the simulation |
|---|---|---|
| **T200**, 4 pieces, Omni-X 45° [7] | 5.25 kgf forward and 4.1 kgf astern at 16 V, 24 A, 76 mm propeller, 427 g | Blue Robotics test table for 10–20 V [8] in [t200.csv](../ros2_ws/src/jaladhi_gazebo/data/t200.csv): PWM and voltage give thrust and current |
| **Basic ESC**, 4 pieces [9] | 30 A, 1100–1900 µs, stop at 1500 µs, dead band ±25 µs, 16.3 g | same, including the dead band |
| **Li-ion battery 4S 14.8 V 18 Ah**, 5 pieces [10] | 266.4 Wh, 60 A continuous, lower limit 12 V, 1,152 g | 4 for the thrusters (2 per hull), 1 for the electronics. The voltage drops with the current and the remaining charge |
| **Power Sense Module** [11] | 100 A, 11.0 V/V, 37.8788 A/V, 0.330 V at zero current | read through a 12-bit 3.3 V ADC |
| **5 V 5 A buck converter and NMOS cut-off**, 4 pairs | as in Figure 2 of the paper; size and mass **(k)** | only in the 3D model |

The largest current per hull is 2 × 24 = 48 A, below the 2 × 60 A of the batteries and the 100 A of the power sensor.

## Survey sensors

| Part | From the datasheet | In the simulation |
|---|---|---|
| **RS-FSJT-N01 anemometer** [12] | 0–30 m/s, step 0.1 m/s, error ±(0.2 + 0.03 v) m/s **(k)**, starts to turn at 0.5 m/s, 10–30 V, RS485 Modbus 4800 baud, register 0 = speed × 10 | same |
| **RS-FXJT-N01 wind vane** [13] | only 8 directions, 10–30 V, RS485 Modbus, register 0 = direction 0–7, register 1 = degrees | steps of 45°, the vane swings by 5° **(k)** |
| **Ping2 echosounder** [14] | 115 kHz, beam 25°, 0.3–100 m, resolution 0.5 %, 4.5–5.5 V 100 mA (900 mA peak), UART 115200 baud 3.3 V, 187 g | 0.14 m below the waterline, 2 Hz |
| **Arduino Mega 2560** | 101.5 × 53.3 mm, 37 g **(k)** | the same NMEA 0183 lines as the real program |
| **FS-iA10B** [15] | 10 PWM channels, 19.3 g | 10 channels in `/mavros/rc/in` |

## Frame

Light 40 × 40 aluminium profile [16]: 1.74 kg/m, area 6.46 cm², moment of inertia 9.00 cm⁴. The material is 6063-T66 with a yield strength of 200 MPa [17]. The largest stress is 35.3 MPa in the roughest sea with a factor of 2, so the frame is far from its limit.

## Wiring

| From | To | Connection |
|---|---|---|
| C920 cameras × 5 | Jetson | USB through a hub |
| RPLIDAR A2M12 | Jetson | USB–UART adapter, 256000 baud |
| Arduino Mega | Jetson | USB, 115200 baud, NMEA 0183 |
| Pixhawk | Jetson | USB or TELEM2, MAVLink |
| HERE3 | Pixhawk | CAN |
| FS-iA10B | Pixhawk | RC IN |
| Telemetry radio | Pixhawk | TELEM1 |
| Power sensors | Pixhawk | ADC |
| ESC 1–4 | Pixhawk | MAIN OUT 1–4: front left, front right, rear left, rear right |

### Arduino Mega 2560

Program: [jaladhi_atmega2560.ino](../arduino/jaladhi_atmega2560/jaladhi_atmega2560.ino). It does not need any extra library.

| Pin | Connected to |
|---|---|
| 18 (TX1), 19 (RX1) | DI and RO of the MAX485 module |
| 22 | DE and RE of the MAX485 module, joined |
| 16 (TX2) | green wire of the Ping2 (RX) |
| 17 (RX2) | white wire of the Ping2 (TX) |
| 13 | LED, blinks when all three sensors answer |

- Both wind sensors share one RS485 line: green to A, blue to B, brown to 10–30 V, black to GND.
- **Change the address of one wind sensor first.** Both leave the factory with address 1. Connect the wind vane alone, send `address 2` from the Serial Monitor (115200 baud), then switch the sensor off and on.
- The arrow at the base of the wind vane has to point to the bow.
- The Ping2 can draw 0.9 A for a moment. Give it its own 5 V supply, not the 5 V pin of the Arduino.

This program has only been tested on a computer with simulated sensors, including 1 % damaged bytes and the change of address: `python3 arduino/test/run_test.py`. It has never been compiled for the ATmega2560, so check it with the Arduino IDE first.

## Before you build it

1. **This LiDAR is made for indoor use.** Its datasheet says so. The model has a splash hood, but for offshore work a waterproof outdoor type is better.
2. **Five C920 cameras on one USB 2.0 hub** have not been tested on a Jetson Nano. Start with 640 × 360 MJPEG and check that all five open at the same time.
3. **The C920 is not waterproof.** Its housing **(k)** still has to be made or bought.
4. **Small vessels in Indonesia usually do not send AIS.** Regulation PM 18/2022 [18] requires class B AIS only for fishing vessels from 60 GT and for non-convention passenger and cargo ships from 35 GT. This is why the cameras and the LiDAR remain the main sensors.

## Sources

1. [RPLIDAR A2M12 datasheet](https://cdn.robotshop.com/media/r/rpk/rb-rpk-22/pdf/rplidar-a2m12-360-laser-range-scanner-datasheet.pdf)
2. [Slamtec A2, specifications](https://www.slamtec.com/en/Lidar/A2Spec)
3. [Logitech C920, specifications](https://support.logi.com/hc/en-au/articles/360023307294-C920-Technical-Specifications)
4. [CubePilot HERE3](https://docs.cubepilot.org/user-guides/here-3/here-3-manual)
5. [ArduPilot, Pixhawk](https://ardupilot.org/copter/docs/common-pixhawk-overview.html)
6. [NVIDIA Jetson Nano](https://developer.nvidia.com/embedded/jetson-nano-developer-kit), mass from [Waveshare](https://www.waveshare.com/jetson-nano-developer-kit.htm)
7. [Blue Robotics T200](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/)
8. [T200 test data 10–20 V](https://cad.bluerobotics.com/T200-Public-Performance-Data-10-20V-September-2019.xlsx)
9. [Basic ESC](https://bluerobotics.com/store/thrusters/speed-controllers/besc30-r3/)
10. [14.8 V 18 Ah battery](https://bluerobotics.com/store/comm-control-power/batteries/battery-li-4s-18ah-r3)
11. [Power Sense Module](https://bluerobotics.com/store/comm-control-power/control/psm-asm-r2-rp/)
12. [RS-FSJT-N01, ESPHome page](https://devices.esphome.io/devices/renke-rs-fsjt-n01-wind-speed)
13. [RS-FXJT-N01, ESPHome page](https://devices.esphome.io/devices/renke-rs-fxjt-n01-wind-direction)
14. [Ping2](https://bluerobotics.com/store/sonars/echosounders/ping-sonar-r2-rp/) and the [Ping protocol](https://docs.bluerobotics.com/ping-protocol/)
15. [FlySky FS-iA10B](https://www.flysky-cn.com/ia10b-canshu)
16. [item, profile 8 40x40 light](https://www.item24.com/en-id/perfil-8-40x40-4no-l-natural-48911)
17. [RS PRO, aluminium profile](https://docs.rs-online.com/a3d9/A700000016255280.pdf)
18. [PM 18/2022, BN 833/2022](https://www.peraturan.go.id/files/bn833-2022.pdf) (in Indonesian)

Sources 12 and 13 are notes from users collected by ESPHome, not datasheets of the manufacturer. No source was found for the anemometer error ±(0.2 + 0.03 v), so it is marked (k); the ESPHome page gives ±0.3 m/s.
