#!/usr/bin/env python3
"""Writes models/jaladhi/model.sdf from analysis/massa.json: mass, inertia, collision boxes and the
sensors at the places they have in the CAD.

Sensors as in the datasheets: Logitech C920 (70.42 x 43.3 degrees), RPLIDAR A2M12 (16 kHz, 10 Hz,
0.2 to 12 m), MPU6000 in the Pixhawk, HERE3.
"""

import json
import pathlib

PKG = pathlib.Path(__file__).resolve().parents[1]
d = json.loads((PKG.parents[2] / "analysis" / "massa.json").read_text())
keys = dict(
    line.strip().split(",")
    for line in open(PKG / "data" / "kapal.csv")
    if not line.startswith("#")
)
T = float(keys["draught"])
RATE = 10


def pose(p, yaw=0.0):
    return f"<pose>{p[0]:.4f} {p[1]:.4f} {p[2] - T:.4f} 0 0 {yaw:.5f}</pose>"


def noise(deviation):
    return f'<noise type="gaussian"><mean>0</mean><stddev>{deviation}</stddev></noise>'


def camera(name, place):
    return f"""
      <sensor name="kamera_{name}" type="camera">
        {pose(place[:3], place[3])}
        <topic>/jaladhi/kamera_{name}</topic>
        <update_rate>{RATE}</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>1.22906</horizontal_fov>
          <image><width>640</width><height>360</height><format>R8G8B8</format></image>
          <clip><near>0.08</near><far>4000</far></clip>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.006</stddev></noise>
        </camera>
        <gz_frame_id>kamera_{name}</gz_frame_id>
      </sensor>"""


def hull(name, y):
    return f"""
      <collision name="{name}">
        <pose>-0.03 {y} {0.17 - T:.3f} 0 0 0</pose>
        <geometry><box><size>1.70 0.20 0.26</size></box></geometry>
      </collision>"""


CAMERAS = {
    "depan": "front",
    "kiri": "port",
    "kanan": "starboard",
    "buritan_kiri": "port_aft",
    "buritan_kanan": "starboard_aft",
}
cams = "".join(camera(name, d["cameras"][key]) for name, key in CAMERAS.items())
hulls = hull("lambung_kiri", "0.35") + hull("lambung_kanan", "-0.35")
cg = d["cg"]
inertia = "\n          ".join(
    f"<{key}>{d['inertia'][key]:.5f}</{key}>" for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
)
gyro = "".join(f"<{a}>{noise(0.0006)}</{a}>" for a in "xyz")
accelerometer = "".join(f"<{a}>{noise(0.028)}</{a}>" for a in "xyz")

(PKG / "models" / "jaladhi" / "model.sdf").write_text(f"""<?xml version="1.0"?>
<!-- Written by scripts/buat_model.py from the CAD masses. Origin: midship, centre line, design
     waterline; x forward, y port, z up. -->
<sdf version="1.10">
  <model name="jaladhi">
    <link name="base_link">
      <inertial>
        <pose>{cg[0]:.5f} {cg[1]:.5f} {cg[2] - T:.5f} 0 0 0</pose>
        <mass>{d['mass']:.4f}</mass>
        <inertia>
          {inertia}
        </inertia>
      </inertial>
      <visual name="badan">
        <geometry><mesh><uri>model://jaladhi/meshes/jaladhi.obj</uri></mesh></geometry>
      </visual>{hulls}{cams}
      <sensor name="lidar" type="gpu_lidar">
        {pose(d['lidar'])}
        <topic>/jaladhi/lidar_ideal</topic>
        <update_rate>10</update_rate>
        <always_on>true</always_on>
        <lidar>
          <scan>
            <horizontal>
              <samples>1600</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159265</min_angle>
              <max_angle>3.13766566</max_angle>
            </horizontal>
          </scan>
          <range><min>0.2</min><max>12.0</max><resolution>0.001</resolution></range>
          <visibility_mask>1</visibility_mask>
        </lidar>
        <gz_frame_id>lidar</gz_frame_id>
      </sensor>
      <sensor name="imu" type="imu">
        {pose(d['imu'])}
        <topic>/jaladhi/imu</topic>
        <update_rate>50</update_rate>
        <always_on>true</always_on>
        <imu>
          <angular_velocity>{gyro}</angular_velocity>
          <linear_acceleration>{accelerometer}</linear_acceleration>
        </imu>
        <gz_frame_id>imu</gz_frame_id>
      </sensor>
      <sensor name="gnss" type="navsat">
        {pose(d['gnss'])}
        <topic>/jaladhi/gnss_ideal</topic>
        <update_rate>8</update_rate>
        <always_on>true</always_on>
        <gz_frame_id>gnss</gz_frame_id>
      </sensor>
    </link>
  </model>
</sdf>
""")
(PKG / "models" / "jaladhi" / "model.config").write_text("""<?xml version="1.0"?>
<model>
  <name>jaladhi</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <description>Jaladhi, katamaran ASV 1,8 m untuk survei lepas pantai</description>
</model>
""")
print("models/jaladhi/model.sdf")
