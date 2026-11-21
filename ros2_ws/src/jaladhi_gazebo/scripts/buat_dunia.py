#!/usr/bin/env python3
"""Writes everything Gazebo needs for one run into a folder: dunia.sdf, laut.csv, lalu_lintas.csv,
dasar_laut.csv and the shaders of water and sky.

The list of waves goes to three places, with the same numbers: the physics plugin, the traffic
plugin and the vertex shader that draws the water. Local frame: x east, y north, origin 7.6500 S
113.2500 E, about 3 km north of Gili Ketapang where the Madura Strait is 37 m deep (GEBCO).
"""

import argparse
import json
import pathlib

import numpy as np

import laut

PKG = pathlib.Path(__file__).resolve().parents[1]
if not (PKG / "data").exists():  # installed without links
    PKG = PKG.parent / "share" / "jaladhi_gazebo"
LAT0, LON0 = -7.6500, 113.2500
SIZE = {
    "perahu": (11.9, 3.4, 0.16),
    "jukung": (6.9, 3.7, 0.25),
    "tunda": (22.0, 7.5, 0.08),
    "pelampung_merah": (2.4, 2.4, 0.0),
    "pelampung_hijau": (2.4, 2.4, 0.0),
    "pelampung_tambat": (1.2, 1.2, 0.0),
    "anjungan": (18.0, 18.0, 0.0),
}


# Meshes that never change

def sea_mesh(path, rings=300, around=200, inner=0.12, outer=3000.0):
    """Flat disc whose cells grow with the distance; the vertex shader keeps it under the camera
    and lifts it with the waves.
    """
    r = np.geomspace(inner, outer, rings)
    a = np.arange(around) * 2 * np.pi / around
    v = [(0, 0)] + [(q * np.cos(b), q * np.sin(b)) for q in r for b in a]
    with open(path, "w") as f:
        f.write("o laut\n" + "".join("v %.4f %.4f 0\n" % p for p in v) + "vn 0 0 1\n")

        def k(i, j):
            return 2 + i * around + j % around

        f.write("".join(f"f 1//1 {k(0, j)}//1 {k(0, j + 1)}//1\n" for j in range(around)))
        for i in range(rings - 1):
            for j in range(around):
                a, b, c, d = k(i, j), k(i + 1, j), k(i + 1, j + 1), k(i, j + 1)
                f.write(f"f {a}//1 {b}//1 {c}//1\nf {a}//1 {c}//1 {d}//1\n")
    return outer / inner, rings


def sky_mesh(path, radius=2900.0, rows=24, around=48):
    """Dome seen from the inside, down to 12 degrees below the horizon."""
    el = np.radians(np.linspace(-12, 90, rows))
    with open(path, "w") as f:
        f.write("o langit\n")
        for e in el:
            for j in range(around):
                a = 2 * np.pi * j / around
                f.write(
                    "v %.2f %.2f %.2f\n" % (
                        radius * np.cos(e) * np.cos(a),
                        radius * np.cos(e) * np.sin(a),
                        radius * np.sin(e),
                    )
                )
        f.write("vn 0 0 -1\n")

        def k(i, j):
            return 1 + i * around + j % around

        for i in range(rows - 1):
            for j in range(around):
                a, b, c, d = k(i, j), k(i + 1, j), k(i + 1, j + 1), k(i, j + 1)
                f.write(f"f {a}//1 {c}//1 {d}//1\nf {a}//1 {b}//1 {c}//1\n")


def static_model(name, text):
    d = PKG / "models" / name
    (d / "meshes").mkdir(parents=True, exist_ok=True)
    (d / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <description>{text}</description>
</model>
""")
    (d / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="{name}">
        <geometry><mesh><uri>model://{name}/meshes/{name}.obj</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
""")
    return d / "meshes" / f"{name}.obj"


# Shaders
SKY = """
// Sky as a function of the direction: gradient, sun and clouds.
// The water uses the same function for its reflections.
const vec3 SUN = vec3(%(sx).5f, %(sy).5f, %(sz).5f);
const vec3 ZENITH = vec3(%(zenith)s), HORIZON = vec3(%(horizon)s), SUNLIGHT = vec3(%(sunlight)s);
const float CLOUD = %(cloud).3f, SEED = %(seed).3f;
float hash(vec2 p) {
  p = fract(p * vec2(123.34, 456.21) + SEED);
  p += dot(p, p + 45.32);
  return fract(p.x * p.y);
}
float noise(vec2 p) {
  vec2 i = floor(p), f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  float low = mix(hash(i), hash(i + vec2(1, 0)), f.x);
  float high = mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x);
  return mix(low, high, f.y);
}
float fbm(vec2 p, int n) {
  float s = 0.0, a = 0.5;
  for (int i = 0; i < n; ++i) { s += a * noise(p); p = p * 2.03 + 17.1; a *= 0.5; }
  return s;
}
vec3 sky(vec3 d, int detail) {
  float up = max(d.z, 0.0);
  vec3 c = mix(HORIZON, ZENITH, 1.0 - exp(-4.5 * up));
  float s = max(dot(d, SUN), 0.0);
  c += SUNLIGHT * (0.10 * pow(s, 8.0) + 0.22 * pow(s, 90.0));
  if (detail > 0) {
    vec2 q = d.xy / (up + 0.10);
    float thick = fbm(q * 0.9 + 3.0, detail) + 0.30 * fbm(q * 3.7, detail);
    float m = smoothstep(1.0 - CLOUD, 1.35 - CLOUD, thick) * smoothstep(0.0, 0.16, up);
    float side = 0.55 + 0.45 * fbm(q * 2.3 + SUN.xy * 0.4, 3);
    vec3 lit = mix(vec3(0.62, 0.66, 0.72), vec3(1.0, 0.98, 0.94), side)
      * (0.35 + 0.65 * max(SUN.z, 0.15)) * (0.6 + 0.4 * SUNLIGHT.r);
    c = mix(c, lit, 0.85 * m);
  }
  return c;
}
"""

SKY_VS = """#version 330
in vec4 vertex;
uniform mat4 worldviewproj_matrix;
uniform vec3 camera_position;
out block { vec3 dir; } outVs;
out gl_PerVertex { vec4 gl_Position; };
void main() {
  outVs.dir = vertex.xyz;
  gl_Position = worldviewproj_matrix * vec4(vertex.xyz + camera_position, 1.0);
}
"""

SKY_FS = """#version 330
in block { vec3 dir; } inPs;
out vec4 fragColor;
""" + SKY + """
void main() {
  vec3 d = normalize(inPs.dir);
  vec3 c = sky(d, 5);
  c += SUNLIGHT * 6.0 * smoothstep(0.99985, 0.99993, dot(d, SUN)) * (1.0 - 0.8 * CLOUD);
  fragColor = vec4(c, 1.0);
}
"""

WAVES = """
const int N = %(n)d;
const vec4 W[%(n)d] = vec4[%(n)d](%(w)s);   // amplitude, wave number, angular frequency, phase
const vec2 D[%(n)d] = vec2[%(n)d](%(d)s);   // direction
const float CELL = %(cell).5f;              // size of a mesh cell / distance
"""

SEA_VS = """#version 330
in vec4 vertex;
uniform mat4 worldviewproj_matrix;
uniform vec3 camera_position;
uniform float t;
out block { vec3 pos; } outVs;
out gl_PerVertex { vec4 gl_Position; };
%(waves)s
void main() {
  vec3 p = vec3(vertex.xy + camera_position.xy, 0.0);
  float cell = length(vertex.xy) * CELL;
  for (int i = 0; i < N; ++i) {
    // a wave shorter than about three cells is left to the fragment shader
    float seen = clamp(2.2 - 1.1 * cell * W[i].y, 0.0, 1.0);
    p.z += W[i].x * seen * cos(W[i].y * dot(D[i], p.xy) - W[i].z * t + W[i].w);
  }
  outVs.pos = p;
  gl_Position = worldviewproj_matrix * vec4(p, 1.0);
}
"""

SEA_FS = """#version 330
in block { vec3 pos; } inPs;
uniform vec3 camera_position;
uniform float t;
out vec4 fragColor;
%(waves)s
%(sky)s
const vec3 DEEP = vec3(%(deep)s);
const float WIND = %(wind).2f, PIXEL = %(pixel).6f;
const vec2 BLOW = vec2(%(bx).4f, %(by).4f);
// slope of short wind waves from a moving noise
vec2 ripple(vec2 p, float size, float speed) {
  vec2 q = p / size - BLOW * t * speed / size;
  float e = 0.35, a = noise(q);
  return vec2(noise(q + vec2(e, 0)) - a, noise(q + vec2(0, e)) - a) / e;
}
void main() {
  vec3 v = inPs.pos - camera_position;
  float dist = length(v);
  v /= dist;
  float foot = dist * PIXEL / max(-v.z, 0.03);  // length of water under one pixel
  vec2 slope = vec2(0.0);
  float lost = 0.0, crest = 0.0;
  for (int i = 0; i < N; ++i) {
    float k = W[i].y, a = W[i].x, f = exp(-0.12 * k * k * foot * foot);
    float p = k * dot(D[i], inPs.pos.xy) - W[i].z * t + W[i].w;
    slope -= D[i] * a * k * f * sin(p);
    crest += a * k * f * cos(p);
    lost += 0.5 * a * a * k * k * (1.0 - f * f);
  }
  float rough = 0.016 + 0.0022 * WIND;  // ripples too short for the wave list
  vec2 r = vec2(0.0);
  float s1 = exp(-foot * foot * 20.0);
  float s2 = exp(-foot * foot * 160.0);
  float s3 = exp(-foot * foot * 1200.0);
  r += 1.3 * s1 * ripple(inPs.pos.xy, 0.45, 0.6)
    + 1.0 * s2 * ripple(inPs.pos.yx * vec2(1, -1) + 7.0, 0.17, 0.35)
    + 0.8 * s3 * ripple(inPs.pos.xy + 31.0, 0.06, 0.2);
  slope += rough * 4.2 * r;
  lost += rough * rough * 6.0 * (3.0 - s1 - s2 - s3) / 3.0;
  vec3 n = normalize(vec3(-slope, 1.0));
  float look = max(dot(-v, n), 0.02);
  look = sqrt(look * look + lost * 0.9);  // unresolved slopes make far water less of a mirror
  float fresnel = 0.02 + 0.98 * pow(1.0 - min(look, 1.0), 5.0);
  vec3 d = reflect(v, n);
  d = normalize(vec3(d.xy, abs(d.z) + 0.9 * sqrt(lost)));
  vec3 body = DEEP * (0.55 + 0.45 * max(SUN.z, 0.0)) * (0.8 + 0.5 * SUNLIGHT.r);
  // light through the crests
  body += DEEP * vec3(0.8, 1.3, 1.1) * clamp(0.8 * crest + 0.25 * dot(slope, -SUN.xy), 0.0, 0.8);
  vec3 c = mix(body, sky(d, 2), fresnel);
  // glitter of the sun on the facets
  vec3 h = normalize(SUN - v);
  float var = 0.0016 + 2.0 * lost + rough * rough * 1.6;
  float nh = max(dot(n, h), 0.0);
  c += SUNLIGHT * (1.0 - 0.75 * CLOUD) * 0.9 * exp(-(1.0 - nh * nh) / (nh * nh) / var)
    / (12.0 * var + 0.05) * (0.02 + 0.98 * pow(1.0 - max(dot(-v, h), 0.0), 5.0)) * 2.2;
  float high = crest + 0.10 * (fbm(inPs.pos.xy * 1.7 + t * 0.12, 4) - 0.5);
  float cap = smoothstep(%(foam0).3f, %(foam1).3f, high);
  float lace = smoothstep(0.42, 0.75, fbm(inPs.pos.xy * 5.0 - BLOW * t * 0.4, 4));
  c = mix(c, vec3(0.80, 0.84, 0.86) * (0.35 + 0.65 * SUN.z), cap * lace * 0.9);
  c = mix(c, HORIZON, 1.0 - exp(-dist / %(visibility).0f));
  fragColor = vec4(c, 1.0);
}
"""


def vec(v):
    return ", ".join(f"{q:.5f}" for q in v)


def sdf(v):
    return " ".join(f"{q:.5f}" for q in v)


def shaders(out, waves, wind, sky, fps_pixel):
    """sky: sun azimuth (deg, from east, counter-clockwise) and elevation, cloud 0..1, haze 0..1,
    deep colour, seed.
    """
    az, el = np.radians(sky["azimuth"]), np.radians(sky["elevation"])
    low = np.clip((25 - sky["elevation"]) / 25, 0, 1)  # warm light when the sun is low
    grey = np.array([0.52, 0.56, 0.60])
    zenith = np.array([0.055, 0.17, 0.42]) * (1 - 0.35 * low)
    horizon = np.array([0.50, 0.64, 0.76]) * (1 - low) + np.array([0.80, 0.55, 0.36]) * low
    sun = np.array([1.0, 0.95, 0.86]) * (1 - low) + np.array([1.0, 0.62, 0.30]) * low
    over = max(0.0, sky["cloud"] - 0.55) / 0.45
    zenith = zenith * (1 - 0.75 * over) + grey * 0.55 * 0.75 * over
    horizon = horizon * (1 - 0.8 * over) + grey * 0.8 * over
    sun = sun * (1 - 0.7 * over)
    horizon = (
        horizon * (1 - 0.35 * sky["haze"]) + np.array([0.72, 0.75, 0.77]) * 0.35 * sky["haze"]
    )
    s = SKY % dict(
        sx=np.cos(el) * np.cos(az), sy=np.cos(el) * np.sin(az), sz=np.sin(el), zenith=vec(zenith),
        horizon=vec(horizon), sunlight=vec(sun), cloud=sky["cloud"], seed=sky["seed"],
    )
    w = waves if len(waves) else np.array([[0.0, 1.0, 0.0, 0.0]])
    k = w[:, 1] ** 2 / laut.G
    ws = WAVES % dict(
        n=len(w),
        w=", ".join(f"vec4({a:.6f}, {q:.6f}, {o:.6f}, {p:.6f})" for (a, o, _, p), q in zip(w, k)),
        d=", ".join(f"vec2({np.cos(b):.6f}, {np.sin(b):.6f})" for b in w[:, 2]),
        cell=np.log(3000.0 / 0.12) / 299,
    )
    speed = float(np.hypot(*wind))
    steep = np.sqrt(((w[:, 0] * k) ** 2).sum() / 2)
    # white crests start at about 4 m/s
    foam = steep * (3.6 - 0.09 * min(speed, 14)) if speed > 4 else 9.0
    blow = np.array(wind) / speed if speed > 0.1 else np.array([1.0, 0.0])
    (out / "langit_vs.glsl").write_text(SKY_VS)
    (out / "langit_fs.glsl").write_text(SKY_FS.replace(SKY, s))
    (out / "laut_vs.glsl").write_text(SEA_VS % dict(waves=ws))
    (out / "laut_fs.glsl").write_text(
        SEA_FS % dict(
            waves=ws,
            sky=s,
            deep=vec(sky["deep"]),
            wind=speed,
            pixel=fps_pixel,
            bx=blow[0],
            by=blow[1],
            foam0=foam,
            foam1=foam * 1.35 + 0.01,
            visibility=9000 * (1 - sky["haze"]) + 1500,
        )
    )
    return np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]), sun, over


# World

def shader_visual(name, out, extra):
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">
        <visual name="{name}">
          <cast_shadows>false</cast_shadows>
          <visibility_flags>2</visibility_flags>
          <geometry><mesh><uri>model://{name}/meshes/{name}.obj</uri></mesh></geometry>
          <plugin filename="gz-sim-shader-param-system" name="gz::sim::systems::ShaderParam">
            <shader>
              <vertex>{out}/{name}_vs.glsl</vertex>
              <fragment>{out}/{name}_fs.glsl</fragment>
            </shader>
            <param><shader>vertex</shader><name>worldviewproj_matrix</name></param>
            <param><shader>vertex</shader><name>camera_position</name></param>{extra}
          </plugin>
        </visual>
      </link>
    </model>"""


def seabed(path, half=1200.0, step=50.0):
    """GEBCO 2020 around the origin as x, y, z rows."""
    g = np.load(PKG / "data" / "gebco.npz")
    lat, lon, z = g["lat"], g["lon"], g["z"]
    x, y = (lon - LON0) * 111320 * np.cos(np.radians(LAT0)), (lat - LAT0) * 110574
    q = np.arange(-half, half + 1, step)
    if y[0] > y[-1]:
        y, z = y[::-1], z[::-1]
    along = np.array([np.interp(q, x, row) for row in z])
    grid = np.array([np.interp(q, y, along[:, i]) for i in range(len(q))]).T
    with open(path, "w") as f:
        f.write("# GEBCO 2020: x, y, z m; origin 7.65 S 113.25 E\n")
        for j, b in enumerate(q):
            for i, a in enumerate(q):
                f.write(f"{a:.0f},{b:.0f},{grid[j, i]:.2f}\n")
    return float(np.interp(0, q, grid[len(q) // 2]))


def build(
    out, sea="selat_tenang", crafts=(), start=(0, 0, 0), sky=None, seed=1, current=(0.0, 0.0),
    realtime=1.0, charge=1.0, vessel=True, extra="", step=0.004, film=False,
):
    """crafts: dicts with name, model, x, y, yaw, and optionally speed, start, route [(x, y,
    speed), ...], length, beam, turn_rate. film: an extra camera that flies along behind and above
    Jaladhi, only for videos.
    """
    out = pathlib.Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    s = laut.state(sea, seed=seed)
    sky = {
        **dict(
            azimuth=60.0, elevation=48.0, cloud=0.42, haze=0.2, deep=(0.012, 0.075, 0.085),
            seed=0.37,
        ),
        **(sky or {}),
    }
    laut.write(out / "laut.csv", s["waves"], current, s["wind"], note=s["label"])
    depth = seabed(out / "dasar_laut.csv")
    with open(out / "lalu_lintas.csv", "w") as f:
        f.write("# craft,name,model,length,beam,turn_rate,x,y,yaw,speed,start\n")
        f.write("# route,name,x,y,speed\n")
        for c in crafts:
            length, beam, rate = SIZE[c["model"]]
            f.write(
                "craft,%s,%s,%.2f,%.2f,%.3f,%.3f,%.3f,%.5f,%.3f,%.2f\n" % (
                    c["name"], c["model"], c.get("length", length), c.get("beam", beam),
                    c.get("turn_rate", rate), c["x"], c["y"], c["yaw"], c.get("speed", 0),
                    c.get("start", 0),
                )
            )
            for p in c.get("route", ()):
                f.write("route,%s,%.3f,%.3f,%.3f\n" % (c["name"], *p))
    sun, colour, over = shaders(
        out, s["waves"], s["wind"], sky, 2 * np.tan(np.radians(70.42 / 2)) / 640
    )
    others = "".join(
        f"""
    <include>
      <uri>model://{c['model']}</uri>
      <name>{c['name']}</name>
      <pose>{c['x']:.3f} {c['y']:.3f} 0 0 0 {c['yaw']:.5f}</pose>
    </include>"""
        for c in crafts
    )
    drone = "" if not film else """
      <experimental:params>
        <sensor element_id="base_link" action="add" name="film" type="camera">
          <pose>-12 0 5.6 0 0.27 0</pose>
          <topic>/jaladhi/film</topic>
          <update_rate>15</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>1.25</horizontal_fov>
            <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.5</near><far>4000</far></clip>
          </camera>
        </sensor>
      </experimental:params>"""
    ship = "" if not vessel else f"""
    <include>
      <uri>model://jaladhi</uri>
      <name>jaladhi</name>
      <pose>{start[0]:.3f} {start[1]:.3f} 0 0 0 {start[2]:.5f}</pose>{drone}
      <plugin filename="jaladhi_vessel" name="jaladhi::VesselSystem">
        <data>{PKG}/data</data>
        <sea>{out}/laut.csv</sea>
        <seabed>{out}/dasar_laut.csv</seabed>
        <state_of_charge>{charge}</state_of_charge>
      </plugin>
    </include>"""
    light = 1.0 - 0.6 * over
    ambient = " ".join(f"{q * light + 0.12:.3f}" for q in (0.42, 0.45, 0.50))
    diffuse = sdf(np.clip(colour * light * 1.0, 0, 1))
    clock = """
            <param><shader>fragment</shader><name>camera_position</name></param>
            <param><shader>vertex</shader><name>t</name><value>TIME</value></param>
            <param><shader>fragment</shader><name>t</name><value>TIME</value></param>"""
    (out / "dunia.sdf").write_text(f"""<?xml version="1.0"?>
<!-- Written by buat_dunia.py: {s['label']}, Hs {s['hs']} m, Tp {s['tp']} s,
     wind {s['wind_speed']} m/s. Do not edit, run the script again. -->
<sdf version="1.10" xmlns:experimental="http://sdformat.org/schemas/experimental">
  <world name="jaladhi">
    <physics name="tick" type="ignored">
      <max_step_size>{step}</max_step_size>
      <real_time_factor>{realtime}</real_time_factor>
    </physics>
    <gravity>0 0 -9.81</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="jaladhi_traffic" name="jaladhi::TrafficSystem">
      <sea>{out}/laut.csv</sea>
      <traffic>{out}/lalu_lintas.csv</traffic>
    </plugin>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{LAT0}</latitude_deg>
      <longitude_deg>{LON0}</longitude_deg>
      <elevation>0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
    <scene>
      <ambient>{ambient} 1</ambient>
      <background>{sdf([0.6, 0.7, 0.8])} 1</background>
      <grid>false</grid>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="matahari">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 200 0 0 0</pose>
      <diffuse>{diffuse} 1</diffuse>
      <specular>0.35 0.35 0.35 1</specular>
      <intensity>{1.15 * light:.2f}</intensity>
      <direction>{sdf(-sun)}</direction>
    </light>
{shader_visual('langit', out, '')}
{shader_visual('laut', out, clock)}
{ship}{others}
{extra}
  </world>
</sdf>
""")
    (out / "info.json").write_text(
        json.dumps(
            dict(
                sea=sea,
                seed=seed,
                hs=s["hs"],
                tp=s["tp"],
                start=list(start),
                depth=-depth,
                sky={k: (list(v) if isinstance(v, tuple) else v) for k, v in sky.items()},
                crafts=[dict(c) for c in crafts],
            ),
            indent=1,
            default=list,
        )
    )
    return out / "dunia.sdf"


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out")
    ap.add_argument("--laut", default="selat_tenang", choices=list(laut.SEA_STATES))
    ap.add_argument("--mesh", action="store_true", help="write the meshes of water and sky again")
    a = ap.parse_args()
    if a.mesh:
        sea_mesh(static_model("laut", "Water surface, lifted by the vertex shader"))
        sky_mesh(static_model("langit", "Sky dome"))
    print(build(a.out, a.laut))
