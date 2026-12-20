"""Adds to the water shader of the simulation what a moving hull does to the water: wake waves,
foam, reflection and the dark line along the hull. Only for the video; the tests never use it.
"""

import numpy as np

# half length, half beam of one hull, distance of the hulls from the centre line, strength of the
# waves
SHAPE = {
    "jaladhi": (0.87, 0.10, 0.36, 1.0),
    "fishing_boat": (5.2, 1.35, 0.0, 1.5),
    "tug": (10.0, 3.4, 0.0, 1.6),
    "jukung": (3.0, 0.32, 0.0, 0.8),
}
# boxes that the water mirrors: centre, half size, colour
BOX = {
    "jaladhi": [
        ((0, 0.36, 0.09), (0.87, 0.10, 0.10), (0.035, 0.038, 0.047)),
        ((0, -0.36, 0.09), (0.87, 0.10, 0.10), (0.035, 0.038, 0.047)),
        ((0, 0.36, 0.205), (0.87, 0.10, 0.018), (0.50, 0.26, 0.06)),
        ((0, -0.36, 0.205), (0.87, 0.10, 0.018), (0.50, 0.26, 0.06)),
        ((-0.17, 0, 0.42), (0.24, 0.15, 0.09), (0.60, 0.62, 0.64)),
        ((0.17, 0, 0.62), (0.035, 0.035, 0.38), (0.45, 0.47, 0.50)),
        ((0.17, 0, 1.0), (0.14, 0.14, 0.03), (0.75, 0.77, 0.79)),
        ((-0.62, 0, 0.6), (0.02, 0.18, 0.34), (0.50, 0.52, 0.55)),
    ],
    "fishing_boat": [
        ((0, 0, 0.45), (4.6, 1.3, 0.55), (0.012, 0.17, 0.165)),
        ((0.1, 0, 1.03), (4.8, 1.4, 0.05), (0.40, 0.32, 0.07)),
        ((-1.2, 0, 2.55), (3.4, 1.3, 0.06), (0.45, 0.58, 0.66)),
        ((-2.9, 0, 1.75), (1.4, 1.1, 0.75), (0.68, 0.66, 0.58)),
    ],
    "tug": [
        ((0, 0, 0.8), (10.4, 3.5, 1.2), (0.05, 0.06, 0.08)),
        ((1.5, 0, 4.2), (3.6, 2.2, 2.4), (0.70, 0.70, 0.68)),
    ],
    "jukung": [((0, 0, 0.25), (3.2, 0.35, 0.28), (0.75, 0.74, 0.70))],
}

CODE = """
const int WN = %(n)d, WV = %(v)d, BN = %(b)d;
// recorded seconds per second of video, and the start of the shot
const float RATE = %(rate).4f, LEAD = %(lead).4f;
// x, y, time of every vessel on its way
const vec3 WP[%(nv)d] = vec3[%(nv)d](%(points)s);
const vec4 WH[%(v)d] = vec4[%(v)d](%(shape)s);
// heading of a vessel at rest
const float WY[%(v)d] = float[%(v)d](%(yaw)s);
// boxes for the reflection: centre and vessel, half size, colour
const vec4 BC[%(b)d] = vec4[%(b)d](%(centre)s);
const vec3 BH[%(b)d] = vec3[%(b)d](%(half)s);
const vec3 BK[%(b)d] = vec3[%(b)d](%(colour)s);
struct Trail { vec2 slope; float foam, calm, shade; };
vec2 wakeAt[%(v)d], wakeTo[%(v)d];

Trail trail(vec2 p) {
  Trail o = Trail(vec2(0.0), 0.0, 0.0, 0.0);
  float now = (t - LEAD) * RATE;
  for (int v = 0; v < WV; ++v) {
    vec4 h = WH[v];
    float best = 1e12, age = 0.0, speed = 0.1;
    vec2 off = vec2(0.0), dir = vec2(1, 0);
    wakeAt[v] = WP[v * WN].xy;
    wakeTo[v] = vec2(cos(WY[v]), sin(WY[v]));
    for (int i = 0; i < WN - 1; ++i) {
      vec3 a = WP[v * WN + i], b = WP[v * WN + i + 1];
      if (a.z >= now) break;
      vec2 d = b.xy - a.xy;
      float l2 = dot(d, d), dt = b.z - a.z, lim = min(1.0, (now - a.z) / dt);
      vec2 u = l2 > 1e-6 ? d / sqrt(l2) : wakeTo[v];
      wakeAt[v] = a.xy + d * lim;
      wakeTo[v] = u;
      float s = l2 > 1e-6 ? clamp(dot(p - a.xy, d) / l2, 0.0, lim) : 0.0;
      vec2 e = p - a.xy - d * s;
      float m = dot(e, e);
      if (m <= best) {
        best = m;
        age = now - a.z - s * dt;
        off = e;
        dir = u;
        speed = max(sqrt(l2) / dt, 0.05);
      }
    }
    vec2 q = p - wakeAt[v], head = wakeTo[v];
    float ahead = dot(q, head), across = abs(head.x * q.y - head.y * q.x);
    // distance to the nearer hull
    float beyond = max(abs(ahead) - (h.x - h.y), 0.0);
    float hull = length(vec2(beyond, across - h.z)) - h.y;
    if (abs(across) < h.z) hull = min(hull, length(vec2(beyond, h.z - across)) - h.y);
    float grain = fbm(p * 7.0 + 3.0, 4), wide = fbm(p * 2.1 - 5.0, 3);
    float move = smoothstep(0.2, 1.2, speed);
    o.shade = max(o.shade, exp(-max(hull, 0.0) / (0.16 + 0.10 * h.y)));
    float edge = smoothstep(0.10 + 0.05 * h.y, 0.0, hull) * smoothstep(0.30, 0.62, grain);
    o.foam = max(o.foam, move * edge * 0.9);
    float y = abs(dir.x * off.y - dir.y * off.x);
    float x = speed * age + (age > 0.0 ? h.x : h.x - ahead);
    if (x <= 0.0 || best > 3600.0 || speed < 0.3) continue;
    // water stirred by the hulls and the thrusters
    if (age > 0.02 || ahead < -0.8 * h.x) {
      float since = max(age - 0.8 * h.x / speed, 0.0);
      float w = h.y * 1.1 + 0.055 * sqrt(speed * since * (1.0 + h.y));
      float streak = 1.0 - smoothstep(0.45, 1.0, abs(y - h.z) / w);
      float sheet = 1.0 - smoothstep(0.6, 1.15, y / (h.z + w));
      float fresh = exp(-since / 3.2) * smoothstep(0.36, 0.60, grain + 0.10 * exp(-since));
      float old = exp(-since / 9.0) * smoothstep(0.50, 0.70, 0.5 * grain + 0.5 * wide);
      o.foam = max(o.foam, move * (streak * fresh + 0.55 * sheet * old));
      o.calm = max(o.calm, move * sheet * exp(-since / 26.0) * (0.55 + 0.6 * wide));
    }
    // ship waves after Kelvin: a V of 19.5 degrees
    float k0 = 9.81 / (speed * speed), in_ = 1.0 - y / (0.3535 * x);
    if (in_ > 0.0) {
      float root = sqrt(max(x * x - 8.0 * y * y, 0.0)), yy = max(y, 0.02);
      vec2 out_ = vec2(-dir.y, dir.x) * sign(dir.x * off.y - dir.y * off.x);
      float fade = h.w * move * sqrt(h.x / (x + h.x)) * exp(-age / 16.0)
        * smoothstep(0.0, 0.10, in_);
      for (int j = 0; j < 2; ++j) {
        float T = (x + (j == 0 ? -root : root)) / (4.0 * yy);
        float c = sqrt(1.0 + T * T), k = k0 * (1.0 + T * T), phase = k0 * c * (x - y * T);
        float a = fade * (j == 0 ? 0.050 : 0.115) * exp(-k * k * 0.0011)
          * exp(-(j == 0 ? 0.0 : 1.0) * 0.6 * smoothstep(0.25, 1.0, in_));
        o.slope += a * cos(phase) * (-dir - out_ * T) / c;
        if (j == 1) {
          float crest = smoothstep(0.55, 0.95, cos(phase)) * exp(-x / (1.5 * h.x));
          crest *= smoothstep(0.34, 0.60, grain) * smoothstep(0.35, 0.0, in_);
          o.foam = max(o.foam, 0.8 * move * crest);
        }
      }
    }
  }
  return o;
}

// colour of the vessel that a reflected ray meets
vec4 mirror(vec3 p, vec3 d) {
  float near = 1e6;
  vec4 c = vec4(0.0);
  for (int i = 0; i < BN; ++i) {
    int v = int(BC[i].w + 0.5);
    vec2 h = wakeTo[v], q = p.xy - wakeAt[v];
    if (dot(q, q) > 900.0) continue;
    vec3 o = vec3(dot(q, h), h.x * q.y - h.y * q.x, p.z) - BC[i].xyz;
    vec3 r = vec3(dot(d.xy, h), h.x * d.y - h.y * d.x, d.z);
    r = mix(r, vec3(1e-5), lessThan(abs(r), vec3(1e-5)));
    vec3 a = (-BH[i] - o) / r, b = (BH[i] - o) / r, lo = min(a, b), hi = max(a, b);
    float n = max(max(lo.x, lo.y), lo.z), f = min(min(hi.x, hi.y), hi.z);
    if (n < f && f > 0.0 && n < near && n > -0.02) {
      near = n;
      c = vec4(BK[i] * (0.45 + 0.75 * max(SUN.z, 0.2)), 1.0);
    }
  }
  return c;
}

// crests of wind ripples: longer across the wind than along it
vec2 fine(vec2 p, float foot) {
  vec2 s = vec2(0.0), side = vec2(-BLOW.y, BLOW.x);
  float size = 0.62;
  for (int i = 0; i < 5; ++i) {
    float a = 0.9 * float(i) - 1.6, keep = exp(-foot * foot * 5.0 / (size * size));
    vec2 u = cos(a * 0.45) * BLOW + sin(a * 0.45) * side, w = vec2(-u.y, u.x);
    vec2 q = vec2(dot(p, u) / size - t * 1.25 / sqrt(size), dot(p, w) / (2.3 * size));
    q += 11.3 * float(i);
    float e = 0.18, m = noise(q);
    float dx = (noise(q + vec2(e, 0)) - m) / e, dy = (noise(q + vec2(0, e)) - m) / e / 2.3;
    s += keep * (u * dx + w * dy) * (i == 0 ? 0.8 : 1.0);
    size *= 0.52;
  }
  return s;
}
"""


def patch(vessels, ripple=1.0, rate=1.0, lead=0.0):
    """vessels: list of (model, table with t x y ..., heading), sampled over the whole time the
    water can still remember them. Returns the function that changes the shader text.
    """
    n = max(len(q[1]) for q in vessels)
    pts, box = [], []
    for v, (m, k, _) in enumerate(vessels):
        k = np.asarray(k)[np.linspace(0, len(k) - 1, n).round().astype(int)]
        pts += [f"vec3({x:.3f}, {y:.3f}, {t:.3f})" for t, x, y in k[:, :3]]
        box += [(v, *b) for b in BOX.get(m, ())]

    def f(q):
        return ", ".join(f"{a:.4f}" for a in q)

    code = CODE % dict(
        rate=rate,
        lead=lead,
        n=n,
        v=len(vessels),
        nv=n * len(vessels),
        b=len(box),
        points=", ".join(pts),
        shape=", ".join(f"vec4({f(SHAPE[m])})" for m, *_ in vessels),
        yaw=", ".join(f"{q[2]:.4f}" for q in vessels),
        centre=", ".join(f"vec4({f(c)}, {v}.0)" for v, c, _, _ in box),
        half=", ".join(f"vec3({f(h)})" for _, _, h, _ in box),
        colour=", ".join(f"vec3({f(q)})" for *_, q in box),
    )

    def change(s):
        def sub(a, b):
            nonlocal s
            assert s.count(a) == 1, (s.count(a), a)
            s = s.replace(a, b)

        sub("void main() {", code + "\nvoid main() {")
        sub("  slope += rough * 4.2 * r;\n", f"""
  Trail w = trail(inPs.pos.xy);
  slope *= 1.0 - 0.45 * min(w.calm, 1.0);
  vec2 fresh = rough * 1.6 * r
    + {0.085 * ripple:.4f} * (0.35 + rough * 26.0) * fine(inPs.pos.xy, foot);
  slope += fresh * (1.0 - 0.6 * min(w.calm, 1.0)) + w.slope;
""")
        sub("  vec3 c = mix(body, sky(d, 2), fresnel);\n", """
  float lit = clamp(2.6 * dot(slope, vec2(0.6, 0.8)), -0.42, 0.75) * smoothstep(0.25, 0.8, -v.z);
  body *= 1.0 + lit + 0.16 * (fbm(inPs.pos.xy * 0.045 + 9.0, 3) - 0.5);
  body = mix(body, body * 1.35 + vec3(0.010, 0.030, 0.030), 0.8 * min(w.calm, 1.0));
  vec4 m = mirror(inPs.pos, d);
  vec3 c = mix(body, mix(sky(d, 2), m.rgb, m.a), fresnel);
  c *= 1.0 - 0.62 * w.shade;
""")
        sub("  c = mix(c, HORIZON, 1.0 - exp(-dist /", """
  vec3 white = vec3(0.86, 0.90, 0.92) * (0.42 + 0.58 * max(SUN.z, 0.35));
  c = mix(c, white * mix(vec3(1.0), SUNLIGHT, 0.35), 0.88 * clamp(w.foam, 0.0, 1.0));
  c = mix(c, HORIZON, 1.0 - exp(-dist /""")
        return s

    return change
