// Map: coast, trail, route, other vessels and Jaladhi. Drag moves it, the wheel zooms, a click
// adds a waypoint and a click on a waypoint removes it.

import { data, duty, local, range, title, world } from "./data.js";
import {
  $, BLUE, INK, INK2, ORANGE, RED, circle, fill, hideTip, nice, num, open, stroke, text, tip,
  trace,
} from "./canvas.js";

const canvas = $("map");
const DUTY_COLOR = { "give-way": ORANGE, "stand-on": BLUE, "": "#7a7a7a" };

export const map = {
  x: 0, // centre of the picture in metres
  y: 0,
  k: 2.2, // pixels per metre
  follow: true,
  trail: [],

  size() {
    return [canvas.clientWidth, canvas.clientHeight];
  },

  /** Metres to pixels. */
  px(x, y) {
    const [w, h] = this.size();
    return [w / 2 + (x - this.x) * this.k, h / 2 - (y - this.y) * this.k];
  },

  /** Pixels to metres. */
  back(a, b) {
    const [w, h] = this.size();
    return [this.x + (a - w / 2) / this.k, this.y - (b - h / 2) / this.k];
  },

  /** Zooms around a pixel, or around the centre when none is given. */
  zoom(f, a, b) {
    const [w, h] = this.size();
    a ??= w / 2;
    b ??= h / 2;
    const p = this.back(a, b);
    this.k = Math.min(Math.max(this.k * f, 0.02), 40);
    const q = this.back(a, b);
    this.x += p[0] - q[0];
    this.y += p[1] - q[1];
    this.draw();
  },

  hold(on) {
    this.follow = on;
    $("follow").setAttribute("aria-pressed", on);
  },

  /** Shows all the points and the vessel. */
  fit(points) {
    const own = data.now && data.now.vessel;
    if (own) points = [...points, [own.x, own.y]];
    if (!points.length) return;
    const xs = points.map((p) => p[0]);
    const ys = points.map((p) => p[1]);
    const [w, h] = this.size();
    const [left, right] = [Math.min(...xs), Math.max(...xs)];
    const [low, high] = [Math.min(...ys), Math.max(...ys)];
    this.x = (left + right) / 2;
    this.y = (low + high) / 2;
    this.k = Math.min((w - 90) / Math.max(right - left, 30), (h - 90) / Math.max(high - low, 30));
    this.hold(false);
    this.draw();
  },

  draw() {
    const { now, planned } = data;
    const own = now && now.vessel;
    if (this.follow && own) {
      this.x = own.x;
      this.y = own.y;
    }
    const [g, w, h] = open("map");
    g.fillStyle = "#dcebfa";
    g.fillRect(0, 0, w, h);
    this.drawCoast(g);
    this.line(g, this.trail, "#257de080", 2);
    if (now?.navigation?.route.length > 1) this.drawRoute(g, now.navigation);
    const plan = planned.map((p) => local(...p));
    plan.forEach((q, i) => i && this.line(g, [plan[i - 1], q], RED, 1.5, [3, 4]));
    plan.forEach((q, i) => this.pin(g, ...q, i + 1, RED));
    for (const track of now ? now.tracks : []) this.drawTrack(g, track);
    if (own) this.hull(g, own.x, own.y, own.yaw, 1.7, 0.9, "#0e3d7e", 20);
    this.drawScale(g, w, h);
  },

  line(g, points, color, width, dash = []) {
    if (points.length < 2) return;
    trace(g, points.map(([x, y]) => this.px(x, y)));
    g.setLineDash(dash);
    stroke(g, color, width);
    g.setLineDash([]);
  },

  /** Outline of a vessel to scale, but never shorter than the given number of pixels. */
  hull(g, x, y, yaw, length, beam, color, least) {
    const l = Math.max(length * this.k, least);
    const w = Math.max(beam * this.k, least * 0.42);
    g.save();
    g.translate(...this.px(x, y));
    g.rotate(-yaw);
    trace(g, [
      [l / 2, 0],
      [l * 0.18, w / 2],
      [-l / 2, (w / 2) * 0.85],
      [-l / 2, (-w / 2) * 0.85],
      [l * 0.18, -w / 2],
    ]);
    g.closePath();
    fill(g, color);
    stroke(g, "#fff", 2);
    g.restore();
  },

  pin(g, x, y, n, color) {
    const [a, b] = this.px(x, y);
    g.beginPath();
    g.moveTo(a, b);
    g.bezierCurveTo(a - 4, b - 9, a - 10, b - 12, a - 10, b - 19);
    g.arc(a, b - 19, 10, Math.PI, 0);
    g.bezierCurveTo(a + 10, b - 12, a + 4, b - 9, a, b);
    fill(g, color);
    stroke(g, "#fff", 1.5);
    text(g, String(n), a, b - 18.5, "#fff", "center");
  },

  drawCoast(g) {
    if (!data.coast.length) return;
    trace(g, data.coast.map((p) => this.px(...local(...p))));
    g.closePath();
    fill(g, "#f0ead6");
    stroke(g, "#b9ab7c", 1);
  },

  drawRoute(g, nav) {
    this.line(g, nav.route, INK2, 1.5, [6, 5]);
    if (nav.active && (nav.offset || nav.throttle < 0.95)) {
      this.line(g, nav.predicted, ORANGE, 2.5);
    }
    nav.route.slice(1).forEach(([x, y], i) => {
      const past = i + 1 < nav.waypoint || !nav.active;
      this.pin(g, x, y, i + 1, past ? "#8a8a8a" : RED);
    });
  },

  /** Vessel or buoy with its label and, when it moves, its way in the next 20 s. */
  drawTrack(g, track) {
    const { x, y, vx, vy } = track;
    const [a, b] = this.px(x, y);
    const rule = duty(track);
    const color = DUTY_COLOR[rule];
    const moves = Math.hypot(vx, vy) > 0.45;
    const radius = (track.length * this.k) / 2;
    if (moves) this.line(g, [[x, y], [x + 20 * vx, y + 20 * vy]], color, 1.5);
    if (track.kind === "buoy" || (track.heading === null && !moves)) {
      circle(g, a, b, Math.max(radius, 6));
      fill(g, color);
      stroke(g, "#fff", 2);
    } else {
      const yaw = moves ? Math.atan2(vy, vx) : track.heading;
      this.hull(g, x, y, yaw, track.length, track.beam, color, 14);
    }
    const label = title(track) + (rule ? `, ${track.rule}` : "");
    const left = a + Math.max(radius, 8) + 6;
    g.lineWidth = 3;
    g.strokeStyle = "#ffffffd0";
    g.textAlign = "left";
    g.textBaseline = "middle";
    g.strokeText(label, left, b - 8);
    text(g, label, left, b - 8, INK);
  },

  drawScale(g, w, h) {
    const metres = nice(w / this.k, 5);
    const right = 12 + metres * this.k;
    trace(g, [[12, h - 18], [12, h - 12], [right, h - 12], [right, h - 18]]);
    stroke(g, INK, 2);
    const label = metres >= 1000 ? `${num(metres / 1000, 0)} km` : `${num(metres, 0)} m`;
    text(g, label, 12 + (metres * this.k) / 2, h - 21, INK, "center");
    text(g, "N", w - 18, 34, INK, "center");
    trace(g, [[w - 18, 9], [w - 24, 25], [w - 18, 21], [w - 12, 25]]);
    g.closePath();
    fill(g, INK);
  },
};

let from = null; // where the pointer went down
let moved = false;

function place(e) {
  const r = canvas.getBoundingClientRect();
  return [e.clientX - r.left, e.clientY - r.top];
}

/** Number of the planned waypoint under a pixel, or -1. */
function pinAt([x, y]) {
  return data.planned.findIndex((q) => {
    const [a, b] = map.px(...local(...q));
    return Math.hypot(a - x, b - 14 - y) < 14;
  });
}

function drag([x, y]) {
  if (!moved && Math.hypot(x - from[0], y - from[1]) <= 4) return;
  moved = true;
  map.hold(false);
  map.x -= (x - from[0]) / map.k;
  map.y += (y - from[1]) / map.k;
  from = [x, y];
  map.draw();
  hideTip();
}

function describe(e, pixel) {
  const { now } = data;
  const [x, y] = map.back(...pixel);
  const near = (k) => Math.hypot(k.x - x, k.y - y) < Math.max(k.length / 2, 12 / map.k);
  const track = now ? now.tracks.find(near) : null;
  if (track) {
    const speed = num(Math.hypot(track.vx, track.vy), 1);
    const rest = `speed ${speed} m/s, length ${num(track.length, 1)} m`;
    tip(e, `${title(track)}: ${num(range(track), 0)} m`, `${track.rule || "clear"}, ${rest}`);
  } else if (pinAt(pixel) >= 0) {
    tip(e, `Waypoint ${pinAt(pixel) + 1}`, "Click to remove");
  } else {
    const [lat, lon] = world(x, y);
    const own = now && now.vessel;
    const away = own ? `${num(Math.hypot(x - own.x, y - own.y), 0)} m from the vessel` : "";
    tip(e, `${num(lat, 6)}, ${num(lon, 6)}`, away);
  }
}

canvas.onpointerdown = (e) => {
  canvas.setPointerCapture(e.pointerId);
  from = place(e);
  moved = false;
};
canvas.onpointermove = (e) => (from ? drag(place(e)) : describe(e, place(e)));
canvas.onpointerup = (e) => {
  if (from && !moved) {
    const i = pinAt(place(e));
    if (i >= 0) data.planned.splice(i, 1);
    else data.planned.push(world(...map.back(...place(e))));
    map.draw();
  }
  from = null;
};
canvas.onpointerleave = hideTip;
canvas.addEventListener(
  "wheel",
  (e) => {
    e.preventDefault();
    map.zoom(Math.exp(-e.deltaY / 400), ...place(e));
  },
  { passive: false },
);

$("zoom-in").onclick = () => map.zoom(1.5);
$("zoom-out").onclick = () => map.zoom(1 / 1.5);
$("follow").onclick = () => {
  map.hold(!map.follow);
  map.draw();
};
