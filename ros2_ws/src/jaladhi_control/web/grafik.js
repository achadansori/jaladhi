// Plots of the survey: maps of depth and wind speed along the track, depth over time, wind rose.

import { COLUMN, data, world } from "./data.js";
import {
  $, BLUE, GRAY, GRID, INK, INK2, circle, decimals, fill, hideTip, mix, nice, num, open, stroke,
  text, tip, trace, unit,
} from "./kanvas.js";

const RAMP_BLUE = ["#d5e7fb", "#84b9f3", "#338ced", "#1b64be", "#0e3d7e"];
const RAMP_AQUA = ["#cdeee6", "#7fdcc8", "#26c0a0", "#00866c", "#00493b"];

const has = (row, column) => row[column] !== null && row[column] !== undefined;

function empty(id) {
  const [g, w, h] = open(id);
  text(g, "Belum ada data", w / 2, h / 2, INK2, "center");
  $(id).onpointermove = null;
}

const CELLS = 44; // over the width of a map

/**
 * Turns samples [x, y, value] into a grid of square cells over W by h pixels. A grid point holds
 * the distance-weighted mean of the samples within reach, or NaN where there is none.
 */
function makeGrid(samples, W, h) {
  const xs = samples.map((p) => p[0]);
  const ys = samples.map((p) => p[1]);
  const [left, right] = [Math.min(...xs), Math.max(...xs)];
  const [low, high] = [Math.min(...ys), Math.max(...ys)];
  const span = Math.max(right - left, ((high - low) * W) / h, 40) * 1.2;
  const reach = span / 11;
  const cx = (right + left) / 2;
  const cy = (high + low) / 2;
  const k = W / span; // pixels per metre
  const cell = W / CELLS;
  const lines = Math.round((CELLS * h) / W);
  const toLocal = (a, b) => [cx + (a - W / 2) / k, cy - (b - h / 2) / k];

  const values = [];
  for (let j = 0; j <= lines; j++) {
    for (let i = 0; i <= CELLS; i++) {
      const [x, y] = toLocal(i * cell, j * cell);
      let sum = 0;
      let weight = 0;
      for (const [sx, sy, value] of samples) {
        const d = (sx - x) ** 2 + (sy - y) ** 2;
        if (d < reach * reach) {
          const f = (1 - d / reach / reach) ** 2;
          sum += f * value;
          weight += f;
        }
      }
      values.push(weight > 0 ? sum / weight : NaN);
    }
  }
  return {
    cell, k, lines, span, toLocal, values,
    at: (i, j) => values[j * (CELLS + 1) + i],
    toPixel: ([x, y]) => [W / 2 + (x - cx) * k, h / 2 - (y - cy) * k],
  };
}

/** Points where a level crosses the edges of a cell, in cells. */
function crossings(grid, level, i, j) {
  const a = grid.at(i, j);
  const b = grid.at(i + 1, j);
  const c = grid.at(i, j + 1);
  const d = grid.at(i + 1, j + 1);
  if (![a, b, c, d].every(isFinite)) return [];
  const cuts = [];
  const edge = (p, q, x1, y1, x2, y2) => {
    if (p < level === q < level) return;
    const t = (level - p) / (q - p);
    cuts.push([x1 + t * (x2 - x1), y1 + t * (y2 - y1)]);
  };
  edge(a, b, i, j, i + 1, j);
  edge(b, d, i + 1, j, i + 1, j + 1);
  edge(c, d, i, j + 1, i + 1, j + 1);
  edge(a, c, i, j, i, j + 1);
  return cuts;
}

function drawIsoline(g, grid, level) {
  const { cell, lines } = grid;
  g.beginPath();
  for (let j = 0; j < lines; j++) {
    for (let i = 0; i < CELLS; i++) {
      const cuts = crossings(grid, level, i, j);
      for (let q = 0; q + 1 < cuts.length; q += 2) {
        g.moveTo(cuts[q][0] * cell + cell / 2, cuts[q][1] * cell + cell / 2);
        g.lineTo(cuts[q + 1][0] * cell + cell / 2, cuts[q + 1][1] * cell + cell / 2);
      }
    }
  }
  stroke(g, "#ffffffcc", 1.5);
}

/** Colour bar on the right of a map. */
function drawBar(g, x, h, ramp, { lo, hi, tick, part }) {
  const top = 10;
  const H = h - 20;
  for (let i = 0; i < H; i++) {
    g.fillStyle = mix(ramp, 1 - i / H);
    g.fillRect(x, top + i, 9, 1.5);
  }
  for (let q = lo; q <= hi + 1e-9; q += tick) {
    text(g, num(q, decimals(tick)), x + 14, top + H * (1 - part(q)));
  }
}

/** Map of one column of the history around the track of the vessel. */
function field(id, column, ramp, name, isolines) {
  const rows = data.rows.filter((r) => has(r, column));
  if (rows.length < 5) return empty(id);
  const step = Math.ceil(rows.length / 700);
  const samples = rows
    .filter((_, i) => i % step === 0)
    .map((r) => [r[COLUMN.x], r[COLUMN.y], r[column]]);

  const [g, w, h] = open(id);
  const W = w - 62; // the colour bar stands beside the map
  const grid = makeGrid(samples, W, h);
  const { cell, k, lines, span } = grid;

  const known = grid.values.filter(isFinite);
  const [least, most] = [Math.min(...known), Math.max(...known)];
  const pad = Math.max(0.02 - (most - least), 0) / 2;
  const tick = nice(most - least + 2 * pad, 4);
  const lo = Math.floor((least - pad) / tick) * tick;
  const hi = Math.ceil((most + pad) / tick) * tick;
  const part = (q) => (q - lo) / (hi - lo);

  g.fillStyle = "#f6f6f8";
  g.fillRect(0, 0, W, h);
  for (let j = 0; j < lines; j++) {
    for (let i = 0; i < CELLS; i++) {
      const q = grid.at(i, j);
      if (!isFinite(q)) continue;
      g.fillStyle = mix(ramp, part(q));
      g.fillRect(i * cell, j * cell, cell + 0.6, cell + 0.6);
    }
  }
  if (isolines) {
    for (let level = lo + tick; level < hi - 1e-9; level += tick) drawIsoline(g, grid, level);
  }
  trace(g, samples.map(grid.toPixel));
  stroke(g, "#19191980", 1);
  drawBar(g, W + 10, h, ramp, { lo, hi, tick, part });

  const metres = nice(span, 4);
  trace(g, [[8, h - 9], [8 + metres * k, h - 9]]);
  stroke(g, INK, 1.5);
  text(g, `${num(metres, 0)} m`, 8 + (metres * k) / 2, h - 18, INK, "center");

  $(id).onpointermove = (e) => {
    const r = e.target.getBoundingClientRect();
    const i = Math.floor((e.clientX - r.left) / cell);
    const j = Math.floor((e.clientY - r.top) / cell);
    const q = i < CELLS && j < lines ? grid.at(i, j) : NaN;
    if (!isFinite(q)) return hideTip();
    const [lat, lon] = world(...grid.toLocal((i + 0.5) * cell, (j + 0.5) * cell));
    tip(e, unit(q, 2, name), `${num(lat, 5)}; ${num(lon, 5)}`);
  };
}

/** Depth over time, deeper is lower. */
function profile(id, hover = null) {
  const rows = data.rows.filter((r) => has(r, COLUMN.depth)).slice(-1800);
  if (rows.length < 5) return empty(id);
  const [g, w, h] = open(id);
  const [left, bottom, top] = [40, 34, 8];
  const t0 = rows[0][COLUMN.time];
  const t1 = rows.at(-1)[COLUMN.time];
  const depths = rows.map((r) => r[COLUMN.depth]);
  const [least, most] = [Math.min(...depths), Math.max(...depths)];
  const tick = nice(Math.max(most - least, 0.05), 4);
  const lo = Math.floor(least / tick) * tick;
  const hi = Math.ceil(most / tick) * tick;
  const X = (t) => left + ((w - left - 8) * (t - t0)) / (t1 - t0);
  const Y = (v) => top + ((h - top - bottom) * (v - lo)) / (hi - lo || 1);

  for (let q = lo; q <= hi + 1e-9; q += tick) {
    trace(g, [[left, Y(q)], [w - 8, Y(q)]]);
    stroke(g, GRID, 1);
    text(g, num(q, decimals(tick)), left - 6, Y(q), INK2, "right");
  }
  const step = nice(t1 - t0, 4);
  for (let q = Math.ceil(t0 / step) * step; q <= t1; q += step) {
    text(g, num(q, 0), X(q), h - bottom + 12, INK2, "center");
  }
  text(g, "waktu (s)", (left + w) / 2, h - 7, INK2, "center");
  trace(g, rows.map((r) => [X(r[COLUMN.time]), Y(r[COLUMN.depth])]));
  stroke(g, BLUE, 2);

  if (hover) {
    const x = X(hover[COLUMN.time]);
    trace(g, [[x, top], [x, h - bottom]]);
    stroke(g, GRAY, 1);
    circle(g, x, Y(hover[COLUMN.depth]), 5);
    fill(g, BLUE);
    stroke(g, "#fff", 2);
  }
  $(id).onpointermove = (e) => {
    const r = e.target.getBoundingClientRect();
    const t = t0 + ((e.clientX - r.left - left) / (w - left - 8)) * (t1 - t0);
    const nearest = rows.reduce((a, b) => (Math.abs(b[0] - t) < Math.abs(a[0] - t) ? b : a));
    profile(id, nearest);
    tip(e, unit(nearest[COLUMN.depth], 2, "m"), `pada ${num(nearest[COLUMN.time], 0)} s`);
  };
}

const POINTS = [
  "U", "UTL", "TL", "TTL", "T", "TTG", "TG", "STG",
  "S", "SBD", "BD", "BBD", "B", "BBL", "BL", "UBL",
];
const CLASSES = [
  { from: 0, name: "0–2" },
  { from: 2, name: "2–4" },
  { from: 4, name: "4–6" },
  { from: 6, name: "6–8" },
  { from: 8, name: "> 8" },
];
const RAD = Math.PI / 180;

/** Share of the time in percent for each of the 16 directions and each class of wind speed. */
function countWind(rows) {
  const count = POINTS.map(() => CLASSES.map(() => 0));
  for (const r of rows) {
    const direction = Math.round(r[COLUMN.from] / 22.5) % 16;
    const speed = CLASSES.findLastIndex((c) => r[COLUMN.wind] >= c.from);
    count[direction][speed] += 100 / rows.length;
  }
  return count;
}

/** Wind rose: how often the wind comes from a direction, split by speed. */
function rose(id, hover = -1) {
  const rows = data.rows.filter((r) => r[COLUMN.wind] !== null && has(r, COLUMN.from));
  if (rows.length < 5) return empty(id);
  const [g, w, h] = open(id);
  const count = countWind(rows);
  const sum = count.map((c) => c.reduce((a, b) => a + b, 0));
  const tick = nice(Math.max(...sum), 2.5);
  const top = Math.ceil(Math.max(...sum) / tick - 1e-6) * tick;
  const legend = w - 74;
  const R = Math.min(legend / 2, h / 2) - 18;
  const [cx, cy] = [legend / 2, h / 2];

  for (let q = tick; q <= top + 1e-9; q += tick) {
    circle(g, cx, cy, (R * q) / top);
    stroke(g, GRID, 1);
  }
  const half = 9 * RAD;
  count.forEach((shares, i) => {
    const mid = (i * 22.5 - 90) * RAD;
    let inner = 0;
    shares.forEach((v, j) => {
      if (!v) return;
      g.beginPath();
      g.arc(cx, cy, (R * (inner + v)) / top, mid - half, mid + half);
      g.arc(cx, cy, (R * inner) / top, mid + half, mid - half, true);
      g.closePath();
      fill(g, RAMP_BLUE[j]);
      stroke(g, "#fff", 1.5);
      inner += v;
    });
    if (i === hover && sum[i]) {
      g.beginPath();
      g.arc(cx, cy, (R * sum[i]) / top + 2, mid - half, mid + half);
      stroke(g, INK, 2);
    }
  });

  for (let q = tick; q <= top + 1e-9; q += tick) {
    const d = ((R * q) / top) * 0.707;
    text(g, `${num(q, decimals(tick))} %`, cx + d + 2, cy - d);
  }
  for (const i of [0, 4, 8, 12]) {
    const a = i * 22.5 * RAD;
    text(g, POINTS[i], cx + (R + 10) * Math.sin(a), cy - (R + 10) * Math.cos(a), INK, "center");
  }
  text(g, "m/s", legend + 12, 22);
  CLASSES.forEach((c, i) => {
    g.fillStyle = RAMP_BLUE[i];
    g.fillRect(legend + 12, 34 + 19 * i, 11, 11);
    text(g, c.name, legend + 29, 40 + 19 * i, INK);
  });

  $(id).onpointermove = (e) => {
    const r = e.target.getBoundingClientRect();
    const dx = e.clientX - r.left - cx;
    const dy = e.clientY - r.top - cy;
    const i = Math.round(((Math.atan2(dx, -dy) / RAD + 360) % 360) / 22.5) % 16;
    if (Math.hypot(dx, dy) > R + 14 || !sum[i]) {
      hideTip();
      if (hover >= 0) rose(id);
      return;
    }
    rose(id, i);
    const parts = CLASSES.map((c, j) => [c.name, count[i][j]]).filter(([, v]) => v >= 0.5);
    const label = parts.map(([name, v]) => `${name} m/s: ${num(v, 0)} %`).join(", ");
    tip(e, `${num(sum[i], 0)} % dari ${POINTS[i]}`, label);
  };
}

export function drawPlots() {
  field("g-dalam", COLUMN.depth, RAMP_BLUE, "m", true);
  field("g-angin", COLUMN.wind, RAMP_AQUA, "m/s", false);
  if (!$("g-profil").matches(":hover")) profile("g-profil");
  if (!$("g-mawar").matches(":hover")) rose("g-mawar");
}

$("g-dalam").onpointerleave = hideTip;
$("g-angin").onpointerleave = hideTip;
$("g-profil").onpointerleave = () => {
  hideTip();
  profile("g-profil");
};
$("g-mawar").onpointerleave = () => {
  hideTip();
  rose("g-mawar");
};
