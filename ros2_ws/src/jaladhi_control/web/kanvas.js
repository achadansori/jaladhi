// Numbers, colours and drawing helpers shared by the tables, the map and the plots.

export const INK = "#191919";
export const INK2 = "#666666";
export const GRID = "#e4e4e4";
export const GRAY = "#b5b5b5";
export const BLUE = "#257de0";
export const ORANGE = "#f47230";
export const RED = "#c42f30";

export const $ = (id) => document.getElementById(id);

/** Number in Indonesian notation; a dash when there is no value. */
export function num(v, digits = 1) {
  if (v === null || v === undefined || !isFinite(v)) return "–";
  return v.toFixed(digits).replace(".", ",").replace("-", "−");
}

export function unit(v, digits, name) {
  return v === null || v === undefined ? "–" : `${num(v, digits)} ${name}`;
}

/** Context and size of a canvas, cleared and matched to the pixels of the screen. */
export function open(id) {
  const canvas = $(id);
  const d = devicePixelRatio || 1;
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * d) || canvas.height !== Math.round(h * d)) {
    canvas.width = Math.round(w * d);
    canvas.height = Math.round(h * d);
  }
  const g = canvas.getContext("2d");
  g.setTransform(d, 0, 0, d, 0, 0);
  g.clearRect(0, 0, w, h);
  g.font = "12px system-ui, Liberation Sans, Arial, sans-serif";
  g.lineJoin = g.lineCap = "round";
  return [g, w, h];
}

/** Starts a path through points in pixels. */
export function trace(g, points) {
  g.beginPath();
  points.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y)));
}

export function circle(g, x, y, r) {
  g.beginPath();
  g.arc(x, y, r, 0, 7);
}

export function fill(g, color) {
  g.fillStyle = color;
  g.fill();
}

export function stroke(g, color, width) {
  g.strokeStyle = color;
  g.lineWidth = width;
  g.stroke();
}

export function text(g, s, x, y, color = INK2, align = "left") {
  g.fillStyle = color;
  g.textAlign = align;
  g.textBaseline = "middle";
  g.fillText(s, x, y);
}

/** Round step that divides a span into about n parts. */
export function nice(span, n) {
  const e = 10 ** Math.floor(Math.log10(span / n));
  const f = span / n / e;
  return e * (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10);
}

/** Decimals needed to write the multiples of a step. */
export function decimals(step) {
  return Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
}

const channels = (color) => [1, 3, 5].map((k) => parseInt(color.slice(k, k + 2), 16));

/** Colour at the fraction f of a ramp. */
export function mix(ramp, f) {
  const place = Math.min(Math.max(f, 0), 1) * (ramp.length - 1);
  const i = Math.min(Math.floor(place), ramp.length - 2);
  const [a, b] = [channels(ramp[i]), channels(ramp[i + 1])];
  return `rgb(${a.map((v, k) => Math.round(v + (place - i) * (b[k] - v))).join(",")})`;
}

/** Small note beside the pointer. */
export function tip(e, value, label) {
  const note = $("petunjuk");
  const b = document.createElement("b");
  const span = document.createElement("span");
  b.textContent = value;
  span.textContent = label;
  note.replaceChildren(b, span);
  note.hidden = false;
  note.style.left = `${Math.min(e.clientX + 14, innerWidth - note.offsetWidth - 8)}px`;
  note.style.top = `${Math.min(e.clientY + 14, innerHeight - note.offsetHeight - 8)}px`;
}

export function hideTip() {
  $("petunjuk").hidden = true;
}
