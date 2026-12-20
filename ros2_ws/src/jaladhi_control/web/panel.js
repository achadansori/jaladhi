// Web panel of Jaladhi: shows the state of the vessel and sends arming, mode, waypoints and manual
// steering. The answers come from web_node.py.

import { COLUMN, data, duty, local, range, title } from "./data.js";
import { drawPlots } from "./plots.js";
import { $, num, unit } from "./canvas.js";
import { map } from "./map.js";

const CAMERAS = {
  front: "Front",
  left: "Left",
  right: "Right",
  rear_left: "Rear left",
  rear_right: "Rear right",
};
const MODES = { MANUAL: "Manual", HOLD: "Hold", GUIDED: "Auto" };
const waypoints = (n) => `${n} waypoint${n === 1 ? "" : "s"}`;

function say(message, failed = false) {
  $("message").textContent = message;
  $("message").className = failed ? "failed" : "";
}

// Commands

async function post(path, body) {
  try {
    const answer = await fetch(`api/${path}`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    return await answer.json();
  } catch {
    return { ok: false, message: "no connection to the vessel" };
  }
}

async function act(path, body, message) {
  const answer = await post(path, body);
  say(answer.ok ? message : `Refused: ${answer.message}`, !answer.ok);
  return answer.ok;
}

$("b-arm").onclick = () => {
  const on = !(data.now && data.now.arm);
  act("arming", { on }, on ? "Motors armed" : "Motors off");
};

for (const button of document.querySelectorAll("[data-mode]")) {
  const { mode } = button.dataset;
  button.onclick = () => act("mode", { mode }, `Mode: ${button.textContent.toLowerCase()}`);
}

$("speed").oninput = (e) => {
  $("speed-value").textContent = unit(+e.target.value, 1, "m/s");
};

$("b-route").onclick = () => {
  data.planned = data.info.route.map((p) => [...p]);
  map.fit(data.planned.map((p) => local(...p)));
  say(`${waypoints(data.planned.length)} loaded, not sent yet`);
};

$("b-clear").onclick = () => {
  data.planned = [];
  act("waypoint", { points: [], speed: 0 }, "Waypoints cleared");
};

$("b-send").onclick = async () => {
  const { planned } = data;
  if (!planned.length) return say("Click the map to add a waypoint", true);
  const body = { points: planned, speed: +$("speed").value };
  if (!(await act("waypoint", body, `${waypoints(planned.length)} sent`))) return;
  data.planned = [];
  if (data.now && !(data.now.arm && data.now.mode === "GUIDED")) {
    say("Route stored. The vessel leaves once the motors are armed and the mode is Auto");
  }
};

// Manual steering. The page keeps sending while the mode is MANUAL, so the motors stop by
// themselves when the link breaks.

const KEYS = ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "q", "e"];
const pressed = new Set();
const manual = () => data.now && data.now.mode === "MANUAL";
const steering = document.querySelectorAll("[data-k]");

function press(key, on) {
  if (on) pressed.add(key);
  else pressed.delete(key);
  for (const b of steering) b.classList.toggle("pressed", pressed.has(b.dataset.k));
}

addEventListener("keydown", (e) => {
  if (!manual() || !KEYS.includes(e.key) || e.target.type === "range") return;
  press(e.key, true);
  e.preventDefault();
});
addEventListener("keyup", (e) => press(e.key, false));
addEventListener("blur", () => {
  pressed.clear();
  press("", false);
});

for (const button of steering) {
  const release = () => press(button.dataset.k, false);
  button.onpointerdown = (e) => {
    button.setPointerCapture(e.pointerId);
    press(button.dataset.k, true);
  };
  button.onpointerup = release;
  button.onpointercancel = release;
}

setInterval(() => {
  if (!manual()) return;
  const axis = (plus, minus) => pressed.has(plus) - pressed.has(minus);
  post("steer", {
    forward: 0.6 * axis("ArrowUp", "ArrowDown"),
    sideways: 0.8 * axis("q", "e"),
    turn: 0.6 * axis("ArrowLeft", "ArrowRight"),
  });
}, 150);

// Cameras

function showCamera(name) {
  $("picture").src = `video/${name}`;
  for (const b of document.querySelectorAll("#cameras button")) {
    b.setAttribute("aria-pressed", b.dataset.camera === name);
  }
}

for (const [name, label] of Object.entries(CAMERAS)) {
  const button = document.createElement("button");
  button.textContent = label;
  button.dataset.camera = name;
  button.onclick = () => showCamera(name);
  $("cameras").append(button);
}

// State of the vessel

/** Fills the body of a table. marks: class of the sign in front of each row. */
function fillTable(id, rows, marks) {
  const lines = rows.map((row, i) => {
    const tr = document.createElement("tr");
    for (const value of row) {
      const td = document.createElement("td");
      td.append(value);
      tr.append(td);
    }
    if (marks) {
      const sign = document.createElement("span");
      sign.className = `sign ${marks[i]}`;
      tr.firstChild.prepend(sign);
    }
    return tr;
  });
  $(id).tBodies[0].replaceChildren(...lines);
}

const side = (angle) => (angle > 0 ? "left" : "right");

/** Relative direction in words, as a look-out calls it. */
function bearing(track) {
  const own = data.now.vessel;
  const course = Math.atan2(track.y - own.y, track.x - own.x) - own.yaw;
  const a = ((((course * 180) / Math.PI + 540) % 360) - 180);
  return Math.abs(a) < 3 ? "ahead" : `${num(Math.abs(a), 0)}° ${side(a)}`;
}

function showVessel({ time, vessel, depth, wind, battery }) {
  $("r-time").textContent = unit(time, 0, "s");
  if (vessel) {
    $("r-speed").textContent = unit(vessel.speed, 1, "m/s");
    $("r-heading").textContent = `${num(vessel.heading, 0)}°`;
    $("r-motion").textContent = `${num(vessel.roll, 1)}° / ${num(vessel.pitch, 1)}°`;
    $("position").textContent = `GNSS ${num(vessel.lat, 6)}, ${num(vessel.lon, 6)}`;
  }
  $("r-depth").textContent = unit(depth, 1, "m");
  $("r-wind").textContent = wind
    ? `${unit(wind.speed, 1, "m/s")} from ${num(wind.direction, 0)}°`
    : "–";
  $("r-battery").textContent = battery
    ? `${unit(battery.volt, 1, "V")}, ${num(100 * battery.charge, 0)} %`
    : "–";
}

function showMode({ mode, arm, note }) {
  $("state").textContent = `${MODES[mode] || "Waiting"} – motors ${arm ? "armed" : "off"}`;
  $("lamp").className = arm ? "on" : mode ? "ready" : "off";
  $("note").textContent = note || "";
  $("b-arm").textContent = arm ? "Disarm motors" : "Arm motors";
  $("b-arm").className = arm ? "red" : "blue";
  for (const b of document.querySelectorAll("[data-mode]")) {
    b.setAttribute("aria-pressed", b.dataset.mode === mode);
  }
  $("steering").hidden = mode !== "MANUAL";
}

function turnWords(offset) {
  if (!offset) return "none";
  if (Math.abs(offset) < 1) return "parallel to the route";
  return `${num(Math.abs(offset), 0)}° ${side(offset)}`;
}

function showNavigation(nav, mode) {
  const { active } = nav;
  const waits = active && mode !== "GUIDED"; // the route is known, but not followed now
  const words = waits ? "route paused, goes on in auto mode" : nav.situation || "following the route";
  $("s-text").textContent = words[0].toUpperCase() + words.slice(1);
  $("s-waypoint").textContent = active ? `${nav.waypoint} of ${nav.waypoints}` : "–";
  $("s-distance").textContent = active ? unit(nav.distance, 0, "m") : "–";
  $("s-cross").textContent = active ? unit(Math.abs(nav.cross_track), 1, "m") : "–";
  $("s-turn").textContent = active && !waits ? turnWords(nav.offset) : "–";
  $("s-throttle").textContent = active && !waits ? `${num(100 * nav.throttle, 0)} %` : "–";
}

function showTracks(tracks) {
  const sorted = [...tracks].sort((a, b) => range(a) - range(b));
  const rows = sorted.map((k) => [
    title(k),
    k.rule || "–",
    num(range(k), 0),
    bearing(k),
    num(Math.hypot(k.vx, k.vy), 1),
    k.tcpa > 0 ? num(k.cpa, 0) : "–",
    k.tcpa > 0 ? num(k.tcpa, 0) : "–",
    (k.sensors || "memory").replace("lidar", "LiDAR"),
  ]);
  fillTable("t-tracks", rows, sorted.map(duty));
}

function keepTrail({ x, y }) {
  const last = map.trail.at(-1);
  if (!last || Math.hypot(x - last[0], y - last[1]) > 0.5) map.trail.push([x, y]);
  if (map.trail.length > 6000) map.trail.shift();
}

async function pollState() {
  try {
    const now = await (await fetch("api/state")).json();
    data.now = now;
    showVessel(now);
    showMode(now);
    if (now.navigation) showNavigation(now.navigation, now.mode);
    if (now.vessel) {
      keepTrail(now.vessel);
      showTracks(now.tracks);
    }
    map.draw();
  } catch {
    $("state").textContent = "Disconnected";
    $("lamp").className = "off";
  }
  setTimeout(pollState, 250);
}

async function pollHistory() {
  try {
    const answer = await (await fetch(`api/history?since=${data.rows.length}`)).json();
    if (answer.count < data.rows.length) {
      data.rows = []; // the vessel was started anew
      map.trail = [];
    } else {
      data.rows.push(...answer.rows);
    }
    const last = data.rows.slice(-60).reverse();
    const place = (r) => [num(r[COLUMN.lat], 6), num(r[COLUMN.lon], 6)];
    fillTable("t-geo", last.map((r) => [...place(r), num(r[COLUMN.depth], 1)]));
    fillTable("t-speed", last.map((r) => [...place(r), num(r[COLUMN.wind], 1)]));
    fillTable(
      "t-direction",
      last.map((r) => [num(r[COLUMN.from], 0), num(r[COLUMN.wind], 1), num(r[COLUMN.time], 0)]),
    );
    drawPlots();
  } catch {
    // the lamp already says that the link is broken
  }
  setTimeout(pollHistory, 2000);
}

async function load(url, use) {
  try {
    use(await (await fetch(url)).json());
  } catch {
    // the panel also works without it
  }
}

addEventListener("resize", () => {
  map.draw();
  drawPlots();
});

await load("api/info", (info) => Object.assign(data.info, info));
await load("coast.json", (coast) => {
  data.coast = coast.points;
  $("source").textContent = coast.source.split(" (")[0];
});
$("b-route").hidden = !data.info.route.length;
showCamera("front");
pollState();
pollHistory();
