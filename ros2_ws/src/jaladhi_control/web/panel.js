// Web panel of Jaladhi: shows the state of the vessel and sends arming, mode, waypoints and manual
// steering. The answers come from web_node.py.

import { COLUMN, data, duty, local, range, title } from "./data.js";
import { drawPlots } from "./grafik.js";
import { $, num, unit } from "./kanvas.js";
import { map } from "./peta.js";

const CAMERAS = {
  depan: "Depan",
  kiri: "Kiri",
  kanan: "Kanan",
  buritan_kiri: "Buritan kiri",
  buritan_kanan: "Buritan kanan",
};
const MODES = { MANUAL: "Manual", HOLD: "Tahan", GUIDED: "Otomatis" };

function say(message, failed = false) {
  $("pesan").textContent = message;
  $("pesan").className = failed ? "gagal" : "";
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
    return { baik: false, pesan: "panel terputus dari kapal" };
  }
}

async function act(path, body, message) {
  const answer = await post(path, body);
  say(answer.baik ? message : `Ditolak: ${answer.pesan}`, !answer.baik);
  return answer.baik;
}

$("b-arm").onclick = () => {
  const on = !(data.now && data.now.arm);
  act("arming", { nyala: on }, on ? "Motor menyala" : "Motor mati");
};

for (const button of document.querySelectorAll("[data-mode]")) {
  const { mode } = button.dataset;
  button.onclick = () => act("mode", { mode }, `Mode ${button.textContent.toLowerCase()}`);
}

$("laju").oninput = (e) => {
  $("l-nilai").textContent = unit(+e.target.value, 1, "m/s");
};

$("b-rute").onclick = () => {
  data.planned = data.info.rute.map((p) => [...p]);
  map.fit(data.planned.map((p) => local(...p)));
  say(`${data.planned.length} waypoint dimuat, belum dikirim`);
};

$("b-hapus").onclick = () => {
  data.planned = [];
  act("waypoint", { titik: [], kecepatan: 0 }, "Waypoint dihapus");
};

$("b-kirim").onclick = async () => {
  const { planned } = data;
  if (!planned.length) return say("Klik peta untuk menambah waypoint", true);
  const body = { titik: planned, kecepatan: +$("laju").value };
  if (!(await act("waypoint", body, `${planned.length} waypoint terkirim`))) return;
  data.planned = [];
  if (data.now && !(data.now.arm && data.now.mode === "GUIDED")) {
    say("Rute tersimpan. Kapal berangkat setelah motor menyala dan mode Otomatis");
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
  for (const b of steering) b.classList.toggle("tekan", pressed.has(b.dataset.k));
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
  post("kemudi", {
    maju: 0.6 * axis("ArrowUp", "ArrowDown"),
    samping: 0.8 * axis("q", "e"),
    belok: 0.6 * axis("ArrowLeft", "ArrowRight"),
  });
}, 150);

// Cameras

function showCamera(name) {
  $("gambar").src = `video/${name}`;
  for (const b of document.querySelectorAll("#kamera button")) {
    b.setAttribute("aria-pressed", b.dataset.nama === name);
  }
}

for (const [name, label] of Object.entries(CAMERAS)) {
  const button = document.createElement("button");
  button.textContent = label;
  button.dataset.nama = name;
  button.onclick = () => showCamera(name);
  $("kamera").append(button);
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
      sign.className = `tanda ${marks[i]}`;
      tr.firstChild.prepend(sign);
    }
    return tr;
  });
  $(id).tBodies[0].replaceChildren(...lines);
}

const side = (angle) => (angle > 0 ? "kiri" : "kanan");

/** Relative direction in words, as a look-out calls it. */
function bearing(track) {
  const own = data.now.kapal;
  const course = Math.atan2(track.y - own.y, track.x - own.x) - own.yaw;
  const a = ((((course * 180) / Math.PI + 540) % 360) - 180);
  return Math.abs(a) < 3 ? "depan" : `${num(Math.abs(a), 0)}° ${side(a)}`;
}

function showVessel({ waktu, kapal, kedalaman, angin, baterai }) {
  $("r-waktu").textContent = unit(waktu, 0, "s");
  if (kapal) {
    $("r-laju").textContent = unit(kapal.kecepatan, 1, "m/s");
    $("r-haluan").textContent = `${num(kapal.haluan, 0)}°`;
    $("r-gerak").textContent = `${num(kapal.oleng, 1)}° / ${num(kapal.angguk, 1)}°`;
    $("koordinat").textContent = `GNSS ${num(kapal.lintang, 6)}; ${num(kapal.bujur, 6)}`;
  }
  $("r-dalam").textContent = unit(kedalaman, 1, "m");
  $("r-angin").textContent = angin
    ? `${unit(angin.kecepatan, 1, "m/s")} dari ${num(angin.arah, 0)}°`
    : "–";
  $("r-baterai").textContent = baterai
    ? `${unit(baterai.volt, 1, "V")}, ${num(100 * baterai.isi, 0)} %`
    : "–";
}

function showMode({ mode, arm, catatan }) {
  $("keadaan").textContent = `${MODES[mode] || "Menunggu"} – motor ${arm ? "menyala" : "mati"}`;
  $("titik").className = arm ? "nyala" : mode ? "siap" : "mati";
  $("catatan").textContent = catatan || "";
  $("b-arm").textContent = arm ? "Matikan motor" : "Nyalakan motor";
  $("b-arm").className = arm ? "merah" : "biru";
  for (const b of document.querySelectorAll("[data-mode]")) {
    b.setAttribute("aria-pressed", b.dataset.mode === mode);
  }
  $("kemudi").hidden = mode !== "MANUAL";
}

function turnWords(offset) {
  if (!offset) return "tidak";
  if (Math.abs(offset) < 1) return "sejajar rute";
  return `${num(Math.abs(offset), 0)}° ke ${side(offset)}`;
}

function showNavigation(nav, mode) {
  const active = nav.aktif;
  const waits = active && mode !== "GUIDED"; // the route is known, but not followed now
  const words = waits ? "rute dijeda, lanjut di mode otomatis" : nav.situasi || "ikut rute";
  $("s-teks").textContent = words[0].toUpperCase() + words.slice(1);
  $("s-titik").textContent = active ? `${nav.titik} dari ${nav.jumlah}` : "–";
  $("s-jarak").textContent = active ? unit(nav.jarak, 0, "m") : "–";
  $("s-simpang").textContent = active ? unit(Math.abs(nav.simpangan), 1, "m") : "–";
  $("s-belok").textContent = active && !waits ? turnWords(nav.geser) : "–";
  $("s-gas").textContent = active && !waits ? `${num(100 * nav.gas, 0)} %` : "–";
}

function showTracks(tracks) {
  const sorted = [...tracks].sort((a, b) => range(a) - range(b));
  const rows = sorted.map((k) => [
    title(k),
    k.aturan || "–",
    num(range(k), 0),
    bearing(k),
    num(Math.hypot(k.vx, k.vy), 1),
    k.tcpa > 0 ? num(k.cpa, 0) : "–",
    k.tcpa > 0 ? num(k.tcpa, 0) : "–",
    (k.sensor || "ingatan").replace("lidar", "LiDAR"),
  ]);
  fillTable("t-jejak", rows, sorted.map(duty));
}

function keepTrail({ x, y }) {
  const last = map.trail.at(-1);
  if (!last || Math.hypot(x - last[0], y - last[1]) > 0.5) map.trail.push([x, y]);
  if (map.trail.length > 6000) map.trail.shift();
}

async function pollState() {
  try {
    const now = await (await fetch("api/keadaan")).json();
    data.now = now;
    showVessel(now);
    showMode(now);
    if (now.navigasi) showNavigation(now.navigasi, now.mode);
    if (now.kapal) {
      keepTrail(now.kapal);
      showTracks(now.jejak);
    }
    map.draw();
  } catch {
    $("keadaan").textContent = "Terputus";
    $("titik").className = "mati";
  }
  setTimeout(pollState, 250);
}

async function pollHistory() {
  try {
    const answer = await (await fetch(`api/riwayat?sejak=${data.rows.length}`)).json();
    if (answer.jumlah < data.rows.length) {
      data.rows = []; // the vessel was started anew
      map.trail = [];
    } else {
      data.rows.push(...answer.baris);
    }
    const last = data.rows.slice(-60).reverse();
    const place = (r) => [num(r[COLUMN.lat], 6), num(r[COLUMN.lon], 6)];
    fillTable("t-geo", last.map((r) => [...place(r), num(r[COLUMN.depth], 1)]));
    fillTable("t-laju", last.map((r) => [...place(r), num(r[COLUMN.wind], 1)]));
    fillTable(
      "t-arah",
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
await load("pesisir.json", (coast) => {
  data.coast = coast.titik;
  $("sumber").textContent = coast.sumber.split(" (")[0];
});
$("b-rute").hidden = !data.info.rute.length;
showCamera("depan");
pollState();
pollHistory();
