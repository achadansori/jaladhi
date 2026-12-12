// What the panel knows: the last state of the vessel, its history and the route being planned.
// panel.js fills it, the map and the plots read it.

export const data = {
  info: { asal: [-7.65, 113.25], meter: [110600, 110340], rute: [] },
  now: null, // last answer of api/keadaan
  rows: [], // history, one row per second
  coast: [],
  planned: [], // waypoints that are not sent yet
};

/** Places in a row of the history, see COLUMNS in web_node.py. */
export const COLUMN = { time: 0, lat: 1, lon: 2, x: 3, y: 4, depth: 7, wind: 8, from: 9 };

/** Latitude and longitude to metres east and north of the origin. */
export function local(lat, lon) {
  const { asal, meter } = data.info;
  return [(lon - asal[1]) * meter[1], (lat - asal[0]) * meter[0]];
}

/** Metres east and north of the origin to latitude and longitude. */
export function world(x, y) {
  const { asal, meter } = data.info;
  return [asal[0] + y / meter[0], asal[1] + x / meter[1]];
}

const KIND = { boat: "kapal", buoy: "pelampung", head: "haluan", "": "benda" };

export function title(track) {
  return `${KIND[track.jenis] || track.jenis} ${track.id}`;
}

/** Distance from the vessel in metres. */
export function range(track) {
  return Math.hypot(track.x - data.now.kapal.x, track.y - data.now.kapal.y);
}

/** What the rules ask of the vessel: give way ("wajib"), keep course ("lurus") or nothing. */
export function duty(track) {
  if (!track.aturan || track.aturan === "bebas") return "";
  return track.aturan === "silang kiri" || track.aturan === "disusul" ? "lurus" : "wajib";
}
