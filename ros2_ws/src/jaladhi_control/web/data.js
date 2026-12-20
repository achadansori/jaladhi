// What the panel knows: the last state of the vessel, its history and the route being planned.
// panel.js fills it, the map and the plots read it.

export const data = {
  info: { origin: [-7.65, 113.25], metres: [110600, 110340], route: [] },
  now: null, // last answer of api/state
  rows: [], // history, one row per second
  coast: [],
  planned: [], // waypoints that are not sent yet
};

/** Places in a row of the history, see COLUMNS in web_node.py. */
export const COLUMN = { time: 0, lat: 1, lon: 2, x: 3, y: 4, depth: 7, wind: 8, from: 9 };

/** Latitude and longitude to metres east and north of the origin. */
export function local(lat, lon) {
  const { origin, metres } = data.info;
  return [(lon - origin[1]) * metres[1], (lat - origin[0]) * metres[0]];
}

/** Metres east and north of the origin to latitude and longitude. */
export function world(x, y) {
  const { origin, metres } = data.info;
  return [origin[0] + y / metres[0], origin[1] + x / metres[1]];
}

const KIND = { boat: "vessel", buoy: "buoy", head: "bow", "": "object" };

export function title(track) {
  return `${KIND[track.kind] || track.kind} ${track.id}`;
}

/** Distance from the vessel in metres. */
export function range(track) {
  return Math.hypot(track.x - data.now.vessel.x, track.y - data.now.vessel.y);
}

/** What the rules ask of the vessel: "give-way", "stand-on" or nothing. */
export function duty(track) {
  if (!track.rule || track.rule === "clear") return "";
  return track.rule === "crossing left" || track.rule === "overtaken" ? "stand-on" : "give-way";
}
