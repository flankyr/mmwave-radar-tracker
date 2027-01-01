// Draws the README figures. Run with: node sim/figures.js
const fs = require("node:fs");
const path = require("node:path");
const Radar = require("../docs/radar.js");
const out = (f, s) => fs.writeFileSync(path.join(__dirname, "../docs/img", f), s);
const themes = {
  light: { ink: "#14222b", soft: "#465761", line: "#c3ccd1", panel: "#f6f8f9", accent: "#0c6076", raw: "#9a5200" },
  dark: { ink: "#e4ebee", soft: "#a3b2ba", line: "#33414a", panel: "#182126", accent: "#7cc4d9", raw: "#eaae55" },
};
const FONT = `font-family="system-ui,-apple-system,'Segoe UI',sans-serif"`;

function architecture(c) {
  const box = (x, w, title, lines) => `<rect x="${x}" y="40" width="${w}" height="132" rx="8" fill="${c.panel}" stroke="${c.line}"/>
<text x="${x + 16}" y="70" font-size="17" font-weight="650" fill="${c.ink}">${title}</text>
${lines.map((l, i) => `<text x="${x + 16}" y="${97 + i * 21}" font-size="14.5" fill="${c.soft}">${l}</text>`).join("\n")}`;
  const arrow = (x0, x1, a, b) => `<path d="M${x0 + 8} 106H${x1 - 14}" stroke="${c.accent}" stroke-width="2"/><path d="M${x1 - 8} 106l-10-5.5v11z" fill="${c.accent}"/>
<text x="${(x0 + x1) / 2}" y="92" font-size="14" font-weight="600" text-anchor="middle" fill="${c.accent}">${a}</text><text x="${(x0 + x1) / 2}" y="130" font-size="13.5" text-anchor="middle" fill="${c.soft}">${b}</text>`;
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 200" ${FONT}>
<text x="0" y="22" font-size="14.5" font-weight="600" fill="${c.soft}">Sensor unit</text><text x="690" y="22" font-size="14.5" font-weight="600" fill="${c.soft}">Handheld</text>
${box(1, 190, "HLK-LD2450", ["24 GHz radar", "3 target slots", "±60°, about 6 m"])}
${arrow(191, 330, "UART", "30 bytes")}
${box(330, 216, "ESP32 radar node", ["Finds and checks frames", "Keeps the sensor's slots", "Numbers each packet"])}
${arrow(546, 690, "ESP-NOW", "22 bytes")}
${box(690, 309, "ESP32 touchscreen", ["Kalman filter and track numbers", "Lock, alerts and zones", "Redraws only what changed"])}
</svg>`;
}

async function walk() {
  const sim = await Radar.load(fs.readFileSync(path.join(__dirname, "../docs/radar.wasm")));
  const room = new Radar.Room({ seed: 7 }), p = room.add([[-2600, 5200], [-300, 2000], [2400, 3400], [2600, 3500]], 1100);
  const truth = [], raw = [], filt = [];
  while (raw.length < 62) {
    const f = room.step(1);
    if (f) sim.uart(f);
    sim.step(1);
    if (!f || !room.raw[0]) continue;
    const t = sim.tracks()[0];
    truth.push([p.x, p.y]); raw.push([room.raw[0].x, room.raw[0].y]); filt.push([t.x, t.y]);
  }
  return { truth, raw, filt };
}
function plot(c, d) {
  const X = (x) => 60 + (x + 3000) * 0.145, Y = (y) => 400 - (y - 1500) * 0.095;
  const line = (pts) => "M" + pts.map(([x, y]) => `${X(x).toFixed(1)} ${Y(y).toFixed(1)}`).join("L");
  const grid = [2, 3, 4, 5].map((m) => `<path d="M60 ${Y(m * 1000)}H930" stroke="${c.line}"/><text x="48" y="${Y(m * 1000) + 5}" font-size="14" text-anchor="end" fill="${c.soft}">${m} m</text>`).join("") +
    [-2, -1, 0, 1, 2, 3].map((m) => `<text x="${X(m * 1000)}" y="426" font-size="14" text-anchor="middle" fill="${c.soft}">${m} m</text>`).join("");
  const key = (x, mark, label) => `${mark}<text x="${x + 30}" y="25" font-size="15" fill="${c.ink}">${label}</text>`;
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 440" ${FONT}>
${key(60, `<circle cx="74" cy="20" r="4" fill="${c.raw}"/>`, "Sensor reading")}${key(230, `<path d="M232 20h22" stroke="${c.accent}" stroke-width="3"/>`, "Filtered track")}${key(390, `<path d="M392 20h22" stroke="${c.soft}" stroke-width="2" stroke-dasharray="5 4"/>`, "Actual path")}
${grid}
<path d="${line(d.truth)}" fill="none" stroke="${c.soft}" stroke-width="2" stroke-dasharray="5 4"/>
<path d="${line(d.filt)}" fill="none" stroke="${c.accent}" stroke-width="3" stroke-linejoin="round"/>
${d.raw.map(([x, y]) => `<circle cx="${X(x).toFixed(1)}" cy="${Y(y).toFixed(1)}" r="4" fill="${c.raw}"/>`).join("")}
</svg>`;
}
walk().then((d) => { for (const t in themes) { out(`architecture-${t}.svg`, architecture(themes[t])); out(`walk-${t}.svg`, plot(themes[t], d)); } });
