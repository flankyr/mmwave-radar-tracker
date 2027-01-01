// What the handheld's Kalman filter adds, measured on random walks.
//   position: sensor reading vs filtered position, against the true position
//   velocity: difference between two readings vs the filter's velocity
//   identity: how often a person keeps their number after a second out of sight
// The noise level is an assumption (Gaussian, 120 mm per axis), not a measurement
// of the sensor. Run with: node sim/accuracy.js
const fs = require("node:fs");
const path = require("node:path");
const Radar = require("../docs/radar.js");

const wasm = () => fs.readFileSync(path.join(__dirname, "../docs/radar.wasm"));
function walker(seed, noise) {
  const room = new Radar.Room({ seed, noise }), r = Radar.random(seed + 9999);
  const point = () => { const d = 1200 + r() * 3800, a = (r() - 0.5) * 1.6; return [d * Math.sin(a), d * Math.cos(a)]; };
  return { room, p: room.add([point(), point(), point(), point()], 600 + r() * 900) };
}

async function measure(walks = 200, noise = 120) {
  const bytes = wasm(), sum = { raw: 0, filtered: 0, rawV: 0, filteredV: 0 };
  let n = 0, better = 0;
  for (let seed = 1; seed <= walks; seed++) {
    const sim = await Radar.load(bytes), { room, p } = walker(seed, noise);
    let a = 0, b = 0, last = null, lastT = 0;
    for (let i = 0; i < 115; ) {
      const f = room.step(1);
      if (!f) { sim.step(1); continue; }
      sim.uart(f); sim.step(1); i++;
      const raw = room.raw[0], t = sim.tracks()[0], prev = last, dt = (room.time - lastT) / 1000;
      last = raw; lastT = room.time;
      if (i <= 5 || !raw || !prev || t.state !== "live") continue;      // the filter settles first
      a += (raw.x - p.x) ** 2 + (raw.y - p.y) ** 2;
      b += (t.x - p.x) ** 2 + (t.y - p.y) ** 2;
      sum.rawV += ((raw.x - prev.x) / dt - p.vx) ** 2 + ((raw.y - prev.y) / dt - p.vy) ** 2;
      sum.filteredV += (t.vx - p.vx) ** 2 + (t.vy - p.vy) ** 2;
      n++;
    }
    if (b < a) better++;
    sum.raw += a; sum.filtered += b;
  }
  for (const k in sum) sum[k] = Math.sqrt(sum[k] / n);
  return { walks, samples: n, better, ...sum };
}

// Hides each walker for a second, then checks the number they come back with.
async function identity(walks = 200, hiddenMs = 1000, noise = 120) {
  const bytes = wasm(), empty = Radar.encodeFrame([null, null, null]);
  let kept = 0, tried = 0;
  for (let seed = 1; seed <= walks; seed++) {
    const sim = await Radar.load(bytes), { room } = walker(seed, noise);
    const run = (ms, hidden) => { for (let t = 0; t < ms; t++) { const f = room.step(1); if (f) sim.uart(hidden ? empty : f); sim.step(1); } };
    run(3000, false);
    const before = sim.tracks().find((t) => t.state === "live");
    if (!before) continue;
    tried++;
    run(hiddenMs, true);
    run(300, false);
    if (sim.tracks().some((t) => t.state === "live" && t.id === before.id)) kept++;
  }
  return { tried, kept };
}

module.exports = { measure, identity };
if (require.main === module) (async () => {
  const r = await measure(), id = await identity(), two = await identity(200, 2000);
  console.log(`${r.walks} walks, ${r.samples} samples, RMS error
            readings   filtered
position    ${r.raw.toFixed(0).padStart(5)} mm   ${r.filtered.toFixed(0).padStart(5)} mm   better on ${r.better} of ${r.walks} walks
velocity    ${(r.rawV / 1000).toFixed(2).padStart(5)} m/s  ${(r.filteredV / 1000).toFixed(2).padStart(5)} m/s
number kept after 1 s hidden: ${id.kept} of ${id.tried}
number kept after 2 s hidden: ${two.kept} of ${two.tried}`);
})();
