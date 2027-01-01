// Position error before and after the handheld's Kalman filter, on random walks.
// The noise level is an assumption (Gaussian, 120 mm per axis), not a measurement
// of the sensor. Run with: node sim/accuracy.js
const fs = require("node:fs");
const path = require("node:path");
const Radar = require("../docs/radar.js");

async function measure(walks = 200, noise = 120) {
  const wasm = fs.readFileSync(path.join(__dirname, "../docs/radar.wasm"));
  let sumRaw = 0, sumFilt = 0, n = 0, better = 0;
  for (let seed = 1; seed <= walks; seed++) {
    const sim = await Radar.load(wasm), room = new Radar.Room({ seed, noise }), r = Radar.random(seed + 9999);
    const point = () => { const d = 1200 + r() * 3800, a = (r() - 0.5) * 1.6; return [d * Math.sin(a), d * Math.cos(a)]; };
    const p = room.add([point(), point(), point(), point()], 600 + r() * 900);
    let a = 0, b = 0, k = 0;
    for (let i = 0; i < 115; ) {
      const f = room.step(1);
      if (!f) { sim.step(1); continue; }
      sim.uart(f); sim.step(1); i++;
      const raw = room.raw[0], t = sim.tracks()[0];
      if (i <= 5 || !raw || t.state !== "live") continue;      // the filter settles first
      a += (raw.x - p.x) ** 2 + (raw.y - p.y) ** 2;
      b += (t.x - p.x) ** 2 + (t.y - p.y) ** 2;
      k++;
    }
    if (b < a) better++;
    sumRaw += a; sumFilt += b; n += k;
  }
  return { walks, samples: n, raw: Math.sqrt(sumRaw / n), filtered: Math.sqrt(sumFilt / n), better };
}

module.exports = { measure };
if (require.main === module) measure().then((r) => console.log(
  `${r.walks} walks, ${r.samples} samples\nraw      ${r.raw.toFixed(0)} mm RMS\nfiltered ${r.filtered.toFixed(0)} mm RMS\nimproved on ${r.better} of ${r.walks} walks`));
