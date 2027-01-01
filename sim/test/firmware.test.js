// End-to-end tests: sensor bytes in, pixels and packets out, through both
// units' real firmware. Run with: node --test sim/test/*.test.js
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const Radar = require("../../docs/radar.js");

const wasm = fs.readFileSync(path.join(__dirname, "../../docs/radar.wasm"));
const boot = () => Radar.load(wasm);

function run(sim, room, ms, onFrame = (b) => b) {
  for (let t = 0; t < ms; t += 5) {
    const f = room.step(5);
    if (f) { const b = onFrame(f); if (b) sim.uart(b); }
    sim.step(5);
  }
}
function tap(sim, room, x, y) {
  sim.touch(true, x, y); run(sim, room, 60);
  sim.touch(false); run(sim, room, 300);
}
const frame = (...slots) => Radar.encodeFrame([0, 1, 2].map((i) => slots[i] || null));
const live = (sim) => sim.tracks().filter((t) => t.state === "live");

// ---- Radar node --------------------------------------------------------------
test("decodes a frame and sends a 22-byte packet", async () => {
  const sim = await boot();
  sim.uart(frame({ x: -1200, y: 2500, v: -45 }, null, { x: 800, y: 4100, v: 30 }));
  sim.step(10);
  const p = new DataView(sim.packet().buffer);
  assert.equal(p.byteLength, 22);
  assert.equal(p.getUint8(0), 2, "protocol version");
  assert.equal(p.getUint8(1), 0b101, "slots 0 and 2 in use");
  assert.deepEqual([p.getInt16(4, true), p.getInt16(6, true), p.getInt16(8, true)], [-1200, 2500, -45]);
  assert.deepEqual([p.getInt16(16, true), p.getInt16(18, true), p.getInt16(20, true)], [800, 4100, 30]);
});

test("recovers after a lost byte, wherever it was lost", async () => {
  for (let lost = 0; lost < 30; lost++) {
    const sim = await boot();
    const f = frame({ x: 500, y: 2000, v: 10 });
    sim.uart(f.filter((_, i) => i !== lost));
    for (let i = 0; i < 4; i++) sim.uart(f);
    sim.step(20);
    assert.ok(sim.framesGood() >= 3, `byte ${lost}: ${sim.framesGood()} good frames of 4`);
    assert.ok(sim.framesBad() <= 1, `byte ${lost}: ${sim.framesBad()} bad frames`);
  }
});

test("rejects a bad footer and out-of-range targets", async () => {
  const sim = await boot();
  const bad = frame({ x: 500, y: 2000, v: 10 });
  bad[29] = 0;
  sim.uart(bad);
  sim.step(10);
  assert.equal(sim.packets(), 0);
  assert.equal(sim.framesBad(), 1);
  sim.uart(frame({ x: 7000, y: 2000, v: 0 }));
  sim.step(10);
  assert.equal(sim.packet()[1], 0, "no slot marked as used");
});

// ---- Link ----------------------------------------------------------------------
test("counts lost packets", async () => {
  const sim = await boot(), room = new Radar.Room();
  room.add([[0, 3000], [1500, 3500]]);
  run(sim, room, 1000);
  for (let i = 0; i < 3; i++) { sim.dropNextPacket(); run(sim, room, 300); }
  assert.equal(sim.lost(), 3);
});

test("clears within the timeout when the radar node goes silent", async () => {
  const sim = await boot(), room = new Radar.Room();
  room.add([[-1500, 3000], [1500, 3000]]);
  run(sim, room, 2000);
  assert.equal(live(sim).length, 1);
  sim.radarPower(false);
  run(sim, room, 600);
  assert.equal(live(sim).length, 0, "no live tracks after 500 ms of silence");
  run(sim, room, 2600);
  assert.ok(sim.tracks().every((t) => t.state === "none"), "ghosts expire");
});

// ---- Tracker ---------------------------------------------------------------------
test("people keep their number when someone else leaves", async () => {
  const sim = await boot();
  const a = { x: -1500, y: 3000, v: 0 }, b = { x: 1500, y: 3000, v: 0 };
  for (let i = 0; i < 10; i++) { sim.uart(frame(a, b)); sim.step(87); }
  const before = sim.tracks()[1].id;
  for (let i = 0; i < 10; i++) { sim.uart(frame(null, b)); sim.step(87); }
  const after = live(sim);
  assert.equal(after.length, 1);
  assert.equal(after[0].id, before);
});

test("a person hidden for a second comes back with the same number, in any slot", async () => {
  const sim = await boot();
  let x = -1500;
  const walk = () => ({ x: (x += 87), y: 3000, v: 0 });
  for (let i = 0; i < 12; i++) { sim.uart(frame(walk())); sim.step(87); }
  const id = live(sim)[0].id;
  for (let i = 0; i < 11; i++) { walk(); sim.uart(frame()); sim.step(87); }
  assert.equal(sim.tracks()[0].state, "ghost");
  for (let i = 0; i < 3; i++) { sim.uart(frame(null, null, walk())); sim.step(87); }
  assert.equal(live(sim)[0].id, id);
});

test("alerts on a head-on approach, not on a wide pass", async () => {
  const headOn = await boot();
  let alerted = false;
  for (let y = 5000; y > 1200; y -= 87) { headOn.uart(frame({ x: 0, y, v: -100 })); headOn.step(87); alerted ||= headOn.tracks()[0].alert; }
  assert.ok(alerted);
  const wide = await boot();
  for (let x = -2000; x < 2000; x += 87) { wide.uart(frame({ x, y: 2500, v: 0 })); wide.step(87); assert.ok(!wide.tracks()[0].alert); }
});

test("the filter lowers position and velocity error on 200 random walks", async () => {
  const { raw, filtered, rawV, filteredV, better, walks } = await require("../accuracy.js").measure(200);
  assert.equal(walks, 200);
  assert.ok(filtered < raw * 0.75, `raw ${raw.toFixed(0)} mm, filtered ${filtered.toFixed(0)} mm`);
  assert.ok(filteredV < rawV * 0.25, `velocity ${rawV.toFixed(0)} and ${filteredV.toFixed(0)} mm/s`);
  assert.ok(better >= 190, `${better} of 200 walks improved`);
});

// ---- Display -----------------------------------------------------------------------
test("tapping a person locks, and the next tap on empty space releases", async () => {
  const sim = await boot();
  const still = async (n) => { for (let i = 0; i < n; i++) { sim.uart(frame({ x: 0, y: 3000, v: 0 })); sim.step(87); } };
  await still(12);
  sim.touch(true, 160, 238 - 91); await still(1); sim.touch(false); await still(10);
  assert.ok(sim.tracks()[0].locked);
  sim.touch(true, 90, 130); await still(1); sim.touch(false); await still(2);
  assert.ok(!sim.tracks()[0].locked);
});

test("nothing is left on the screen after people leave", async () => {
  const sim = await boot(), room = new Radar.Room({ seed: 3 });
  const MENU = [296, 220], SCAN = [240, 50], BACK = [240, 205];
  const idle = (ms) => { for (let t = 0; t < ms; t += 87) { sim.uart(frame()); sim.step(87); } };
  tap(sim, room, ...MENU); tap(sim, room, ...SCAN); tap(sim, room, ...SCAN); tap(sim, room, ...BACK);   // scan off
  room.add([[-2400, 4300], [-500, 1700], [600, 2600]], 900);
  room.add([[2300, 3000], [900, 4800], [2600, 4400]], 700);
  for (let i = 0; i < 4; i++) { run(sim, room, 1500); tap(sim, room, 70, 220); }                        // lock, release, lock, release
  idle(7000);
  const dirty = sim.pixels().slice();
  sim.touch(true, ...MENU); idle(87); sim.touch(false); idle(300);
  sim.touch(true, ...BACK); idle(87); sim.touch(false); idle(1000);                                     // full repaint
  const clean = sim.pixels();
  let left = 0;
  for (let y = 48; y < 240; y++) for (let x = 0; x < 320; x++) {
    const i = (y * 320 + x) * 4;
    if (dirty[i] !== clean[i] || dirty[i + 1] !== clean[i + 1] || dirty[i + 2] !== clean[i + 2]) left++;
  }
  assert.equal(left, 0, `${left} stale pixels`);
});
