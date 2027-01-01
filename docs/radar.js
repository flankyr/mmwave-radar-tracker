// Loads both units' firmware (radar.wasm) and simulates what the hardware would see.
// Used by the demo page and by the tests in sim/test.
(function (root) {
  "use strict";

  async function load(source) {
    const stub = () => 0;
    const imports = { wasi_snapshot_preview1: { fd_close: stub, fd_seek: stub, fd_write: stub } };
    const { instance } = await WebAssembly.instantiate(source, imports);
    const x = instance.exports;
    x._initialize();
    x.sim_boot();
    const mem = (Type, ptr, n) => new Type(x.memory.buffer, ptr, n);
    return {
      step: (ms) => x.sim_step(ms),
      uart(bytes) { mem(Uint8Array, x.sim_uartBuffer(), bytes.length).set(bytes); x.sim_uartWrite(bytes.length); },
      pixels: () => mem(Uint8ClampedArray, x.sim_pixels(), 320 * 240 * 4),
      touch: (down, px = 0, py = 0) => x.sim_touch(down ? 1 : 0, px, py),
      key: (unit, c) => x.sim_key(unit, c.charCodeAt(0)),
      radarPower: (on) => x.sim_radarPower(on ? 1 : 0),
      dropNextPacket: () => x.sim_dropNextPacket(),
      packet: () => mem(Uint8Array, x.sim_packet(), 22).slice(),
      packets: () => x.sim_packetCount() >>> 0,
      log(unit) { const n = x.sim_logTake(unit); return new TextDecoder().decode(mem(Uint8Array, x.sim_log(unit), n).slice()); },
      tone: () => x.sim_toneHz(),
      led: () => { const v = x.sim_led(); return [(v >> 16) & 255, (v >> 8) & 255, v & 255]; },
      tracks() {
        const f = mem(Float32Array, x.sim_tracks(), 24), out = [];
        for (let i = 0; i < 3; i++) {
          const [state, id, px, py, vx, vy, alert, locked] = f.slice(i * 8, i * 8 + 8);
          out.push({ state: ["none", "live", "ghost"][state], id, x: px, y: py, vx, vy, alert: !!alert, locked: !!locked });
        }
        return out;
      },
      framesGood: () => x.sim_framesGood() >>> 0,
      framesBad: () => x.sim_framesBad() >>> 0,
      lost: () => x.sim_lost() >>> 0,
    };
  }

  // ---- LD2450 output: 30 bytes, three slots ----------------------------------
  const signMag = (v) => { v = Math.round(v); return v >= 0 ? v + 0x8000 : -v; };
  function encodeFrame(slots) {
    const b = new Uint8Array(30), d = new DataView(b.buffer);
    b.set([0xaa, 0xff, 0x03, 0x00]);
    slots.forEach((t, i) => {
      if (!t) return;
      const o = 4 + i * 8;
      d.setUint16(o, signMag(t.x), true);
      d.setUint16(o + 2, signMag(t.y), true);
      d.setUint16(o + 4, signMag(t.v), true);
      d.setUint16(o + 6, 360, true);
    });
    b.set([0x55, 0xcc], 28);
    return b;
  }

  function random(seed) {                       // mulberry32, so runs can be repeated
    return () => {
      seed = (seed + 0x6d2b79f5) | 0;
      let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // ---- The room --------------------------------------------------------------
  const FRAME_MS = 87;                          // 11.5 frames a second, as measured
  const STILL_MS = 2500;                        // the sensor loses people who stop moving

  class Room {
    constructor({ seed = 1, noise = 120 } = {}) {
      this.rand = random(seed);
      this.noise = noise;                       // mm per axis. An assumption, not a measurement
      this.people = [];
      this.slots = [null, null, null];
      this.raw = [null, null, null];
      this.nextFrame = FRAME_MS;
      this.time = 0;
    }
    gauss() {
      return Math.sqrt(-2 * Math.log(1 - this.rand())) * Math.cos(2 * Math.PI * this.rand());
    }
    add(path, speed = 1000) {
      const p = { x: path[0][0], y: path[0][1], vx: 0, vy: 0, path, leg: 1 % path.length, speed, still: 0, held: false, hiddenUntil: 0 };
      this.people.push(p);
      return p;
    }
    walk(p, ms) {
      if (p.held) return;
      let [tx, ty] = p.path[p.leg], dx = tx - p.x, dy = ty - p.y, d = Math.hypot(dx, dy);
      const go = (p.speed * ms) / 1000;
      if (d <= go) { p.leg = (p.leg + 1) % p.path.length; [tx, ty] = p.path[p.leg]; dx = tx - p.x; dy = ty - p.y; d = Math.hypot(dx, dy); }
      const want = d > 1 ? [(dx / d) * p.speed, (dy / d) * p.speed] : [0, 0];
      const k = Math.min(1, ms / 250);          // people turn, they don't bounce
      p.vx += (want[0] - p.vx) * k;
      p.vy += (want[1] - p.vy) * k;
      p.x += (p.vx * ms) / 1000;
      p.y += (p.vy * ms) / 1000;
    }
    visible(p) {
      const d = Math.hypot(p.x, p.y);
      return this.time >= p.hiddenUntil && p.y > 0 && d > 250 && d < 6000 && Math.abs(Math.atan2(p.x, p.y)) < Math.PI / 3 && p.still < STILL_MS;
    }
    // Advances the room. Returns the sensor's next frame when one is due, otherwise null.
    step(ms) {
      this.time += ms;
      for (const p of this.people) {
        this.walk(p, ms);
        p.still = Math.hypot(p.vx, p.vy) < 80 ? p.still + ms : 0;
      }
      if (this.time < this.nextFrame) return null;
      this.nextFrame += FRAME_MS;
      for (let i = 0; i < 3; i++) if (this.slots[i] && (!this.people.includes(this.slots[i]) || !this.visible(this.slots[i]))) this.slots[i] = null;
      for (const p of this.people) {
        if (!this.visible(p) || this.slots.includes(p)) continue;
        const free = this.slots.indexOf(null);
        if (free >= 0) this.slots[free] = p;
      }
      this.raw = this.slots.map((p) => p && {
        x: p.x + this.gauss() * this.noise,
        y: Math.max(1, p.y + this.gauss() * this.noise),
        v: (p.x * p.vx + p.y * p.vy) / Math.hypot(p.x, p.y) / 10,   // cm/s, + = moving away
      });
      return encodeFrame(this.raw);
    }
  }

  const api = { load, Room, encodeFrame, random, FRAME_MS };
  if (typeof module !== "undefined") module.exports = api; else root.Radar = api;
})(typeof self !== "undefined" ? self : this);
