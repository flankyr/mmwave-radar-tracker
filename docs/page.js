// The demo page: draws the room, feeds the firmware and shows what it does.
(async function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const svg = (name, attrs, parent) => {
    const e = document.createElementNS("http://www.w3.org/2000/svg", name);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.append(e);
    return e;
  };
  const say = (t) => { $("said").textContent = t; };

  let sim;
  try {
    const res = await fetch("radar.wasm");
    if (!res.ok) throw new Error(res.status);
    sim = await Radar.load(await res.arrayBuffer());
  } catch (e) {
    say("The firmware didn't load. Check your connection and reload the page.");
    return;
  }

  // ---- Room ------------------------------------------------------------------
  const room = new Radar.Room({ seed: 11 });
  room.add([[-2500, 4100], [-700, 1900], [500, 3000], [-1500, 4900]], 850);
  room.add([[2400, 3300], [1100, 4900], [2900, 4400]], 700);

  const plan = $("plan");
  const arc = (r) => { const s = r * Math.sin(Math.PI / 3), c = r * Math.cos(Math.PI / 3); return `M${-s} ${-c}A${r} ${r} 0 0 1 ${s} ${-c}`; };
  svg("path", { class: "fan", d: arc(6000) + "L0 0Z" }, plan);
  for (let r = 1000; r < 6000; r += 1000) svg("path", { class: "ring", d: arc(r) }, plan);
  svg("rect", { class: "unit", x: -260, y: 20, width: 520, height: 150, rx: 40 }, plan);
  svg("text", { x: 0, y: 520 }, plan).textContent = "Sensor unit";
  const readings = svg("g", { class: "readings" }, plan), trackLines = svg("g", { class: "tracks" }, plan);
  const figures = room.people.map((p, i) => {
    const g = svg("g", { class: "person", tabindex: 0, role: "button", "aria-label": `Person ${i + 1}. Drag, or use the arrow keys` }, plan);
    svg("circle", { class: "grip", r: 620 }, g);
    svg("circle", { class: "body", r: 210 }, g);
    svg("text", { y: 88 }, g).textContent = i + 1;
    const at = (e) => { const m = plan.getScreenCTM().inverse(); const q = new DOMPoint(e.clientX, e.clientY).matrixTransform(m); return [q.x, -q.y]; };
    g.addEventListener("pointerdown", (e) => { g.setPointerCapture(e.pointerId); p.held = true; p.goal = at(e); e.preventDefault(); });
    g.addEventListener("pointermove", (e) => { if (p.held && p.goal) p.goal = at(e); });
    const drop = () => { p.held = false; p.goal = null; };
    g.addEventListener("pointerup", drop);
    g.addEventListener("pointercancel", drop);
    g.addEventListener("keydown", (e) => {
      const d = { ArrowLeft: [-400, 0], ArrowRight: [400, 0], ArrowUp: [0, 400], ArrowDown: [0, -400] }[e.key];
      if (!d) return;
      e.preventDefault();
      p.held = true;
      const from = p.goal || [p.x, p.y];
      p.goal = [from[0] + d[0], from[1] + d[1]];
    });
    g.addEventListener("blur", drop);
    return g;
  });
  // A held person walks towards the pointer, no faster than a run.
  function follow(ms) {
    for (const p of room.people) {
      if (!p.goal) continue;
      const gx = Math.max(-5200, Math.min(5200, p.goal[0])), gy = Math.max(150, Math.min(5900, p.goal[1]));
      const dx = gx - p.x, dy = gy - p.y, d = Math.hypot(dx, dy), v = Math.min(3500, d * 6), k = Math.min(1, ms / 60);
      p.vx += ((d ? dx / d : 0) * v - p.vx) * k;
      p.vy += ((d ? dy / d : 0) * v - p.vy) * k;
      p.x += (p.vx * ms) / 1000;
      p.y += (p.vy * ms) / 1000;
    }
  }

  // ---- Readings, tracks and error ------------------------------------------------
  const KEEP_MS = 3000, AVERAGE_MS = 5000;
  const past = [], samples = [];
  let lastRead = [null, null, null];
  function record() {
    const tracks = sim.tracks(), now = room.time;
    past.push({ now, raw: room.raw.slice(), tracks });
    while (past[0].now < now - KEEP_MS) past.shift();
    room.slots.forEach((p, i) => {
      const r = room.raw[i], t = tracks[i], q = lastRead[i];
      lastRead[i] = r && { x: r.x, y: r.y, now, p };
      if (!p || !r || t.state !== "live" || !q || q.p !== p) return;
      const dt = (now - q.now) / 1000;
      samples.push({ now, e: [
        (r.x - p.x) ** 2 + (r.y - p.y) ** 2, (t.x - p.x) ** 2 + (t.y - p.y) ** 2,
        ((r.x - q.x) / dt - p.vx) ** 2 + ((r.y - q.y) / dt - p.vy) ** 2, (t.vx - p.vx) ** 2 + (t.vy - p.vy) ** 2] });
    });
    while (samples.length && samples[0].now < now - AVERAGE_MS) samples.shift();
  }
  function drawTracks() {
    const dots = [], lines = [];
    for (const f of past) f.raw.forEach((r, i) => { if (r) dots.push(`<circle cx="${r.x | 0}" cy="${-r.y | 0}" r="52" class="s${i}"/>`); });
    const now = past.length ? past[past.length - 1].tracks : [];
    now.forEach((t, i) => {
      if (t.state === "none") return;
      let d = "", pen = "M";
      for (const f of past) { const q = f.tracks.find((k) => k.id === t.id && k.state === "live"); if (q) { d += `${pen}${q.x | 0} ${-q.y | 0}`; pen = "L"; } }
      if (d) lines.push(`<path d="${d}" class="s${i}"/>`);
      if (t.state === "live" && Math.hypot(t.vx, t.vy) > 200) {
        const a = (Math.atan2(-t.vy, t.vx) * 180) / Math.PI, x = t.x + t.vx, y = -(t.y + t.vy);
        lines.push(`<path d="M${t.x | 0} ${-t.y | 0}L${x | 0} ${y | 0}" class="s${i} speed"/><path d="M-170 -110L30 0L-170 110" class="s${i}" transform="translate(${x | 0} ${y | 0}) rotate(${a | 0})"/>`);
      }
    });
    readings.innerHTML = dots.join("");
    trackLines.innerHTML = lines.join("");
  }
  let shownAt = -1e9;
  function showError() {
    if (room.time - shownAt < 500) return;
    shownAt = room.time;
    const rms = (k) => (samples.length ? Math.sqrt(samples.reduce((a, s) => a + s.e[k], 0) / samples.length) : NaN);
    const put = (id, v, digits, unit) => { $(id).textContent = isNaN(v) ? "–" : v.toFixed(digits) + unit; };
    put("pos-raw", rms(0), 0, " mm"); put("pos-kf", rms(1), 0, " mm");
    put("vel-raw", rms(2) / 1000, 2, " m/s"); put("vel-kf", rms(3) / 1000, 2, " m/s");
  }

  // ---- Bytes -----------------------------------------------------------------
  const hex = (b) => b.toString(16).toUpperCase().padStart(2, "0");
  function showBytes(el, bytes, slotOf, gone = -1) {
    el.innerHTML = Array.from(bytes, (b, i) => {
      const s = slotOf(i), c = [s >= 0 ? "s" + s : "", i === gone ? "gone" : ""].join(" ").trim();
      return c ? `<span class="${c}">${hex(b)}</span>` : hex(b);
    }).join(" ");
  }
  const uartSlot = (i) => (i >= 4 && i < 28 ? (i - 4) >> 3 : -1);
  const packetSlot = (i) => (i >= 4 ? Math.floor((i - 4) / 6) : -1);

  let loseByte = false, radarOn = true, holdBytes = 0;
  function onFrame(bytes) {
    if (!radarOn) return;
    let gone = -1;
    if (loseByte) { gone = 9; loseByte = false; holdBytes = 14; }
    sim.uart(gone < 0 ? bytes : bytes.filter((_, i) => i !== gone));
    if (gone >= 0 || holdBytes-- <= 0) showBytes($("uart"), bytes, uartSlot, gone);
  }

  // ---- Screen, LED, sound ----------------------------------------------------
  const ctx = $("screen").getContext("2d");
  let audio = null, osc, gain;
  function draw() {
    ctx.putImageData(new ImageData(sim.pixels().slice(), 320, 240), 0, 0);
    const [r, g, b] = sim.led().map((v) => Math.round(255 * Math.pow(v / 255, 0.45)));
    $("led").style.background = `rgb(${r} ${g} ${b})`;
    room.people.forEach((p, i) => {
      figures[i].setAttribute("transform", `translate(${p.x} ${-p.y})`);
      figures[i].classList.toggle("unseen", !radarOn || !room.slots.includes(p));
    });
    if (audio) { const hz = sim.tone(); if (hz) osc.frequency.value = hz; gain.gain.setTargetAtTime(hz ? 0.05 : 0, audio.currentTime, 0.003); }
  }
  const screenXY = (e) => { const r = $("screen").getBoundingClientRect(); return [Math.max(0, Math.min(319, ((e.clientX - r.left) / r.width) * 320)) | 0, Math.max(0, Math.min(239, ((e.clientY - r.top) / r.height) * 240)) | 0]; };
  let touching = false, touchMs = 0;
  $("screen").addEventListener("pointerdown", (e) => { $("screen").setPointerCapture(e.pointerId); touching = true; touchMs = 40; sim.touch(true, ...screenXY(e)); });
  $("screen").addEventListener("pointermove", (e) => { if (touching) sim.touch(true, ...screenXY(e)); });
  for (const t of ["pointerup", "pointercancel"]) $("screen").addEventListener(t, () => { touching = false; });

  // ---- Serial ----------------------------------------------------------------
  const text = ["", ""];
  function logs() {
    for (const u of [0, 1]) {
      const add = sim.log(u);
      if (!add) continue;
      text[u] = (text[u] + add).slice(-6000);
      const el = $("log" + u), end = el.scrollTop + el.clientHeight > el.scrollHeight - 30;
      el.textContent = text[u];
      if (end) el.scrollTop = el.scrollHeight;
    }
  }

  // ---- Controls --------------------------------------------------------------
  $("hide").addEventListener("click", () => {
    const slot = room.slots.findIndex((p) => p === room.people[0]);
    const before = slot >= 0 ? sim.tracks()[slot] : null;
    if (!before || before.state !== "live") { say("The sensor can't see person 1 at the moment."); return; }
    const name = (id) => "T" + String(id).padStart(2, "0");
    room.people[0].hiddenUntil = room.time + 1200;
    say(`Person 1 is hidden. The handheld keeps predicting where ${name(before.id)} should be.`);
    later(1900, () => {
      const back = room.slots.indexOf(room.people[0]), t = back >= 0 ? sim.tracks()[back] : null;
      if (!t || t.state !== "live") say("Person 1 is out of the sensor's view.");
      else say(t.id === before.id ? `Person 1 is back, and is still ${name(t.id)}.` : `Person 1 came back too far from the prediction, and is now ${name(t.id)}.`);
    });
  });
  const press = (el, on) => el.setAttribute("aria-pressed", on);
  const after = [];
  const later = (ms, fn) => after.push({ at: room.time + ms, fn });
  $("byte").addEventListener("click", () => {
    if (!radarOn) { say("The sensor unit is off."); return; }
    const good = sim.framesGood(), bad = sim.framesBad();
    loseByte = true;
    later(700, () => say(`One byte lost. The parser rejected ${sim.framesBad() - bad} frame and has decoded ${sim.framesGood() - good} since.`));
  });
  $("drop").addEventListener("click", () => {
    if (!radarOn) { say("The sensor unit is off."); return; }
    sim.dropNextPacket();
    later(300, () => say(`The handheld saw a gap in the sequence numbers. Packets lost so far: ${sim.lost()}.`));
  });
  $("power").addEventListener("click", () => {
    radarOn = !radarOn;
    sim.radarPower(radarOn);
    press($("power"), !radarOn);
    if (!radarOn) { $("uart").textContent = "No data"; $("packet").textContent = "No data"; }
    say(radarOn ? "The link is back." : "After 500 ms without a packet, the handheld stops trusting its tracks.");
  });
  $("sound").addEventListener("click", async () => {
    if (audio) { audio.close(); audio = null; press($("sound"), false); return; }
    audio = new AudioContext();
    osc = audio.createOscillator(); gain = audio.createGain();
    osc.type = "square"; gain.gain.value = 0;
    osc.connect(gain).connect(audio.destination); osc.start();
    press($("sound"), true);
    say("Pings speed up and rise in pitch as the nearest person gets closer.");
  });
  let paused = false;
  const setPaused = (on) => { paused = on; press($("pause"), on); if (on && audio) gain.gain.value = 0; };
  $("pause").addEventListener("click", () => setPaused(!paused));

  // ---- Clock -------------------------------------------------------------------
  let packets = 0;
  function advance(ms) {
    for (let t = 0; t < ms; t += 4) {
      follow(4);
      const f = room.step(4);
      if (f) onFrame(f);
      if (!touching && touchMs <= 0) sim.touch(false); else touchMs -= 4;
      sim.step(4);
      if (f) record();
    }
    while (after.length && after[0].at <= room.time) after.shift().fn();
    if (sim.packets() !== packets) { packets = sim.packets(); showBytes($("packet"), sim.packet(), packetSlot); }
    draw();
    drawTracks();
    showError();
    logs();
  }
  advance(2600);
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) setPaused(true);

  if (location.hash === "#manual") { window.demo = { advance, room }; return; }   // used to record the README clip
  let last = performance.now(), owed = 0;
  requestAnimationFrame(function tick(now) {
    owed = Math.min(100, owed + now - last);
    last = now;
    const ms = Math.floor(owed / 4) * 4;
    if (!paused && ms) advance(ms);
    owed -= ms;
    requestAnimationFrame(tick);
  });
})();
