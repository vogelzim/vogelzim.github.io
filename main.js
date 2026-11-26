'use strict';

const $ = (id) => document.getElementById(id);
const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)').matches;
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const COLORS = {
  green: css('--green'), amber: css('--amber'), muted: css('--muted'),
  line: css('--line'), line2: css('--line2'), ink: css('--ink'),
};

// ---------------------------------------------------------------------------
// Scroll reveal + count-up numbers
// ---------------------------------------------------------------------------
function countUp(el) {
  const to = Number(el.dataset.to), unit = el.dataset.unit || '';
  if (reduceMotion) { el.textContent = to + unit; return; }
  const t0 = performance.now(), dur = 1100;
  const step = (t) => {
    const p = Math.min(1, (t - t0) / dur), e = 1 - Math.pow(1 - p, 3);
    el.textContent = Math.round(to * e) + unit;
    if (p < 1) requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}

const io = new IntersectionObserver((entries) => {
  for (const e of entries) {
    if (!e.isIntersecting) continue;
    e.target.classList.add('in');
    e.target.querySelectorAll('[data-to]').forEach(countUp);
    io.unobserve(e.target);
  }
}, { threshold: 0.1 });
document.querySelectorAll('.reveal').forEach((el) => io.observe(el));

// Copy email
$('copy')?.addEventListener('click', async (ev) => {
  try {
    await navigator.clipboard.writeText('ardaalici30@gmail.com');
    ev.target.textContent = 'copied ✓';
    setTimeout(() => (ev.target.textContent = 'copy'), 1500);
  } catch { /* clipboard blocked */ }
});

// ---------------------------------------------------------------------------
// CAN encoding (same layout as firmware/components/can_msg)
// ---------------------------------------------------------------------------
const CAN_ID = 0x100, PERIOD_MS = 10, TIMEOUT_MS = 100, FAILSAFE_DDEG = 900;

function crc8j1850(bytes) {                 // poly 0x1D, init 0xFF, final XOR 0xFF
  let crc = 0xff;
  for (const b of bytes) {
    crc ^= b;
    for (let i = 0; i < 8; i++) crc = crc & 0x80 ? ((crc << 1) ^ 0x1d) & 0xff : (crc << 1) & 0xff;
  }
  return crc ^ 0xff;
}

function encodeAngle(ddeg, counter) {
  const b0 = ddeg & 0xff, b1 = ddeg >> 8, b2 = (counter & 0x0f) | (1 << 4);
  return [b0, b1, b2, crc8j1850([CAN_ID & 0xff, CAN_ID >> 8, b0, b1, b2])];
}

function crc15(bits) {                      // CAN CRC: poly 0x4599
  let crc = 0;
  for (const b of bits) {
    const nxt = b ^ ((crc >> 14) & 1);
    crc = (crc << 1) & 0x7fff;
    if (nxt) crc ^= 0x4599;
  }
  return crc;
}

// Build the bit sequence of a CAN 2.0A data frame as it appears on the wire.
function buildFrame(id, data) {
  const raw = [];
  const push = (v, n, f) => { for (let i = n - 1; i >= 0; i--) raw.push({ b: (v >> i) & 1, f }); };
  push(0, 1, 'SOF');
  push(id, 11, 'ID');
  push(0, 1, 'RTR');
  push(0, 1, 'CTRL'); push(0, 1, 'CTRL');   // IDE, r0
  push(data.length, 4, 'CTRL');            // DLC
  for (const d of data) push(d, 8, 'DATA');
  const crc = crc15(raw.map((x) => x.b));
  push(crc, 15, 'CRC');

  // Bit stuffing: after 5 equal bits insert one opposite bit (SOF .. end of CRC).
  const bits = [];
  let last = -1, run = 0, stuffed = 0;
  for (const x of raw) {
    bits.push({ ...x, stuff: false });
    if (x.b === last) run++; else { last = x.b; run = 1; }
    if (run === 5) {
      const s = 1 - last;
      bits.push({ b: s, f: x.f, stuff: true });
      stuffed++; last = s; run = 1;
    }
  }
  bits.push({ b: 1, f: 'ACK' }, { b: 0, f: 'ACK' }, { b: 1, f: 'ACK' });   // CRC delim, ACK slot, ACK delim
  for (let i = 0; i < 7; i++) bits.push({ b: 1, f: 'EOF' });
  return { bits, crc, stuffed, data };
}

const FIELD = {
  SOF:  { label: 'SOF',  color: '#6cb6ff', name: 'Start of frame' },
  ID:   { label: 'ID 0x100', color: '#3ddc97', name: 'Identifier (arbitration)' },
  RTR:  { label: 'RTR',  color: '#3ddc97', name: 'Remote request bit' },
  CTRL: { label: 'CTRL · DLC', color: '#b48cff', name: 'Control field (IDE, r0, DLC)' },
  DATA: { label: 'DATA', color: '#ffb547', name: 'Data field' },
  CRC:  { label: 'CRC-15', color: '#ff6b6b', name: 'CRC field' },
  ACK:  { label: 'ACK', color: '#6cb6ff', name: 'CRC delimiter / ACK slot / ACK delimiter' },
  EOF:  { label: 'EOF', color: '#8a96a3', name: 'End of frame' },
};

const hex = (n, w = 2) => n.toString(16).toUpperCase().padStart(w, '0');

// ---------------------------------------------------------------------------
// Simulation: sensor ECU -> bus -> actuator ECU
// ---------------------------------------------------------------------------
const pot = $('pot'), potval = $('potval'), log = $('log'), horn = $('horn');
const ui = { st: $('st'), ang: $('ang'), crc: $('crc'), tmo: $('tmo'), fcount: $('fcount') };

const sensor = { plugged: true, counter: 0, corruptNext: false, lastData: encodeAngle(900, 0) };
const act = { state: 'INIT', ddeg: null, lastValid: 0, lastCounter: null, crcErr: 0, timeouts: 0, frames: 0 };
let servoDeg = 90, lastLog = 0;

function addLog(text, bad) {
  const li = document.createElement('li');
  if (bad) li.className = 'bad';
  li.textContent = text;
  log.prepend(li);
  while (log.children.length > 7) log.lastChild.remove();
}

function actuatorReceive(data, now) {
  const [b0, b1, b2, crc] = data;
  if (crc8j1850([CAN_ID & 0xff, CAN_ID >> 8, b0, b1, b2]) !== crc) { act.crcErr++; return 'crc'; }
  const counter = b2 & 0x0f;
  if (act.lastCounter !== null && counter === act.lastCounter) return 'counter';
  act.lastCounter = counter;
  act.ddeg = b0 | (b1 << 8);
  act.lastValid = now;
  act.state = 'NORMAL';
  return 'ok';
}

function simTick() {
  const now = performance.now();
  if (sensor.plugged) {
    const data = encodeAngle(Number(pot.value), sensor.counter);
    sensor.counter = (sensor.counter + 1) % 16;
    let injected = false;
    if (sensor.corruptNext) { data[0] ^= 0x40; sensor.corruptNext = false; injected = true; }
    sensor.lastData = data;
    act.frames++;
    const r = actuatorReceive(data, now);
    if (injected || now - lastLog > 140) {
      lastLog = now;
      const t = `0x100 [4] ${data.map((b) => hex(b)).join(' ')}`;
      addLog(r === 'ok' ? `${t}  ✓` : `${t}  ✗ CRC mismatch, dropped`, r !== 'ok');
    }
  }
  if (act.state === 'NORMAL' && now - act.lastValid > TIMEOUT_MS) {
    act.state = 'FAILSAFE'; act.timeouts++; act.ddeg = FAILSAFE_DDEG; act.lastCounter = null;
    addLog(`!! no valid frame for ${TIMEOUT_MS} ms → FAILSAFE`, true);
  }
}

function uiTick() {
  const target = act.ddeg === null ? 90 : act.ddeg / 10;
  servoDeg += (target - servoDeg) * 0.18;   // a servo moves, it doesn't jump
  horn.setAttribute('transform', `rotate(${(servoDeg - 90).toFixed(2)} 100 120)`);
  ui.st.textContent = act.state;
  ui.st.className = act.state.toLowerCase();
  ui.ang.textContent = act.ddeg === null ? '—' : `${(act.ddeg / 10).toFixed(1)}°`;
  ui.crc.textContent = act.crcErr;
  ui.tmo.textContent = act.timeouts;
  ui.fcount.textContent = `${act.frames.toLocaleString('en')} frames`;
}

pot.addEventListener('input', () => (potval.textContent = `${(pot.value / 10).toFixed(1)}°`));
$('unplug').addEventListener('click', (e) => {
  sensor.plugged = !sensor.plugged;
  e.currentTarget.textContent = sensor.plugged ? '⏻ Unplug sensor' : '⏻ Plug sensor back in';
  e.currentTarget.classList.toggle('on', !sensor.plugged);
  addLog(sensor.plugged ? '-- sensor ECU back on the bus' : '-- sensor ECU unplugged, bus silent…', !sensor.plugged);
});
$('corrupt').addEventListener('click', () => {
  if (!sensor.plugged) { addLog('-- sensor is unplugged, nothing to corrupt', true); return; }
  sensor.corruptNext = true;
});
setInterval(simTick, PERIOD_MS);

// ---------------------------------------------------------------------------
// Canvas helpers
// ---------------------------------------------------------------------------
function fitCanvas(c) {
  const r = c.getBoundingClientRect(), d = window.devicePixelRatio || 1;
  if (c.width !== Math.round(r.width * d) || c.height !== Math.round(r.height * d)) {
    c.width = Math.round(r.width * d); c.height = Math.round(r.height * d);
  }
  const ctx = c.getContext('2d');
  ctx.setTransform(d, 0, 0, d, 0, 0);
  return { ctx, w: r.width, h: r.height };
}

// ---------------------------------------------------------------------------
// Oscilloscope: draws the current SENSOR_ANGLE frame bit by bit
// ---------------------------------------------------------------------------
const scope = { el: $('scope'), frame: null, t0: 0, hover: -1, idle: false };
const SWEEP_MS = 2000, HOLD_MS = 1300;
const read = $('scope-read'), hoverEl = $('scope-hover'), liveEl = $('scope-live');

function newScopeFrame(now) {
  scope.t0 = now;
  scope.idle = !sensor.plugged;
  scope.frame = scope.idle ? null : buildFrame(CAN_ID, sensor.lastData.slice());
  liveEl.textContent = scope.idle ? '● BUS IDLE' : '● LIVE';
  liveEl.classList.toggle('idle', scope.idle);
  if (scope.idle) {
    read.innerHTML = 'No frames: the sensor ECU is unplugged. Both lines sit at the recessive level.';
  } else {
    const f = scope.frame, d = f.data;
    const ddeg = d[0] | (d[1] << 8);
    read.innerHTML =
      `ID <b>0x100</b> · DLC <b>4</b> · DATA <b>${d.map((b) => hex(b)).join(' ')}</b>` +
      ` → angle <b>${(ddeg / 10).toFixed(1)}°</b>, counter <b>${d[2] & 15}</b>, CRC-8 <b>0x${hex(d[3])}</b>` +
      ` · CRC-15 <b>0x${hex(f.crc, 4)}</b> · <b>${f.bits.length}</b> bits incl. <b>${f.stuffed}</b> stuff bits` +
      ` = <b>${f.bits.length * 2} µs</b> on the wire`;
  }
}

function drawScope(now) {
  const { ctx, w, h } = fitCanvas(scope.el);
  ctx.clearRect(0, 0, w, h);
  const L = 46, R = w - 14;
  const yMid = 74, yHdom = 34, yLdom = 114, yBits = 140, yBand = 152, bandH = 24;

  // grid
  ctx.strokeStyle = 'rgba(255,255,255,0.05)'; ctx.lineWidth = 1;
  for (let x = L; x <= R; x += (R - L) / 12) { ctx.beginPath(); ctx.moveTo(x, 14); ctx.lineTo(x, 130); ctx.stroke(); }
  for (const y of [yHdom, yMid, yLdom]) { ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(R, y); ctx.stroke(); }
  ctx.font = '10px ui-monospace, Consolas, monospace'; ctx.fillStyle = COLORS.muted; ctx.textAlign = 'right';
  ctx.fillText('3.5V', L - 6, yHdom + 3); ctx.fillText('2.5V', L - 6, yMid + 3); ctx.fillText('1.5V', L - 6, yLdom + 3);

  const f = scope.frame;
  const n = f ? f.bits.length : 120;
  const bw = (R - L) / n;
  const elapsed = now - scope.t0;
  const p = reduceMotion ? 1 : Math.min(1, elapsed / SWEEP_MS);
  const shown = p * n;

  // traces
  const trace = (color, domY, offset) => {
    ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.shadowColor = color; ctx.shadowBlur = 8;
    ctx.beginPath();
    let prevY = null;
    for (let i = 0; i < Math.ceil(shown); i++) {
      const bit = f ? f.bits[i].b : 1;
      const y = (bit === 0 ? domY : yMid) + offset;
      const x0 = L + i * bw, x1 = L + Math.min(i + 1, shown) * bw;
      if (prevY === null) ctx.moveTo(x0, y); else ctx.lineTo(x0, y);
      ctx.lineTo(x1, y); prevY = y;
    }
    ctx.stroke(); ctx.shadowBlur = 0;
  };
  trace(COLORS.amber, yLdom, 2);
  trace(COLORS.green, yHdom, -2);

  if (f) {
    // bit values (only if wide enough) and stuff markers
    ctx.textAlign = 'center';
    for (let i = 0; i < Math.floor(shown); i++) {
      const bit = f.bits[i], cx = L + (i + 0.5) * bw;
      if (bit.stuff) {
        ctx.fillStyle = 'rgba(255,181,71,0.13)';
        ctx.fillRect(L + i * bw, 14, bw, 118);
      }
      if (bw >= 7) {
        ctx.fillStyle = bit.stuff ? COLORS.amber : 'rgba(231,234,238,0.55)';
        ctx.fillText(String(bit.b), cx, yBits);
      }
    }
    // field bands
    let start = 0;
    for (let i = 1; i <= n; i++) {
      if (i < n && f.bits[i].f === f.bits[start].f) continue;
      const fi = FIELD[f.bits[start].f];
      const x0 = L + start * bw, x1 = L + Math.min(i, shown) * bw;
      if (x1 > x0) {
        ctx.fillStyle = fi.color + '2a'; ctx.fillRect(x0 + 1, yBand, x1 - x0 - 2, bandH);
        ctx.fillStyle = fi.color; ctx.fillRect(x0 + 1, yBand, x1 - x0 - 2, 2);
        const label = f.bits[start].f === 'DATA' ? `DATA ${f.data.map((b) => hex(b)).join(' ')}` : fi.label;
        ctx.font = '10.5px ui-monospace, Consolas, monospace';
        if (ctx.measureText(label).width < x1 - x0 - 6) {
          ctx.fillStyle = fi.color; ctx.textAlign = 'center';
          ctx.fillText(label, (x0 + x1) / 2, yBand + 16);
        }
      }
      start = i;
    }
    // hover column
    if (scope.hover >= 0 && scope.hover < shown) {
      ctx.fillStyle = 'rgba(255,255,255,0.08)';
      ctx.fillRect(L + scope.hover * bw, 14, bw, yBand + bandH - 14);
    }
  } else {
    ctx.fillStyle = COLORS.amber; ctx.textAlign = 'center'; ctx.font = '12px ui-monospace, Consolas, monospace';
    ctx.fillText('BUS IDLE: waiting for a dominant start-of-frame bit…', (L + R) / 2, yBand + 16);
  }

  // sweep cursor
  if (p < 1) {
    const x = L + shown * bw;
    const g = ctx.createLinearGradient(x - 40, 0, x, 0);
    g.addColorStop(0, 'rgba(61,220,151,0)'); g.addColorStop(1, 'rgba(61,220,151,0.18)');
    ctx.fillStyle = g; ctx.fillRect(x - 40, 14, 40, 118);
    ctx.fillStyle = COLORS.green; ctx.fillRect(x - 1, 14, 2, 118);
  }
  ctx.textAlign = 'left'; ctx.fillStyle = COLORS.muted; ctx.font = '10px ui-monospace, Consolas, monospace';
  ctx.fillText('0 = dominant · 1 = recessive · amber = stuff bit', L, h - 8);
}

scope.el.addEventListener('mousemove', (e) => {
  const r = scope.el.getBoundingClientRect();
  const L = 46, R = r.width - 14, f = scope.frame;
  if (!f) return;
  const i = Math.floor((e.clientX - r.left - L) / ((R - L) / f.bits.length));
  if (i < 0 || i >= f.bits.length) { scope.hover = -1; return; }
  scope.hover = i;
  const b = f.bits[i];
  hoverEl.textContent = `bit ${i} · ${FIELD[b.f].name} · ${b.b} (${b.b ? 'recessive' : 'dominant'})` +
    (b.stuff ? ' · STUFF BIT: inserted after five equal bits so receivers stay in sync' : '');
});
scope.el.addEventListener('mouseleave', () => {
  scope.hover = -1;
  hoverEl.textContent = 'Hover over the trace to inspect single bits.';
});

// ---------------------------------------------------------------------------
// Live plot: pot command vs. servo position
// ---------------------------------------------------------------------------
const plot = { el: $('plot'), hist: [], last: 0 };
const PLOT_SPAN_MS = 6000, PLOT_STEP_MS = 40;

function drawPlot(now) {
  if (now - plot.last >= PLOT_STEP_MS) {
    plot.last = now;
    plot.hist.push({ t: now, pot: sensor.plugged ? pot.value / 10 : null, servo: servoDeg, fs: act.state === 'FAILSAFE' });
    while (plot.hist.length && now - plot.hist[0].t > PLOT_SPAN_MS) plot.hist.shift();
  }
  const { ctx, w, h } = fitCanvas(plot.el);
  ctx.clearRect(0, 0, w, h);
  const L = 34, R = w - 8, T = 10, B = h - 12;
  const X = (t) => R - ((now - t) / PLOT_SPAN_MS) * (R - L);
  const Y = (deg) => B - (deg / 180) * (B - T);

  ctx.font = '10px ui-monospace, Consolas, monospace'; ctx.textAlign = 'right';
  for (const d of [0, 90, 180]) {
    ctx.strokeStyle = 'rgba(255,255,255,0.06)'; ctx.beginPath(); ctx.moveTo(L, Y(d)); ctx.lineTo(R, Y(d)); ctx.stroke();
    ctx.fillStyle = COLORS.muted; ctx.fillText(d + '°', L - 5, Y(d) + 3);
  }
  const H = plot.hist;
  for (let i = 1; i < H.length; i++) {
    if (H[i].fs) { ctx.fillStyle = 'rgba(255,181,71,0.16)'; ctx.fillRect(X(H[i - 1].t), T, X(H[i].t) - X(H[i - 1].t) + 0.5, B - T); }
  }
  ctx.setLineDash([4, 3]); ctx.strokeStyle = COLORS.muted; ctx.lineWidth = 1.5; ctx.beginPath();
  let pen = false;
  for (const s of H) {
    if (s.pot === null) { pen = false; continue; }
    if (!pen) { ctx.moveTo(X(s.t), Y(s.pot)); pen = true; } else ctx.lineTo(X(s.t), Y(s.pot));
  }
  ctx.stroke(); ctx.setLineDash([]);
  ctx.strokeStyle = COLORS.green; ctx.lineWidth = 2; ctx.shadowColor = COLORS.green; ctx.shadowBlur = 6; ctx.beginPath();
  H.forEach((s, i) => (i ? ctx.lineTo(X(s.t), Y(s.servo)) : ctx.moveTo(X(s.t), Y(s.servo))));
  ctx.stroke(); ctx.shadowBlur = 0;
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------
newScopeFrame(performance.now());
function frame(now) {
  if (now - scope.t0 > SWEEP_MS + HOLD_MS || (scope.idle && sensor.plugged) || (!scope.idle && !sensor.plugged && now - scope.t0 > SWEEP_MS)) {
    newScopeFrame(now);
  }
  drawScope(now);
  drawPlot(now);
  uiTick();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
