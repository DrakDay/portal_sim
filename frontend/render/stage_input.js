// Pointing at the 3D stage: both of its cameras, and what a click lands on.
//
// The stage has two cameras and one set of pointer handlers. The gesture is the same and its effect
// differs, so the handlers branch on what the stage shows:
//
//   * 3D fusion view: the orbit camera is in the browser (S.orbit), so a drag redraws immediately.
//   * Simulator view, live: the Isaac presentation camera is in the simulator, so each gesture sends a
//     `camera` command and the next rendered frame shows the result.
//
// Drag = orbit around the target, right / middle / Shift drag = pan, wheel = zoom, double click = back
// to the preset.
//
// For the simulator camera one command is in flight at a time and a newer pose replaces the queued one,
// so a drag does not queue one command per mouse-move event behind a simulator that renders slower than
// the hand moves. `settle: true` on release asks for a fully converged still while time stands.
'use strict';

const FC = { inFlight: false, wanted: null, wheelTimer: null };
const freeCamLimits = () => S.cfg && S.cfg.presentation && S.cfg.presentation.free_camera;
const canFreeCam = () => mainKey() === 'sim' && !isReplay() && S.conn && Boolean(freeCamLimits());
const clampTo = (v, [lo, hi]) => Math.max(lo, Math.min(hi, v));
function ensureFreeCam() {
  if (S.freeCam) return S.freeCam;
  const c = simFrameCache.camera || presentationCamera();
  if (!c || !c.pose || !c.intrinsics) return null;
  const e = c.pose.eye, t = c.pose.target, d = [e[0] - t[0], e[1] - t[1], e[2] - t[2]], dist = Math.hypot(...d);
  if (!(dist > 0)) return null;
  S.freeCam = { target: [...t], dist, yaw: Math.atan2(d[1], d[0]), pitch: Math.asin(d[2] / dist), focal: c.intrinsics.focal_mm };
  return S.freeCam;
}
function freeCamEye(f) {
  const cp = Math.cos(f.pitch);
  return [f.target[0] + f.dist * cp * Math.cos(f.yaw), f.target[1] + f.dist * cp * Math.sin(f.yaw), f.target[2] + f.dist * Math.sin(f.pitch)];
}
function pushFreeCam(settle) {
  const f = S.freeCam, L = freeCamLimits();
  f.dist = clampTo(f.dist, L.distance_m_range);
  f.pitch = clampTo(f.pitch, [-1.5, 1.5]);
  f.target = f.target.map((v, i) => clampTo(v, [L.bounds_min_m[i], L.bounds_max_m[i]]));
  FC.wanted = { eye: freeCamEye(f), target: [...f.target], focal_mm: f.focal, settle };
  if (!FC.inFlight) flushFreeCam();
}
async function flushFreeCam() {
  const args = FC.wanted;
  if (!args) return;
  FC.wanted = null; FC.inFlight = true; schedule('stage');
  try {
    const a = await post('/api/control', { cmd: 'camera', args });
    if (!a.ok) showAck(`View not changed: ${a.error || 'refused'}`, true);
  } catch (err) { showAck(`View not changed: ${err}`, true); }
  FC.inFlight = false;
  if (FC.wanted) flushFreeCam(); else schedule('stage');
}

// orbit / pan / zoom and click targets
let drag = null;
canvas.addEventListener('mousedown', e => {
  if (mainKey() === 'sim') {
    if (!canFreeCam() || !ensureFreeCam()) return;
    e.preventDefault();
    drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey, moved: false, sim: true };
    canvas.classList.add('dragging');
    return;
  }
  if (mainKey() !== 'cloud' || !S.orbit) return;
  drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey, moved: false };
  canvas.classList.add('dragging');
});
canvas.addEventListener('contextmenu', e => e.preventDefault());
window.addEventListener('mouseup', () => {
  if (drag && drag.sim && drag.moved && S.freeCam) pushFreeCam(true);
  drag = null; canvas.classList.remove('dragging');
});
canvas.addEventListener('dblclick', () => {
  if (mainKey() !== 'sim' || !canFreeCam()) return;
  S.freeCam = null;
  send('view', { preset: S.lastPreset || S.cfg.default_preset });
});
canvas.addEventListener('mousemove', e => {
  const r = canvas.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
  if (drag && drag.sim) {
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y, f = S.freeCam;
    if (Math.abs(dx) + Math.abs(dy) > 2) drag.moved = true;
    drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) {
      const s = f.dist * 0.0015, cy = Math.cos(f.yaw), sy = Math.sin(f.yaw);
      f.target[0] -= -sy * dx * s; f.target[1] -= cy * dx * s; f.target[2] += dy * s;   // same grab feel as the 3D fusion view
    } else {
      f.yaw -= dx * 0.006; f.pitch += dy * 0.006;
    }
    pushFreeCam(false);
    return;
  }
  if (drag) {
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 2) drag.moved = true;
    drag.x = e.clientX; drag.y = e.clientY;
    const o = S.orbit;
    if (drag.pan) {
      const s = o.dist * 0.0015, cy = Math.cos(o.yaw), sy = Math.sin(o.yaw);
      o.target[0] -= -sy * dx * s; o.target[1] -= cy * dx * s; o.target[2] += dy * s;
      S.followCart = false;
    } else {
      o.yaw -= dx * 0.008; o.pitch = Math.max(-1.45, Math.min(1.45, o.pitch + dy * 0.008));
    }
    S.preset = null;
    schedule('stage');
    return;
  }
  const hit = S.hits.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  showTip(e, hit ? esc(hit.tip).replace(/\n+/g, '<br>') : '');
  canvas.style.cursor = hit ? 'pointer' : '';
});
canvas.addEventListener('mouseleave', e => showTip(e, ''));
canvas.addEventListener('click', e => {
  if (drag && drag.moved) return;
  const r = canvas.getBoundingClientRect();
  const hit = S.hits.find(t => Math.hypot(e.clientX - r.left - t.x, e.clientY - r.top - t.y) <= t.r);
  if (hit) hit.act();
});
canvas.addEventListener('wheel', e => {
  if (mainKey() === 'sim') {
    if (!canFreeCam() || !ensureFreeCam()) return;
    e.preventDefault();
    S.freeCam.dist *= Math.exp(e.deltaY * 0.001);
    pushFreeCam(false);
    clearTimeout(FC.wheelTimer);                           // converged still once the wheel stops
    FC.wheelTimer = setTimeout(() => { if (S.freeCam) pushFreeCam(true); }, 300);
    return;
  }
  if (mainKey() !== 'cloud' || !S.orbit) return;
  e.preventDefault();
  S.orbit.dist = Math.max(0.5, Math.min(12, S.orbit.dist * Math.exp(e.deltaY * 0.001)));
  S.preset = null;
  schedule('stage');
}, { passive: false });
window.addEventListener('resize', () => schedule('stage', 'feeds', 'page'));

// The temperature under the pointer while a thermal camera is the large picture.
$('stage-pic').addEventListener('mousemove', e => {
  const key = mainKey(), f = feedKind(key) === 'thermal' ? currentFrame(key) : null, r = $('stage-pic').getBoundingClientRect();
  const x = e.clientX - r.left, y = e.clientY - r.top;
  const hit = f && FusionLogic.imageCursorToNorm(x, y, r.width, r.height, f.width, f.height);
  S.cursor = hit ? { ...hit, x, y } : null;
  renderReadout();
});
$('stage-pic').addEventListener('mouseleave', () => { S.cursor = null; renderReadout(); });

if (typeof module !== 'undefined') module.exports = { canFreeCam, ensureFreeCam, pushFreeCam, freeCamEye };
