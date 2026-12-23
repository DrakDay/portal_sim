// The latest picture of anything the viewer can show, painted into an element: the simulator picture, the fused cloud, the
// room map, one of the nine instruments, one of the robot's cameras. The same key is small in a strip or large in the
// stage. A picture that is missing says why; nothing older or made up takes its place.
//
// The scan previews are the gateway's thinned copies and the pictures are its JPEGs; the colours come from logic/layers.js.
'use strict';

// The robot's cameras by stream name: { channel, photo } for the live stream and for the photographs of each head.
function ptzFeed(key) {
  const r = S.cfg && S.cfg.robot;
  if (!r || !r.ptz || !r.ptz.enabled) return null;
  for (const s of r.ptz.streams) {
    if (s.stream === key) return { channel: s.channel, photo: s.stream, live: false };
    if (s.live_stream && s.live_stream === key) return { channel: s.channel, photo: s.stream, live: true };
  }
  return null;
}
function feedKind(key) {
  if (key === 'sim' || key === 'cloud' || key === 'map') return key;
  if (ptzFeed(key)) return 'ptz';
  return (instrument(key) || {}).type;
}
function feedName(key) {
  const fixed = { sim: 'Simulator view', cloud: 'Fused cloud', map: 'Top view' }[key];
  if (fixed) return fixed;
  const ptz = ptzFeed(key);
  return ptz ? `${Labels.PTZ_LABEL[ptz.channel] || ptz.channel}${ptz.live ? '' : ' photo'}` : Labels.instrumentLabel(instrument(key));
}
// The latest frame of a robot camera. A head that has no live picture now shows its last photograph.
function ptzFrame(key) {
  const p = ptzFeed(key), current = s => { const f = S.robotFrames[s]; return f && Acq.isCurrent(S, f) && f.jpeg_b64 ? f : null; };
  return current(key) || (p.live ? current(p.photo) : null);
}
// The time of the picture on the pass clock, or null when there is none.
function feedTime(key) {
  switch (feedKind(key)) {
    case 'sim': return S.frame && Acq.isCurrent(S, S.frame) ? S.frame.sim_t : null;
    case 'cloud': return S.cloud ? S.cloud.t_end : null;
    case 'map': return simT();
    case 'ptz': { const f = ptzFrame(key); return f ? f.sim_t : null; }
    case 'lidar': return S.scans[key] ? S.scans[key].t_end : null;
    case 'acoustic': { const a = currentSound(key); return a ? a.t_end : null; }
    default: { const f = currentFrame(key); return f ? f.sim_t : null; }
  }
}
const REASONS = [[/not on the live channel/i, 'This stream is off'], [/not recorded/i, 'Not recorded']];
function reasonLabel(text) {
  for (const [re, zh] of REASONS) if (re.test(text || '')) return zh;
  return text || '';
}
// Why there is no picture.
function feedMissing(key) {
  const kind = feedKind(key);
  if (!isReplay() && !S.conn) return 'Simulator not connected';
  if (kind === 'sim' && isReplay() && S.status && S.status.presentation) return 'The simulator view was not recorded';
  if (kind === 'ptz') {
    if (isReplay() && S.status && S.status.presentation) return 'The PTZ view was not recorded';
    return S.phases.length || !isReplay() ? 'Pictures appear once the robot is sent' : 'The robot was not sent this time';
  }
  if (instrument(key)) {
    const h = health(key), [cls, text] = sensorStateText(key);
    if (cls === 'off') return reasonLabel(h && h.reason) || text;
  }
  if (simState() === 'idle') return 'Pictures appear once it starts';
  return kind === 'cloud' ? 'The cloud appears when the cart reaches the gantry' : 'Waiting for the first frame';
}

// ---------------------------------------------------------------- one LiDAR scan in a view that can be turned
function drawLidarInto(view, id, mode) {
  const c = view.c, w = c.clientWidth, h = c.clientHeight;
  if (w && h && (c.width !== w || c.height !== h)) { c.width = w; c.height = h; }
  view.layers.clear();
  const s = S.scans[id];
  if (s && s.xyz_b64) {
    const dec = decodedScan(id, s);
    view.setLayer(id, dec.xyz, Projection.hexToRgb(lidarHex(id)), scanColours(dec, mode, id));
  }
  view.draw();
}
const LIDAR_VIEW = { yaw: 0.9, pitch: 0.5, dist: 3.0, target: [0, 0, 0.1], gridExtent: 2.0, gridStep: 0.5 };

// ---------------------------------------------------------------- one array's sound map
// The map as the array sees it: +X to the left for an array on the +Y side.
const soundMirrored = id => (instrument(id) || {}).side === 'left';
function drawSound(canvas, id) {
  const a = currentSound(id);
  if (canvas.drawn === a) return;
  canvas.drawn = a;
  canvas.width = a.nx; canvas.height = a.nz;
  const ramp = (v, lo, hi) => Projection.temperatureToRgb(v, lo, hi, S.disp.thermal.palette);
  canvas.getContext('2d').putImageData(
    new ImageData(Layers.soundMapRgba(a, S.disp.acoustic_range_db, soundMirrored(id), ramp), a.nx, a.nz), 0, 0);
}
// The block's spectrum as an SVG line; the shaded part is the band the map and the levels use.
function spectrumSvg(a) {
  const f = a.spectrum_hz, v = a.spectrum_db, w = 300, h = 80;
  const fMax = f[f.length - 1], lo = Math.min(...v), hi = Math.max(...v, lo + 1);
  const x = hz => (w * hz / fMax).toFixed(1);
  const pts = v.map((d, i) => `${x(f[i])},${(h - h * (d - lo) / (hi - lo)).toFixed(1)}`).join(' ');
  return `<svg viewBox="0 0 ${w} ${h}" class="spectrum" role="img" aria-label="Spectrum">` +
    `<rect x="${x(a.band_hz[0])}" y="0" width="${x(a.band_hz[1] - a.band_hz[0])}" height="${h}" fill="var(--line2)"></rect>` +
    `<polyline points="${pts}" fill="none" stroke="var(--ink)" stroke-width="1.5"></polyline></svg>` +
    `<p class="dim small">0 to ${fmt(fMax / 1000, 0)} kHz, ${fmt(lo, 0)} to ${fmt(hi, 0)} dB. The grey part is the band used for localisation.</p>`;
}

// ---------------------------------------------------------------- painting
const jpegSrc = f => 'data:image/jpeg;base64,' + f.jpeg_b64;
function buildFeed(el, kind) {
  el.replaceChildren();
  const add = tag => { const e = document.createElement(tag); el.append(e); return e; };
  const parts = { kind, none: add('span') };
  parts.none.className = 'no';
  if (kind === 'map') { parts.body = add('div'); parts.body.className = 'fill'; }
  else parts.body = add(kind === 'cloud' || kind === 'lidar' || kind === 'acoustic' ? 'canvas' : 'img');
  if (kind === 'lidar') parts.view = new PointCloudView(parts.body, LIDAR_VIEW);
  if (parts.body.tagName === 'IMG') parts.body.alt = '';
  return parts;
}
// Paint `key` into `el`. Elements are built once per kind and updated in place: a rebuilt <img> decodes again and blinks.
function paintFeed(el, key, large = false) {
  const kind = feedKind(key);
  if (!el.feed || el.feed.kind !== kind) { el.feed = buildFeed(el, kind); el.dataset.kind = kind; }
  const { body, none, view } = el.feed;
  if (kind === 'map') { none.hidden = true; put(body, roomMapSvg(large)); return; }
  const shown = feedTime(key) !== null;
  none.hidden = shown; body.hidden = !shown;
  if (!shown) { none.textContent = feedMissing(key); return; }
  if (kind === 'lidar') drawLidarInto(view, key, large ? S.scanMode : 'device');
  else if (kind === 'acoustic') drawSound(body, key);
  else if (kind === 'cloud') drawCloudThumb(body);
  else {
    const f = kind === 'sim' ? S.frame : kind === 'ptz' ? ptzFrame(key) : currentFrame(key);
    const src = jpegSrc(f);
    if (body.src !== src) body.src = src;
  }
}
const thumbHtml = (key, on = false, act = `main:${key}`) =>
  `<button class="tn ${on ? 'on' : ''}" data-act="${esc(act)}"><span class="pic" data-feed="${esc(key)}"></span><span>${esc(feedName(key))}</span></button>`;
function paintFeeds() {
  $(`page-${S.page}`).querySelectorAll('[data-feed]').forEach(el => paintFeed(el, el.dataset.feed));
}

if (typeof module !== 'undefined') module.exports = { feedKind, feedName, feedTime, paintFeed, paintFeeds, drawLidarInto, drawSound, spectrumSvg };
