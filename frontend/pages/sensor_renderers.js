// Drawing one instrument's latest sample, by modality: a LiDAR scan into an orbit view, a camera frame
// into an <img>, an array's sound map into a canvas.
//
// Split out of pages/sensors_page.js in Commit 5.2 (2026-12-20). The page decides which instruments to
// show and in what layout; these put the data on the screen, and are called both from the grid of nine
// tiles and from the full-screen focus view of one.
//
// Display only. The scan previews are the gateway's decimated copies (backend/state.py scan_preview) and
// the pictures are its JPEGs; the colours come from logic/layers.js over Projection's ramps.
'use strict';

const pcViews = {};
function pcView(key, canvasEl, opts) {
  let v = pcViews[key];
  if (!v || v.c !== canvasEl) v = pcViews[key] = new PointCloudView(canvasEl, opts || { yaw: -2.3, pitch: 0.55, dist: 3.4, target: [0, 0, 0.15], gridExtent: 1.5, gridStep: 0.5 });
  const w = canvasEl.clientWidth, h = canvasEl.clientHeight;
  if (w && h && (canvasEl.width !== w || canvasEl.height !== h)) { canvasEl.width = w; canvasEl.height = h; }
  return v;
}
function drawLidarInto(view, id, mode = 'device') {
  view.layers.clear();
  const s = S.scans[id];
  if (s && s.xyz_b64) {
    const dec = decodedScan(id, s);
    view.setLayer(id, dec.xyz, Projection.hexToRgb(lidarHex(id)), S.disp ? scanColours(dec, mode, id) : null);
  }
  view.draw();
}

function setImage(img, id) {
  const f = currentFrame(id);
  const ok = Boolean(f && f.jpeg_b64);
  if (ok) { const src = 'data:image/jpeg;base64,' + f.jpeg_b64; if (img.src !== src) img.src = src; }
  img.hidden = !ok;
  return ok;
}

// The sound map as the array sees it: +X to the left for an array on the +Y side.
const soundMirrored = id => (instrument(id) || {}).side === 'left';
function drawSound(canvas, id) {
  const a = currentSound(id);
  canvas.hidden = !a || !S.disp;
  if (canvas.hidden) return false;
  if (canvas.drawn !== a) {
    canvas.drawn = a;
    canvas.width = a.nx; canvas.height = a.nz;
    const ramp = (v, lo, hi) => Projection.temperatureToRgb(v, lo, hi, S.disp.thermal.palette);
    canvas.getContext('2d').putImageData(
      new ImageData(Layers.soundMapRgba(a, S.disp.acoustic_range_db, soundMirrored(id), ramp), a.nx, a.nz), 0, 0);
  }
  return true;
}

// The block's spectrum as an SVG line; the shaded part is the band the map and the levels use.
function spectrumSvg(a) {
  const f = a.spectrum_hz, v = a.spectrum_db, w = 300, h = 90;
  const fMax = f[f.length - 1], lo = Math.min(...v), hi = Math.max(...v, lo + 1);
  const x = hz => (w * hz / fMax).toFixed(1);
  const pts = v.map((d, i) => `${x(f[i])},${(h - h * (d - lo) / (hi - lo)).toFixed(1)}`).join(' ');
  return `<svg viewBox="0 0 ${w} ${h}" style="width:100%;margin-top:8px" role="img" aria-label="频谱">` +
    `<rect x="${x(a.band_hz[0])}" y="0" width="${x(a.band_hz[1] - a.band_hz[0])}" height="${h}" fill="currentColor" opacity="0.08"></rect>` +
    `<polyline points="${pts}" fill="none" stroke="${S.disp ? S.disp.colors.acoustic : 'currentColor'}" stroke-width="1.5"></polyline></svg>` +
    `<div class="hint">频谱 0–${fmt(fMax / 1000, 0)} kHz · 每频格 ${fmt(lo, 0)}–${fmt(hi, 0)} dB（传声器处，通道平均）· 阴影 = 定位所用频段</div>`;
}

// grid mode ------------------------------------------------------------------------------------------------
function tileBodyHtml(id) {
  const inst = instrument(id) || {};
  const [cls] = sensorStateText(id);
  if (cls === 'off') return `<div class="tile-msg" data-msg="${esc(id)}"></div>`;
  if (inst.type === 'lidar') return `<canvas data-pc="${esc(id)}"></canvas>`;
  if (inst.type === 'acoustic') return `<canvas data-snd="${esc(id)}" hidden></canvas><div class="tile-msg" data-msg="${esc(id)}"></div>`;
  return `<img data-img="${esc(id)}" alt=""><div class="tile-msg" data-msg="${esc(id)}">等待画面…</div>`;
}

if (typeof module !== 'undefined') module.exports = { pcView, scanColours, drawLidarInto, setImage, drawSound, spectrumSvg, tileBodyHtml };
