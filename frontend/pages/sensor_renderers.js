// Drawing one instrument's latest sample, by modality: a LiDAR scan into an orbit view, a camera frame
// into an <img>.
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

// grid mode ------------------------------------------------------------------------------------------------
function tileBodyHtml(id) {
  const inst = instrument(id) || {};
  const [cls] = sensorStateText(id);
  if (cls === 'off') return `<div class="tile-msg" data-msg="${esc(id)}"></div>`;
  if (inst.type === 'lidar') return `<canvas data-pc="${esc(id)}"></canvas>`;
  return `<img data-img="${esc(id)}" alt=""><div class="tile-msg" data-msg="${esc(id)}">等待画面…</div>`;
}

if (typeof module !== 'undefined') module.exports = { pcView, scanColours, drawLidarInto, setImage, tileBodyHtml };
