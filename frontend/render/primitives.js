// Drawing pieces shared by every canvas in the viewer: the box a bounding box is, the label a marker
// carries, the polyline a ring becomes.
//
// Split out of render/stage3d.js in Commit 5.2 (2026-12-20). The twelve edges of a box were written out
// three times (two in stage3d.js, one in render/pointcloud_view.js) and `label` lived in stage3d.js
// while the robot page called it across files -- a page that happened to load after it.
'use strict';

// The eight corners of an axis-aligned box, in the order BOX_EDGES indexes.
function boxCorners(min, max) {
  const [x0, y0, z0] = min, [x1, y1, z1] = max;
  return [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
          [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
}

// Its twelve edges as index pairs: bottom face, top face, then the four uprights.
const BOX_EDGES = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];

// Stroke a box's edges. `project` maps a world point to canvas pixels or null behind the camera;
// a box with any corner behind it is not drawn at all rather than drawn with a wrong edge.
function strokeBoxEdges(ctx, project, min, max) {
  const p = boxCorners(min, max).map(c => project(...c));
  if (p.some(q => !q)) return false;
  for (const [a, b] of BOX_EDGES) {
    ctx.beginPath(); ctx.moveTo(...p[a]); ctx.lineTo(...p[b]); ctx.stroke();
  }
  return true;
}

// Stroke a closed polyline through already-projected points. Returns false if any is behind the camera.
function strokeClosedPath(ctx, pts) {
  if (!pts.length || pts.some(p => !p)) return false;
  ctx.beginPath();
  ctx.moveTo(...pts[0]);
  for (const p of pts.slice(1)) ctx.lineTo(...p);
  ctx.closePath();
  ctx.stroke();
  return true;
}

// Fill and stroke a closed polyline in one go (a coverage ring, a blind-zone disc).
function fillClosedPath(ctx, pts) {
  if (!pts.length || pts.some(p => !p)) return false;
  ctx.beginPath();
  ctx.moveTo(...pts[0]);
  for (const p of pts.slice(1)) ctx.lineTo(...p);
  ctx.closePath();
  ctx.fill();
  return true;
}

// An arrowhead at `to`, pointing away from `from`. Used for a velocity arrow and a heading.
function fillArrowHead(ctx, from, to, len = 9, spread = 0.4) {
  const a = Math.atan2(to[1] - from[1], to[0] - from[0]);
  ctx.beginPath();
  ctx.moveTo(...to);
  ctx.lineTo(to[0] - len * Math.cos(a - spread), to[1] - len * Math.sin(a - spread));
  ctx.lineTo(to[0] - len * Math.cos(a + spread), to[1] - len * Math.sin(a + spread));
  ctx.closePath();
  ctx.fill();
}

// A boxed caption at (x, y), returning its width. Markers on the 3D stage and on the robot page's floor
// map both draw it, and the robot page used to call it across files into stage3d.js -- which works only
// because that file happens to load first.
function label(ctx, x, y, text, { fg = '#e2e8f0', bg = 'rgba(11,14,19,.86)', border = 'rgba(65,82,108,.8)', bold = false } = {}) {
  ctx.font = `${bold ? 700 : 600} 11px "JetBrains Mono", Consolas, monospace`;
  const w = ctx.measureText(text).width + 10;
  ctx.fillStyle = bg; ctx.strokeStyle = border; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.roundRect(x, y - 9, w, 18, 4); ctx.fill(); ctx.stroke();
  ctx.fillStyle = fg; ctx.fillText(text, x + 5, y + 4);
  return w;
}

// Size a canvas to its CSS box at the device pixel ratio. Returns [cssWidth, cssHeight, dpr].
// Every canvas in the viewer needs this and each one had its own copy of it.
function fitCanvas(canvas, dpr = window.devicePixelRatio || 1) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (w && h && (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr))) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  return [w, h, dpr];
}

if (typeof module !== 'undefined') module.exports = {
  boxCorners, BOX_EDGES, strokeBoxEdges, strokeClosedPath, fillClosedPath, fillArrowHead, label, fitCanvas,
};
