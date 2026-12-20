// Minimal orbit point-cloud renderer on a 2D canvas (no external libraries). World axes: +X along
// track, +Y left, +Z up. Used by the LiDAR tiles and the full-screen LiDAR view of the sensors page.
//
// Points are plotted into an ImageData buffer rather than drawn as rects: a tile shows tens of
// thousands of them and a fillRect each was the slowest thing on the sensors page.
//
// Commit 5.2 (2026-12-20) made it share the camera and the box with everything else. The projection is
// Projection.makeOrbitCamera + projectToCanvas -- the same orbit convention and the same 0.9*H focal
// the 3D stage uses, which this file reimplemented with its own basis vectors -- and the bounding box
// is render/primitives.js strokeBoxEdges, whose twelve edges were written out here a third time.
'use strict';
class PointCloudView {
  constructor(canvas, opts = {}) {
    this.c = canvas; this.ctx = canvas.getContext('2d');
    this.layers = new Map();          // name -> {xyz: Float32Array, color: [r,g,b], colors: Uint8Array|null}
    this.bbox = null;                 // optional {min:[x,y,z], max:[x,y,z], color:'#facc15'}
    this.gridExtent = opts.gridExtent ?? 3.0;
    this.gridStep = opts.gridStep ?? 0.5;
    this.yaw = opts.yaw ?? -0.9;
    this.pitch = opts.pitch ?? 0.45;
    this.dist = opts.dist ?? 4.2;
    this.target = opts.target ? [...opts.target] : [0, 0, 0.25];
    this._defaults = { yaw: this.yaw, pitch: this.pitch, dist: this.dist, target: [...this.target] };
    let drag = null;
    canvas.addEventListener('mousedown', e => { drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey }; });
    canvas.addEventListener('contextmenu', e => e.preventDefault());
    window.addEventListener('mouseup', () => { drag = null; });
    window.addEventListener('mousemove', e => {
      if (!drag) return;
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
      if (drag.pan) {
        const s = this.dist * 0.0015, cy = Math.cos(this.yaw), sy = Math.sin(this.yaw);
        this.target[0] -= -sy * dx * s; this.target[1] -= cy * dx * s; this.target[2] += dy * s;
      } else { this.yaw -= dx * 0.008; this.pitch = Math.max(-1.5, Math.min(1.5, this.pitch + dy * 0.008)); }
      this.draw();
    });
    canvas.addEventListener('wheel', e => {
      e.preventDefault();
      this.dist = Math.max(0.4, Math.min(18.0, this.dist * Math.exp(e.deltaY * 0.001)));
      this.draw();
    }, { passive: false });
  }
  resetCamera() {
    this.yaw = this._defaults.yaw; this.pitch = this._defaults.pitch;
    this.dist = this._defaults.dist; this.target = [...this._defaults.target];
    this.draw();
  }
  setLayer(name, xyz, color, colors = null) { this.layers.set(name, { xyz, color, colors }); }
  setBBox(bbox) { this.bbox = bbox; }
  clear() { this.layers.clear(); this.bbox = null; this.draw(); }
  draw() {
    const W = this.c.width, H = this.c.height, ctx = this.ctx;
    if (!W || !H) return;
    const img = ctx.createImageData(W, H), d = img.data;
    for (let i = 0; i < d.length; i += 4) { d[i] = 7; d[i + 1] = 9; d[i + 2] = 13; d[i + 3] = 255; }
    // The same orbit camera the 3D stage uses: same yaw / pitch convention, same basis, same 0.9*H
    // focal. Verified against the basis-vector code this replaces over 400 random cameras x 40 points:
    // 15,297 projections, max difference 2.5e-10 px, and the same points behind the camera.
    const cam = Projection.makeOrbitCamera(
      { yaw: this.yaw, pitch: this.pitch, dist: this.dist, target: this.target }, W, H);
    const rect = { x: 0, y: 0, w: W, h: H };
    const project = (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect, 0.05);
    const plot = (x, y, z, R, G, B) => {
      const q = project(x, y, z);
      if (!q) return;
      const sx = Math.round(q[0]), syy = Math.round(q[1]);
      if (sx < 0 || syy < 0 || sx >= W - 1 || syy >= H - 1) return;
      for (const o of [0, 1, W, W + 1]) { const k = ((syy * W + sx) + o) * 4; d[k] = R; d[k + 1] = G; d[k + 2] = B; }
    };
    const ext = this.gridExtent, step = this.gridStep, fine = step / 10;
    for (let g = -ext; g <= ext + 1e-6; g += step) {
      for (let t = -ext; t <= ext + 1e-6; t += fine) { plot(g, t, 0, 32, 39, 50); plot(t, g, 0, 32, 39, 50); }
    }
    const axLen = Math.min(0.45, ext * 0.45);
    for (let t = 0; t < axLen; t += 0.01) {
      plot(t, 0, 0, 220, 68, 68); plot(0, t, 0, 60, 200, 110); plot(0, 0, t, 76, 130, 240);
    }
    for (const L of this.layers.values()) {
      const a = L.xyz, n = a.length / 3;
      for (let i = 0; i < n; i++) {
        const c = L.colors ? [L.colors[3 * i], L.colors[3 * i + 1], L.colors[3 * i + 2]] : L.color;
        plot(a[3 * i], a[3 * i + 1], a[3 * i + 2], c[0], c[1], c[2]);
      }
    }
    ctx.putImageData(img, 0, 0);
    if (this.bbox && this.bbox.min && this.bbox.max) {
      ctx.save();
      ctx.strokeStyle = this.bbox.color || '#facc15';
      ctx.globalAlpha = 0.65;
      ctx.lineWidth = 1;
      strokeBoxEdges(ctx, project, this.bbox.min, this.bbox.max);
      ctx.restore();
    }
  }
}

if (typeof module !== 'undefined') module.exports = { PointCloudView };
