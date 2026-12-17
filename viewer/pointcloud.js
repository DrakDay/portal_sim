// Minimal orbit point-cloud renderer on a 2D canvas (no external libraries). World axes: +X along track, +Y left, +Z up.
// Used by the PiP 3D cart-frame cloud and the Sensors page detail view.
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
    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw), cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    const f = [-cp * cy, -cp * sy, -sp], r = [-sy, cy, 0];
    const u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]];
    const eye = [this.target[0] - f[0] * this.dist, this.target[1] - f[1] * this.dist, this.target[2] - f[2] * this.dist];
    const focal = 0.9 * H;
    const project = (x, y, z) => {
      const px = x - eye[0], py = y - eye[1], pz = z - eye[2];
      const zc = px * f[0] + py * f[1] + pz * f[2];
      if (zc < 0.05) return null;
      return [W / 2 + focal * (px * r[0] + py * r[1] + pz * r[2]) / zc,
              H / 2 - focal * (px * u[0] + py * u[1] + pz * u[2]) / zc];
    };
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
      const [x0, y0, z0] = this.bbox.min, [x1, y1, z1] = this.bbox.max;
      const cs = [[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]].map(p => project(p[0], p[1], p[2]));
      if (!cs.some(p => !p)) {
        ctx.save();
        ctx.strokeStyle = this.bbox.color || '#facc15';
        ctx.globalAlpha = 0.65;
        ctx.lineWidth = 1;
        for (const [a, b] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]) {
          ctx.beginPath(); ctx.moveTo(cs[a][0], cs[a][1]); ctx.lineTo(cs[b][0], cs[b][1]); ctx.stroke();
        }
        ctx.restore();
      }
    }
  }
}
function b64ToU8(b64) {
  if (!b64) return new Uint8Array(0);
  const bin = atob(b64), u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return u8;
}
function b64ToF32(b64) {
  if (!b64) return new Float32Array(0);
  const bin = atob(b64), buf = new ArrayBuffer(bin.length), u8 = new Uint8Array(buf);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Float32Array(buf);
}
function b64ToU16(b64) {
  if (!b64) return new Uint16Array(0);
  const bin = atob(b64), buf = new ArrayBuffer(bin.length), u8 = new Uint8Array(buf);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Uint16Array(buf);
}
function f16BitsToNumber(bits) {
  const sign = (bits & 0x8000) ? -1 : 1;
  const exp = (bits >> 10) & 0x1f;
  const frac = bits & 0x03ff;
  if (exp === 0) return frac === 0 ? sign * 0 : sign * Math.pow(2, -14) * (frac / 1024);
  if (exp === 31) return frac === 0 ? sign * Infinity : NaN;
  return sign * Math.pow(2, exp - 15) * (1 + frac / 1024);
}
function b64ToF16(b64) {
  if (!b64) return new Float32Array(0);
  const u8 = b64ToU8(b64);
  const n = Math.floor(u8.length / 2);
  const out = new Float32Array(n);
  for (let i = 0; i < n; i++) {
    out[i] = f16BitsToNumber(u8[2 * i] | (u8[2 * i + 1] << 8));
  }
  return out;
}
