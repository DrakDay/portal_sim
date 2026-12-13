// Minimal orbit point-cloud renderer on a 2D canvas (no external libraries). World axes: +X travel, +Y left, +Z up.
'use strict';
class PointCloudView {
  constructor(canvas) {
    this.c = canvas; this.ctx = canvas.getContext('2d');
    this.layers = new Map();          // name -> {xyz: Float32Array, color: [r,g,b], colors: Uint8Array|null}
    this.yaw = -0.9; this.pitch = 0.45; this.dist = 4.2; this.target = [0, 0, 0.25];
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
    canvas.addEventListener('wheel', e => { e.preventDefault(); this.dist *= Math.exp(e.deltaY * 0.001); this.draw(); }, { passive: false });
  }
  setLayer(name, xyz, color, colors = null) { this.layers.set(name, { xyz, color, colors }); }
  clear() { this.layers.clear(); this.draw(); }
  draw() {
    const W = this.c.width, H = this.c.height, ctx = this.ctx;
    const img = ctx.createImageData(W, H), d = img.data;
    for (let i = 3; i < d.length; i += 4) d[i] = 255;
    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw), cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    // camera on a sphere around target; forward f, right r, up u
    const f = [-cp * cy, -cp * sy, -sp], r = [-sy, cy, 0];            // r = f x up (normalised)
    const u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]];   // u = r x f
    const eye = [this.target[0] - f[0] * this.dist, this.target[1] - f[1] * this.dist, this.target[2] - f[2] * this.dist];
    const focal = 0.9 * H;
    const plot = (x, y, z, R, G, B) => {
      const px = x - eye[0], py = y - eye[1], pz = z - eye[2];
      const zc = px * f[0] + py * f[1] + pz * f[2];
      if (zc < 0.05) return;
      const sx = Math.round(W / 2 + focal * (px * r[0] + py * r[1] + pz * r[2]) / zc);
      const syy = Math.round(H / 2 - focal * (px * u[0] + py * u[1] + pz * u[2]) / zc);
      if (sx < 0 || syy < 0 || sx >= W - 1 || syy >= H - 1) return;
      for (const o of [0, 1, W, W + 1]) { const k = ((syy * W + sx) + o) * 4; d[k] = R; d[k + 1] = G; d[k + 2] = B; }
    };
    // ground grid at z=0 (1 m) and axes, so scale is readable
    for (let g = -3; g <= 3; g += 0.5) for (let t = -3; t <= 3; t += 0.05) { plot(g, t, 0, 45, 50, 58); plot(t, g, 0, 45, 50, 58); }
    for (let t = 0; t < 0.5; t += 0.01) { plot(t, 0, 0, 220, 60, 60); plot(0, t, 0, 60, 200, 60); plot(0, 0, t, 70, 110, 230); }
    for (const L of this.layers.values()) {
      const a = L.xyz, n = a.length / 3;
      for (let i = 0; i < n; i++) {
        const c = L.colors ? [L.colors[3 * i], L.colors[3 * i + 1], L.colors[3 * i + 2]] : L.color;
        plot(a[3 * i], a[3 * i + 1], a[3 * i + 2], c[0], c[1], c[2]);
      }
    }
    ctx.putImageData(img, 0, 0);
  }
}
function b64ToF32(b64) {
  if (!b64) return new Float32Array(0);
  const bin = atob(b64), buf = new ArrayBuffer(bin.length), u8 = new Uint8Array(buf);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Float32Array(buf);
}
