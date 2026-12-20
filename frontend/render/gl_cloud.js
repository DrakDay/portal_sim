// The fused cart cloud on an offscreen WebGL canvas: persistent buffers, one draw per alpha group.
//
// Split out of render/stage3d.js in Commit 5.2 (2026-12-20). The class is the only WebGL in the viewer
// and has nothing to do with the stage's overlays, picking or camera; keeping it beside them made
// stage3d.js the file every change to either had to be made in.
//
// Pinhole cameras only. `draw` returns false when the camera carries distortion or the context could
// not be created, and the caller falls back to drawing the points one by one on the 2D canvas -- a
// vertex shader cannot apply Brown-Conrady and a cloud drawn without it would be subtly wrong rather
// than visibly absent.
'use strict';

class GlCloud {
  // Fused cloud on an offscreen WebGL canvas with persistent buffers; pinhole cameras only (2D fallback otherwise).
  constructor() {
    this.canvas = document.createElement('canvas');
    this.ready = false; this.capacity = 0; this.key = null; this.nTotal = 0; this.nDim = 0;
    try {
      const gl = this.canvas.getContext('webgl', { alpha: true, antialias: false, depth: false, premultipliedAlpha: true });
      if (!gl) return;
      const vs = `attribute vec3 aPos; attribute vec3 aCol; uniform vec3 uEye, uRight, uUp, uForward; uniform vec4 uIntr, uRect;
        uniform vec2 uImg, uCanvas; uniform float uDx, uSize; varying vec3 vCol;
        void main() { vec3 p = vec3(aPos.x + uDx, aPos.y, aPos.z) - uEye; float d = dot(p, uForward);
          if (d < 0.05) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); gl_PointSize = 0.0; } else {
          float u = uIntr.z + uIntr.x * dot(p, uRight) / d; float v = uIntr.w - uIntr.y * dot(p, uUp) / d;
          float sx = uRect.x + u / uImg.x * uRect.z; float sy = uRect.y + v / uImg.y * uRect.w;
          gl_Position = vec4(sx / uCanvas.x * 2.0 - 1.0, 1.0 - sy / uCanvas.y * 2.0, 0.0, 1.0); gl_PointSize = uSize; }
          vCol = aCol; }`;
      const fs = `precision mediump float; uniform float uAlpha; varying vec3 vCol; void main() { gl_FragColor = vec4(vCol * uAlpha, uAlpha); }`;
      const sh = (t, src) => { const s = gl.createShader(t); gl.shaderSource(s, src); gl.compileShader(s); return gl.getShaderParameter(s, gl.COMPILE_STATUS) ? s : null; };
      const v = sh(gl.VERTEX_SHADER, vs), f = sh(gl.FRAGMENT_SHADER, fs);
      if (!v || !f) return;
      const prog = gl.createProgram(); gl.attachShader(prog, v); gl.attachShader(prog, f); gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) return;
      this.gl = gl; this.prog = prog;
      this.aPos = gl.getAttribLocation(prog, 'aPos'); this.aCol = gl.getAttribLocation(prog, 'aCol');
      this.u = {};
      for (const n of ['uEye', 'uRight', 'uUp', 'uForward', 'uIntr', 'uRect', 'uImg', 'uCanvas', 'uDx', 'uSize', 'uAlpha']) this.u[n] = gl.getUniformLocation(prog, n);
      this.posBuf = gl.createBuffer(); this.colBuf = gl.createBuffer();
      this.ready = true;
    } catch (_) { this.ready = false; }
  }
  // `colours` is the {measured(i), rgb(i)} pair the caller resolved (stage3d.js pointColours): this
  // class decides nothing about colour, it only packs what it is given. It used to reach for the
  // global pointColours directly, which tied it to the fusion page's own file.
  upload(dec, mode, colours) {
    const n = dec.xyz.length / 3;
    const key = `${dec.key}|${mode}`;
    if (this.key === key) return;
    this.key = key; this.nTotal = n;
    const gl = this.gl;
    if (n > this.capacity) {
      this.capacity = Math.max(4096, 2 ** Math.ceil(Math.log2(n)));
      this.pos = new Float32Array(this.capacity * 3); this.col = new Uint8Array(this.capacity * 3);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf); gl.bufferData(gl.ARRAY_BUFFER, this.pos.byteLength, gl.DYNAMIC_DRAW);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf); gl.bufferData(gl.ARRAY_BUFFER, this.col.byteLength, gl.DYNAMIC_DRAW);
    }
    const c = colours;
    // measured points (coloured / temperature) are drawn after the dim ones
    let nDim = 0;
    for (let i = 0; i < n; i++) if (!c.measured(i)) nDim++;
    let wd = 0, wm = nDim;
    for (let i = 0; i < n; i++) {
      const o = (c.measured(i) ? wm++ : wd++) * 3;
      this.pos[o] = dec.xyz[3 * i]; this.pos[o + 1] = dec.xyz[3 * i + 1]; this.pos[o + 2] = dec.xyz[3 * i + 2];
      const rgb = c.rgb(i);
      this.col[o] = rgb[0]; this.col[o + 1] = rgb[1]; this.col[o + 2] = rgb[2];
    }
    this.nDim = nDim;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, this.pos.subarray(0, n * 3));
    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, this.col.subarray(0, n * 3));
  }
  draw(cam, rect, W, H, dpr, dx, measured, dim) {
    if (!this.ready || !this.nTotal || !Projection.distortionIsZero(cam.intrinsics.distortion)) return false;
    const pw = Math.round(W * dpr), ph = Math.round(H * dpr);
    if (this.canvas.width !== pw || this.canvas.height !== ph) { this.canvas.width = pw; this.canvas.height = ph; }
    const gl = this.gl, u = this.u, p = cam.pose, k = cam.intrinsics;
    gl.viewport(0, 0, pw, ph); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT);
    gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); gl.useProgram(this.prog);
    gl.uniform3f(u.uEye, ...p.eye); gl.uniform3f(u.uRight, ...p.right); gl.uniform3f(u.uUp, ...p.up); gl.uniform3f(u.uForward, ...p.forward);
    gl.uniform4f(u.uIntr, k.fx, k.fy, k.cx, k.cy); gl.uniform4f(u.uRect, rect.x, rect.y, rect.w, rect.h);
    gl.uniform2f(u.uImg, k.width, k.height); gl.uniform2f(u.uCanvas, W, H); gl.uniform1f(u.uDx, dx);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf); gl.enableVertexAttribArray(this.aPos); gl.vertexAttribPointer(this.aPos, 3, gl.FLOAT, false, 0, 0);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf); gl.enableVertexAttribArray(this.aCol); gl.vertexAttribPointer(this.aCol, 3, gl.UNSIGNED_BYTE, true, 0, 0);
    if (this.nDim && dim.alpha > 0) { gl.uniform1f(u.uAlpha, dim.alpha); gl.uniform1f(u.uSize, dim.sizePx * dpr); gl.drawArrays(gl.POINTS, 0, this.nDim); }
    const nm = this.nTotal - this.nDim;
    if (nm && measured.alpha > 0) { gl.uniform1f(u.uAlpha, measured.alpha); gl.uniform1f(u.uSize, measured.sizePx * dpr); gl.drawArrays(gl.POINTS, this.nDim, nm); }
    return true;
  }
}

if (typeof module !== 'undefined') module.exports = { GlCloud };
