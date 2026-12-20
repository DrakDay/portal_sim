// 3D stage of the fusion page: fused cloud, scans, overlays, simulator picture, picking and camera interaction.
'use strict';
// ---------------------------------------------------------------- 3D stage
const stage = $('stage'), canvas = $('stage-canvas'), tooltip = $('tooltip');
const displacement = () => (S.fusion && S.fusion.displacement !== null && S.fusion.displacement !== undefined)
  ? S.fusion.displacement : ((S.cloud && S.cloud.displacement) ?? 0);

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
  upload(dec, cloud, mode) {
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
    const c = pointColours(dec, cloud, mode);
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
const glCloud = new GlCloud();

// Per-point colours of the fused cloud for a colour mode. Colours, observed flags and ranges come from fusion/.
function pointColours(dec, cloud, mode) {
  const disp = S.disp;
  const dimRgb = Projection.hexToRgb(mode === 'thermal' ? disp.thermal.unobserved_color : disp.uncoloured.color);
  if (mode === 'device') {
    const pal = (cloud.sources || []).map(s => Projection.hexToRgb(lidarHex(s)));
    return { measured: () => true, rgb: i => pal[dec.src[i]] || dimRgb };
  }
  if (mode === 'thermal') {
    const th = dec.thermal, rng = FusionLogic.resolveThermalRange(cloud, null, disp);
    if (!th || !th.observed || !rng) return { measured: () => false, rgb: () => dimRgb };
    const ok = i => th.observed[i] === 1 && Number.isFinite(th.temperature[i]);
    return { measured: ok, rgb: i => (ok(i) && Projection.temperatureToRgb(th.temperature[i], rng[0], rng[1], disp.thermal.palette)) || dimRgb };
  }
  if (mode === 'range') {
    const [lo, hi] = disp.range_color_m;
    const ok = i => Boolean(dec.range && Number.isFinite(dec.range[i]));
    return { measured: ok, rgb: i => ok(i) ? Projection.rangeToRgb(dec.range[i], lo, hi) : dimRgb };
  }
  if (!dec.rgb || !dec.coloured) return { measured: () => false, rgb: () => dimRgb };
  return { measured: i => dec.coloured[i] === 1, rgb: i => dec.coloured[i] === 1 ? [dec.rgb[3 * i], dec.rgb[3 * i + 1], dec.rgb[3 * i + 2]] : dimRgb };
}

function presentationCamera() {
  if (S.frame && Acq.isCurrent(S, S.frame) && S.frame.camera) return S.frame.camera;
  if (S.status && S.status.camera) return S.status.camera;
  const name = (S.status && S.status.preset) || (S.cfg && S.cfg.default_preset);
  const cams = S.cfg && S.cfg.presentation && S.cfg.presentation.preset_cameras;
  return (cams && name && cams[name]) || null;
}
function rgbCalibration(id) {
  const f = S.instrumentFrames[id];
  if (f && Acq.isCurrent(S, f) && f.camera && f.camera.intrinsics && f.camera.pose) return f.camera;
  const dm = S.meta && S.meta.devices && S.meta.devices[id];
  const inst = instrument(id);
  for (const src of [dm, inst]) {
    if (!src || !src.intrinsics) continue;
    if (src.pose) return { intrinsics: src.intrinsics, pose: src.pose };
    if (src.origin && src.rpy_deg) return Projection.cameraFromOriginRpy(src.origin, src.rpy_deg, src.intrinsics);
  }
  return null;
}
function mountPose(id) {
  const dm = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const inst = instrument(id) || {};
  return { origin: dm.origin || inst.origin, rpy: dm.rpy_deg || inst.rpy_deg, vfov: dm.vfov_bounds_deg || inst.vfov_bounds_deg };
}

function label(ctx, x, y, text, { fg = '#e2e8f0', bg = 'rgba(11,14,19,.86)', border = 'rgba(65,82,108,.8)', bold = false } = {}) {
  ctx.font = `${bold ? 700 : 600} 11px "JetBrains Mono", Consolas, monospace`;
  const w = ctx.measureText(text).width + 10;
  ctx.fillStyle = bg; ctx.strokeStyle = border; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.roundRect(x, y - 9, w, 18, 4); ctx.fill(); ctx.stroke();
  ctx.fillStyle = fg; ctx.fillText(text, x + 5, y + 4);
  return w;
}

function renderStage() {
  const W = stage.clientWidth, H = stage.clientHeight;
  if (!W || !H) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
  const ctx = canvas.getContext('2d');
  ctx.save(); ctx.scale(dpr, dpr);
  ctx.fillStyle = '#07090d'; ctx.fillRect(0, 0, W, H);
  S.hits = [];
  const disp = S.disp;
  let cam = null, rect = { x: 0, y: 0, w: W, h: H };
  const empty = $('stage-empty'), note = $('stage-note');
  empty.hidden = true; note.hidden = true;

  if (S.viewMode === 'sim') {
    const img = simFrameImage();
    if (img) {
      rect = Projection.fitAspectRect(W, H, img.naturalWidth, img.naturalHeight);
      ctx.drawImage(img, rect.x, rect.y, rect.w, rect.h);
      cam = simFrameCache.camera || presentationCamera();     // the pose this very frame was rendered with
      note.hidden = false;
      note.textContent = '仿真演示画面（不是仪器数据）· 叠加层按演示相机投影' + (canFreeCam()
        ? ` · 拖动旋转 · 右键 / Shift 拖动平移 · 滚轮缩放 · 双击回到预设${FC.inFlight ? ' · Isaac 渲染新视角…' : ''}` : '');
    } else {
      empty.hidden = false;
      empty.textContent = isReplay() ? '本录制不含演示画面，请切换到「3D 融合」。' : '尚未收到仿真演示画面。';
    }
  } else {
    if (!S.orbit) applyOrbitPreset(disp && disp.orbit_presets[0] && disp.orbit_presets[0].name);
    if (S.orbit) {
      if (S.followCart) S.orbit.target = cartCentre();
      cam = Projection.makeOrbitCamera(S.orbit, W, H);
      drawGround(ctx, cam, rect);
    }
    if (!S.cloud || !S.cloud.xyz_b64) {
      empty.hidden = false;
      const st = simState();
      if (!isReplay() && !S.conn) {
        empty.hidden = true;                          // the simulator panel explains and launches
      } else {
        empty.textContent = st === 'idle' ? `按「▶ 开始」${isReplay() ? `回放 ${S.cfg.replay_pass || ''}` : '开始一次实时过车'}`
          : (S.cfg && S.cfg.fusion && !S.cfg.fusion.enabled ? '网关未运行融合。' : '等待小车进入门架，融合点云会在这里逐步出现…');
      }
    }
  }

  if (cam && disp) {
    const project = (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect);
    const L = S.layers, dx = displacement();
    if (L.removed_bg.on) {
      ctx.save(); ctx.globalAlpha = 0.4; ctx.fillStyle = disp.colors.removed_bg;
      for (const [stream, bg] of Object.entries(S.removedBg)) {
        if (!bg || !bg.xyz_b64) continue;
        const p = decodedBg(stream, bg).xyz;
        for (let i = 0; i < p.length; i += 3) { const q = project(p[i], p[i + 1], p[i + 2]); if (q) ctx.fillRect(q[0] - 1, q[1] - 1, 2, 2); }
      }
      ctx.restore();
    }
    if (L.lidar_fov.on) for (const i of instruments('lidar')) drawFrustum(ctx, project, i, 0.55);
    if (L.rgb_frustum_outlines.on) for (const i of instruments('rgb')) drawFrustum(ctx, project, i, 0.6);
    if (S.thermalLive && L.thermal_frustum_outlines.on) for (const i of instruments('thermal')) drawFrustum(ctx, project, i, 0.6);
    if (L.coverage.on) drawCoverage(ctx, project);
    if (S.viewMode === 'fusion') drawRgbPlanes(ctx, cam, rect);
    if (L.lidar_accum.on && S.cloud && S.cloud.xyz_b64) drawCloud(ctx, cam, rect, W, H, dpr, dx, project);
    if (L.lidar_scan.on) drawScans(ctx, project);
    if (L.fusion_track.on && S.fusion && S.fusion.tracks) drawTracks(ctx, project, S.fusion.tracks);
    if (L.fusion_bbox.on && S.fusion && S.fusion.bbox_portal) drawBBox(ctx, project, S.fusion.bbox_portal);
    if (L.sensor_markers.on) drawMarkers(ctx, project);
    if (S.thermalLive && L.thermal_hotspots.on) drawHotspots(ctx, project, dx);
  }
  ctx.restore();
  renderLegend();
  renderPip();
}

// Live presentation render as a small window over the rotatable 3D view (demo render, not instrument data).
function renderPip() {
  const show = S.page === 'fusion' && S.viewMode === 'fusion' && !isReplay() && S.pipOn;
  $('pip').hidden = !show;
  if (!show) return;
  const src = Acq.frameSrc(S), img = $('pip-img');
  if (src) { if (img.src !== src) img.src = src; }
  img.hidden = !src;
  $('pip-msg').hidden = Boolean(src);
  $('pip-msg').textContent = !S.conn ? '仿真未连接' : '等待演示画面…';
}

function drawGround(ctx, cam, rect) {
  const project = (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect);
  const pg = S.cfg && S.cfg.portal;
  const z0 = (pg && pg.rail_top_z) || 0;
  const [gr, gg, gb] = S.disp ? Projection.hexToRgb(S.disp.colors.ref_grid) : [148, 163, 184];
  const line = (a, b, style, w = 1) => { if (a && b) { ctx.strokeStyle = style; ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); } };
  ctx.save();
  for (let i = -6; i <= 6; i++) {
    const v = i * 0.25, style = `rgba(${gr},${gg},${gb},${i === 0 ? 0.22 : 0.08})`;
    line(project(-1.5, v, z0), project(1.5, v, z0), style);
    line(project(v, -1.5, z0), project(v, 1.5, z0), style);
  }
  if (pg) {
    const [x0, x1] = pg.usable_rail_x;
    for (const y of [pg.rail_gauge / 2, -pg.rail_gauge / 2]) line(project(x0, y, z0), project(x1, y, z0), 'rgba(148,163,184,.55)', 2);
    const yl = pg.post_inner_y.left, yr = pg.post_inner_y.right, zb = pg.beam_underside_z, zg = pg.ground_z;
    const pts = [project(0, yl, zg), project(0, yl, zb), project(0, yr, zb), project(0, yr, zg)];
    if (pts.every(Boolean)) {
      ctx.strokeStyle = 'rgba(203,213,225,.45)'; ctx.lineWidth = 2.2; ctx.beginPath();
      ctx.moveTo(...pts[0]); for (const p of pts.slice(1)) ctx.lineTo(...p); ctx.stroke();
    }
  }
  const o = project(0, 0, z0);
  for (const [v, c] of [[[0.3, 0, 0], '#ef4444'], [[0, 0.3, 0], '#22c55e'], [[0, 0, 0.3], '#3b82f6']]) line(o, project(v[0], v[1], z0 + v[2]), c, 2);
  const tip = project(0.62, 0, z0);
  if (o && tip) label(ctx, tip[0] + 4, tip[1], '+X', { fg: '#fca5a5' });
  ctx.restore();
}

function drawFrustum(ctx, project, inst, opacity) {
  const sf = S.disp.sensor_fov;
  const { origin, rpy } = mountPose(inst.id);
  if (!origin || !rpy) return;
  const hfov = inst.fov_deg ? Math.min(inst.fov_deg[0], sf.max_hfov_deg) : sf.default_hfov_deg;
  const vfov = inst.fov_deg ? Math.min(inst.fov_deg[1], sf.max_vfov_deg) : sf.default_vfov_deg;
  const corners = Projection.sensorFrustumCorners(origin, rpy, hfov, vfov, inst.type === 'rgb' ? sf.rgb_depth_m : sf.side_depth_m);
  const o = project(...origin), ps = corners && corners.map(c => project(...c));
  if (!o || !ps || ps.some(p => !p)) return;
  const notCap = devState(inst.id)[0] === 'off';
  ctx.save();
  ctx.strokeStyle = deviceHex(inst.id); ctx.lineWidth = 1.1; ctx.setLineDash(notCap ? [4, 4] : []);
  ctx.globalAlpha = opacity * (notCap ? 0.5 : 0.8);
  for (const p of ps) { ctx.beginPath(); ctx.moveTo(...o); ctx.lineTo(...p); ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(...ps[0]); for (const p of ps.slice(1)) ctx.lineTo(...p); ctx.closePath(); ctx.stroke();
  ctx.restore();
}

function drawCoverage(ctx, project) {
  const pg = S.cfg && S.cfg.portal, cov = S.disp.coverage;
  if (!pg) return;
  const [cr, cg, cb] = Projection.hexToRgb(S.disp.colors.coverage);
  ctx.save();
  for (const inst of instruments('lidar')) {
    const { origin, rpy, vfov } = mountPose(inst.id);
    if (!origin || !rpy || !vfov) continue;
    const g = Projection.lidarBlindZoneGeometry({ origin, rpyDeg: rpy, elMinDeg: vfov[0], elMaxDeg: vfov[1], floorZ: pg.ground_z,
      upperHeightM: cov.upper_cone_height_m, segments: cov.circle_segments });
    if (!g || g.lowerRing.length < 3) continue;
    const ring = g.lowerRing.map(p => project(...p));
    if (!ring.every(Boolean)) continue;
    ctx.beginPath(); ctx.moveTo(...ring[0]); for (const p of ring.slice(1)) ctx.lineTo(...p); ctx.closePath();
    ctx.fillStyle = `rgba(${cr},${cg},${cb},${cov.fill_alpha})`; ctx.fill();
    ctx.strokeStyle = `rgba(${cr},${cg},${cb},.85)`; ctx.setLineDash([5, 4]); ctx.stroke(); ctx.setLineDash([]);
    const c = project(origin[0], origin[1], pg.ground_z);
    if (c && g.lowerRadiusM !== null) label(ctx, c[0] - 60, c[1], `${inst.id} 盲区 r=${g.lowerRadiusM.toFixed(2)} m`, { fg: S.disp.colors.coverage });
  }
  ctx.restore();
}

function drawRgbPlanes(ctx, cam, rect) {
  const disp = S.disp, items = [];
  for (const inst of instruments('rgb')) {
    const layer = S.layers.rgb_cameras[inst.id];
    if (!layer || !layer.on) continue;
    const cal = rgbCalibration(inst.id);
    if (!cal) continue;
    // 'beam_underside' is the mount name the schema defines (portal_core/config/schema/sensors.py
    // Mount) and the one /api/config carries. This read 'beam_center' until 2026-12-20, a name nothing
    // in the project ever used, so the comparison was never true and rgb_top -- the only beam-mounted
    // instrument -- was drawn at the side cameras' plane depth instead of its own.
    const depth = inst.mount === 'beam_underside' ? disp.rgb_frustum.top_plane_depth_m : disp.rgb_frustum.side_plane_depth_m;
    const grid = Projection.cameraImagePlaneGrid(cal, depth, disp.rgb_frustum.grid_subdivisions);
    if (!grid) continue;
    const e = cam.pose.eye, c = grid.center;
    items.push({ inst, layer, cal, grid, d: (c[0] - e[0]) ** 2 + (c[1] - e[1]) ** 2 + (c[2] - e[2]) ** 2 });
  }
  items.sort((a, b) => b.d - a.d);
  const project = p => Projection.projectToCanvas(p, cam, rect);
  for (const { inst, layer, cal, grid } of items) {
    const n = grid.cols - 1, cols = grid.cols;
    const pv = grid.vertices.map(v => project(v.world));
    const perim = [];
    for (let i = 0; i <= n; i++) perim.push(pv[i]);
    for (let j = 1; j <= n; j++) perim.push(pv[j * cols + n]);
    for (let i = n - 1; i >= 0; i--) perim.push(pv[n * cols + i]);
    for (let j = n - 1; j >= 1; j--) perim.push(pv[j * cols]);
    if (perim.some(p => !p)) continue;
    const img = frameImage(inst.id);
    const eye = project(grid.eye);
    ctx.save();
    ctx.globalAlpha = layer.opacity;
    if (img) {
      const sx = img.naturalWidth / cal.intrinsics.width, sy = img.naturalHeight / cal.intrinsics.height;
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        const a = j * cols + i, b = a + 1, c = a + cols, d = c + 1;
        for (const [ia, ib, ic] of [[a, b, d], [a, d, c]]) {
          const [pa, pb, pc] = [pv[ia], pv[ib], pv[ic]];
          if (!pa || !pb || !pc) continue;
          const [va, vb, vc] = [grid.vertices[ia], grid.vertices[ib], grid.vertices[ic]];
          const m = Projection.solveAffineTriangle([va.u * sx, va.v * sy], [vb.u * sx, vb.v * sy], [vc.u * sx, vc.v * sy], pa, pb, pc);
          if (!m) continue;
          const cx = (pa[0] + pb[0] + pc[0]) / 3, cy = (pa[1] + pb[1] + pc[1]) / 3;
          const grow = p => { const vx = p[0] - cx, vy = p[1] - cy, l = Math.hypot(vx, vy) || 1; return [p[0] + vx / l * 0.6, p[1] + vy / l * 0.6]; };
          ctx.save(); ctx.beginPath(); ctx.moveTo(...grow(pa)); ctx.lineTo(...grow(pb)); ctx.lineTo(...grow(pc)); ctx.closePath(); ctx.clip();
          ctx.transform(...m); ctx.drawImage(img, 0, 0); ctx.restore();
        }
      }
    }
    ctx.globalAlpha = 1;
    ctx.strokeStyle = img ? disp.colors.rgb : 'rgba(248,113,113,.8)'; ctx.lineWidth = 1.4; ctx.setLineDash(img ? [] : [5, 4]);
    ctx.beginPath(); ctx.moveTo(...perim[0]); for (const p of perim.slice(1)) ctx.lineTo(...p); ctx.closePath(); ctx.stroke();
    if (eye) for (const k of [0, n, n * cols + n, n * cols]) { ctx.beginPath(); ctx.moveTo(...eye); ctx.lineTo(...pv[k]); ctx.stroke(); }
    ctx.setLineDash([]);
    const top = pv[Math.floor(n / 2)];
    if (top) label(ctx, top[0] - 40, top[1] - 12, img ? inst.id : `${inst.id} 无画面`, { fg: img ? '#e0e7ff' : '#fca5a5' });
    ctx.restore();
  }
}

function drawCloud(ctx, cam, rect, W, H, dpr, dx, project) {
  const dec = decodedCloud(S.cloud);
  if (!dec) return;
  const mode = S.layers.lidar_accum.colorMode;
  const thermal = mode === 'thermal';
  const op = thermal ? (S.layers.thermal.opacity || S.disp.thermal.default_opacity) : S.layers.lidar_accum.opacity;
  const meas = thermal ? FusionLogic.resolveThermalPointStyle(S.disp, op, true) : FusionLogic.resolveFusedPointStyle(S.disp, op, true);
  const dim = thermal ? FusionLogic.resolveThermalPointStyle(S.disp, op, false) : FusionLogic.resolveFusedPointStyle(S.disp, op, false);
  if (glCloud.ready) {
    glCloud.upload(dec, S.cloud, mode);
    if (glCloud.draw(cam, rect, W, H, dpr, dx, meas, dim)) { ctx.drawImage(glCloud.canvas, 0, 0, W, H); return; }
  }
  const c = pointColours(dec, S.cloud, mode), p = dec.xyz;
  ctx.save();
  for (const pass of [false, true]) {
    const st = pass ? meas : dim;
    ctx.globalAlpha = st.alpha;
    for (let i = 0, n = p.length / 3; i < n; i++) {
      if (c.measured(i) !== pass) continue;
      const q = project(p[3 * i] + dx, p[3 * i + 1], p[3 * i + 2]);
      if (!q) continue;
      const rgb = c.rgb(i); ctx.fillStyle = `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
      ctx.fillRect(q[0] - st.sizePx / 2, q[1] - st.sizePx / 2, st.sizePx, st.sizePx);
    }
  }
  ctx.restore();
}

function drawScans(ctx, project) {
  const mode = S.layers.lidar_scan.colorMode;
  ctx.save(); ctx.globalAlpha = 0.85;
  for (const [stream, sc] of Object.entries(S.scans)) {
    if (!sc || !sc.xyz_b64) continue;
    const dec = decodedScan(stream, sc), p = dec.xyz;
    const cols = scanColours(dec, mode, stream);
    ctx.fillStyle = lidarHex(stream);
    for (let i = 0, k = 0; i < p.length; i += 3, k++) {
      const q = project(p[i], p[i + 1], p[i + 2]);
      if (!q) continue;
      if (cols) ctx.fillStyle = `rgb(${cols[3 * k]},${cols[3 * k + 1]},${cols[3 * k + 2]})`;
      ctx.fillRect(q[0] - 1.2, q[1] - 1.2, 2.4, 2.4);
    }
  }
  ctx.restore();
}

function drawTracks(ctx, project, tracks) {
  // Objects the scan was segmented into. The cart has its own box (drawBBox, from the fused model), so
  // only the others are drawn here: this layer exists to show that a robot walking through the corridor
  // was told apart from the cart rather than fused into it.
  const col = S.disp.colors.fusion_track;
  ctx.save(); ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 1.2; ctx.globalAlpha = 0.85;
  ctx.setLineDash([4, 3]);                       // dashed: unclassified, unlike the cart's solid box
  for (const t of tracks) {
    if (t.is_cart || !t.bbox_min || !t.bbox_max) continue;
    const [x0, y0, z0] = t.bbox_min, [x1, y1, z1] = t.bbox_max;
    const p = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
               [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]].map(c => project(...c));
    if (p.some(q => !q)) continue;
    for (const [a, c] of [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4],
                          [0, 4], [1, 5], [2, 6], [3, 7]]) {
      ctx.beginPath(); ctx.moveTo(...p[a]); ctx.lineTo(...p[c]); ctx.stroke();
    }
    const top = project(t.centre[0], t.centre[1], z1 + 0.05);
    if (!top) continue;
    // The id and how fast it is going, which is what separates it from the cart in the first place.
    const vx = (t.vx === null || t.vx === undefined) ? null : t.vx;
    const text = `#${t.track_id ?? '?'}` + (vx === null ? '' : `  ${fmt(vx, 2)} m/s`);
    ctx.setLineDash([]);
    label(ctx, top[0] - 34, top[1] - 8, text, { fg: col, border: col });
    ctx.setLineDash([4, 3]);
  }
  ctx.restore();
}

function drawBBox(ctx, project, b) {
  const [x0, y0, z0] = b.min, [x1, y1, z1] = b.max;
  const p = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]].map(c => project(...c));
  if (p.some(q => !q)) return;
  const col = S.disp.colors.fusion_bbox;
  ctx.save(); ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.globalAlpha = 0.9;
  for (const [a, c] of [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]) {
    ctx.beginPath(); ctx.moveTo(...p[a]); ctx.lineTo(...p[c]); ctx.stroke();
  }
  if (b.v_est !== null && b.v_est !== undefined && Math.abs(b.v_est) > 0.01) {
    const dir = b.v_est > 0 ? 1 : -1, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2, fx = dir > 0 ? x1 : x0;
    const s = project(fx, cy, cz), e = project(fx + dir * 0.3, cy, cz);
    if (s && e) {
      ctx.lineWidth = 2.4; ctx.beginPath(); ctx.moveTo(...s); ctx.lineTo(...e); ctx.stroke();
      const a = Math.atan2(e[1] - s[1], e[0] - s[0]);
      ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(...e);
      ctx.lineTo(e[0] - 9 * Math.cos(a - 0.4), e[1] - 9 * Math.sin(a - 0.4)); ctx.lineTo(e[0] - 9 * Math.cos(a + 0.4), e[1] - 9 * Math.sin(a + 0.4));
      ctx.closePath(); ctx.fill();
    }
  }
  const top = project(b.center[0], b.center[1], z1 + 0.06);
  if (top) label(ctx, top[0] - 50, top[1] - 8, `${fmt(b.v_est, 3)} m/s`, { fg: col, border: col, bold: true });
  ctx.restore();
}

function drawMarkers(ctx, project) {
  ctx.save();
  for (const inst of instruments()) {
    const { origin } = mountPose(inst.id);
    if (!origin) continue;
    const p = project(...origin);
    if (!p) continue;
    const [cls, stLabel] = devState(inst.id);
    const col = deviceHex(inst.id);
    ctx.beginPath(); ctx.arc(p[0], p[1], 4.5, 0, Math.PI * 2);
    ctx.fillStyle = cls === 'off' ? '#10151d' : col; ctx.fill();
    ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.stroke();
    S.hits.push({ x: p[0], y: p[1], r: 12, tip: `${inst.id} · ${KIND_LABEL[inst.type] || inst.type}\n${inst.model || ''}\n状态：${stLabel}\n点击查看传感器详情`, act: () => openSensor(inst.id) });
  }
  ctx.restore();
}

function drawHotspots(ctx, project, dx) {
  const col = (S.disp.thermal && S.disp.thermal.hotspot_color) || S.disp.colors.alerts;
  ctx.save();
  for (const h of hotspotsNow()) {
    if (!Array.isArray(h.centroid_cart_m)) continue;
    const q = project(h.centroid_cart_m[0] + dx, h.centroid_cart_m[1], h.centroid_cart_m[2]);
    if (!q) continue;
    const focused = S.focus && S.focus.part === h.part;
    ctx.beginPath(); ctx.arc(q[0], q[1], focused ? 15 : 10, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(244,63,94,.18)'; ctx.fill(); ctx.strokeStyle = col; ctx.lineWidth = focused ? 3 : 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(q[0], q[1], 3, 0, Math.PI * 2); ctx.fillStyle = '#fff'; ctx.fill();
    label(ctx, q[0] + 16, q[1] - 14, `${partLabel(h.part)} ${fmt(h.t_peak_c, 1)}°C`, { fg: '#fecdd3', bg: 'rgba(30,10,16,.92)', border: col, bold: true });
    S.hits.push({ x: q[0], y: q[1], r: 18, tip: `热点 #${h.id} · ${partLabel(h.part)}\n峰值 ${fmt(h.t_peak_c, 1)} °C，比车体参考高 ${fmt(h.delta_c, 1)} °C\n${h.n_voxels} 体素 · 证据 ${(h.evidence && h.evidence.streams || []).join(', ')}`,
      act: () => focusHotspot(h, null) });
  }
  ctx.restore();
}

function renderLegend() {
  const el = $('legend');
  if (S.page !== 'fusion' || S.viewMode !== 'fusion' || !S.disp || !S.cloud) { el.hidden = true; return; }
  const mode = S.layers.lidar_accum.colorMode, d = S.disp;
  const sw = (c, o = 1) => `<span class="swatch" style="background:${c};opacity:${o}"></span>`;
  let html;
  if (mode === 'thermal') {
    const rng = FusionLogic.resolveThermalRange(S.cloud, null, d);
    const ticks = rng ? [0, 0.5, 1].map(u => `<span>${(rng[0] + u * (rng[1] - rng[0])).toFixed(0)} °C</span>`).join('') : '';
    html = `表观温度（${esc(d.thermal.palette)}）<div class="bar" style="background:${Projection.ironPaletteGradientCss(d.thermal.palette)}"></div><div class="ticks">${ticks}</div>` +
      `<div style="margin-top:6px">${sw(d.thermal.unobserved_color, 0.8)} 热像未看到（未测温）</div>` +
      (FusionLogic.isThermalPlaceholder(S.cfg, S.meta) ? '<div style="color:#fbbf24;margin-top:4px">温度表为占位值，数值仅供演示</div>' : '');
  } else if (mode === 'device') {
    html = (S.cloud.sources || []).map(s => `<div>${sw(lidarHex(s))} <span class="mono">${esc(s)}</span> 首次看到</div>`).join('');
  } else if (mode === 'range') {
    html = `按 LiDAR 观测距离着色 ${d.range_color_m[0]}–${d.range_color_m[1]} m`;
  } else {
    const ci = FusionLogic.fusedCloudColourInfo(S.cloud);
    html = `RGB 相机颜色投到 LiDAR 体素<div style="margin-top:4px">${sw(d.uncoloured.color, 0.8)} 灰色 = 没有相机看到（未着色）</div>` +
      (ci.state === 'no_rgb' ? '<div style="color:#fbbf24">本过车无 RGB 数据</div>' : '');
  }
  el.innerHTML = html; el.hidden = false;
}

// Live presentation frames are decoded off-screen and drawn only once decoded: drawing an <img> whose src was just
// replaced blanked the canvas until the decode finished (flicker on every frame, 2026-12-15).
const simFrameCache = { img: null, src: null, camera: null, pendingSrc: null, req: 0, shown: 0 };
function simFrameImage() {
  const src = Acq.frameSrc(S);
  if (!src) { Object.assign(simFrameCache, { img: null, src: null, camera: null, pendingSrc: null }); return null; }
  if (src !== simFrameCache.src && src !== simFrameCache.pendingSrc) {
    const n = ++simFrameCache.req, im = new Image(), camera = S.frame && S.frame.camera;
    simFrameCache.pendingSrc = src;
    im.onload = () => {
      if (n <= simFrameCache.shown) return;                  // an even newer frame is already on screen
      Object.assign(simFrameCache, { shown: n, img: im, src, camera });
      schedule('stage');
    };
    im.src = src;
  }
  return simFrameCache.img;
}

// Free presentation view (live, 「仿真画面全屏」): the simulator renders the Isaac camera where the mouse puts it.
// Drag = orbit around the target, right / middle / Shift drag = pan, wheel = zoom, double click = back to the preset.
// One camera command in flight; newer poses replace the queued one (latest wins). settle=true on release renders a
// fully converged still while time stands.
const FC = { inFlight: false, wanted: null, wheelTimer: null };
const freeCamLimits = () => S.cfg && S.cfg.presentation && S.cfg.presentation.free_camera;
const canFreeCam = () => S.viewMode === 'sim' && !isReplay() && S.conn && Boolean(freeCamLimits());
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
    const a = await (await fetch('/api/control', { method: 'POST', headers: { 'Content-Type': 'application/json' },
                                                     body: JSON.stringify({ cmd: 'camera', args }) })).json();
    if (!a.ok) showAck(`✗ 视角：${a.error || '被拒绝'}`, true);
  } catch (err) { showAck(`✗ 视角：${err}`, true); }
  FC.inFlight = false;
  if (FC.wanted) flushFreeCam(); else schedule('stage');
}

// orbit / pan / zoom and click targets
let drag = null;
canvas.addEventListener('mousedown', e => {
  if (S.viewMode === 'sim') {
    if (!canFreeCam() || !ensureFreeCam()) return;
    e.preventDefault();
    drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey, moved: false, sim: true };
    canvas.classList.add('dragging');
    return;
  }
  if (S.viewMode !== 'fusion' || !S.orbit) return;
  drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey, moved: false };
  canvas.classList.add('dragging');
});
canvas.addEventListener('contextmenu', e => e.preventDefault());
window.addEventListener('mouseup', () => {
  if (drag && drag.sim && drag.moved && S.freeCam) pushFreeCam(true);
  drag = null; canvas.classList.remove('dragging');
});
canvas.addEventListener('dblclick', () => {
  if (S.viewMode !== 'sim' || !canFreeCam()) return;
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
      f.target[0] -= -sy * dx * s; f.target[1] -= cy * dx * s; f.target[2] += dy * s;   // same grab feel as 3D 融合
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
    schedule('stage', 'side');
    return;
  }
  const hit = S.hits.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  tooltip.hidden = !hit;
  if (hit) {
    tooltip.textContent = hit.tip;
    tooltip.style.left = `${Math.min(r.width - 330, mx + 14)}px`; tooltip.style.top = `${Math.max(8, my - 10)}px`;
  }
  canvas.style.cursor = hit ? 'pointer' : '';
});
canvas.addEventListener('mouseleave', () => { tooltip.hidden = true; });
canvas.addEventListener('click', e => {
  if (drag && drag.moved) return;
  const r = canvas.getBoundingClientRect();
  const hit = S.hits.find(t => Math.hypot(e.clientX - r.left - t.x, e.clientY - r.top - t.y) <= t.r);
  if (hit) hit.act();
});
canvas.addEventListener('wheel', e => {
  if (S.viewMode === 'sim') {
    if (!canFreeCam() || !ensureFreeCam()) return;
    e.preventDefault();
    S.freeCam.dist *= Math.exp(e.deltaY * 0.001);
    pushFreeCam(false);
    clearTimeout(FC.wheelTimer);                           // converged still once the wheel stops
    FC.wheelTimer = setTimeout(() => { if (S.freeCam) pushFreeCam(true); }, 300);
    return;
  }
  if (S.viewMode !== 'fusion' || !S.orbit) return;
  e.preventDefault();
  S.orbit.dist = Math.max(0.5, Math.min(12, S.orbit.dist * Math.exp(e.deltaY * 0.001)));
  S.preset = null;
  schedule('stage', 'side');
}, { passive: false });
window.addEventListener('resize', () => schedule('stage', 'sensors'));
