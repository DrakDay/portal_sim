// Everything the 3D stage draws on top of the cloud: the reference ground grid, sensor frusta and
// coverage, the camera image planes, the scans, the segmented tracks, the cart box, sensor markers,
// the thermal hotspots and the axle ends with an abnormal sound.
//
// Split out of render/stage3d.js in Commit 5.2 (2026-12-20), which had grown to 660 lines holding the
// WebGL renderer, every overlay, the free-camera controls and the pointer handling at once. Each
// function here takes the canvas context and a `project` that maps a portal-frame point to canvas
// pixels (or null behind the camera); none of them decides what is shown -- stage3d.js consults the
// layer state and calls the ones that are switched on.
//
// Nothing here computes a fusion quantity. Boxes, tracks, displacements and hotspots are relayed from
// fusion/ through the gateway (docs/SENSOR_FUSION.md); this file turns them into pixels.
'use strict';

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
  // The colouring is resolved once and handed to whichever renderer draws: neither decides colour.
  const c = pointColours(dec, S.cloud, mode);
  if (glCloud.ready) {
    glCloud.upload(dec, mode, c);
    if (glCloud.draw(cam, rect, W, H, dpr, dx, meas, dim)) { ctx.drawImage(glCloud.canvas, 0, 0, W, H); return; }
  }
  // 2D fallback: a distorted camera, or no WebGL context. One fillRect per point.
  const p = dec.xyz;
  ctx.save();
  for (const pass of [false, true]) {
    const st = pass ? meas : dim;
    ctx.globalAlpha = st.alpha;
    for (let i = 0, n = p.length / 3; i < n; i++) {
      if (c.measured(i) !== pass) continue;
      const q = project(p[3 * i] + dx, p[3 * i + 1], p[3 * i + 2]);
      if (!q) continue;
      ctx.fillStyle = Projection.rgbCss(c.rgb(i));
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
  const [, , z0] = b.min, [x1, y1, z1] = b.max;
  const [x0, y0] = b.min;
  const col = S.disp.colors.fusion_bbox;
  ctx.save(); ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.globalAlpha = 0.9;
  if (!strokeBoxEdges(ctx, project, b.min, b.max)) { ctx.restore(); return; }
  if (b.v_est !== null && b.v_est !== undefined && Math.abs(b.v_est) > 0.01) {
    const dir = b.v_est > 0 ? 1 : -1, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2, fx = dir > 0 ? x1 : x0;
    const s = project(fx, cy, cz), e = project(fx + dir * 0.3, cy, cz);
    if (s && e) {
      ctx.lineWidth = 2.4; ctx.beginPath(); ctx.moveTo(...s); ctx.lineTo(...e); ctx.stroke();
      ctx.fillStyle = col; fillArrowHead(ctx, s, e);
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

// A dashed ring round the whole axle end, unlike a hotspot's solid dot: the sound says which end, the ring's place
// comes from the configured part table (fusion/acoustic/evidence.py nominal_cart_m).
function drawSounds(ctx, project, dx) {
  const col = S.disp.colors.acoustic;
  ctx.save();
  for (const v of soundAlertsNow()) {
    const [x, y, z] = [v.nominal_cart_m[0] + dx, v.nominal_cart_m[1], v.nominal_cart_m[2]];
    const q = project(x, y, z), side = project(x + v.radius_m, y, z), top = project(x, y, z + v.radius_m);
    if (!q || !side || !top) continue;
    const r = Math.max(12, Math.hypot(side[0] - q[0], side[1] - q[1]), Math.hypot(top[0] - q[0], top[1] - q[1]));
    const focused = S.focus && S.focus.part === v.name;
    ctx.beginPath(); ctx.arc(q[0], q[1], r, 0, Math.PI * 2);
    ctx.setLineDash([7, 5]); ctx.strokeStyle = col; ctx.lineWidth = focused ? 3 : 2; ctx.stroke(); ctx.setLineDash([]);
    // Below the ring: a hotspot of the same axle end puts its label above.
    label(ctx, q[0] - 40, q[1] + r + 14, `异响 · ${locationLabel(v.name)} ${fmt(v.level_db, 1)} dB`, { fg: '#ddd6fe', bg: 'rgba(18,12,34,.92)', border: col, bold: true });
    S.hits.push({ x: q[0], y: q[1] + r, r: 16, tip: `异响 · ${locationLabel(v.name)}\n1 m 处 ${fmt(v.level_db, 1)} dB，轴承或车轮（阵列分不开）\n虚线圈位置来自部件表，不是声音测出的\n点击查看声源图`,
      act: () => openSensor(v.stream) });
  }
  ctx.restore();
}

if (typeof module !== 'undefined') module.exports = {
  drawGround, drawFrustum, drawCoverage, drawRgbPlanes, drawCloud, drawScans, drawTracks, drawBBox,
  drawMarkers, drawHotspots, drawSounds,
};
