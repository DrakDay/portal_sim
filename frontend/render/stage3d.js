// The 3D stage of the fusion page: what is drawn, in what order, and from which camera.
//
// Commit 5.2 (2026-12-20) left this file with the decisions and moved the drawing out: the WebGL cloud
// to render/gl_cloud.js, every overlay to render/stage_overlays.js, the free presentation camera to
// render/free_camera.js, and the shared box / label / canvas-fit pieces to render/primitives.js. What
// stays here is the stage's own state -- which camera, which layers, what the empty screen says.
'use strict';
// ---------------------------------------------------------------- 3D stage
const stage = $('stage'), canvas = $('stage-canvas'), tooltip = $('tooltip');

const glCloud = new GlCloud();

// Per-point colours of the fused cloud for a colour mode, as {measured(i), rgb(i)}. Colours, observed
// flags, temperatures and ranges all come from fusion/ through the gateway; this only chooses which of
// them to show. Passed to GlCloud.upload and to drawCloud, neither of which decides colour itself.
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

function renderStage() {
  const W = stage.clientWidth, H = stage.clientHeight;
  if (!W || !H) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  fitCanvas(canvas, dpr);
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
    if (L.sound_markers.on) drawSounds(ctx, project, dx);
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

// Shared by render/gl_cloud.js and render/stage_overlays.js, which both need the colouring this file
// resolves, and by the pointer handling below.
if (typeof module !== 'undefined') module.exports = { pointColours, presentationCamera, rgbCalibration, mountPose };
