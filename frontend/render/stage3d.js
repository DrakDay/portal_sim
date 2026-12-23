// The large picture: the simulator picture with its marks, the fused cloud, or any other picture of render/feeds.js.
//
// The stage exists once and moves into the page on screen (shell/navigation.js). This file chooses the camera and the
// layers. The drawing is in render/gl_cloud.js (the WebGL cloud) and render/stage_overlays.js (everything over it).
'use strict';
const canvas = $('stage-canvas');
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

// Draw the cloud with this key's colours and what the layers ask for. L is S.layers or the smaller set of the simulator
// picture; `own` is true for the cloud view, where the cloud itself is drawn.
function drawLayers(ctx, cam, rect, W, H, dpr, L, own) {
  const project = (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect), dx = displacement(), on = k => Boolean(L[k] && L[k].on);
  if (on('removed_bg')) drawRemovedBackground(ctx, project);
  if (on('lidar_fov')) for (const i of instruments('lidar')) drawFrustum(ctx, project, i, 0.7);
  if (on('rgb_frustum_outlines')) for (const i of instruments('rgb')) drawFrustum(ctx, project, i, 0.7);
  if (S.thermalLive && on('thermal_frustum_outlines')) for (const i of instruments('thermal')) drawFrustum(ctx, project, i, 0.7);
  if (on('coverage')) drawCoverage(ctx, project);
  if (own) drawRgbPlanes(ctx, cam, rect);
  if (own && on('lidar_accum') && S.cloud && S.cloud.xyz_b64) drawCloud(ctx, cam, rect, W, H, dpr, dx, project);
  if (on('lidar_scan')) drawScans(ctx, project);
  if (on('fusion_track') && S.fusion && S.fusion.tracks) drawTracks(ctx, project, S.fusion.tracks);
  if (on('fusion_bbox') && S.fusion && S.fusion.bbox_portal) drawBBox(ctx, project, S.fusion.bbox_portal);
  if (on('sensor_markers')) drawMarkers(ctx, project);
  if (S.thermalLive && on('thermal_hotspots')) drawHotspots(ctx, project, dx);
  if (on('sound_markers')) drawSounds(ctx, project, dx);
}
// The simulator picture's layers, one switch each (S.simLayers).
const SIM_LAYERS = [['marks', 'Finding markers'], ['box', 'Cart tracking box'], ['sensors', 'Instrument positions'], ['fov', 'Instrument fields of view'], ['lidar_scan', 'Current scan']];
function simLayers() {
  const has = k => ({ on: S.simLayers.has(k) });
  return {
    thermal_hotspots: has('marks'), sound_markers: has('marks'), fusion_bbox: has('box'), sensor_markers: has('sensors'),
    lidar_fov: has('fov'), rgb_frustum_outlines: has('fov'), thermal_frustum_outlines: has('fov'),
    lidar_scan: { ...S.layers.lidar_scan, on: S.simLayers.has('lidar_scan') },
  };
}

function renderStage() {
  const key = mainKey(), kind = feedKind(key), onCanvas = kind === 'sim' || kind === 'cloud';
  const W = canvas.parentElement.clientWidth, H = canvas.parentElement.clientHeight, t = feedTime(key);
  if (!W || !H) return;
  $('stage-name').textContent = feedName(key);
  $('stage-time').textContent = t === null || kind === 'map' ? '' : seconds(t, 2);
  canvas.hidden = !onCanvas; $('stage-pic').hidden = onCanvas;
  putMenus($('stage-tools'), stageToolsHtml(kind));
  S.hits = [];
  const none = $('stage-none');
  if (!onCanvas) {
    none.hidden = true;
    paintFeed($('stage-pic'), key, true);
    renderLegend(kind, key);
    renderReadout();
    return;
  }
  $('stage-readout').hidden = true;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  fitCanvas(canvas, dpr);
  const ctx = canvas.getContext('2d');
  ctx.save(); ctx.scale(dpr, dpr);
  ctx.fillStyle = themeColour('--well'); ctx.fillRect(0, 0, W, H);
  let missing = null;
  if (kind === 'sim') {
    const img = simFrameImage();
    if (img) {
      const rect = Projection.fitAspectRect(W, H, img.naturalWidth, img.naturalHeight);
      ctx.drawImage(img, rect.x, rect.y, rect.w, rect.h);
      const cam = simFrameCache.camera || presentationCamera();     // the pose this frame was rendered with
      if (cam) drawLayers(ctx, cam, rect, W, H, dpr, simLayers(), false);
    } else missing = feedMissing(key);
  } else {
    if (!S.orbit) applyOrbitPreset(S.disp.orbit_presets[0].name);
    if (S.followCart) S.orbit.target = cartCentre();
    const cam = Projection.makeOrbitCamera(S.orbit, W, H), rect = { x: 0, y: 0, w: W, h: H };
    drawGround(ctx, cam, rect);
    drawLayers(ctx, cam, rect, W, H, dpr, S.layers, true);
    if (!S.cloud || !S.cloud.xyz_b64) missing = S.cfg.fusion && !S.cfg.fusion.enabled ? 'The gateway is not running fusion' : feedMissing(key);
  }
  ctx.restore();
  none.hidden = missing === null; none.textContent = missing || '';
  renderLegend(kind, key);
}

// The cloud in a small picture: from the first preset, with the colours chosen for the large one.
function drawCloudThumb(el) {
  const p = S.disp.orbit_presets[0], [W, H, dpr] = fitCanvas(el);
  if (!W || !H) return;
  const d2r = Math.PI / 180, rect = { x: 0, y: 0, w: W, h: H }, ctx = el.getContext('2d');
  const cam = Projection.makeOrbitCamera({ yaw: p.yaw_deg * d2r, pitch: p.pitch_deg * d2r, dist: p.dist_m, target: cartCentre() }, W, H);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, W, H);
  drawCloud(ctx, cam, rect, W, H, dpr, displacement(), (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect));
}

// ---------------------------------------------------------------- the buttons over the picture
const CLOUD_MODES = [['rgb', 'Colour'], ['thermal', 'Temperature'], ['device', 'By LiDAR'], ['range', 'Range']];
const SCAN_MODES = [['device', 'Plain'], ['range', 'Range'], ['intensity', 'Intensity']];
const orbitChoices = () => S.disp.orbit_presets.map(o => [o.name, o.label]);
const nameOf = (choices, v) => (choices.find(c => c[0] === v) || [null, 'Free view'])[1];
function stageToolsHtml(kind) {
  if (kind === 'sim') {
    const presets = Object.entries(S.cfg.presets).map(([k, p]) => [k, p.label]), cur = S.freeCam ? null : S.status && S.status.preset;
    return menuHtml('simlay', 'Markers', SIM_LAYERS.map(([k, n]) => `<button data-act="simlayer:${k}" class="${S.simLayers.has(k) ? 'on' : ''}">${n}</button>`).join('')) +
      (isReplay() || !S.conn ? '' : menuHtml('preset', nameOf(presets, cur), choicesHtml('preset', presets, cur) + '<p>Drag to rotate, right-drag to pan, wheel to zoom, double-click to reset</p>'));
  }
  if (kind === 'cloud' && S.page !== 'fusion') {
    return menuHtml('mode', nameOf(CLOUD_MODES, S.layers.lidar_accum.colorMode), choicesHtml('mode', CLOUD_MODES, S.layers.lidar_accum.colorMode)) +
      menuHtml('orbit', 'View', choicesHtml('orbit', orbitChoices(), S.preset));
  }
  return kind === 'lidar' ? segHtml('scanview', SCAN_MODES, S.scanMode) : '';
}
ACTIONS.simlayer = k => { if (!S.simLayers.delete(k)) S.simLayers.add(k); syncSubscriptions(); schedule('stage'); };
ACTIONS.preset = k => { S.freeCam = null; S.lastPreset = k; closeMenus(); send('view', { preset: k }); schedule('stage'); };
ACTIONS.mode = m => { FusionLogic.setFusedColorMode(S.layers, m); closeMenus(); schedule('stage', 'feeds', 'page'); };
ACTIONS.orbit = name => { applyOrbitPreset(name); closeMenus(); };
ACTIONS.scanview = m => { S.scanMode = m; schedule('stage'); };

// ---------------------------------------------------------------- what the colours mean
const rampHtml = (gradient, lo, hi) => `<span>${lo}</span><i class="grd" style="background:${gradient}"></i><span>${hi}</span>`;
const rampCss = toRgb => `linear-gradient(90deg,${[0, 0.25, 0.5, 0.75, 1].map(u => Projection.rgbCss(toRgb(u))).join(',')})`;
const percentText = v => `${(100 * v).toFixed(0)}%`;
function cloudLegend() {
  const mode = S.layers.lidar_accum.colorMode, d = S.disp;
  if (!S.cloud) return '';
  if (mode === 'thermal') {
    const r = FusionLogic.resolveThermalRange(S.cloud, null, d), i = thermalInfo();
    return r ? rampHtml(Projection.ironPaletteGradientCss(d.thermal.palette), `${r[0].toFixed(0)} °C`, `${r[1].toFixed(0)} °C`) +
      (i.state === 'ok' ? `<span class="dim">${percentText(i.coverage)} of points measured; grey points were not</span>` : '') : '<span>No temperature yet</span>';
  }
  if (mode === 'device') return (S.cloud.sources || []).map(s => `<i style="background:${lidarHex(s)}"></i><span>first seen by ${esc(Labels.instrumentLabel(instrument(s)))}</span>`).join('');
  if (mode === 'range') {
    const [lo, hi] = d.range_color_m;
    return rampHtml(rampCss(u => Projection.rangeToRgb(lo + u * (hi - lo), lo, hi)), `${lo} m`, `${hi} m`) + '<span class="dim">distance to the LiDAR</span>';
  }
  const i = FusionLogic.fusedCloudColourInfo(S.cloud);
  return i.state === 'ok' ? `<span>Cameras coloured ${percentText(i.coverage)} of points; grey points were not seen</span>` : '<span>No camera colour this time</span>';
}
function thermalInfo() {
  const dec = S.cloud && S.cloud.xyz_b64 ? decodedCloud(S.cloud) : null;
  return FusionLogic.fusedCloudThermalInfo(S.cloud, dec && dec.thermal);
}
function renderLegend(kind, key) {
  const d = S.disp, iron = Projection.ironPaletteGradientCss(d.thermal.palette);
  let html = '';
  if (kind === 'cloud') html = cloudLegend();
  else if (kind === 'thermal' && feedTime(key) !== null) {
    const r = currentFrame(key).range_c || d.thermal.range_c;
    html = rampHtml(iron, `${(+r[0]).toFixed(0)} °C`, `${(+r[1]).toFixed(0)} °C`);
  } else if (kind === 'acoustic' && currentSound(key)) {
    const a = currentSound(key), x = soundMirrored(key) ? [a.x_m[1], a.x_m[0]] : a.x_m;
    html = rampHtml(iron, `${d.acoustic_range_db[0]} dB`, `${d.acoustic_range_db[1]} dB`) +
      `<span class="dim">left x = ${fmt(x[0], 1)} m, right x = ${fmt(x[1], 1)} m, height ${fmt(a.z_m[0], 1)} to ${fmt(a.z_m[1], 1)} m</span>`;
  } else if (kind === 'lidar' && S.scanMode !== 'device' && S.scans[key]) {
    const range = S.scanMode === 'range', [lo, hi] = range ? d.range_color_m : d.intensity_color_range;
    const ramp = range ? Projection.rangeToRgb : Projection.intensityToRgb;
    html = rampHtml(rampCss(u => ramp(lo + u * (hi - lo), lo, hi)), `${lo}${range ? ' m' : ''}`, `${hi}${range ? ' m' : ''}`);
  }
  put($('legend'), html);
  $('legend').hidden = !html;
}
// The temperature under the pointer, from the frame's own temperature grid.
function renderReadout() {
  const el = $('stage-readout'), key = mainKey(), f = feedKind(key) === 'thermal' ? currentFrame(key) : null;
  el.hidden = !f || !S.cursor;
  if (el.hidden) return;
  const grid = decodedGrid(key, f), v = grid ? FusionLogic.sampleRadiometricGrid(grid, S.cursor.normX, S.cursor.normY) : null;
  el.textContent = !v ? 'No temperature data' : v.valid ? `${v.tempC.toFixed(1)} °C` : 'Not measured here';
  el.style.left = `${S.cursor.x}px`; el.style.top = `${S.cursor.y}px`;
}

// A frame is decoded off-screen and drawn once decoded: drawing an <img> whose src was just replaced blanks the canvas
// until the decode finishes.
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

if (typeof module !== 'undefined') module.exports = { pointColours, presentationCamera, rgbCalibration, mountPose, drawLayers };
