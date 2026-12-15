// Unified Fusion View + Sensors Viewer over the gateway's /api/events SSE stream (same origin, loopback only).
// Missing or stale data is shown honestly: never interpolated, never filled from neighbours, never faked.
'use strict';
const $ = id => document.getElementById(id);
const fmt = (v, d = 2, unit = '') => (v === null || v === undefined || Number.isNaN(v)) ? '—' : `${(+v).toFixed(d)}${unit}`;

const S = {
  cfg: null, clientId: null, lastSubSig: null,
  acqKey: null, epoch: null, generation: null, pass_id: null,
  status: null, meta: null, health: null, fusion: null, cloud: null,
  frame: null, instrumentFrames: {}, scans: {}, removedBg: {}, conn: false, pending: false,
  page: 'overview', selected: null,
  viewMode: 'sim', userChoseMode: false, autoReplayNotice: null,
  layers: FusionLogic.createLayerState(),
  scanPointBudget: null,
  layerPanelCollapsed: false,
  plannedUserExpanded: null,
  inspectorOpen: false,
  inspectedDevice: null,
  fusionCam: null,
  userOrbitedFusion: false,
  hitTargets: [],
  decodedScans: {},      // stream -> {key, xyz, range, intensity}
  decodedBg: {},         // stream -> {key, xyz}
  decodedCloud: null,    // {cloudRef, key, xyz, src, rgb, coloured, range, thermal}
  thermalLive: false,
  prevNonThermalMode: 'rgb',
  activeThermalPreviewStream: null,
  decodedThermalGrids: {}, // stream -> {frameRef, decoded}
  simThermalCursor: null,
  devThermalCursor: null,
  browser: { frames: [], lastSeq: null, missingSeq: 0, e2e: [] },
};

const pipPc = new PointCloudView($('pip-canvas'), { yaw: -2.42, pitch: 0.48, dist: 1.55, target: [0, 0, 0.14], gridExtent: 1.0, gridStep: 0.25 });
const devpc = new PointCloudView($('dev-pc'));

// ---------------------------------------------------------------- coalesced rAF render scheduler
// Coalesces bursts of SSE events, image loads, and mouse-orbit drags into at most one screen-frame redraw.
const _dirty = { header: false, controls: false, chrome: false, health: false, inspector: false, stage: false, pip: false, sensors: false };
let _rafPending = 0;

function flushScheduledRender() {
  _rafPending = 0;
  const d = { ..._dirty };
  for (const k of Object.keys(_dirty)) _dirty[k] = false;
  if (d.header) renderHeader();
  if (d.controls) renderControls();
  if (d.chrome) renderFusionChrome();
  if (d.health) renderHealthStrip();
  if (d.inspector) renderInspector();
  if (d.stage) renderStage();
  if (d.pip) renderPiP();
  if (d.sensors) renderSensors();
}

function scheduleRender(flags) {
  for (const [k, v] of Object.entries(flags)) {
    if (v && k in _dirty) _dirty[k] = true;
  }
  if (!_rafPending) {
    _rafPending = requestAnimationFrame(flushScheduledRender);
  }
}

// ---------------------------------------------------------------- persistent GPU point-cloud renderer (reused VBOs)
// Draws the fused coloured cloud on an offscreen WebGL canvas with persistent GPU vertex buffers (rebuilt only when
// point capacity grows; uploaded via bufferSubData only when cloud/mode/style changes). Falls back cleanly to 2D canvas
// if WebGL is unavailable or camera distortion is non-zero.
class GlPointCloudLayer {
  constructor() {
    this.canvas = document.createElement('canvas');
    this.gl = null;
    this.ready = false;
    this.capacity = 0;
    this.posData = new Float32Array(0);
    this.colData = new Uint8Array(0);
    this.posBuf = null;
    this.colBuf = null;
    this.uploadKey = null;
    this.nUncol = 0;
    this.nTotal = 0;
    try {
      const gl = this.canvas.getContext('webgl', { alpha: true, antialias: false, depth: false, premultipliedAlpha: true, preserveDrawingBuffer: false });
      if (!gl) return;
      const vsSrc = `
        attribute vec3 aPos;
        attribute vec3 aCol;
        uniform vec3 uEye, uRight, uUp, uForward;
        uniform vec4 uIntr;       // fx, fy, cx, cy
        uniform vec4 uRect;       // x, y, w, h (CSS px)
        uniform vec2 uImgSize;    // intr.width, intr.height
        uniform vec2 uCanvasSize; // cssW, cssH
        uniform float uDx;
        uniform float uPointSize;
        varying vec3 vCol;
        void main() {
          vec3 p = vec3(aPos.x + uDx, aPos.y, aPos.z) - uEye;
          float depth = dot(p, uForward);
          if (depth < 0.05) {
            gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
            gl_PointSize = 0.0;
          } else {
            float xCam = dot(p, uRight);
            float yCam = dot(p, uUp);
            float u = uIntr.z + uIntr.x * (xCam / depth);
            float v = uIntr.w - uIntr.y * (yCam / depth);
            float sx = uRect.x + (u / uImgSize.x) * uRect.z;
            float sy = uRect.y + (v / uImgSize.y) * uRect.w;
            gl_Position = vec4((sx / uCanvasSize.x) * 2.0 - 1.0, 1.0 - (sy / uCanvasSize.y) * 2.0, 0.0, 1.0);
            gl_PointSize = uPointSize;
          }
          vCol = aCol;
        }`;
      const fsSrc = `
        precision mediump float;
        uniform float uAlpha;
        varying vec3 vCol;
        void main() {
          gl_FragColor = vec4(vCol * uAlpha, uAlpha);
        }`;
      const compile = (type, src) => {
        const sh = gl.createShader(type);
        gl.shaderSource(sh, src);
        gl.compileShader(sh);
        if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) return null;
        return sh;
      };
      const vs = compile(gl.VERTEX_SHADER, vsSrc);
      const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
      if (!vs || !fs) return;
      const prog = gl.createProgram();
      gl.attachShader(prog, vs);
      gl.attachShader(prog, fs);
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) return;
      this.gl = gl;
      this.prog = prog;
      this.aPos = gl.getAttribLocation(prog, 'aPos');
      this.aCol = gl.getAttribLocation(prog, 'aCol');
      this.u = {};
      for (const name of ['uEye', 'uRight', 'uUp', 'uForward', 'uIntr', 'uRect', 'uImgSize', 'uCanvasSize', 'uDx', 'uPointSize', 'uAlpha']) {
        this.u[name] = gl.getUniformLocation(prog, name);
      }
      this.posBuf = gl.createBuffer();
      this.colBuf = gl.createBuffer();
      this.ready = true;
    } catch (_) {
      this.ready = false;
    }
  }

  _ensureCapacity(n) {
    if (n <= this.capacity) return;
    let cap = Math.max(4096, this.capacity || 4096);
    while (cap < n) cap *= 2;
    this.capacity = cap;
    this.posData = new Float32Array(cap * 3);
    this.colData = new Uint8Array(cap * 3);
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf);
    gl.bufferData(gl.ARRAY_BUFFER, this.posData.byteLength, gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf);
    gl.bufferData(gl.ARRAY_BUFFER, this.colData.byteLength, gl.DYNAMIC_DRAW);
  }

  uploadIfNeeded(dec, cloud, mode, disp) {
    if (!this.ready) return;
    const n = dec.xyz.length / 3;
    const unc = disp.uncoloured;
    const thDisp = disp.thermal;
    const rng = disp.range_color_m;
    const thRng = mode === 'thermal' ? FusionLogic.resolveThermalRange(cloud, null, disp) : null;
    const srcSig = mode === 'device' ? (cloud.sources || []).join(',') : '';
    const thSig = mode === 'thermal' && thRng ? `${thRng[0]}:${thRng[1]}|${thDisp.unobserved_color}|${thDisp.palette}` : '';
    const key = `${dec.key}|${mode}|${unc.color}|${rng[0]}:${rng[1]}|${srcSig}|${thSig}`;
    if (this.uploadKey === key) return;
    this.uploadKey = key;
    this.nTotal = n;
    if (n === 0) { this.nUncol = 0; return; }
    this._ensureCapacity(n);

    const xyz = dec.xyz;
    const uncRgb = Projection.hexToRgb(unc.color);
    const pos = this.posData;
    const col = this.colData;

    // Pack uncoloured/unobserved points first [0..nUncol), coloured/measured points second [nUncol..n) in two linear passes.
    let nUncol = 0;
    if (mode === 'device') {
      const srcPalette = (cloud.sources || []).map(s => rgbForLidar(s) || uncRgb);
      for (let i = 0; i < n; i++) {
        const c = srcPalette[dec.src[i]] || uncRgb;
        pos[3 * i] = xyz[3 * i]; pos[3 * i + 1] = xyz[3 * i + 1]; pos[3 * i + 2] = xyz[3 * i + 2];
        col[3 * i] = c[0]; col[3 * i + 1] = c[1]; col[3 * i + 2] = c[2];
      }
      nUncol = 0;
    } else if (mode === 'thermal') {
      const thUncRgb = Projection.hexToRgb(thDisp.unobserved_color);
      const th = dec.thermal;
      const hasTh = Boolean(th && th.temperature && th.observed && thRng);
      if (!hasTh) {
        for (let i = 0; i < n; i++) {
          pos[3 * i] = xyz[3 * i]; pos[3 * i + 1] = xyz[3 * i + 1]; pos[3 * i + 2] = xyz[3 * i + 2];
          col[3 * i] = thUncRgb[0]; col[3 * i + 1] = thUncRgb[1]; col[3 * i + 2] = thUncRgb[2];
        }
        nUncol = n;
      } else {
        const obs = th.observed, temp = th.temperature;
        const pal = thDisp.palette;
        for (let i = 0; i < n; i++) {
          if (obs[i] !== 1 || !Number.isFinite(temp[i])) nUncol++;
        }
        let wU = 0, wC = nUncol;
        for (let i = 0; i < n; i++) {
          const isM = obs[i] === 1 && Number.isFinite(temp[i]);
          const o = (isM ? wC++ : wU++) * 3;
          pos[o] = xyz[3 * i]; pos[o + 1] = xyz[3 * i + 1]; pos[o + 2] = xyz[3 * i + 2];
          if (isM) {
            const c = Projection.temperatureToRgb(temp[i], thRng[0], thRng[1], pal) || thUncRgb;
            col[o] = c[0]; col[o + 1] = c[1]; col[o + 2] = c[2];
          } else {
            col[o] = thUncRgb[0]; col[o + 1] = thUncRgb[1]; col[o + 2] = thUncRgb[2];
          }
        }
      }
    } else if (mode === 'range') {
      const rArr = dec.range;
      let wU = 0;
      for (let i = 0; i < n; i++) {
        if (!rArr || !Number.isFinite(rArr[i])) nUncol++;
      }
      let wC = nUncol;
      for (let i = 0; i < n; i++) {
        const ok = Boolean(rArr && Number.isFinite(rArr[i]));
        const o = (ok ? wC++ : wU++) * 3;
        pos[o] = xyz[3 * i]; pos[o + 1] = xyz[3 * i + 1]; pos[o + 2] = xyz[3 * i + 2];
        if (ok) {
          const css = Projection.colorByRange(rArr[i], rng[0], rng[1]);
          const m = css.match(/\d+/g);
          col[o] = +m[0]; col[o + 1] = +m[1]; col[o + 2] = +m[2];
        } else {
          col[o] = uncRgb[0]; col[o + 1] = uncRgb[1]; col[o + 2] = uncRgb[2];
        }
      }
    } else {
      const hasRgb = Boolean(dec.rgb && dec.coloured);
      if (!hasRgb) {
        for (let i = 0; i < n; i++) {
          pos[3 * i] = xyz[3 * i]; pos[3 * i + 1] = xyz[3 * i + 1]; pos[3 * i + 2] = xyz[3 * i + 2];
          col[3 * i] = uncRgb[0]; col[3 * i + 1] = uncRgb[1]; col[3 * i + 2] = uncRgb[2];
        }
        nUncol = n;
      } else {
        const cFlag = dec.coloured;
        const rgb = dec.rgb;
        for (let i = 0; i < n; i++) { if (cFlag[i] !== 1) nUncol++; }
        let wU = 0, wC = nUncol;
        for (let i = 0; i < n; i++) {
          const isC = cFlag[i] === 1;
          const o = (isC ? wC++ : wU++) * 3;
          pos[o] = xyz[3 * i]; pos[o + 1] = xyz[3 * i + 1]; pos[o + 2] = xyz[3 * i + 2];
          if (isC) {
            col[o] = rgb[3 * i]; col[o + 1] = rgb[3 * i + 1]; col[o + 2] = rgb[3 * i + 2];
          } else {
            col[o] = uncRgb[0]; col[o + 1] = uncRgb[1]; col[o + 2] = uncRgb[2];
          }
        }
      }
    }
    this.nUncol = nUncol;
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf);
    gl.bufferSubData(gl.ARRAY_BUFFER, 0, pos.subarray(0, n * 3));
    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf);
    gl.bufferSubData(gl.ARRAY_BUFFER, 0, col.subarray(0, n * 3));
  }

  draw(camera, rect, cssW, cssH, dpr, dx, colStyle, uncStyle) {
    if (!this.ready || this.nTotal === 0) return false;
    const intr = camera.intrinsics;
    if (!Projection.distortionIsZero(intr.distortion)) return false;
    const pw = Math.max(1, Math.round(cssW * dpr));
    const ph = Math.max(1, Math.round(cssH * dpr));
    if (this.canvas.width !== pw || this.canvas.height !== ph) {
      this.canvas.width = pw;
      this.canvas.height = ph;
    }
    const gl = this.gl;
    gl.viewport(0, 0, pw, ph);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.useProgram(this.prog);

    const pose = camera.pose;
    gl.uniform3f(this.u.uEye, pose.eye[0], pose.eye[1], pose.eye[2]);
    gl.uniform3f(this.u.uRight, pose.right[0], pose.right[1], pose.right[2]);
    gl.uniform3f(this.u.uUp, pose.up[0], pose.up[1], pose.up[2]);
    gl.uniform3f(this.u.uForward, pose.forward[0], pose.forward[1], pose.forward[2]);
    gl.uniform4f(this.u.uIntr, intr.fx, intr.fy, intr.cx, intr.cy);
    gl.uniform4f(this.u.uRect, rect.x, rect.y, rect.w, rect.h);
    gl.uniform2f(this.u.uImgSize, intr.width, intr.height);
    gl.uniform2f(this.u.uCanvasSize, cssW, cssH);
    gl.uniform1f(this.u.uDx, dx);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf);
    gl.enableVertexAttribArray(this.aPos);
    gl.vertexAttribPointer(this.aPos, 3, gl.FLOAT, false, 0, 0);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf);
    gl.enableVertexAttribArray(this.aCol);
    gl.vertexAttribPointer(this.aCol, 3, gl.UNSIGNED_BYTE, true, 0, 0);

    if (this.nUncol > 0 && uncStyle.alpha > 0) {
      gl.uniform1f(this.u.uAlpha, uncStyle.alpha);
      gl.uniform1f(this.u.uPointSize, uncStyle.sizePx * dpr);
      gl.drawArrays(gl.POINTS, 0, this.nUncol);
    }
    const nCol = this.nTotal - this.nUncol;
    if (nCol > 0 && colStyle.alpha > 0) {
      gl.uniform1f(this.u.uAlpha, colStyle.alpha);
      gl.uniform1f(this.u.uPointSize, colStyle.sizePx * dpr);
      gl.drawArrays(gl.POINTS, this.nUncol, nCol);
    }
    return true;
  }
}

const glCloudLayer = new GlPointCloudLayer();

// ---------------------------------------------------------------- config-driven palette & discovery
function displayConfigCheck() {
  return FusionLogic.validateDisplayConfig(S.cfg);
}

function displayCfg() {
  const res = displayConfigCheck();
  return res.ok ? res.display : null;
}

function lidarStreamIds() {
  const fromInst = (S.cfg && S.cfg.instruments || []).filter(i => i.type === 'lidar').map(i => i.id);
  const fromScans = Object.keys(S.scans || {});
  const fromMeta = Object.entries((S.meta && S.meta.devices) || {}).filter(([, d]) => d.kind === 'lidar').map(([k]) => k);
  return [...new Set([...fromInst, ...fromMeta, ...fromScans])].sort();
}

function hexForLidar(stream) {
  const disp = displayCfg();
  if (!disp) return null;
  const pal = disp.colors.lidar_palette;
  const ids = lidarStreamIds();
  const idx = Math.max(0, ids.indexOf(stream));
  return pal[idx % pal.length];
}

function rgbForLidar(stream) {
  const hex = hexForLidar(stream);
  return hex ? Projection.hexToRgb(hex) : null;
}

function colorForDevice(id) {
  const disp = displayCfg();
  if (!disp) return null;
  const c = disp.colors;
  const inst = (S.cfg && S.cfg.instruments || []).find(i => i.id === id);
  const kind = inst ? inst.type : (S.health && S.health.devices && S.health.devices[id] && S.health.devices[id].kind);
  if (kind === 'lidar') return hexForLidar(id);
  if (kind === 'rgb') return c.rgb;
  if (kind === 'thermal') return c.thermal;
  if (kind === 'acoustic') return c.acoustic;
  return c.presentation;
}

function applyPaletteTokens() {
  const disp = displayCfg();
  if (!disp) return;
  const c = disp.colors;
  const root = document.documentElement.style;
  root.setProperty('--accent-primary', c.lidar_palette[0]);
  root.setProperty('--accent-fusion', c.fusion_bbox);
  root.setProperty('--accent-rgb', c.rgb);
  const setBg = (id, col) => { const el = $(id); if (el) el.style.background = col; };
  const setCol = (id, col) => { const el = $(id); if (el) el.style.color = col; };
  setBg('swatch-lidar_accum', c.fusion_accum);
  setCol('swatch-fusion_bbox', c.fusion_bbox);
  setBg('swatch-alerts', c.alerts);
  setBg('swatch-sensor_markers', c.lidar_palette[0]);
  setCol('swatch-lidar_fov', c.lidar_palette[0]);
  setCol('swatch-rgb_frustum_outlines', c.rgb);
  setBg('swatch-removed_bg', c.removed_bg);
  setCol('swatch-coverage', c.coverage);
  setBg('leg-obs-dot', c.lidar_palette[0]);
  setCol('leg-blind-dot', c.coverage);
  setCol('leg-grid-dot', c.ref_grid);
  setBg('swatch-thermal', c.thermal);
  setBg('swatch-thermal-live', c.thermal);
  setBg('sim-thermal-swatch', c.thermal);
  setBg('swatch-acoustic', c.acoustic);
  const ironCss = Projection.ironPaletteGradientCss(disp.thermal ? disp.thermal.palette : 'iron');
  if (ironCss) document.querySelectorAll('.ramp-bar.thermal-iron').forEach(el => { el.style.background = ironCss; });
  const pair = $('swatch-lidar-pair');
  if (pair) {
    pair.innerHTML = lidarStreamIds().map(id =>
      `<span class="swatch circle" style="background:${hexForLidar(id)};" title="${id}"></span>`
    ).join('');
  }
}

// ---------------------------------------------------------------- two-mode view & presentation camera
function hasPresentationStream() {
  return Boolean(S.meta && S.meta.streams && S.meta.streams.presentation);
}

function rgbInstruments() { return ((S.cfg && S.cfg.instruments) || []).filter(i => i.type === 'rgb'); }
function thermalInstruments() { return ((S.cfg && S.cfg.instruments) || []).filter(i => i.type === 'thermal'); }
function thermalStreamIds() {
  const fromInst = thermalInstruments().map(i => i.id);
  const fromMeta = Object.entries((S.meta && S.meta.devices) || {}).filter(([, d]) => d.kind === 'thermal').map(([k]) => k);
  const fromFrames = Object.entries(S.instrumentFrames || {}).filter(([, f]) => f && f.kind === 'thermal').map(([k]) => k);
  return [...new Set([...fromInst, ...fromMeta, ...fromFrames])].sort();
}

function syncThermalAvailability() {
  const disp = displayCfg();
  const prevLive = S.thermalLive;
  const curFrames = {};
  for (const [k, f] of Object.entries(S.instrumentFrames || {})) {
    if (f && Acq.isCurrent(S, f)) curFrames[k] = f;
  }
  S.thermalLive = FusionLogic.hasThermalData({
    healthDevices: S.health && S.health.devices,
    meta: S.meta,
    cloud: S.cloud,
    fusion: S.fusion,
    instrumentFrames: curFrames,
  });
  FusionLogic.syncThermalLayerAvailability(S.layers, S.thermalLive, disp && disp.thermal);
  const thIds = thermalStreamIds();
  if (S.thermalLive && (!S.activeThermalPreviewStream || !thIds.includes(S.activeThermalPreviewStream))) {
    S.activeThermalPreviewStream = thIds[0] || null;
  }
  if (S.thermalLive !== prevLive) {
    syncStreamSubscriptions();
  }
  return S.thermalLive;
}

function syncViewModeResolution() {
  const metaKnown = S.meta !== null;
  const hasPres = hasPresentationStream();
  const res = FusionLogic.resolveViewMode({
    currentMode: S.viewMode,
    userChoseMode: S.userChoseMode,
    source: S.cfg ? S.cfg.source : 'live',
    metaKnown,
    hasPresentationStream: hasPres,
  });
  const prevMode = S.viewMode;
  S.viewMode = res.mode;
  S.autoReplayNotice = res.notice;
  if (S.viewMode !== prevMode) syncStreamSubscriptions();
  document.querySelectorAll('#mode-switch .seg-btn').forEach(b => {
    b.classList.toggle('active', b.dataset.mode === S.viewMode);
  });
  const simTag = $('mode-sim-tag');
  if (simTag) {
    if (S.cfg && S.cfg.source === 'replay' && metaKnown && !hasPres) {
      simTag.textContent = '未录制'; simTag.className = 'mini-tag miss';
    } else {
      simTag.textContent = '演示·非仪器'; simTag.className = 'mini-tag';
    }
  }
}

function rgbCameraCalibration(camId) {
  const f = (S.instrumentFrames || {})[camId];
  if (f && Acq.isCurrent(S, f) && f.camera && f.camera.intrinsics && f.camera.pose) {
    return f.camera;
  }
  const devMeta = S.meta && S.meta.devices && S.meta.devices[camId];
  if (devMeta && devMeta.intrinsics) {
    if (devMeta.pose) return { intrinsics: devMeta.intrinsics, pose: devMeta.pose };
    if (devMeta.origin && devMeta.rpy_deg) {
      return Projection.cameraFromOriginRpy(devMeta.origin, devMeta.rpy_deg, devMeta.intrinsics);
    }
  }
  const inst = rgbInstruments().find(i => i.id === camId);
  if (inst && inst.intrinsics) {
    if (inst.pose) return { intrinsics: inst.intrinsics, pose: inst.pose };
    if (inst.origin && inst.rpy_deg) {
      return Projection.cameraFromOriginRpy(inst.origin, inst.rpy_deg, inst.intrinsics);
    }
  }
  return null;
}

function rgbPlaneDepthM(inst, disp) {
  const rf = disp.rgb_frustum;
  return (inst && inst.mount === 'beam_center') ? rf.top_plane_depth_m : rf.side_plane_depth_m;
}

function activePresentationCamera() {
  if (S.frame && Acq.isCurrent(S, S.frame) && S.frame.camera) return S.frame.camera;
  if (S.status && S.status.camera) return S.status.camera;
  const pres = S.meta && S.meta.streams && S.meta.streams.presentation;
  const presetName = (S.status && S.status.preset) || (S.cfg && S.cfg.default_preset);
  if (pres && pres.preset_cameras && presetName && pres.preset_cameras[presetName]) return pres.preset_cameras[presetName];
  if (pres && pres.camera) return pres.camera;
  const cfgCams = S.cfg && S.cfg.presentation && S.cfg.presentation.preset_cameras;
  return (cfgCams && presetName && cfgCams[presetName]) || null;
}

function syncFusionOrbitFromPreset() {
  if (S.userOrbitedFusion) return;
  const cam = activePresentationCamera();
  if (cam && cam.pose && cam.pose.eye && cam.pose.target) {
    const orb = Projection.orbitFromPose(cam.pose.eye, cam.pose.target);
    if (orb) { S.fusionCam = orb; return; }
  }
  const presets = S.cfg && S.cfg.presets;
  const presetName = (S.status && S.status.preset) || (S.cfg && S.cfg.default_preset);
  const p = presets && presetName && presets[presetName];
  if (p && p.eye && p.target) {
    const orb = Projection.orbitFromPose(p.eye, p.target);
    if (orb) S.fusionCam = orb;
  }
}

// ---------------------------------------------------------------- per-client SSE stream subscriptions
function selectedDeviceKind() {
  if (!S.selected) return null;
  const inst = ((S.cfg && S.cfg.instruments) || []).find(i => i.id === S.selected);
  if (inst) return inst.type;
  const d = S.health && S.health.devices && S.health.devices[S.selected];
  return (d && d.kind) || (S.selected === 'presentation' ? 'presentation' : null);
}

function currentSubscriptions() {
  return FusionLogic.computeStreamSubscriptions({
    page: S.page,
    viewMode: S.viewMode,
    selectedDevice: S.selected,
    selectedKind: selectedDeviceKind(),
    layers: S.layers,
    thermalIds: thermalStreamIds(),
    thermalLive: S.thermalLive,
    activeThermalPreviewStream: S.activeThermalPreviewStream,
  });
}

function syncStreamSubscriptions() {
  if (!S.clientId) return;
  const subs = currentSubscriptions();
  const sig = JSON.stringify(subs);
  if (sig === S.lastSubSig) return;
  S.lastSubSig = sig;
  postDisplayOptions({ client_id: S.clientId, subscriptions: subs });
}

function ensureRgbImageDecoded(stream) {
  const f = (S.instrumentFrames || {})[stream];
  if (!f || !Acq.isCurrent(S, f) || !f.jpeg_b64) return;
  if (rgbImages[stream] && rgbImages[stream].frame === f) return;
  const image = new Image();
  image.addEventListener('load', () => {
    if (S.instrumentFrames[stream] === f && Acq.isCurrent(S, f)) {
      rgbImages[stream] = { image, frame: f };
      if (S.page === 'overview' && S.viewMode === 'fusion') { scheduleRender({ stage: true }); }
    }
  });
  image.src = 'data:image/jpeg;base64,' + f.jpeg_b64;
}

// ---------------------------------------------------------------- pages
function showPage() {
  const hash = (location.hash || '#overview').slice(1);
  S.page = (hash === 'sensors') ? 'sensors' : 'overview';
  $('page-overview').hidden = S.page !== 'overview';
  $('page-sensors').hidden = S.page !== 'sensors';
  document.querySelectorAll('nav a[data-page]').forEach(a => a.classList.toggle('active', a.dataset.page === S.page));
  syncStreamSubscriptions();
  syncImages();
  if (S.page === 'sensors') scheduleRender({ sensors: true });
  else scheduleRender({ stage: true, pip: true });
}
window.addEventListener('hashchange', showPage);

// ---------------------------------------------------------------- controls
async function send(cmd, args = {}) {
  if (S.pending) return;
  S.pending = true; renderControls();
  const btn = document.querySelector(`[data-cmd="${cmd}"]`); if (btn) btn.classList.add('busy');
  $('ack').className = 'ack-pill mono'; $('ack').textContent = `${cmd} … 等待仿真确认`;
  const t0 = performance.now();
  try {
    const r = await fetch('/api/control', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ cmd, args }) });
    const a = await r.json();
    const ms = (performance.now() - t0).toFixed(0);
    $('ack').className = 'ack-pill mono ' + (a.ok ? 'ok' : 'err');
    $('ack').textContent = a.ok ? `✓ ${cmd} 已确认 → ${a.state} (${ms} ms)` : `✗ ${cmd}: ${a.error}`;
  } catch (e) {
    $('ack').className = 'ack-pill mono err'; $('ack').textContent = `✗ ${cmd}: ${e}`;
  } finally {
    S.pending = false; if (btn) btn.classList.remove('busy'); renderControls();
  }
}

document.querySelectorAll('[data-cmd]').forEach(b => b.addEventListener('click', () => send(b.dataset.cmd)));
$('speed').addEventListener('change', e => send('speed', { rate: e.target.value === 'max' ? null : +e.target.value }));
$('dev-select').addEventListener('change', e => {
  S.selected = e.target.value;
  S.devThermalCursor = null;
  syncStreamSubscriptions();
  syncImages();
  scheduleRender({ sensors: true });
});

$('mode-switch').addEventListener('click', e => {
  const b = e.target.closest('[data-mode]');
  if (!b) return;
  S.viewMode = b.dataset.mode; S.userChoseMode = true;
  syncStreamSubscriptions();
  syncImages();
  if (S.viewMode === 'fusion') {
    for (const cid of currentSubscriptions().rgb_streams) ensureRgbImageDecoded(cid);
  }
  scheduleRender({ controls: true, chrome: true, stage: true, pip: true });
});

function renderControls() {
  syncViewModeResolution();
  const st = S.status ? S.status.state : null;
  const live = S.cfg && S.cfg.source === 'live';
  const allowed = { start: ['idle', 'completed'], pause: ['running'], resume: ['paused'], reset: ['idle', 'running', 'paused', 'completed'] };
  document.querySelectorAll('[data-cmd]').forEach(b => {
    const cmd = b.dataset.cmd;
    b.disabled = S.pending || !S.conn || !allowed[cmd].includes(st);
    b.classList.toggle('primary', (cmd === 'start' && st === 'idle') || (cmd === 'resume' && st === 'paused'));
  });
  $('speed').disabled = S.pending || !S.conn;
  const presetsEnabled = !S.pending && S.conn && live && st !== 'stopped' && S.viewMode === 'sim';
  document.querySelectorAll('#views button').forEach(b => {
    b.disabled = !presetsEnabled;
    b.classList.toggle('active', S.status && S.status.preset === b.dataset.preset);
    b.title = !live ? '回放：已录制视角不可实时切换'
      : (S.viewMode !== 'sim' ? '仅在仿真视图 Sim View 下可切换演示相机预设' : `切换演示相机至 ${b.textContent}（不影响仪器外参）`);
  });
  const rate = S.status ? S.status.requested_rate : undefined;
  if (rate !== undefined && document.activeElement !== $('speed')) $('speed').value = rate === null ? 'max' : String(rate);
}

// ---------------------------------------------------------------- header & timeline
function renderHeader() {
  const src = S.cfg ? S.cfg.source : null;
  const st = (S.status && S.status.state) || 'idle';
  const b = $('source-badge');
  b.className = 'mode-badge ' + (src || '') + (src === 'live' && st === 'running' ? ' pulsing' : '');
  $('source-badge-text').textContent = src === 'live' ? 'LIVE' : src === 'replay' ? 'REPLAY' : '—';
  b.title = src === 'live' ? 'Isaac Sim 实时仿真（仿真可慢于墙钟，见运行时实测 RTF）' : '回放已录制 pass，不是实时数据';

  const s = S.status || {};
  $('h-pass').textContent = S.pass_id || '—（空闲）';
  $('h-epoch').textContent = S.epoch !== null && S.epoch !== undefined ? `Ep ${S.epoch}` : '—';
  $('h-simt').innerHTML = s.sim_t === null || s.sim_t === undefined
    ? '—' + (s.pass_sim_s ? ` <span class="h-val-sub">/ ${(+s.pass_sim_s).toFixed(2)} s</span>` : '')
    : `${s.sim_t.toFixed(3)} s` + (s.pass_sim_s ? ` <span class="h-val-sub">/ ${(+s.pass_sim_s).toFixed(2)} s</span>` : '');
  $('h-rtf').textContent = s.rtf_measured === null || s.rtf_measured === undefined ? '—（未运行）' : `${s.rtf_measured.toFixed(3)}×`;
  $('h-rtf-tag').textContent = src === 'replay' ? '回放实测' : '运行时实测·慢动作正常';
  $('h-req').textContent = s.requested_rate === undefined ? '' : (s.requested_rate === null ? '上限 max' : `上限 ≤${s.requested_rate}×`);

  const stEl = $('h-state');
  stEl.className = 'state-pill ' + (s.state || 'idle');
  $('h-state-text').textContent = s.state || '—';

  const conn = $('h-conn');
  if (S.conn) {
    conn.className = 'conn-chip ' + (src === 'replay' ? 'replay' : 'ok');
    $('h-conn-text').textContent = src === 'replay' ? '回放就绪' : '仿真已连接';
  } else {
    conn.className = 'conn-chip err';
    $('h-conn-text').textContent = '连接断开';
  }

  // Timeline
  const dur = s.pass_sim_s || null;
  const pct = (s.sim_t !== null && s.sim_t !== undefined && dur) ? Math.max(0, Math.min(100, (s.sim_t / dur) * 100))
    : (s.progress !== null && s.progress !== undefined ? Math.max(0, Math.min(100, s.progress * 100)) : 0);
  $('tl-time').innerHTML = `${s.sim_t === null || s.sim_t === undefined ? '0.000 s' : s.sim_t.toFixed(3) + ' s'} <span>/ ${dur ? (+dur).toFixed(3) + ' s' : '—'}</span>`;
  const prog = $('tl-progress');
  prog.style.width = pct.toFixed(2) + '%';
  prog.className = 'tl-progress' + (src === 'replay' ? ' replay' : '');
  $('tl-playhead').style.left = pct.toFixed(2) + '%';
  $('tl-right-meta').textContent = S.fusion ? `已融合 ${S.fusion.processed} 圈` : `${lidarStreamIds().length} 路 LiDAR`;
  $('tl-mode-note').textContent = src === 'replay'
    ? 'REPLAY 录制回放'
    : (st === 'idle' ? 'LIVE 空闲 · 点击启动开始过车' : 'LIVE 实时写入 runs/');
}

// ---------------------------------------------------------------- presentation & RGB image sync
const rgbImages = {};
function clearRgbImages() {
  for (const k of Object.keys(rgbImages)) delete rgbImages[k];
}
function getDecodedThermalGrid(stream, f) {
  if (!f || !f.radiometric) return null;
  const cached = S.decodedThermalGrids[stream];
  if (cached && cached.frameRef === f) return cached.decoded;
  const decoded = FusionLogic.decodeRadiometricGrid(f.radiometric);
  S.decodedThermalGrids[stream] = { frameRef: f, decoded };
  return decoded;
}

function onFrame(f) {
  const subs = currentSubscriptions();
  if (f.instrument) {
    S.instrumentFrames[f.stream] = f;
    if (f.kind === 'thermal') {
      syncThermalAvailability();
      if (S.page === 'overview' && S.viewMode === 'sim' && S.layers.thermal_preview.on) {
        syncSimThermalPreviewImage();
        updateThermalCursorDisplay('sim');
        scheduleRender({ chrome: true });
      }
      if (S.page === 'sensors' && S.selected === f.stream) {
        syncImages();
        updateThermalCursorDisplay('dev');
        scheduleRender({ sensors: true });
      }
      if (S.inspectorOpen && S.inspectedDevice === f.stream) {
        scheduleRender({ inspector: true });
      }
      return;
    }
    // Only decode RGB JPEG when this camera's texture layer is enabled in Fusion view or selected on Sensors page.
    if (subs.rgb_streams.includes(f.stream)) {
      ensureRgbImageDecoded(f.stream);
      if (S.page === 'sensors' && S.selected === f.stream) syncImages();
    }
    return;
  }
  S.frame = f;
  const now = Date.now() / 1000;
  const win = (S.cfg && S.cfg.rate_window_s) || 5.0;
  S.browser.frames.push(now);
  while (S.browser.frames.length > 2 && now - S.browser.frames[0] > win) S.browser.frames.shift();
  if (S.browser.lastSeq !== null && f.seq > S.browser.lastSeq + 1) S.browser.missingSeq += f.seq - S.browser.lastSeq - 1;
  S.browser.lastSeq = f.seq;
  if (f.rendered_wall) {
    S.browser.e2e.push(now - f.rendered_wall);
    if (S.browser.e2e.length > 100) S.browser.e2e.shift();
  }
  if (subs.presentation) syncImages();
}

function syncSimThermalPreviewImage() {
  const img = $('sim-thermal-img');
  const empty = $('sim-thermal-empty');
  if (!img || !empty) return;
  const stream = S.activeThermalPreviewStream;
  const f = stream && (S.instrumentFrames || {})[stream];
  if (f && Acq.isCurrent(S, f) && f.jpeg_b64) {
    const src = 'data:image/jpeg;base64,' + f.jpeg_b64;
    if (img.src !== src) img.src = src;
    img.hidden = false;
    empty.hidden = true;
  } else {
    img.removeAttribute('src');
    img.hidden = true;
    empty.hidden = false;
  }
}

function syncImages() {
  const subs = currentSubscriptions();
  if (subs.presentation) {
    Acq.syncImages(
      S,
      { frame: $('frame'), devFrame: $('dev-frame'), devWrap: $('dev-frame-wrap') },
      S.page === 'sensors' && S.selected === 'presentation'
    );
  }
  const f = (S.instrumentFrames || {})[S.selected];
  const wantRgb = subs.rgb_streams && subs.rgb_streams.includes(S.selected);
  const wantThermal = subs.thermal_streams && subs.thermal_streams.includes(S.selected);
  if (S.page === 'sensors' && f && Acq.isCurrent(S, f) && f.jpeg_b64 && (wantRgb || wantThermal)) {
    const src = 'data:image/jpeg;base64,' + f.jpeg_b64;
    if ($('dev-frame').src !== src) $('dev-frame').src = src;
    $('dev-frame-wrap').hidden = false;
  } else if (S.page === 'sensors' && S.selected !== 'presentation' && selectedDeviceKind() !== 'lidar') {
    $('dev-frame').removeAttribute('src');
    $('dev-frame-wrap').hidden = true;
  }
  if (S.page === 'overview' && S.viewMode === 'sim' && S.thermalLive && S.layers.thermal_preview.on) {
    syncSimThermalPreviewImage();
  }
}
$('frame').addEventListener('load', () => {
  if (S.page === 'overview' && S.viewMode === 'sim') scheduleRender({ stage: true });
});

// ---------------------------------------------------------------- decoded point cache
function getDecodedScan(stream, s) {
  const key = `${s.t_start}:${s.shown}`;
  const cached = S.decodedScans[stream];
  if (cached && cached.key === key) return cached;
  const dec = {
    key,
    xyz: b64ToF32(s.xyz_b64),
    range: s.range_b64 ? b64ToF32(s.range_b64) : null,
    intensity: s.intensity_b64 ? b64ToF32(s.intensity_b64) : null,
  };
  S.decodedScans[stream] = dec;
  return dec;
}

function getDecodedBg(stream, b) {
  const key = `${b.t_end}:${b.shown}`;
  const cached = S.decodedBg[stream];
  if (cached && cached.key === key) return cached;
  const dec = { key, xyz: b64ToF32(b.xyz_b64) };
  S.decodedBg[stream] = dec;
  return dec;
}

function getDecodedCloud(c) {
  if (!c || !c.xyz_b64) return null;
  if (S.decodedCloud && S.decodedCloud.cloudRef === c) return S.decodedCloud;
  const th = c.thermal;
  const thSig = th
    ? `|th:${(th.streams || []).join(',')}:${(th.hotspots || []).length}:${(th.temperature_b64 || '').slice(0, 16)}`
    : '';
  const rgbSig = c.rgb_b64 ? `|rgb:${c.rgb_b64.slice(0, 16)}` : '';
  const key = `${c.t_end}:${c.shown}${rgbSig}${thSig}`;
  const decodedThermal = th ? {
    unit: th.unit,
    stat: th.stat,
    temperature: th.temperature_b64 ? b64ToF32(th.temperature_b64) : null,
    p90: th.p90_b64 ? b64ToF32(th.p90_b64) : null,
    observed: th.observed_b64 ? b64ToU8(th.observed_b64) : null,
    observations: th.observations_b64 ? b64ToU16(th.observations_b64) : null,
    range_c: th.range_c || null,
    hotspots: Array.isArray(th.hotspots) ? th.hotspots : [],
    streams: Array.isArray(th.streams) ? th.streams : [],
  } : null;
  // rgb / coloured / range / thermal are fusion/ outputs relayed by the gateway; the viewer only maps them to pixels.
  S.decodedCloud = {
    cloudRef: c, key, xyz: b64ToF32(c.xyz_b64), src: b64ToF32(c.source_b64),
    rgb: c.rgb_b64 ? b64ToU8(c.rgb_b64) : null, coloured: c.coloured_b64 ? b64ToU8(c.coloured_b64) : null,
    range: c.range_b64 ? b64ToF32(c.range_b64) : null,
    thermal: decodedThermal,
  };
  return S.decodedCloud;
}

// ---------------------------------------------------------------- Fusion View Chrome (HUDs, Layers, KPI)
function renderLayerPanel() {
  $('layer-panel').classList.toggle('collapsed', S.layerPanelCollapsed);
  syncThermalAvailability();
  const L = S.layers;
  const dispCheck = displayConfigCheck();
  const disp = dispCheck.ok ? dispCheck.display : null;
  const dispMissing = S.cfg !== null && !dispCheck.ok;
  const ACTIVE_LAYERS = [
    'lidar_scan', 'lidar_accum',
    ...(S.thermalLive ? ['thermal'] : []),
    'fusion_bbox', 'alerts',
    'sensor_markers', 'lidar_fov', 'rgb_frustum_outlines', 'coverage', 'removed_bg',
  ];
  let onCount = 0;
  for (const k of ACTIVE_LAYERS) {
    const active = !dispMissing && L[k].on;
    if (active) onCount++;
    const chk = $('chk-' + k);
    if (chk) { chk.checked = active; chk.disabled = dispMissing; }
    const card = document.querySelector(`[data-layer-card="${k}"]`); if (card) card.classList.toggle('active', active);
    const sl = document.querySelector(`[data-opacity="${k}"]`);
    if (sl) { sl.value = Math.round(L[k].opacity * 100); sl.disabled = dispMissing; }
    const val = document.querySelector(`[data-opacity-val="${k}"]`); if (val) val.textContent = Math.round(L[k].opacity * 100) + '%';
  }
  $('active-layer-count').textContent = dispMissing ? '配置缺失' : `${onCount}/${ACTIVE_LAYERS.length}`;

  // Per-camera RGB frustum layers (Fusion view only; discovered dynamically from instrument config)
  const rgbInsts = rgbInstruments();
  const rgbIds = rgbInsts.map(i => i.id);
  const defRgbOp = disp && disp.rgb_frustum ? disp.rgb_frustum.default_opacity : 0.85;
  FusionLogic.syncRgbLayers(L, rgbIds, defRgbOp);
  const rgbSec = $('rgb-layers-section');
  const rgbList = $('rgb-layers-list');
  if (rgbSec && rgbList) {
    const showRgbSec = S.viewMode === 'fusion' && rgbInsts.length > 0;
    rgbSec.hidden = !showRgbSec;
    const sig = rgbIds.join(',');
    if (rgbList.dataset.sig !== sig) {
      rgbList.dataset.sig = sig;
      const rgbHex = (disp && disp.colors && disp.colors.rgb) || '#818cf8';
      rgbList.innerHTML = rgbInsts.map(inst => {
        const layer = L.rgb_cameras[inst.id];
        const pct = Math.round(layer.opacity * 100);
        return `<div class="layer-card ${layer.on ? 'active' : ''}" data-rgb-card="${inst.id}">` +
          `<div class="layer-top">` +
          `<input type="checkbox" class="layer-toggle" data-rgb-toggle="${inst.id}" ${layer.on ? 'checked' : ''}>` +
          `<span class="swatch" data-rgb-swatch="${inst.id}" style="background:${rgbHex};"></span>` +
          `<div class="layer-name-wrap">` +
          `<span class="layer-name mono">${inst.id}</span>` +
          `<span class="layer-sub" data-rgb-sub="${inst.id}">视锥像平面 · Frustum Plane</span>` +
          `</div>` +
          `<span class="status-chip empty" data-rgb-chip="${inst.id}">—</span>` +
          `</div>` +
          `<div class="layer-opacity-row">` +
          `<span class="opacity-lbl">透明度</span>` +
          `<input type="range" class="opacity-slider" data-rgb-opacity="${inst.id}" min="0" max="100" value="${pct}">` +
          `<span class="opacity-val mono" data-rgb-opacity-val="${inst.id}">${pct}%</span>` +
          `</div></div>`;
      }).join('');
      rgbList.querySelectorAll('[data-rgb-toggle]').forEach(cb => {
        cb.addEventListener('change', e => {
          const cid = e.target.dataset.rgbToggle;
          FusionLogic.setRgbLayerEnabled(S.layers, cid, e.target.checked);
          syncStreamSubscriptions();
          if (e.target.checked) ensureRgbImageDecoded(cid);
          scheduleRender({ chrome: true, stage: true });
        });
      });
      rgbList.querySelectorAll('[data-rgb-opacity]').forEach(sl => {
        sl.addEventListener('input', e => {
          const cid = e.target.dataset.rgbOpacity;
          FusionLogic.setRgbLayerOpacity(S.layers, cid, (+e.target.value) / 100);
          const vEl = rgbList.querySelector(`[data-rgb-opacity-val="${cid}"]`);
          if (vEl) vEl.textContent = e.target.value + '%';
          scheduleRender({ stage: true });
        });
      });
    }
    const nowWall = Date.now() / 1000;
    const stNow = (S.status && S.status.state) || null;
    const staleS = (S.cfg && S.cfg.stale_after_s) || 2.0;
    let rgbOnCount = 0;
    for (const inst of rgbInsts) {
      const layer = L.rgb_cameras[inst.id];
      const active = !dispMissing && layer.on;
      if (active) rgbOnCount++;
      const card = rgbList.querySelector(`[data-rgb-card="${inst.id}"]`);
      const cb = rgbList.querySelector(`[data-rgb-toggle="${inst.id}"]`);
      const sl = rgbList.querySelector(`[data-rgb-opacity="${inst.id}"]`);
      const vEl = rgbList.querySelector(`[data-rgb-opacity-val="${inst.id}"]`);
      const sw = rgbList.querySelector(`[data-rgb-swatch="${inst.id}"]`);
      const chip = rgbList.querySelector(`[data-rgb-chip="${inst.id}"]`);
      const sub = rgbList.querySelector(`[data-rgb-sub="${inst.id}"]`);
      if (sw && disp) sw.style.background = disp.colors.rgb;
      if (cb) { cb.checked = active; cb.disabled = dispMissing; }
      if (sl) { if (document.activeElement !== sl) sl.value = String(Math.round(layer.opacity * 100)); sl.disabled = dispMissing; }
      if (vEl) vEl.textContent = Math.round(layer.opacity * 100) + '%';
      const f = (S.instrumentFrames || {})[inst.id];
      const h = S.health && S.health.devices && S.health.devices[inst.id];
      const cal = rgbCameraCalibration(inst.id);
      const rSt = FusionLogic.evaluateRgbLayerStatus({
        camId: inst.id, frame: f, isCurrentAcq: Boolean(f && Acq.isCurrent(S, f)),
        health: h, simState: stNow, nowWall, staleAfterS: staleS, calibration: cal,
      });
      if (card) {
        card.classList.toggle('active', active);
        card.classList.toggle('not-captured', rSt.state === 'not_captured');
      }
      if (chip) {
        if (rSt.state === 'ok') { chip.className = 'status-chip ok'; chip.textContent = rSt.seq !== null ? `#${rSt.seq}` : 'OK'; }
        else if (rSt.state === 'stale' || rSt.state === 'paused_stale') { chip.className = 'status-chip warn'; chip.textContent = rSt.state === 'stale' ? 'STALE' : '暂停'; }
        else if (rSt.state === 'not_captured') { chip.className = 'status-chip notcap'; chip.textContent = '未采集'; }
        else { chip.className = 'status-chip err'; chip.textContent = '缺失'; }
      }
      if (sub) {
        if (rSt.hasFrame) {
          sub.textContent = `${f.width}×${f.height} · ${rSt.simT !== null ? rSt.simT.toFixed(3) + ' s' : '—'}`;
        } else if (rSt.state === 'not_captured') {
          sub.textContent = rSt.hasCalibration ? '未采集 · 缺失不填充' : '未采集 · 无录制标定';
        } else {
          sub.textContent = rSt.hasCalibration ? '无帧 Missing · 绝不填充' : '无帧 · 无标定';
        }
      }
    }
    const cntEl = $('rgb-layer-count');
    if (cntEl) cntEl.textContent = dispMissing ? '配置缺失' : `${rgbOnCount}/${rgbInsts.length}`;
  }

  // Point budget control (config-driven bounds; live sampling ratio from received scans)
  const budEl = $('scan-budget'), budVal = $('scan-budget-val'), sampEl = $('scan-sampling-info');
  if (budEl) {
    if (disp && disp.scan_point_budget) {
      const b = disp.scan_point_budget;
      budEl.min = String(b.min); budEl.max = String(b.max); budEl.step = String(b.step);
      const cur = S.scanPointBudget ?? b.default;
      budEl.value = String(cur);
      budEl.disabled = false;
      budVal.textContent = cur >= 1000 ? `${(cur / 1000).toFixed(cur % 1000 === 0 ? 0 : 1)}k` : String(cur);
    } else {
      budEl.disabled = true;
      budVal.textContent = '—';
    }
    const scanEntries = Object.values(S.scans || {}).filter(s => s && s.points > 0);
    if (scanEntries.length > 0) {
      const s0 = scanEntries[0];
      const shownTot = scanEntries.reduce((a, s) => a + (s.shown || 0), 0);
      const rawTot = scanEntries.reduce((a, s) => a + (s.points || 0), 0);
      sampEl.textContent = `实抽 1:${s0.stride} · ${s0.shown.toLocaleString()}/${s0.points.toLocaleString()}/圈 (合 ${shownTot.toLocaleString()}/${rawTot.toLocaleString()})`;
    } else {
      sampEl.textContent = '待接收扫描 · 按线无偏抽稀（仅显示）';
    }
  }

  // Dynamic LiDAR stream toggles (no hardcoded sensor IDs)
  const ids = lidarStreamIds();
  const sideRow = $('lidar-side-row');
  const cm = L.lidar_scan.colorMode;
  document.querySelectorAll('#lidar-color-mode button').forEach(b => {
    b.classList.toggle('active', b.dataset.cmode === cm);
    b.disabled = dispMissing;
  });
  sideRow.hidden = cm !== 'device' || !disp;
  const curSig = disp ? ids.join(',') : '';
  if (disp && sideRow.dataset.sig !== curSig) {
    sideRow.dataset.sig = curSig;
    sideRow.innerHTML = ids.map(id =>
      `<label><input type="checkbox" data-lidar-stream="${id}" ${L.lidar_scan.hiddenStreams[id] ? '' : 'checked'}>` +
      `<span class="swatch circle" style="background:${hexForLidar(id)};"></span>${id}</label>`
    ).join('');
    sideRow.querySelectorAll('[data-lidar-stream]').forEach(cb => {
      cb.addEventListener('change', e => {
        L.lidar_scan.hiddenStreams[e.target.dataset.lidarStream] = !e.target.checked;
        scheduleRender({ stage: true });
      });
    });
  }

  // Range / Intensity colour ramp bar strictly from viewer.display config
  const ramp = $('lidar-ramp');
  ramp.hidden = cm === 'device' || !disp;
  if (disp && cm === 'range') {
    const rng = disp.range_color_m;
    $('lidar-ramp-bar').className = 'ramp-bar';
    $('ramp-min').textContent = `${rng[0].toFixed(1)} m`;
    $('ramp-mid').textContent = '测距 Range';
    $('ramp-max').textContent = `${rng[1].toFixed(1)} m`;
  } else if (disp && cm === 'intensity') {
    const irng = disp.intensity_color_range;
    $('lidar-ramp-bar').className = 'ramp-bar intensity';
    $('ramp-min').textContent = irng[0].toFixed(2);
    $('ramp-mid').textContent = '强度 Intensity';
    $('ramp-max').textContent = irng[1].toFixed(2);
  }

  // Status chips per layer
  const st = (S.status && S.status.state) || 'idle';
  const hasScans = Object.keys(S.scans).length > 0;
  const chipScan = $('chip-lidar_scan');
  chipScan.className = 'status-chip ' + (hasScans ? 'ok' : 'empty');
  chipScan.textContent = hasScans ? 'OK' : (st === 'idle' ? '空闲' : '无数据');

  // Fused cloud colour mode + legend (coverage reported by fusion/, never computed here)
  const acm = L.lidar_accum.colorMode;
  document.querySelectorAll('#accum-color-mode button').forEach(b => {
    b.classList.toggle('active', b.dataset.amode === acm);
    b.disabled = dispMissing || (b.dataset.amode === 'thermal' && !S.thermalLive);
  });
  const decCloud = S.cloud && S.cloud.xyz_b64 ? getDecodedCloud(S.cloud) : null;
  const ci = FusionLogic.fusedCloudColourInfo(S.cloud);
  const ti = FusionLogic.fusedCloudThermalInfo(S.cloud, decCloud && decCloud.thermal);
  const thRng = disp ? FusionLogic.resolveThermalRange(S.cloud, null, disp) : null;
  const isPlaceholder = FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
  const hotspots = FusionLogic.activeThermalHotspots(S.fusion, S.cloud);
  const legEl = $('accum-colour-legend');
  if (legEl) {
    const unc = disp ? disp.uncoloured : null;
    const sw = unc
      ? `<span class="swatch circle" style="background:${unc.color};opacity:${Math.max(0.45, unc.opacity).toFixed(2)};border:1px solid rgba(148,163,184,0.55);"></span>`
      : '<span class="swatch circle"></span>';
    const thUnc = disp && disp.thermal ? disp.thermal : null;
    const thSw = thUnc
      ? `<span class="swatch circle" style="background:${thUnc.unobserved_color};opacity:${Math.max(0.45, thUnc.unobserved_opacity).toFixed(2)};border:1px solid rgba(148,163,184,0.55);"></span>`
      : '<span class="swatch circle"></span>';
    let txt;
    if (acm === 'thermal') {
      if (ti.state === 'ok') {
        const rngTxt = thRng ? `${thRng[0].toFixed(0)}–${thRng[1].toFixed(0)} °C` : '°C';
        txt = `热像测温 ${(100 * ti.coverage).toFixed(1)}% · ${ti.observed.toLocaleString()} / ${ti.total.toLocaleString()} 体素 (${rngTxt} iron)<br>${thSw}未测温 not measured ${ti.unobserved.toLocaleString()}`;
      } else if (ti.state === 'no_thermal') {
        txt = `${thSw}尚无融合热像层数据 · 全部未测温 (not measured)`;
      } else {
        txt = '等待融合点云';
      }
    } else if (acm !== 'rgb') {
      txt = acm === 'device' ? '按首个观测 LiDAR 着色' : '按融合报告的观测距离着色（range_color_m 色带）';
    } else if (ci.state === 'ok') {
      txt = `RGB 着色 ${(100 * ci.coverage).toFixed(1)}% · ${ci.coloured.toLocaleString()} / ${ci.voxels.toLocaleString()} 体素<br>${sw}未着色 uncoloured ${ci.uncoloured.toLocaleString()}（无相机可见 · 暗色半透明）· 规则 ${ci.selection}`;
    } else if (ci.state === 'no_rgb') {
      txt = `${sw}本采集无 RGB 相机数据 · 全部未着色（无相机可见）`;
    } else if (ci.state === 'no_colour') {
      txt = `${sw}融合未输出颜色（RGB 着色关闭）· 全部未着色`;
    } else {
      txt = '等待融合点云';
    }
    legEl.innerHTML = txt;
  }

  // Live Thermal Layer card vs Planned M3/M4 Thermal card promotion
  const liveThCard = $('live-thermal-card');
  const plannedThCard = $('planned-thermal-card');
  if (liveThCard) liveThCard.hidden = !S.thermalLive;
  if (plannedThCard) plannedThCard.hidden = S.thermalLive;
  const plannedTitle = $('planned-summary-title');
  if (plannedTitle) plannedTitle.textContent = S.thermalLive ? '规划模态 · Planned (M4)' : '规划模态 · Planned (M3/M4)';
  if (S.thermalLive && liveThCard) {
    const thBadgePh = $('badge-thermal-placeholder');
    if (thBadgePh) thBadgePh.hidden = !isPlaceholder;
    const pal = (disp && disp.thermal && disp.thermal.palette) || 'iron';
    const rMin = thRng ? `${thRng[0].toFixed(1)} °C` : '—';
    const rMax = thRng ? `${thRng[1].toFixed(1)} °C` : '—';
    $('thermal-ramp-min').textContent = rMin;
    $('thermal-ramp-mid').textContent = `${pal} · °C`;
    $('thermal-ramp-max').textContent = rMax;
    $('sub-thermal-live').textContent = thRng
      ? `FLIR A70 · ${pal} · ${thRng[0].toFixed(0)}–${thRng[1].toFixed(0)} °C`
      : `FLIR A70 · ${pal}`;
    const chipTh = $('chip-thermal');
    if (ti.state === 'ok') {
      chipTh.className = 'status-chip ok';
      chipTh.textContent = `${(100 * ti.coverage).toFixed(0)}%`;
    } else {
      const anyFrame = thermalStreamIds().some(id => S.instrumentFrames[id] && Acq.isCurrent(S, S.instrumentFrames[id]));
      chipTh.className = 'status-chip ' + (anyFrame ? 'ok' : 'empty');
      chipTh.textContent = anyFrame ? 'LIVE' : '待数据';
    }
    const thLeg = $('thermal-layer-legend');
    const thUnc = disp && disp.thermal;
    const swU = thUnc
      ? `<span class="swatch circle" style="background:${thUnc.unobserved_color};opacity:${Math.max(0.45, thUnc.unobserved_opacity).toFixed(2)};border:1px solid rgba(148,163,184,0.55);"></span>`
      : '';
    thLeg.innerHTML = ti.state === 'ok'
      ? `已测温 ${ti.observed.toLocaleString()} / ${ti.total.toLocaleString()} (${ti.stat})<br>${swU}未测温 not measured: ${ti.unobserved.toLocaleString()}`
      : `${swU}等待融合热像层（预览帧就绪即可读温）`;
    const chkHs = $('chk-thermal_hotspots');
    if (chkHs) { chkHs.checked = Boolean(L.thermal_hotspots.on); chkHs.disabled = dispMissing; }
    const chipHs = $('chip-thermal_hotspots');
    if (chipHs) {
      chipHs.className = 'status-chip ' + (hotspots.length > 0 ? 'err' : 'empty');
      chipHs.textContent = String(hotspots.length);
    }
    const chkPrev = $('chk-thermal_preview');
    if (chkPrev) { chkPrev.checked = Boolean(L.thermal_preview.on); chkPrev.disabled = dispMissing; }
    const chkFr = $('chk-thermal_frustum_outlines');
    if (chkFr) { chkFr.checked = Boolean(L.thermal_frustum_outlines.on); chkFr.disabled = dispMissing; }

    const hsListEl = $('thermal-hotspot-list');
    if (hsListEl) {
      if (hotspots.length > 0) {
        hsListEl.hidden = false;
        hsListEl.innerHTML = hotspots.map((h, idx) => {
          const lbl = FusionLogic.formatHotspotLabel(h);
          const targetDev = (h.evidence && Array.isArray(h.evidence.streams) && h.evidence.streams.find(s => s.startsWith('thermal')))
            || (h.side ? `thermal_${h.side}` : (thermalStreamIds()[0] || ''));
          return `<button class="thermal-hotspot-item" data-hs-inspect="${targetDev}" title="点击检视 ${targetDev}">` +
            `<span class="hs-title"><span>#${h.id ?? idx} ${lbl.partLabel}</span><span>${lbl.stateLabel}</span></span>` +
            `<span class="hs-stats mono">${lbl.statsLine} · ${lbl.detailLine}</span>` +
            `</button>`;
        }).join('');
        hsListEl.querySelectorAll('[data-hs-inspect]').forEach(btn => {
          btn.addEventListener('click', () => { if (btn.dataset.hsInspect) openInspector(btn.dataset.hsInspect); });
        });
      } else {
        hsListEl.hidden = true;
        hsListEl.innerHTML = '';
      }
    }
  }

  const vox = (S.fusion && S.fusion.accumulated) || (S.cloud && S.cloud.points) || 0;
  const chipAccum = $('chip-lidar_accum');
  chipAccum.className = 'status-chip ' + (vox > 0 ? 'ok' : 'empty');
  chipAccum.textContent = vox >= 1000 ? `${(vox / 1000).toFixed(1)}k` : String(vox);

  const hasBbox = Boolean(S.fusion && S.fusion.bbox_portal);
  const chipBbox = $('chip-fusion_bbox');
  chipBbox.className = 'status-chip ' + (hasBbox ? 'ok' : 'empty');
  chipBbox.textContent = hasBbox ? 'TRACK' : '无追踪';

  const alerts = (S.fusion && S.fusion.alerts) || [];
  $('chip-alerts').className = 'status-chip ' + (alerts.length ? 'err' : 'empty');
  $('chip-alerts').textContent = `${alerts.length} 条`;
  $('sub-alerts').textContent = alerts.length ? `${alerts.length} 条异常告警` : '0 条告警 · defects: [] (M4 接入)';

  const allInsts = (S.cfg && S.cfg.instruments) || [];
  const lidarInsts = allInsts.filter(i => i.type === 'lidar');
  const syncOverlayDevices = (rowId, layerId, insts) => {
    const row = $(rowId);
    if (!row) return;
    const ids = insts.map(i => i.id);
    const sig = ids.join(',');
    if (row.dataset.sig !== sig) {
      row.dataset.sig = sig;
      row.innerHTML = ids.map(id =>
        `<label><input type="checkbox" data-ov-layer="${layerId}" data-ov-dev="${id}" ${L[layerId].hiddenDevices[id] ? '' : 'checked'}>` +
        `<span class="swatch circle" style="background:${colorForDevice(id)};"></span>${id}</label>`
      ).join('');
      row.querySelectorAll('[data-ov-dev]').forEach(cb => {
        cb.addEventListener('change', e => {
          FusionLogic.setLayerDeviceEnabled(S.layers, e.target.dataset.ovLayer, e.target.dataset.ovDev, e.target.checked);
          scheduleRender({ chrome: true, stage: true });
        });
      });
    }
    row.querySelectorAll('[data-ov-dev]').forEach(cb => {
      cb.checked = !L[layerId].hiddenDevices[cb.dataset.ovDev];
      cb.disabled = dispMissing || !L[layerId].on;
    });
  };
  syncOverlayDevices('markers-device-row', 'sensor_markers', allInsts);
  syncOverlayDevices('lidar-fov-device-row', 'lidar_fov', lidarInsts);
  syncOverlayDevices('rgb-outline-device-row', 'rgb_frustum_outlines', rgbInsts);
  syncOverlayDevices('coverage-device-row', 'coverage', lidarInsts);

  const setOverlayChip = (chipId, layerId, insts) => {
    const el = $(chipId);
    if (!el) return;
    const vis = insts.filter(i => FusionLogic.isLayerDeviceVisible(L, layerId, i.id)).length;
    el.className = 'status-chip ' + (L[layerId].on && vis > 0 ? 'ok' : 'empty');
    el.textContent = L[layerId].on ? `${vis}/${insts.length}` : 'OFF';
  };
  setOverlayChip('chip-sensor_markers', 'sensor_markers', allInsts);
  setOverlayChip('chip-lidar_fov', 'lidar_fov', lidarInsts);
  setOverlayChip('chip-rgb_frustum_outlines', 'rgb_frustum_outlines', rgbInsts);
  setOverlayChip('chip-coverage', 'coverage', lidarInsts);

  const hasBg = Boolean(S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass);
  $('sub-removed_bg').textContent = hasBg ? `基准 ${S.cfg.fusion.background_pass}` : '未配置空轨 pass';
  $('chip-removed_bg').className = 'status-chip ' + (L.removed_bg.on && hasBg ? 'ok' : 'empty');
  $('chip-removed_bg').textContent = !hasBg ? '无基准' : (L.removed_bg.on ? 'ON' : 'OFF');

  const pg = S.cfg && S.cfg.portal;
  if (pg && pg.ground_z !== undefined) {
    $('leg-blind-txt').innerHTML = `<strong>垂直盲区</strong> FOV 盲锥 · 地面 z=${(+pg.ground_z).toFixed(3)} m`;
    $('leg-grid-txt').innerHTML = `<strong>参考网格</strong> 轨面高度 z=${(+pg.rail_top_z || 0).toFixed(2)} m（非观测地面）`;
  }

  // Decision #3: Planned M3/M4 group collapsed by default until data exists
  const plannedEl = $('planned-group');
  const collapsed = FusionLogic.isPlannedGroupCollapsed(S.health && S.health.devices, S.plannedUserExpanded);
  plannedEl.open = !collapsed;
}

function renderFusionChrome() {
  syncViewModeResolution();
  renderLayerPanel();

  // PiP 3D cart-frame cloud shows in Sim view and auto-hides in Fusion view
  $('hud-pip').hidden = !FusionLogic.shouldShowPiP(S.viewMode);

  const dispCheck = displayConfigCheck();
  const disp = dispCheck.ok ? dispCheck.display : null;

  // Fusion view floating Thermal Colour Bar + Hotspots HUD, and Sim view live Thermal Preview HUD
  renderThermalHuds(disp);
  const now = Date.now() / 1000;
  const st = (S.status && S.status.state) || null;
  const hasCurFrame = Boolean(S.frame && Acq.isCurrent(S, S.frame));
  const align = FusionLogic.computeTimeAlignment({
    simState: st,
    source: S.cfg ? S.cfg.source : 'live',
    viewMode: S.viewMode,
    frame: hasCurFrame ? S.frame : null,
    scans: S.scans,
    nowWall: now,
    staleAfterS: (S.cfg && S.cfg.stale_after_s) || 2.0,
    alignWarnS: disp ? disp.alignment_warn_s : undefined,
  });

  // Top-left provenance banner + honest missing-frame card
  const hb = $('hud-base'), hbt = $('hud-base-tag'), hbTitle = $('hud-base-title'), hbSub = $('hud-base-sub');
  const card = $('stage-empty-card');
  const alertEl = $('hud-stage-alert');
  card.hidden = true;
  alertEl.hidden = true;

  if (S.viewMode === 'sim') {
    if (!hasCurFrame) {
      hb.className = 'hud hud-base-banner missing';
      hbt.className = 'base-tag missing'; hbt.textContent = S.cfg && S.cfg.source === 'replay' ? '未录制演示画面' : '无画面 · 非仪器';
      hbTitle.textContent = S.cfg && S.cfg.source === 'replay'
        ? `REPLAY ${S.pass_id || S.cfg.replay_pass || ''} · 无演示帧 (Not Recorded)`
        : 'Isaac Sim Presentation · 尚未收到画面';
      hbSub.textContent = '演示渲染相机（非仪器数据）· 缺失画面绝不填充静态图';
      card.hidden = false;
      card.className = 'missing-frame-card';
      $('empty-card-title').textContent = S.cfg && S.cfg.source === 'replay'
        ? '本录制不含演示画面 · NOT RECORDED'
        : '无演示画面 · No Presentation Frame';
      $('empty-card-body').textContent = S.cfg && S.cfg.source === 'replay'
        ? '当前回放录制不含演示视频帧。界面不借用静态图冒充录制帧；请切换至“融合视图 Fusion View”查看 3D 点云、融合追踪与 RGB 视锥图层。'
        : '尚未收到 Isaac Sim 演示相机渲染帧（非仪器数据）。可切换至“融合视图 Fusion View”查看已接收的 LiDAR、RGB 与融合结果。';
      $('empty-card-actions').innerHTML = `<button class="btn primary" id="btn-empty-fusion">切换至融合视图 Fusion View</button>`;
      $('btn-empty-fusion').addEventListener('click', () => {
        S.viewMode = 'fusion'; S.userChoseMode = true;
        syncStreamSubscriptions();
        scheduleRender({ controls: true, chrome: true, stage: true, pip: true });
      });
    } else {
      const f = S.frame;
      const presetInfo = S.cfg && S.cfg.presets && S.cfg.presets[f.preset];
      hb.className = 'hud hud-base-banner demo';
      hbt.className = 'base-tag demo'; hbt.textContent = '演示渲染 · 非仪器';
      hbTitle.textContent = `Sim View · ${presetInfo ? presetInfo.label : f.preset} (${f.width}×${f.height})`;
      hbSub.textContent = 'Isaac Sim 演示渲染（Demo Render，非仪器数据）· 叠加层按演示相机标定投影';
    }
  } else {
    hb.className = 'hud hud-base-banner fusion';
    hbt.className = 'base-tag fusion'; hbt.textContent = '融合视图 · 3D Fused';
    hbTitle.textContent = 'Fusion View · world = portal (+X 行进, +Y 左, +Z 上)';
    hbSub.textContent = '拖拽旋转 · Shift+拖拽平移 · 滚轮缩放 · 左侧可切换各 RGB 相机视锥图层';
    if (S.autoReplayNotice) {
      alertEl.hidden = false;
      alertEl.className = 'hud hud-stage-alert info';
      $('hud-stage-alert-text').textContent = S.autoReplayNotice;
    }
  }

  if (S.cfg !== null && !dispCheck.ok) {
    alertEl.hidden = false;
    alertEl.className = 'hud hud-stage-alert';
    $('hud-stage-alert-text').textContent = dispCheck.error;
  }

  // Time-Alignment HUD
  const badge = $('ta-badge');
  badge.className = 'ta-badge ' + align.status;
  const badgeLabels = {
    ok: align.offsetMs !== null ? `对齐 Δt ${align.offsetMs >= 0 ? '+' : ''}${align.offsetMs} ms` : '同步正常',
    warn: `偏移偏大 Δt ${align.offsetMs >= 0 ? '+' : ''}${align.offsetMs} ms`,
    stale: `数据过期 STALE · ${fmt(align.maxAgeS, 1, ' s')}`,
    paused_stale: `已暂停 · 龄 ${fmt(align.maxAgeS, 1, ' s')}`,
    missing: align.frameMissing ? '演示帧缺失' : '扫描缺失',
    idle: '空闲 · 等待启动',
  };
  badge.textContent = badgeLabels[align.status] || align.status;

  const rows = [];
  if (S.viewMode === 'sim') {
    const fStr = hasCurFrame
      ? `#${S.frame.seq} · ${S.frame.sim_t === null || S.frame.sim_t === undefined ? '静帧' : S.frame.sim_t.toFixed(3) + ' s'}`
      : (S.cfg && S.cfg.source === 'replay' ? '未录制 · missing' : '无画面 · missing');
    rows.push(['演示帧 Sim', fStr, hasCurFrame ? '' : 'err']);
  } else {
    rows.push(['视图模式', '融合视图 Fusion (3D)', '']);
  }
  for (const id of lidarStreamIds()) {
    const sc = S.scans[id];
    rows.push([id, sc ? `${sc.t_start.toFixed(3)}–${sc.t_end.toFixed(3)} s` : '无数据 · no data', sc ? (align.status === 'stale' ? 'warn' : '') : '']);
  }
  if (S.viewMode === 'fusion') {
    const staleS = (S.cfg && S.cfg.stale_after_s) || 2.0;
    for (const inst of rgbInstruments()) {
      const layer = S.layers.rgb_cameras && S.layers.rgb_cameras[inst.id];
      if (!layer || !layer.on) continue;
      const f = (S.instrumentFrames || {})[inst.id];
      const h = S.health && S.health.devices && S.health.devices[inst.id];
      const rSt = FusionLogic.evaluateRgbLayerStatus({
        camId: inst.id, frame: f, isCurrentAcq: Boolean(f && Acq.isCurrent(S, f)),
        health: h, simState: st, nowWall: now, staleAfterS: staleS, calibration: rgbCameraCalibration(inst.id),
      });
      if (rSt.hasFrame) {
        rows.push([inst.id, `#${rSt.seq ?? '—'} · ${rSt.simT !== null ? rSt.simT.toFixed(3) + ' s' : '—'}`, rSt.state === 'stale' ? 'warn' : '']);
      } else {
        rows.push([inst.id, rSt.state === 'not_captured' ? '未采集 · not cap' : '缺失 · missing', rSt.state === 'not_captured' ? '' : 'err']);
      }
    }
  }
  if (S.thermalLive) {
    for (const tid of thermalStreamIds()) {
      const tf = (S.instrumentFrames || {})[tid];
      if (tf && Acq.isCurrent(S, tf)) {
        rows.push([tid, `#${tf.seq ?? '—'} · ${tf.sim_t !== null && tf.sim_t !== undefined ? (+tf.sim_t).toFixed(3) + ' s' : '—'}`, '']);
      } else if (S.viewMode === 'sim' && S.layers.thermal_preview.on && tid === S.activeThermalPreviewStream) {
        rows.push([tid, '无热像帧 · no frame', 'warn']);
      }
    }
  }
  const deltaText = align.offsetMs !== null
    ? `${align.offsetMs >= 0 ? '+' : ''}${align.offsetMs} ms · 龄 ${fmt(align.maxAgeS, 2, ' s')}`
    : (align.maxAgeS !== null ? `龄 ${fmt(align.maxAgeS, 2, ' s')}` : '—');
  rows.push(['偏移 Δt / 龄', deltaText, (align.status === 'stale' || align.status === 'warn') ? 'warn' : '']);
  $('ta-rows').innerHTML = rows.map(([k, v, cls]) => `<span class="ta-k">${k}</span><span class="ta-v ${cls}">${v}</span>`).join('');

  const note = $('ta-note');
  if (align.status === 'stale') {
    note.className = 'ta-note warn';
    note.textContent = `超过 ${fmt(S.cfg && S.cfg.stale_after_s, 1, ' s')} 未收到新数据，保留最后真实样本，不做插值`;
    if (alertEl.hidden) {
      alertEl.hidden = false;
      alertEl.className = 'hud hud-stage-alert';
      $('hud-stage-alert-text').textContent = `数据过期 STALE（${fmt(align.maxAgeS, 1, ' s')} 未更新）：画面保留最后一次真实样本，不做插值填充`;
    }
  } else if (align.status === 'missing') {
    note.className = 'ta-note err';
    note.textContent = '缺失通道明确标注为缺失/未采集，绝不从邻帧填充';
  } else {
    note.className = 'ta-note';
    note.textContent = '时间戳为 pass 相对仿真秒 (float64) · 缺失/过期绝不插值';
  }

  // Fusion KPI strip
  const f = S.fusion, d = (f && f.bbox_portal) || (S.cloud && S.cloud.dimensions);
  if (f) {
    $('kpi-vest').textContent = fmt(f.v_est, 3, ' m/s');
    $('kpi-vest').className = 'kpi-val accent mono';
    $('kpi-dims').textContent = d ? `${fmt(d.length_m, 3)} × ${fmt(d.width_m, 3)} × ${fmt(d.height_m, 3)} m` : '—';
    $('kpi-pts').textContent = `${f.foreground ?? '—'} / ${f.accumulated ?? '—'}`;
    $('kpi-proc').textContent = `${fmt(f.proc_ms, 1)} / ${fmt(f.budget_ms, 0, ' ms')}`;
    $('kpi-bg').textContent = f.background ? ((S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass) || '已启用') : '无基准';
  } else {
    $('kpi-vest').textContent = '— 尚无融合结果';
    $('kpi-vest').className = 'kpi-val na mono';
    $('kpi-dims').textContent = '—';
    $('kpi-pts').textContent = '—';
    $('kpi-proc').textContent = '—';
    $('kpi-bg').textContent = (S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass) || '无基准';
  }
}

// ---------------------------------------------------------------- Main Stage Canvas Renderer
function roundRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function renderStage() {
  if (S.page !== 'overview') return;
  const canvas = $('stage-canvas'), wrap = $('stage-wrap');
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const W = wrap.clientWidth, H = wrap.clientHeight;
  if (!W || !H) return;
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) {
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.save();
  ctx.scale(dpr, dpr);
  S.hitTargets = [];

  ctx.fillStyle = '#07090d';
  ctx.fillRect(0, 0, W, H);

  let camera = null;
  let rect = { x: 0, y: 0, w: W, h: H };

  if (S.viewMode === 'sim') {
    canvas.classList.remove('orbit-cursor');
    const imgEl = $('frame');
    if (Acq.frameSrc(S) && imgEl.complete && imgEl.naturalWidth > 0) {
      rect = Projection.fitAspectRect(W, H, imgEl.naturalWidth, imgEl.naturalHeight);
      ctx.drawImage(imgEl, rect.x, rect.y, rect.w, rect.h);
      camera = activePresentationCamera();
    } else {
      drawHatchedBackground(ctx, W, H, 'rgba(239, 68, 68, 0.10)', '#120a0c');
    }
  } else {
    canvas.classList.add('orbit-cursor');
    if (!S.fusionCam) syncFusionOrbitFromPreset();
    if (S.fusionCam) {
      camera = Projection.makeOrbitCamera(S.fusionCam, W, H);
      rect = { x: 0, y: 0, w: W, h: H };
      drawFusion3DGridAndPortal(ctx, camera, rect);
    }
  }

  const disp = displayCfg();
  if (camera && disp) {
    const project = (x, y, z) => Projection.projectToCanvas([x, y, z], camera, rect);
    const L = S.layers;

    // 1. Removed background points (when enabled & available)
    if (L.removed_bg.on) {
      ctx.save();
      ctx.globalAlpha = L.removed_bg.opacity * 0.85;
      ctx.fillStyle = disp.colors.removed_bg;
      for (const [stream, bg] of Object.entries(S.removedBg)) {
        if (!bg || !bg.xyz_b64) continue;
        const pts = getDecodedBg(stream, bg).xyz;
        for (let i = 0; i < pts.length; i += 3) {
          const q = project(pts[i], pts[i + 1], pts[i + 2]);
          if (q) ctx.fillRect(q[0] - 1, q[1] - 1, 2, 2);
        }
      }
      ctx.restore();
    }

    // 2. LiDAR FOV frusta wireframes (Sim & Fusion; default OFF via config/viewer.yaml)
    if (L.lidar_fov.on) {
      drawLidarFOVs(ctx, project, L.lidar_fov.opacity, disp);
    }

    // 2a. RGB camera frusta wireframes (separate from RGB texture layers; Sim & Fusion; default OFF)
    if (L.rgb_frustum_outlines.on) {
      drawRgbFrustumOutlines(ctx, project, L.rgb_frustum_outlines.opacity, disp);
    }

    // 2a-th. Thermal camera frusta wireframes (Sim & Fusion; default OFF via viewer.display.thermal)
    if (S.thermalLive && L.thermal_frustum_outlines.on) {
      drawThermalFrustumOutlines(ctx, project, L.thermal_frustum_outlines.opacity, disp);
    }

    // 2b. Coverage & Vertical-FOV Blind Zone annotations (Sim & Fusion; default OFF)
    if (L.coverage.on) {
      drawCoverageAnnotations(ctx, project, L.coverage.opacity, disp);
    }

    // 2c. Per-camera RGB frusta with textured image planes (Fusion view only; display-only, missing frames stay missing)
    if (S.viewMode === 'fusion') {
      drawRgbCameraLayers(ctx, camera, rect, disp);
    }

    // 3. LiDAR Fused Accumulation (cart-frame voxels shifted into portal frame by fusion displacement)
    if (L.lidar_accum.on && S.cloud && S.cloud.xyz_b64) {
      const dx = (S.fusion && S.fusion.displacement !== null && S.fusion.displacement !== undefined)
        ? S.fusion.displacement : (S.cloud.displacement ?? 0);
      const dec = getDecodedCloud(S.cloud);
      if (dec) {
        const isThermalMode = L.lidar_accum.colorMode === 'thermal';
        const effOp = isThermalMode ? L.thermal.opacity : L.lidar_accum.opacity;
        const colSt = isThermalMode
          ? FusionLogic.resolveThermalPointStyle(disp, effOp, true)
          : FusionLogic.resolveFusedPointStyle(disp, effOp, true);
        const uncSt = isThermalMode
          ? FusionLogic.resolveThermalPointStyle(disp, effOp, false)
          : FusionLogic.resolveFusedPointStyle(disp, effOp, false);
        let drewGl = false;
        if (glCloudLayer.ready) {
          glCloudLayer.uploadIfNeeded(dec, S.cloud, L.lidar_accum.colorMode, disp);
          if (glCloudLayer.draw(camera, rect, W, H, dpr, dx, colSt, uncSt)) {
            ctx.drawImage(glCloudLayer.canvas, 0, 0, W, H);
            drewGl = true;
          }
        }
        if (!drewGl) {
          ctx.save();
          const fills = fusedPointFills(dec, S.cloud, L.lidar_accum.colorMode, disp);
          const pts = dec.xyz;
          // Uncoloured / unobserved voxels first, measured coloured / temperature voxels on top.
          for (const pass of [0, 1]) {
            const isColPass = pass === 1;
            const st = isColPass ? colSt : uncSt;
            if (st.alpha <= 0) continue;
            ctx.globalAlpha = st.alpha;
            const sz = st.sizePx, half = sz * 0.5;
            for (let i = 0, n = pts.length / 3; i < n; i++) {
              if ((fills.isColoured(i) ? 1 : 0) !== pass) continue;
              const q = project(pts[3 * i] + dx, pts[3 * i + 1], pts[3 * i + 2]);
              if (!q) continue;
              ctx.fillStyle = isColPass ? fills.fill(i) : st.color;
              ctx.fillRect(q[0] - half, q[1] - half, sz, sz);
            }
          }
          ctx.restore();
        }
      }
    }

    // 4. LiDAR Current Scan (colour by device / range / intensity)
    if (L.lidar_scan.on) {
      const cm = L.lidar_scan.colorMode;
      const rng = disp.range_color_m;
      const irng = disp.intensity_color_range;
      ctx.save();
      ctx.globalAlpha = L.lidar_scan.opacity;
      for (const [stream, sc] of Object.entries(S.scans)) {
        if (L.lidar_scan.hiddenStreams[stream] || !sc || !sc.xyz_b64) continue;
        const dec = getDecodedScan(stream, sc);
        const pts = dec.xyz, rArr = dec.range, iArr = dec.intensity;
        const devHex = hexForLidar(stream);
        const n = pts.length / 3;
        if (cm === 'device') ctx.fillStyle = devHex;
        for (let idx = 0; idx < n; idx++) {
          const q = project(pts[3 * idx], pts[3 * idx + 1], pts[3 * idx + 2]);
          if (!q) continue;
          if (cm === 'range') ctx.fillStyle = Projection.colorByRange(rArr ? rArr[idx] : q[2], rng[0], rng[1]);
          else if (cm === 'intensity') ctx.fillStyle = Projection.colorByIntensity(iArr ? iArr[idx] : irng[0], irng[0], irng[1]);
          ctx.fillRect(q[0] - 1.3, q[1] - 1.3, 2.6, 2.6);
        }
      }
      ctx.restore();
    }

    // 5. Fusion Cart 3D Bounding Box (strictly from fusion estimate!)
    if (L.fusion_bbox.on && S.fusion && S.fusion.bbox_portal) {
      drawFusionBBox(ctx, project, S.fusion.bbox_portal, L.fusion_bbox.opacity, disp.colors.fusion_bbox, disp.fusion_bbox_fill_alpha);
    }

    // 6. Clickable Sensor Mount Markers & Labels (Sim & Fusion; default ON via config/viewer.yaml)
    if (L.sensor_markers.on) {
      drawSensorNodes(ctx, project, L.sensor_markers.opacity);
    }

    // 7. Thermal Hotspot 3D Markers (drawn on top of sensor labels so hotspot callouts stay legible)
    const hotspots = FusionLogic.activeThermalHotspots(S.fusion, S.cloud);
    if (S.thermalLive && L.thermal_hotspots.on && hotspots.length > 0) {
      const dx = (S.fusion && S.fusion.displacement !== null && S.fusion.displacement !== undefined)
        ? S.fusion.displacement : ((S.cloud && S.cloud.displacement) ?? 0);
      drawThermalHotspots(ctx, project, hotspots, dx, L.thermal_hotspots.opacity, disp);
    }
  }

  ctx.restore();
}

function drawHatchedBackground(ctx, W, H, stroke, fill) {
  ctx.save();
  ctx.fillStyle = fill;
  ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = stroke;
  ctx.lineWidth = 10;
  for (let x = -H; x < W + H; x += 28) {
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x + H, H); ctx.stroke();
  }
  ctx.restore();
}

function drawFusion3DGridAndPortal(ctx, camera, rect) {
  const project = (x, y, z) => Projection.projectToCanvas([x, y, z], camera, rect);
  const disp = displayCfg();
  const [gr, gg, gb] = disp ? Projection.hexToRgb(disp.colors.ref_grid) : [148, 163, 184];
  const pg = S.cfg && S.cfg.portal;
  const railZ = (pg && pg.rail_top_z !== undefined) ? pg.rail_top_z : 0.0;
  ctx.save();
  ctx.lineWidth = 1;
  for (let i = -3; i <= 3; i++) {
    const v = i * 0.5;
    ctx.strokeStyle = i === 0 ? `rgba(${gr}, ${gg}, ${gb}, 0.32)` : `rgba(${gr}, ${gg}, ${gb}, 0.16)`;
    let a = project(-1.5, v, railZ), b = project(1.5, v, railZ);
    if (a && b) { ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
    a = project(v, -1.5, railZ); b = project(v, 1.5, railZ);
    if (a && b) { ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
  }
  const gridTagPt = project(-1.45, -1.45, railZ);
  if (gridTagPt) {
    const label = S.layers.coverage.on
      ? `参考网格 z=${railZ.toFixed(2)} m · 轨面高度（非观测地面）`
      : `参考网格 z=${railZ.toFixed(2)} m · 轨面基准`;
    ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
    const tw = ctx.measureText(label).width + 10;
    ctx.fillStyle = 'rgba(11, 14, 19, 0.82)';
    ctx.strokeStyle = `rgba(${gr}, ${gg}, ${gb}, 0.55)`;
    ctx.lineWidth = 1;
    roundRect(ctx, gridTagPt[0] - 4, gridTagPt[1] - 14, tw, 17, 3);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = disp ? disp.colors.ref_grid : '#94a3b8';
    ctx.fillText(label, gridTagPt[0] + 1, gridTagPt[1] - 2);
  }
  if (pg) {
    // Measured rails from config/portal.yaml
    const hy = pg.rail_gauge / 2;
    const [rx0, rx1] = pg.usable_rail_x || [-1.2, 1.2];
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.55)'; ctx.lineWidth = 2;
    for (const ry of [hy, -hy]) {
      const a = project(rx0, ry, railZ), b = project(rx1, ry, railZ);
      if (a && b) { ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
    }
    // Measured portal arch (posts descend to configured ground_z)
    const yl = pg.post_inner_y.left, yr = pg.post_inner_y.right, zb = pg.beam_underside_z;
    if (pg.ground_z !== undefined) {
      const p1 = project(0, yl, pg.ground_z), p2 = project(0, yl, zb), p3 = project(0, yr, zb), p4 = project(0, yr, pg.ground_z);
      if (p1 && p2 && p3 && p4) {
        ctx.strokeStyle = 'rgba(203, 213, 225, 0.55)'; ctx.lineWidth = 2.4;
        ctx.beginPath(); ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); ctx.lineTo(p3[0], p3[1]); ctx.lineTo(p4[0], p4[1]); ctx.stroke();
      }
    }
  }
  // Portal XYZ axes
  const o = project(0, 0, railZ), ax = project(0.35, 0, railZ), ay = project(0, 0.35, railZ), az = project(0, 0, railZ + 0.35);
  if (o && ax && ay && az) {
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#ef4444'; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(ax[0], ax[1]); ctx.stroke();
    ctx.strokeStyle = '#22c55e'; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(ay[0], ay[1]); ctx.stroke();
    ctx.strokeStyle = '#3b82f6'; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(az[0], az[1]); ctx.stroke();
  }
  ctx.restore();
}

function drawCoverageAnnotations(ctx, project, opacity, disp) {
  const pg = S.cfg && S.cfg.portal;
  if (!pg || pg.ground_z === undefined) return;
  const insts = (S.cfg && S.cfg.instruments || []).filter(i => i.type === 'lidar');
  const cov = disp.coverage;
  const colHex = disp.colors.coverage;
  const [cr, cg, cb] = Projection.hexToRgb(colHex);

  ctx.save();
  for (const inst of insts) {
    if (!FusionLogic.isLayerDeviceVisible(S.layers, 'coverage', inst.id)) continue;
    const devMeta = S.meta && S.meta.devices && S.meta.devices[inst.id];
    const origin = (devMeta && devMeta.origin) || inst.origin;
    const rpy = (devMeta && devMeta.rpy_deg) || inst.rpy_deg;
    const vbounds = (devMeta && devMeta.vfov_bounds_deg) || inst.vfov_bounds_deg;
    if (!origin || !rpy || !vbounds || vbounds.length < 2) continue;

    const geom = Projection.lidarBlindZoneGeometry({
      origin,
      rpyDeg: rpy,
      elMinDeg: vbounds[0],
      elMaxDeg: vbounds[1],
      floorZ: pg.ground_z,
      upperHeightM: cov.upper_cone_height_m,
      segments: cov.circle_segments,
    });
    if (!geom) continue;
    const oPx = project(origin[0], origin[1], origin[2]);

    // Lower blind cone + ground-plane footprint on z = portal.ground_z
    if (geom.lowerRing.length >= 3) {
      const pts2d = geom.lowerRing.map(p => project(p[0], p[1], p[2]));
      if (pts2d.every(Boolean)) {
        ctx.beginPath();
        ctx.moveTo(pts2d[0][0], pts2d[0][1]);
        for (let i = 1; i < pts2d.length; i++) ctx.lineTo(pts2d[i][0], pts2d[i][1]);
        ctx.closePath();
        ctx.fillStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * cov.fill_alpha).toFixed(3)})`;
        ctx.fill();
        ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * 0.90).toFixed(3)})`;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([5, 4]);
        ctx.stroke();

        // Cone ribs from sensor origin to ground footprint
        if (oPx) {
          ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * 0.45).toFixed(3)})`;
          ctx.lineWidth = 1.0;
          ctx.setLineDash([3, 3]);
          const ribStep = Math.max(1, Math.floor(pts2d.length / 8));
          for (let i = 0; i < pts2d.length; i += ribStep) {
            ctx.beginPath(); ctx.moveTo(oPx[0], oPx[1]); ctx.lineTo(pts2d[i][0], pts2d[i][1]); ctx.stroke();
          }
        }
        ctx.setLineDash([]);

        // Footprint label at sensor ground projection
        const footCenter = project(origin[0], origin[1], pg.ground_z);
        if (footCenter && geom.lowerRadiusM !== null) {
          const txt = `${inst.id} 盲区 r=${geom.lowerRadiusM.toFixed(2)}m (el ${vbounds[0].toFixed(1)}°..+${vbounds[1].toFixed(1)}°)`;
          ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
          const tw = ctx.measureText(txt).width + 10;
          const bx = footCenter[0] - tw / 2, by = footCenter[1] - 9;
          ctx.fillStyle = 'rgba(11, 14, 19, 0.86)';
          ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.80)`;
          ctx.lineWidth = 1;
          roundRect(ctx, bx, by, tw, 17, 3); ctx.fill(); ctx.stroke();
          ctx.fillStyle = colHex;
          ctx.fillText(txt, bx + 5, by + 12);
        }
      }
    }

    // Upper blind cone (above sensor)
    if (geom.upperRing.length >= 3) {
      const uPts = geom.upperRing.map(p => project(p[0], p[1], p[2]));
      if (uPts.every(Boolean)) {
        ctx.beginPath();
        ctx.moveTo(uPts[0][0], uPts[0][1]);
        for (let i = 1; i < uPts.length; i++) ctx.lineTo(uPts[i][0], uPts[i][1]);
        ctx.closePath();
        ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * 0.42).toFixed(3)})`;
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 4]);
        ctx.stroke();
        if (oPx) {
          const ribStep = Math.max(1, Math.floor(uPts.length / 8));
          for (let i = 0; i < uPts.length; i += ribStep) {
            ctx.beginPath(); ctx.moveTo(oPx[0], oPx[1]); ctx.lineTo(uPts[i][0], uPts[i][1]); ctx.stroke();
          }
        }
        ctx.setLineDash([]);
      }
    }
  }
  ctx.restore();
}

function drawSensorFrustumWireframe(ctx, project, inst, opacity, disp) {
  const sf = disp.sensor_fov;
  const devMeta = S.meta && S.meta.devices && S.meta.devices[inst.id];
  const origin = (devMeta && devMeta.origin) || inst.origin;
  const rpy = (devMeta && devMeta.rpy_deg) || inst.rpy_deg;
  if (!origin || !rpy) return;
  const h = S.health && S.health.devices && S.health.devices[inst.id];
  const isNotCap = !h || h.state === 'not captured';
  const hfov = inst.fov_deg ? Math.min(inst.fov_deg[0], sf.max_hfov_deg) : sf.default_hfov_deg;
  const vfov = inst.fov_deg ? Math.min(inst.fov_deg[1], sf.max_vfov_deg) : sf.default_vfov_deg;
  const depth = inst.type === 'rgb' ? sf.rgb_depth_m : sf.side_depth_m;
  const corners = Projection.sensorFrustumCorners(origin, rpy, hfov, vfov, depth);
  const o = project(origin[0], origin[1], origin[2]);
  const ps = corners && corners.map(c => project(c[0], c[1], c[2]));
  if (!o || !ps || ps.some(p => !p)) return;
  const col = colorForDevice(inst.id);
  ctx.strokeStyle = col;
  ctx.lineWidth = 1.1;
  ctx.setLineDash(isNotCap ? [4, 4] : []);
  ctx.globalAlpha = opacity * (isNotCap ? 0.45 : 0.72);
  for (const p of ps) { ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(p[0], p[1]); ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(ps[0][0], ps[0][1]);
  for (let i = 1; i < ps.length; i++) ctx.lineTo(ps[i][0], ps[i][1]);
  ctx.closePath(); ctx.stroke();
  ctx.globalAlpha = opacity * (isNotCap ? 0.04 : 0.07);
  ctx.fillStyle = col; ctx.fill();
}

function drawLidarFOVs(ctx, project, opacity, disp) {
  const insts = ((S.cfg && S.cfg.instruments) || []).filter(i => i.type === 'lidar');
  ctx.save();
  for (const inst of insts) {
    if (!FusionLogic.isLayerDeviceVisible(S.layers, 'lidar_fov', inst.id)) continue;
    drawSensorFrustumWireframe(ctx, project, inst, opacity, disp);
  }
  ctx.restore();
}

function drawRgbFrustumOutlines(ctx, project, opacity, disp) {
  const rgbInsts = rgbInstruments();
  ctx.save();
  for (const inst of rgbInsts) {
    if (!FusionLogic.shouldDrawRgbFrustumOutline(S.layers, inst.id, S.viewMode)) continue;
    drawSensorFrustumWireframe(ctx, project, inst, opacity, disp);
  }
  ctx.restore();
}

function drawThermalFrustumOutlines(ctx, project, opacity, disp) {
  const thInsts = thermalInstruments();
  ctx.save();
  for (const inst of thInsts) {
    if (!FusionLogic.isLayerDeviceVisible(S.layers, 'thermal_frustum_outlines', inst.id)) continue;
    drawSensorFrustumWireframe(ctx, project, inst, opacity, disp);
  }
  ctx.restore();
}

function drawThermalHotspots(ctx, project, hotspots, dx, opacity, disp) {
  const color = (disp && disp.thermal && disp.thermal.hotspot_color) || '#f43f5e';
  const [cr, cg, cb] = Projection.hexToRgb(color);
  ctx.save();
  ctx.globalAlpha = opacity;
  for (let idx = 0; idx < hotspots.length; idx++) {
    const h = hotspots[idx];
    const lbl = FusionLogic.formatHotspotLabel(h);
    if (!lbl || !Array.isArray(h.centroid_cart_m) || h.centroid_cart_m.length < 3) continue;
    const cx = h.centroid_cart_m[0] + dx, cy = h.centroid_cart_m[1], cz = h.centroid_cart_m[2];
    const cPx = project(cx, cy, cz);
    if (!cPx) continue;

    // Optional 3D hotspot bounding box in portal frame
    if (h.bbox_cart_m && Array.isArray(h.bbox_cart_m.min) && Array.isArray(h.bbox_cart_m.max)) {
      const [x0, y0, z0] = h.bbox_cart_m.min, [x1, y1, z1] = h.bbox_cart_m.max;
      const cs = [
        [x0 + dx, y0, z0], [x1 + dx, y0, z0], [x1 + dx, y1, z0], [x0 + dx, y1, z0],
        [x0 + dx, y0, z1], [x1 + dx, y0, z1], [x1 + dx, y1, z1], [x0 + dx, y1, z1],
      ].map(p => project(p[0], p[1], p[2]));
      if (cs.every(Boolean)) {
        ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.85)`;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([4, 3]);
        for (const [a, b] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]) {
          ctx.beginPath(); ctx.moveTo(cs[a][0], cs[a][1]); ctx.lineTo(cs[b][0], cs[b][1]); ctx.stroke();
        }
        ctx.setLineDash([]);
      }
    }

    // Concentric hotspot marker + crosshair at centroid
    ctx.beginPath(); ctx.arc(cPx[0], cPx[1], 11, 0, Math.PI * 2);
    ctx.fillStyle = `rgba(${cr}, ${cg}, ${cb}, 0.22)`; ctx.fill();
    ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(cPx[0], cPx[1], 3.5, 0, Math.PI * 2);
    ctx.fillStyle = '#fff'; ctx.fill();
    ctx.strokeStyle = color; ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(cPx[0] - 15, cPx[1]); ctx.lineTo(cPx[0] - 7, cPx[1]);
    ctx.moveTo(cPx[0] + 7, cPx[1]); ctx.lineTo(cPx[0] + 15, cPx[1]);
    ctx.moveTo(cPx[0], cPx[1] - 15); ctx.lineTo(cPx[0], cPx[1] - 7);
    ctx.moveTo(cPx[0], cPx[1] + 7); ctx.lineTo(cPx[0], cPx[1] + 15);
    ctx.stroke();

    // Callout card with part label and max/stat(mean) temperature
    const line1 = `HOTSPOT #${h.id ?? idx} · ${lbl.partLabel}${lbl.candidatesLabel ? ' (' + lbl.candidatesLabel + ')' : ''} [${lbl.stateLabel}]`;
    const line2 = lbl.statsLine;
    ctx.font = '700 10.5px "JetBrains Mono", Consolas, monospace';
    const w1 = ctx.measureText(line1).width;
    ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
    const w2 = ctx.measureText(line2).width;
    const bw = Math.max(w1, w2) + 16, bh = 34;
    const bx = cPx[0] + 18;
    const by = cPx[1] - bh - 18 - (idx % 3) * 8;
    ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.85)`; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(cPx[0] + 8, cPx[1] - 6); ctx.lineTo(bx, by + bh * 0.65); ctx.stroke();
    ctx.fillStyle = 'rgba(18, 9, 14, 0.92)';
    roundRect(ctx, bx, by, bw, bh, 4); ctx.fill(); ctx.stroke();
    ctx.font = '700 10.5px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#fda4af';
    ctx.fillText(line1, bx + 8, by + 13.5);
    ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#fef3c7';
    ctx.fillText(line2, bx + 8, by + 27.5);

    const targetDev = (h.evidence && Array.isArray(h.evidence.streams) && h.evidence.streams.find(s => s.startsWith('thermal')))
      || (h.side ? `thermal_${h.side}` : (thermalStreamIds()[0] || null));
    if (targetDev) {
      const tip = `${line1} | ${line2} | ${lbl.detailLine} · 点击检视 ${targetDev}`;
      S.hitTargets.push({ x: cPx[0], y: cPx[1], r: 18, device: targetDev, label: tip });
      S.hitTargets.push({ x: bx + bw / 2, y: by + bh / 2, r: Math.max(24, bw / 2), device: targetDev, label: tip });
    }
  }
  ctx.restore();
}

function renderThermalHuds(disp) {
  const isPlaceholder = FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
  const hotspots = FusionLogic.activeThermalHotspots(S.fusion, S.cloud);
  const decCloud = S.cloud && S.cloud.xyz_b64 ? getDecodedCloud(S.cloud) : null;
  const ti = FusionLogic.fusedCloudThermalInfo(S.cloud, decCloud && decCloud.thermal);
  const thRng = disp ? FusionLogic.resolveThermalRange(S.cloud, null, disp) : null;

  // 1. Fusion View Floating Thermal Colour Bar HUD
  const barEl = $('hud-thermal-bar');
  const showBar = Boolean(
    S.viewMode === 'fusion' && S.thermalLive && disp &&
    (S.layers.lidar_accum.colorMode === 'thermal' || (S.layers.thermal_hotspots.on && hotspots.length > 0))
  );
  if (barEl) {
    barEl.hidden = !showBar;
    if (showBar) {
      const pal = disp.thermal.palette || 'iron';
      $('hud-thermal-palette-chip').textContent = pal;
      $('hud-thermal-placeholder').hidden = !isPlaceholder;
      if (thRng) {
        const [lo, hi] = thRng;
        const ticks = [0, 0.25, 0.5, 0.75, 1].map(u => `${(lo + u * (hi - lo)).toFixed(0)}°C`);
        $('hud-thermal-ticks').innerHTML = ticks.map(t => `<span>${t}</span>`).join('');
      }
      const swU = `<span class="swatch circle" style="background:${disp.thermal.unobserved_color};opacity:${Math.max(0.45, disp.thermal.unobserved_opacity).toFixed(2)};border:1px solid rgba(148,163,184,0.6);"></span>`;
      $('hud-thermal-unobs-legend').innerHTML = ti.state === 'ok'
        ? `${swU}<span><strong>not measured</strong> ${ti.unobserved.toLocaleString()} / ${ti.total.toLocaleString()} (${(100 * ti.coverage).toFixed(1)}% 测温)</span>`
        : `${swU}<span><strong>not measured</strong> · 等待热像融合点云</span>`;
      const hsWrap = $('hud-thermal-hotspots');
      if (hotspots.length > 0 && S.layers.thermal_hotspots.on) {
        hsWrap.hidden = false;
        hsWrap.innerHTML = hotspots.map((h, idx) => {
          const lbl = FusionLogic.formatHotspotLabel(h);
          const targetDev = (h.evidence && Array.isArray(h.evidence.streams) && h.evidence.streams.find(s => s.startsWith('thermal')))
            || (h.side ? `thermal_${h.side}` : (thermalStreamIds()[0] || ''));
          return `<button class="thermal-hotspot-item" data-hud-hs="${targetDev}">` +
            `<span class="hs-title"><span>#${h.id ?? idx} ${lbl.partLabel}</span><span>${lbl.stateLabel}</span></span>` +
            `<span class="hs-stats mono">${lbl.statsLine} · ${lbl.detailLine}</span>` +
            `</button>`;
        }).join('');
        hsWrap.querySelectorAll('[data-hud-hs]').forEach(btn => {
          btn.addEventListener('click', () => { if (btn.dataset.hudHs) openInspector(btn.dataset.hudHs); });
        });
      } else {
        hsWrap.hidden = true;
        hsWrap.innerHTML = '';
      }
    }
  }

  // 2. Sim View Floating Thermal Preview HUD with Radiometric Cursor Readout
  const prevEl = $('hud-thermal-preview');
  const showPrev = Boolean(S.viewMode === 'sim' && S.thermalLive && S.layers.thermal_preview.on && disp);
  if (prevEl) {
    prevEl.hidden = !showPrev;
    if (showPrev) {
      $('sim-thermal-placeholder').hidden = !isPlaceholder;
      const thIds = thermalStreamIds();
      const tabsEl = $('sim-thermal-tabs');
      const sig = thIds.join(',') + '|' + (S.activeThermalPreviewStream || '');
      if (tabsEl.dataset.sig !== sig) {
        tabsEl.dataset.sig = sig;
        tabsEl.innerHTML = thIds.map(id => {
          const short = id.replace('thermal_', '');
          const act = id === S.activeThermalPreviewStream ? 'active' : '';
          return `<button class="thermal-tab-btn ${act}" data-sim-th="${id}" title="${id}">${short}</button>`;
        }).join('');
        tabsEl.querySelectorAll('[data-sim-th]').forEach(btn => {
          btn.addEventListener('click', () => {
            S.activeThermalPreviewStream = btn.dataset.simTh;
            S.simThermalCursor = null;
            syncStreamSubscriptions();
            syncSimThermalPreviewImage();
            updateThermalCursorDisplay('sim');
            scheduleRender({ chrome: true });
          });
        });
      }
      syncSimThermalPreviewImage();
      const curF = S.activeThermalPreviewStream && S.instrumentFrames[S.activeThermalPreviewStream];
      const hasCurF = Boolean(curF && Acq.isCurrent(S, curF));
      const pRng = FusionLogic.resolveThermalRange(null, hasCurF ? curF : null, disp);
      $('sim-thermal-min').textContent = pRng ? `${pRng[0].toFixed(1)} °C` : '—';
      $('sim-thermal-max').textContent = pRng ? `${pRng[1].toFixed(1)} °C` : '—';
      const pal = (hasCurF && curF.palette) || disp.thermal.palette || 'iron';
      const rateHz = disp.thermal.preview_rate_hz;
      $('sim-thermal-meta').textContent = hasCurF
        ? `${pal} · #${curF.seq ?? '—'} · ${curF.sim_t !== undefined ? (+curF.sim_t).toFixed(2) + 's' : ''}`
        : `${pal} · ${rateHz} Hz`;
      updateThermalCursorDisplay('sim');
    }
  }
}

function updateThermalCursorDisplay(target) {
  const isSim = target === 'sim';
  const stream = isSim ? S.activeThermalPreviewStream : S.selected;
  const cursor = isSim ? S.simThermalCursor : S.devThermalCursor;
  const chEl = $(isSim ? 'sim-thermal-crosshair' : 'dev-thermal-crosshair');
  const roEl = $(isSim ? 'sim-thermal-readout' : 'dev-thermal-readout');
  const barValEl = isSim ? null : $('dev-thermal-cursor-val');
  const f = stream && (S.instrumentFrames || {})[stream];
  const isThermalFrame = Boolean(f && Acq.isCurrent(S, f) && f.kind === 'thermal');

  if (!isThermalFrame) {
    if (chEl) chEl.hidden = true;
    if (roEl) {
      roEl.hidden = !isSim;
      roEl.textContent = '无热像帧 · No Thermal Frame';
    }
    if (barValEl) barValEl.textContent = '无热像帧 · — °C';
    return;
  }
  if (roEl) roEl.hidden = false;
  if (!cursor || cursor.stream !== stream) {
    if (chEl) chEl.hidden = true;
    const grid = f.radiometric;
    const idleTxt = grid ? `悬停读温 · grid ${grid.width}×${grid.height} (°C)` : '悬停读温 · °C';
    if (roEl) roEl.textContent = idleTxt;
    if (barValEl) barValEl.textContent = idleTxt;
    return;
  }
  const decoded = getDecodedThermalGrid(stream, f);
  const sample = decoded ? FusionLogic.sampleRadiometricGrid(decoded, cursor.normX, cursor.normY) : null;
  if (chEl) {
    chEl.hidden = false;
    chEl.style.left = `${cursor.elemX.toFixed(1)}px`;
    chEl.style.top = `${cursor.elemY.toFixed(1)}px`;
  }
  let txt;
  if (!sample) {
    txt = `无辐射网格 · px (${cursor.pxX}, ${cursor.pxY})`;
  } else if (!sample.valid) {
    txt = `未测温 (NaN) · px (${cursor.pxX}, ${cursor.pxY})`;
  } else {
    txt = `${sample.tempC.toFixed(1)} °C · px (${cursor.pxX}, ${cursor.pxY})`;
  }
  if (roEl) roEl.textContent = txt;
  if (barValEl) barValEl.textContent = txt;
}

// Draw enabled RGB instrument camera frusta in the 3D Fusion viewport with the latest frame textured onto
// each camera's calibrated image plane (recorded intrinsics, extrinsics, distortion). Missing frames stay missing.
function drawRgbCameraLayers(ctx, orbitCamera, rect, disp) {
  const rgbInsts = rgbInstruments();
  if (!rgbInsts.length || !S.layers.rgb_cameras) return;
  const nowWall = Date.now() / 1000;
  const stNow = (S.status && S.status.state) || null;
  const staleS = (S.cfg && S.cfg.stale_after_s) || 2.0;
  const subdiv = disp.rgb_frustum.grid_subdivisions;
  const rgbCol = disp.colors.rgb;
  const [rr, rg, rb] = Projection.hexToRgb(rgbCol);
  const eye3d = orbitCamera.pose.eye;

  const items = [];
  for (const inst of rgbInsts) {
    const layer = S.layers.rgb_cameras[inst.id];
    if (!layer || !layer.on || layer.opacity <= 0) continue;
    const cal = rgbCameraCalibration(inst.id);
    if (!cal) continue;
    const depthM = rgbPlaneDepthM(inst, disp);
    const grid = Projection.cameraImagePlaneGrid(cal, depthM, subdiv);
    if (!grid) continue;
    const f = (S.instrumentFrames || {})[inst.id];
    const h = S.health && S.health.devices && S.health.devices[inst.id];
    const rSt = FusionLogic.evaluateRgbLayerStatus({
      camId: inst.id, frame: f, isCurrentAcq: Boolean(f && Acq.isCurrent(S, f)),
      health: h, simState: stNow, nowWall, staleAfterS: staleS, calibration: cal,
    });
    const dx = grid.center[0] - eye3d[0], dy = grid.center[1] - eye3d[1], dz = grid.center[2] - eye3d[2];
    items.push({ inst, layer, cal, grid, frame: f, rSt, distSq: dx * dx + dy * dy + dz * dz });
  }
  // Painter's order: farthest image plane first
  items.sort((a, b) => b.distSq - a.distSq);

  const project = p => Projection.projectToCanvas(p, orbitCamera, rect);
  const expandTri = (p0, p1, p2, pad = 0.65) => {
    const cx = (p0[0] + p1[0] + p2[0]) / 3;
    const cy = (p0[1] + p1[1] + p2[1]) / 3;
    const push = pt => {
      const vx = pt[0] - cx, vy = pt[1] - cy, len = Math.hypot(vx, vy);
      return len > 1e-6 ? [pt[0] + (vx / len) * pad, pt[1] + (vy / len) * pad] : [pt[0], pt[1]];
    };
    return [push(p0), push(p1), push(p2)];
  };

  for (const item of items) {
    const { inst, layer, cal, grid, frame, rSt } = item;
    const opacity = layer.opacity;
    const cols = grid.cols, rows = grid.rows, n = cols - 1;
    const projVerts = grid.vertices.map(v => project(v.world));
    const eyePx = project(grid.eye);
    const cornerIdx = [0, n, n * cols + n, n * cols];
    const cornerPx = cornerIdx.map(idx => projVerts[idx]);
    if (cornerPx.some(p => !p)) continue;

    // Perimeter polygon walking all boundary grid points (respects curved distortion border)
    const perim = [];
    for (let i = 0; i <= n; i++) perim.push(projVerts[i]);
    for (let j = 1; j <= n; j++) perim.push(projVerts[j * cols + n]);
    for (let i = n - 1; i >= 0; i--) perim.push(projVerts[n * cols + i]);
    for (let j = n - 1; j >= 1; j--) perim.push(projVerts[j * cols]);
    if (perim.some(p => !p)) continue;

    const cached = rgbImages[inst.id];
    const img = (rSt.hasFrame && cached && cached.frame === frame && cached.image.complete && cached.image.naturalWidth > 0)
      ? cached.image : null;

    ctx.save();
    // 1. Frustum rays from optical center to image-plane corners
    if (eyePx) {
      ctx.strokeStyle = img ? `rgba(${rr}, ${rg}, ${rb}, ${(opacity * 0.72).toFixed(3)})`
        : (rSt.state === 'not_captured' ? `rgba(143, 160, 181, ${(opacity * 0.45).toFixed(3)})` : `rgba(239, 68, 68, ${(opacity * 0.65).toFixed(3)})`);
      ctx.lineWidth = 1.2;
      ctx.setLineDash(img ? [] : [4, 4]);
      for (const cp of cornerPx) {
        ctx.beginPath(); ctx.moveTo(eyePx[0], eyePx[1]); ctx.lineTo(cp[0], cp[1]); ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    // 2. Textured image plane (if frame present) OR honest missing-frame plane (never filled)
    if (img) {
      const sxImg = img.naturalWidth / cal.intrinsics.width;
      const syImg = img.naturalHeight / cal.intrinsics.height;
      ctx.imageSmoothingEnabled = true;
      for (let j = 0; j < n; j++) {
        for (let i = 0; i < n; i++) {
          const i00 = j * cols + i, i10 = i00 + 1, i01 = i00 + cols, i11 = i01 + 1;
          const tris = [[i00, i10, i11], [i00, i11, i01]];
          for (const [ia, ib, ic] of tris) {
            const pa = projVerts[ia], pb = projVerts[ib], pc = projVerts[ic];
            if (!pa || !pb || !pc) continue;
            const va = grid.vertices[ia], vb = grid.vertices[ib], vc = grid.vertices[ic];
            const mat = Projection.solveAffineTriangle(
              [va.u * sxImg, va.v * syImg], [vb.u * sxImg, vb.v * syImg], [vc.u * sxImg, vc.v * syImg],
              pa, pb, pc
            );
            if (!mat) continue;
            const [ea, eb, ec] = expandTri(pa, pb, pc);
            ctx.save();
            ctx.globalAlpha = opacity;
            ctx.beginPath();
            ctx.moveTo(ea[0], ea[1]); ctx.lineTo(eb[0], eb[1]); ctx.lineTo(ec[0], ec[1]);
            ctx.closePath();
            ctx.clip();
            ctx.transform(mat[0], mat[1], mat[2], mat[3], mat[4], mat[5]);
            ctx.drawImage(img, 0, 0);
            ctx.restore();
          }
        }
      }
      // Perimeter border
      ctx.beginPath();
      ctx.moveTo(perim[0][0], perim[0][1]);
      for (let k = 1; k < perim.length; k++) ctx.lineTo(perim[k][0], perim[k][1]);
      ctx.closePath();
      ctx.strokeStyle = rSt.state === 'stale' ? `rgba(245, 158, 11, ${Math.min(1, opacity + 0.15).toFixed(3)})`
        : `rgba(${rr}, ${rg}, ${rb}, ${Math.min(1, opacity + 0.15).toFixed(3)})`;
      ctx.lineWidth = 1.8;
      ctx.stroke();
    } else {
      // Missing / not-captured image plane: translucent hatch + dashed outline, never fabricated pixels
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(perim[0][0], perim[0][1]);
      for (let k = 1; k < perim.length; k++) ctx.lineTo(perim[k][0], perim[k][1]);
      ctx.closePath();
      const isNotCap = rSt.state === 'not_captured';
      ctx.fillStyle = isNotCap ? `rgba(143, 160, 181, ${(opacity * 0.10).toFixed(3)})` : `rgba(239, 68, 68, ${(opacity * 0.12).toFixed(3)})`;
      ctx.fill();
      ctx.clip();
      const xs = perim.map(p => p[0]), ys = perim.map(p => p[1]);
      const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
      const span = maxY - minY;
      ctx.strokeStyle = isNotCap ? `rgba(143, 160, 181, ${(opacity * 0.22).toFixed(3)})` : `rgba(239, 68, 68, ${(opacity * 0.26).toFixed(3)})`;
      ctx.lineWidth = 3;
      for (let hx = minX - span; hx < maxX + span; hx += 14) {
        ctx.beginPath(); ctx.moveTo(hx, minY); ctx.lineTo(hx + span, maxY); ctx.stroke();
      }
      ctx.restore();

      ctx.beginPath();
      ctx.moveTo(perim[0][0], perim[0][1]);
      for (let k = 1; k < perim.length; k++) ctx.lineTo(perim[k][0], perim[k][1]);
      ctx.closePath();
      ctx.strokeStyle = isNotCap ? `rgba(143, 160, 181, ${(opacity * 0.72).toFixed(3)})` : `rgba(248, 113, 113, ${(opacity * 0.85).toFixed(3)})`;
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 4]);
      ctx.stroke();
      ctx.setLineDash([]);

      const centerPx = project(grid.center);
      if (centerPx) {
        const missTxt = `${inst.id} · ${isNotCap ? '未采集' : 'MISSING 无帧'}`;
        ctx.font = '700 10px "JetBrains Mono", Consolas, monospace';
        const tw = ctx.measureText(missTxt).width + 12;
        const bx = centerPx[0] - tw / 2, by = centerPx[1] - 9;
        ctx.fillStyle = 'rgba(15, 10, 14, 0.90)';
        ctx.strokeStyle = isNotCap ? 'rgba(143, 160, 181, 0.7)' : 'rgba(248, 113, 113, 0.85)';
        ctx.lineWidth = 1;
        roundRect(ctx, bx, by, tw, 18, 3); ctx.fill(); ctx.stroke();
        ctx.fillStyle = isNotCap ? '#cbd5e1' : '#fca5a5';
        ctx.fillText(missTxt, bx + 6, by + 12);
      }
    }

    // 3. Top-edge plane badge (clickable to inspect RGB camera)
    const topMidPx = projVerts[Math.floor(n / 2)];
    if (topMidPx && img) {
      const tagTxt = rSt.state === 'stale' ? `${inst.id} · STALE` : `${inst.id} #${rSt.seq ?? '—'}`;
      ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
      const tw = ctx.measureText(tagTxt).width + 10;
      const bx = topMidPx[0] - tw / 2, by = topMidPx[1] - 20;
      ctx.fillStyle = 'rgba(11, 14, 19, 0.88)';
      ctx.strokeStyle = rSt.state === 'stale' ? 'rgba(245, 158, 11, 0.85)' : `rgba(${rr}, ${rg}, ${rb}, 0.85)`;
      ctx.lineWidth = 1;
      roundRect(ctx, bx, by, tw, 16, 3); ctx.fill(); ctx.stroke();
      ctx.fillStyle = rSt.state === 'stale' ? '#fcd34d' : '#e0e7ff';
      ctx.fillText(tagTxt, bx + 5, by + 11.5);
      S.hitTargets.push({ x: topMidPx[0], y: by + 8, r: 24, device: inst.id, label: `${inst.id}（RGB 像平面 · 点击检视）` });
    }
    ctx.restore();
  }
}

function drawSensorNodes(ctx, project, opacity = 1.0) {
  const insts = (S.cfg && S.cfg.instruments) || [];
  const bboxCenter = S.fusion && S.fusion.bbox_portal ? S.fusion.bbox_portal.center : [0, 0, 0.2];
  const centerPx = project(bboxCenter[0], bboxCenter[1], bboxCenter[2]);
  ctx.save();
  ctx.globalAlpha = opacity;
  for (const inst of insts) {
    if (!FusionLogic.isLayerDeviceVisible(S.layers, 'sensor_markers', inst.id)) continue;
    const devMeta = S.meta && S.meta.devices && S.meta.devices[inst.id];
    const origin = (devMeta && devMeta.origin) || inst.origin;
    if (!origin) continue;
    const p = project(origin[0], origin[1], origin[2]);
    if (!p) continue;
    const h = S.health && S.health.devices && S.health.devices[inst.id];
    const isNotCap = !h || h.state === 'not captured';
    const isSel = S.inspectorOpen && S.inspectedDevice === inst.id;
    const col = colorForDevice(inst.id);

    S.hitTargets.push({ x: p[0], y: p[1], r: 16, device: inst.id, label: `${inst.id}（${isNotCap ? '未采集 · 查看标定' : '点击检视原始观测'}）` });

    if (isSel) {
      ctx.beginPath(); ctx.arc(p[0], p[1], 13, 0, Math.PI * 2);
      ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.setLineDash([3, 2]); ctx.stroke(); ctx.setLineDash([]);
    }
    ctx.beginPath(); ctx.arc(p[0], p[1], isSel ? 6 : 4.5, 0, Math.PI * 2);
    ctx.fillStyle = isNotCap ? '#10151d' : col; ctx.fill();
    ctx.strokeStyle = col; ctx.lineWidth = 1.8; ctx.stroke();

    if (inst.type === 'lidar' || inst.type === 'rgb' || (inst.type === 'thermal' && !isNotCap) || isSel) {
      const txt = inst.id + (isNotCap ? ' · 未采集' : '');
      ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
      const tw = ctx.measureText(txt).width + 10;
      const placeLeft = centerPx && (p[0] < centerPx[0] - 20) && inst.type !== 'rgb';
      const lx = placeLeft ? (p[0] - tw - 10) : (p[0] + 10);
      const ly = p[1] - 9;
      ctx.fillStyle = isSel ? 'rgba(15, 32, 52, 0.94)' : 'rgba(11, 14, 19, 0.85)';
      ctx.strokeStyle = isSel ? col : 'rgba(65, 82, 108, 0.75)';
      ctx.lineWidth = 1;
      roundRect(ctx, lx, ly, tw, 17, 3); ctx.fill(); ctx.stroke();
      ctx.fillStyle = isSel ? '#fff' : '#cbd5e1';
      ctx.fillText(txt, lx + 5, ly + 12);
    }
  }
  ctx.restore();
}

function drawFusionBBox(ctx, project, bbox, opacity, color, fillAlpha) {
  const [x0, y0, z0] = bbox.min, [x1, y1, z1] = bbox.max;
  const corners = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  const p = corners.map(c => project(c[0], c[1], c[2]));
  if (p.some(q => !q)) return;

  const [cr, cg, cb] = Projection.hexToRgb(color);
  ctx.save();
  ctx.globalAlpha = opacity;
  ctx.fillStyle = `rgba(${cr}, ${cg}, ${cb}, ${fillAlpha})`;
  ctx.beginPath();
  ctx.moveTo(p[4][0], p[4][1]); ctx.lineTo(p[5][0], p[5][1]); ctx.lineTo(p[6][0], p[6][1]); ctx.lineTo(p[7][0], p[7][1]);
  ctx.closePath(); ctx.fill();

  ctx.strokeStyle = color; ctx.lineWidth = 2;
  for (const [a, b] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]) {
    ctx.beginPath(); ctx.moveTo(p[a][0], p[a][1]); ctx.lineTo(p[b][0], p[b][1]); ctx.stroke();
  }

  // Velocity vector (+X direction from front face)
  if (bbox.v_est !== null && bbox.v_est !== undefined && Math.abs(bbox.v_est) > 0.01) {
    const dir = bbox.v_est >= 0 ? 1 : -1;
    const cy = 0.5 * (y0 + y1), cz = 0.5 * (z0 + z1);
    const fx = dir > 0 ? x1 : x0;
    const vStart = project(fx, cy, cz), vEnd = project(fx + dir * 0.32, cy, cz);
    if (vStart && vEnd) {
      ctx.strokeStyle = color; ctx.lineWidth = 2.4;
      ctx.beginPath(); ctx.moveTo(vStart[0], vStart[1]); ctx.lineTo(vEnd[0], vEnd[1]); ctx.stroke();
      const ang = Math.atan2(vEnd[1] - vStart[1], vEnd[0] - vStart[0]);
      ctx.fillStyle = color;
      ctx.beginPath(); ctx.moveTo(vEnd[0], vEnd[1]);
      ctx.lineTo(vEnd[0] - 9 * Math.cos(ang - 0.42), vEnd[1] - 9 * Math.sin(ang - 0.42));
      ctx.lineTo(vEnd[0] - 9 * Math.cos(ang + 0.42), vEnd[1] - 9 * Math.sin(ang + 0.42));
      ctx.closePath(); ctx.fill();
    }
  }

  const anchor = project(bbox.center[0], bbox.center[1], z1 + 0.14);
  if (anchor) {
    const line1 = `FUSION CART · v_est ${fmt(bbox.v_est, 3, ' m/s')}`;
    const line2 = `L ${fmt(bbox.length_m, 3)} × W ${fmt(bbox.width_m, 3)} × H ${fmt(bbox.height_m, 3)} m`;
    ctx.font = '700 11px "JetBrains Mono", Consolas, monospace';
    const w1 = ctx.measureText(line1).width;
    ctx.font = '500 10px "JetBrains Mono", Consolas, monospace';
    const w2 = ctx.measureText(line2).width;
    const bw = Math.max(w1, w2) + 18, bh = 36;
    const bx = anchor[0] - bw / 2, by = anchor[1] - bh - 10;
    ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.75)`; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(anchor[0], anchor[1]); ctx.lineTo(anchor[0], by + bh); ctx.stroke();
    ctx.fillStyle = 'rgba(11, 14, 19, 0.90)'; ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.85)`;
    roundRect(ctx, bx, by, bw, bh, 5); ctx.fill(); ctx.stroke();
    ctx.font = '700 11px "JetBrains Mono", Consolas, monospace'; ctx.fillStyle = color; ctx.fillText(line1, bx + 9, by + 15);
    ctx.font = '500 10px "JetBrains Mono", Consolas, monospace'; ctx.fillStyle = '#e2e8f0'; ctx.fillText(line2, bx + 9, by + 29);
    const firstLidar = lidarStreamIds()[0];
    if (firstLidar) S.hitTargets.push({ x: anchor[0], y: by + bh / 2, r: 36, device: firstLidar, label: '融合追踪框（纯融合估计）· 点击检视 LiDAR' });
  }
  ctx.restore();
}

// ---------------------------------------------------------------- PiP 3D Cart-Frame Point Cloud
// Fill style per fused voxel for the selected colour mode. Colours, the observed flag and ranges come from fusion/.
function fusedPointFills(dec, cloud, mode, disp) {
  const neutral = disp.uncoloured.color;
  if (mode === 'device') {
    const hex = (cloud.sources || []).map(s => hexForLidar(s));
    return { isColoured: () => true, fill: i => hex[dec.src[i]] || neutral };
  }
  if (mode === 'thermal') {
    const thNeutral = disp.thermal.unobserved_color;
    const th = dec.thermal;
    const thRng = FusionLogic.resolveThermalRange(cloud, null, disp);
    if (!th || !th.temperature || !th.observed || !thRng) {
      return { isColoured: () => false, fill: () => thNeutral };
    }
    const pal = disp.thermal.palette || 'iron';
    return {
      isColoured: i => th.observed[i] === 1 && Number.isFinite(th.temperature[i]),
      fill: i => (th.observed[i] === 1 && Number.isFinite(th.temperature[i]))
        ? (Projection.colorByTemperature(th.temperature[i], thRng[0], thRng[1], pal) || thNeutral)
        : thNeutral,
    };
  }
  if (mode === 'range') {
    const rng = disp.range_color_m;
    return { isColoured: i => Boolean(dec.range && Number.isFinite(dec.range[i])),
             fill: i => (dec.range && Number.isFinite(dec.range[i])) ? Projection.colorByRange(dec.range[i], rng[0], rng[1]) : neutral };
  }
  if (!dec.rgb || !dec.coloured) return { isColoured: () => false, fill: () => neutral };
  return { isColoured: i => dec.coloured[i] === 1,
           fill: i => dec.coloured[i] === 1 ? `rgb(${dec.rgb[3 * i]},${dec.rgb[3 * i + 1]},${dec.rgb[3 * i + 2]})` : neutral };
}

function renderPiP() {
  if (S.page !== 'overview' || !FusionLogic.shouldShowPiP(S.viewMode)) return;
  pipPc.layers.clear();
  const c = S.cloud;
  const disp = displayCfg();
  const emptyEl = $('pip-empty');
  if (disp && c && c.points && c.xyz_b64) {
    emptyEl.hidden = true;
    const dec = getDecodedCloud(c);
    const cols = new Uint8Array(dec.src.length * 3);
    const mode = S.layers.lidar_accum.colorMode;
    const useThermal = mode === 'thermal' && dec.thermal && dec.thermal.temperature && dec.thermal.observed;
    const useRgb = mode === 'rgb' && dec.rgb && dec.coloured;
    const thRng = useThermal ? FusionLogic.resolveThermalRange(c, null, disp) : null;
    const uncRgb = Projection.hexToRgb(useThermal ? disp.thermal.unobserved_color : disp.uncoloured.color);
    const uncOp = useThermal ? disp.thermal.unobserved_opacity : disp.uncoloured.opacity;
    const neutralRgb = [
      Math.round(7 + uncOp * (uncRgb[0] - 7)),
      Math.round(9 + uncOp * (uncRgb[1] - 9)),
      Math.round(13 + uncOp * (uncRgb[2] - 13)),
    ];
    for (let i = 0; i < dec.src.length; i++) {
      if (useThermal && thRng) {
        const isM = dec.thermal.observed[i] === 1 && Number.isFinite(dec.thermal.temperature[i]);
        const tc = isM ? Projection.temperatureToRgb(dec.thermal.temperature[i], thRng[0], thRng[1], disp.thermal.palette) : null;
        cols.set(tc || neutralRgb, 3 * i);
      } else if (useRgb) {
        cols.set(dec.coloured[i] === 1 ? dec.rgb.subarray(3 * i, 3 * i + 3) : neutralRgb, 3 * i);
      } else {
        cols.set(rgbForLidar(c.sources[dec.src[i]] || ''), 3 * i);
      }
    }
    // Recenter cart cloud around its X center for clear framing in PiP
    const dims = c.dimensions;
    const cx = dims ? 0.5 * (dims.min[0] + dims.max[0]) : 0;
    const centered = new Float32Array(dec.xyz.length);
    for (let i = 0; i < dec.xyz.length; i += 3) {
      centered[i] = dec.xyz[i] - cx; centered[i + 1] = dec.xyz[i + 1]; centered[i + 2] = dec.xyz[i + 2];
    }
    pipPc.setLayer('cart', centered, [200, 200, 200], cols);
    pipPc.setBBox(dims ? { min: [dims.min[0] - cx, dims.min[1], dims.min[2]], max: [dims.max[0] - cx, dims.max[1], dims.max[2]], color: disp.colors.fusion_bbox } : null);
    $('pip-voxels').textContent = `${c.points.toLocaleString()} 体素 · 截至 ${fmt(c.t_end, 2, ' s')}`;
    $('pip-legend').innerHTML = c.sources.map(s =>
      `<span style="display:inline-flex;align-items:center;gap:3px;margin-left:6px;"><span class="swatch circle" style="background:${hexForLidar(s)};width:7px;height:7px;"></span>${s.replace('lidar_', '')}</span>`
    ).join('');
  } else {
    emptyEl.hidden = false;
    pipPc.setBBox(null);
    $('pip-voxels').textContent = '0 体素';
    $('pip-legend').innerHTML = '';
  }
  pipPc.draw();
}

// ---------------------------------------------------------------- Health Strip & Device Inspector
function sortedHealthDevices() {
  if (!S.health || !S.health.devices) return [];
  return Object.values(S.health.devices).sort((a, b) => (b.instrument - a.instrument) || a.stream.localeCompare(b.stream));
}

function dotClassForState(st) {
  if (st === 'ok') return 'ok';
  if (st === 'not captured') return 'notcap';
  if (st === 'no data') return 'nodata';
  if (st === 'idle') return 'idle';
  return 'stale';
}

function renderHealthStrip() {
  const rows = sortedHealthDevices();
  const strip = $('health-strip');
  const sig = rows.map(d => d.stream).join(',');
  if (strip.dataset.sig !== sig) {
    strip.dataset.sig = sig;
    let html = '<span class="health-label">设备健康 Health</span>';
    let addedSep = false;
    for (const d of rows) {
      if (!d.instrument && !addedSep) { html += '<span class="health-sep"></span>'; addedSep = true; }
      html += `<button class="dev-chip" data-inspect="${d.stream}">` +
        `<span class="dev-dot"></span><span class="dev-chip-id">${d.stream}</span>` +
        `${!d.instrument ? '<span style="font-size:9px;color:#fbbf24;">非仪器</span>' : ''}` +
        `<span class="dev-chip-meta"></span></button>`;
    }
    strip.innerHTML = html;
    strip.querySelectorAll('[data-inspect]').forEach(b => b.addEventListener('click', () => openInspector(b.dataset.inspect)));
  }
  for (const d of rows) {
    const btn = strip.querySelector(`[data-inspect="${d.stream}"]`);
    if (!btn) continue;
    const isSel = S.inspectorOpen && S.inspectedDevice === d.stream;
    const dot = dotClassForState(d.state);
    let meta = d.state, metaCls = '';
    if (d.state === 'ok') { meta = `${fmt(d.rate_hz, 1)} Hz · ${d.missing ?? 0}丢`; metaCls = 'ok'; }
    else if (d.state === 'stale') { meta = `过期 ${fmt(d.age_s, 1)}s`; metaCls = 'stale'; }
    else if (d.state === 'not captured') { meta = '未采集'; }
    else if (d.state === 'no data') { meta = '无数据'; metaCls = 'err'; }
    else if (d.state === 'paused' || d.state === 'completed') { meta = `${d.received} · ${d.state}`; metaCls = 'stale'; }
    btn.className = ['dev-chip', dot === 'notcap' ? 'notcap' : '', !d.instrument ? 'demo' : '', isSel ? 'selected' : ''].filter(Boolean).join(' ');
    btn.title = d.reason || `点击检视 ${d.stream}`;
    btn.querySelector('.dev-dot').className = `dev-dot ${dot}`;
    const mEl = btn.querySelector('.dev-chip-meta');
    mEl.className = `dev-chip-meta ${metaCls}`;
    mEl.textContent = meta;
  }
  updateDeviceSelect();
}

function openInspector(id) {
  S.inspectedDevice = id;
  S.inspectorOpen = true;
  scheduleRender({ health: true, inspector: true, stage: true });
}

function shortTabName(id) {
  return id.replace('lidar_', 'lid_').replace('thermal_', 'thm_').replace('acoustic_', 'aco_').replace('presentation', 'demo');
}

function buildDeviceDetailRows(id) {
  const h = S.health && S.health.devices && S.health.devices[id];
  if (!h) return { raw: [], timing: [], calib: [], h: null, inst: null, meta: {} };
  const meta = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const inst = (S.cfg && S.cfg.instruments || []).find(i => i.id === id) || null;
  const timing = [
    ['状态 State', h.state, h.state === 'ok' ? 'ok' : (h.state === 'stale' ? 'warn' : (h.state === 'no data' ? 'err' : ''))],
    ['实测速率 (墙钟)', `${fmt(h.rate_hz, 2, ' Hz')} (窗 ${fmt(S.cfg && S.cfg.rate_window_s, 0, ' s')})`],
    ['标称速率', fmt(h.nominal_hz ?? (inst && inst.nominal_hz), 1, ' Hz/sim·s')],
    ['已接收 / 缺失间隙', `${h.received} / ${h.missing ?? '—'}`],
    ['数据龄 Age', fmt(h.age_s, 2, ' s'), (h.age_s && S.cfg && h.age_s > S.cfg.stale_after_s) ? 'warn' : ''],
    ['传输延迟 Latency', h.latency_s === null || h.latency_s === undefined ? '—' : fmt(1000 * h.latency_s, 1, ' ms')],
    ['最后仿真时间 last_sim_t', fmt(h.last_sim_t, 3, ' s')],
  ];

  const raw = [];
  if (h.kind === 'lidar') {
    const s = S.scans[id];
    if (s) {
      raw.push(
        ['扫描时间窗 t_start–t_end', `${s.t_start.toFixed(3)} – ${s.t_end.toFixed(3)} s`],
        ['点数 (原始 / 显示)', `${s.points.toLocaleString()} / ${s.shown.toLocaleString()} (1:${s.stride})`],
        ['距离范围 range_m', s.range_m ? `${s.range_m[0].toFixed(3)} – ${s.range_m[1].toFixed(3)} m` : '—'],
        ['强度范围', s.intensity ? `${s.intensity[0].toFixed(3)} – ${s.intensity[1].toFixed(3)}` : '—'],
        ['有回波线数 / 坐标系', `${s.rings} · ${s.frame}`],
        ['发布 / 接收 (UTC)', `${s.published_wall ? new Date(s.published_wall * 1000).toISOString().slice(11, 23) : '—'} / ${s.received_wall ? new Date(s.received_wall * 1000).toISOString().slice(11, 23) : '—'}`]
      );
    } else {
      raw.push(['当前样本 Sample', '本 epoch 尚无扫描 · no data', '']);
    }
  } else if (h.kind === 'rgb') {
    const f = (S.instrumentFrames || {})[id];
    if (f && Acq.isCurrent(S, f)) {
      raw.push(['Source', 'RGB instrument data'],
        ['Frame / resolution', `#${f.seq} · ${f.width}×${f.height}`],
        ['Acquisition time', fmt(f.sim_t, 6, ' s')],
        ['Exposure', fmt(f.exposure_s, 6, ' s')],
        ['Profile', meta.profile ? meta.profile.name : 'recorded'],
        ['JPEG preview', fmt(f.jpeg_bytes / 1024, 1, ' KB')]);
    } else {
      raw.push(['RGB frame', 'Missing in this acquisition', 'err']);
    }
  } else if (h.kind === 'thermal') {
    const f = (S.instrumentFrames || {})[id];
    const isPh = FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
    if (f && Acq.isCurrent(S, f)) {
      raw.push(
        ['Source', isPh ? 'Thermal instrument · PLACEHOLDER temperatures' : 'Thermal instrument data', isPh ? 'warn' : ''],
        ['Frame / resolution', `#${f.seq} · ${f.width}×${f.height}`],
        ['Acquisition time', fmt(f.sim_t, 6, ' s')],
        ['Encoding / step', `${f.encoding || '—'} · ${fmt(f.kelvin_per_lsb, 3, ' K/LSB')}`],
        ['Preview palette / range', `${f.palette || '—'} · ${Array.isArray(f.range_c) ? `${(+f.range_c[0]).toFixed(1)} – ${(+f.range_c[1]).toFixed(1)} °C` : '—'}`],
        ['Radiometric grid', f.radiometric ? `${f.radiometric.width}×${f.radiometric.height} (float16 ${String(f.radiometric.dtype).replace(/</g, '&lt;').replace(/>/g, '&gt;')}, °C)` : '—']
      );
      if (meta.synthesis && meta.synthesis.note) {
        raw.push(['Synthesis note', meta.synthesis.note, 'warn']);
      }
    } else if (h.state === 'not captured') {
      raw.push(['采集状态 Capture', '未采集 · not captured', ''], ['缺失策略', '不生成假热图、不插值', '']);
    } else {
      raw.push(['Thermal frame', '本 epoch 尚无热像预览帧 · no frame', 'err']);
    }
  } else if (id === 'presentation') {
    if (Acq.frameSrc(S)) {
      raw.push(
        ['当前视角 Preset', S.frame.preset],
        ['帧号 / 分辨率', `#${S.frame.seq} · ${S.frame.width}×${S.frame.height}`],
        ['仿真 t', S.frame.sim_t === null || S.frame.sim_t === undefined ? '—（时间未推进）' : fmt(S.frame.sim_t, 3, ' s')],
        ['JPEG / 编码耗时', `${(S.frame.jpeg_bytes / 1024).toFixed(0)} KB · ${fmt(S.frame.encode_ms, 1, ' ms')}`]
      );
    } else {
      raw.push(['当前帧 Frame', h.reason || '无演示画面', 'err']);
    }
  } else {
    raw.push(['采集状态 Capture', '未采集 · not captured', ''], ['缺失策略', '不生成假数据、不插值', '']);
  }

  const calibSrc = (inst && inst.calibration_source) || null;
  const calibSrcLabel = calibSrc === 'manifest' ? '录制 manifest' : (calibSrc === 'not_recorded' ? '未记录 (回放)' : (calibSrc === 'config_baseline' ? '场景标定基线' : null));
  const origin = meta.origin || (inst && inst.origin);
  const rpy = meta.rpy_deg || (inst && inst.rpy_deg);
  const calib = [
    ['frame_id', meta.frame_id || (inst && inst.frame) || '—'],
    ...(calibSrcLabel ? [['标定来源 Source', calibSrcLabel]] : []),
    ['原点 Origin [x,y,z] m', origin ? `[${origin.map(v => (+v).toFixed(4)).join(', ')}]` : '—'],
    ['姿态 RPY deg', rpy ? `[${rpy.map(v => (+v).toFixed(1) + '°').join(', ')}]` : '—'],
  ];
  if (h.kind === 'lidar') {
    calib.push(['硬件 Profile', `${meta.revision || '—'} · ${meta.channels || (inst && inst.channels) || '—'} ch · min ${fmt(meta.min_range_m ?? (inst && inst.min_range_m), 2, ' m')}`]);
  } else if (inst) {
    if (inst.fov_deg) calib.push(['视场 FOV deg', `${inst.fov_deg[0]}° × ${inst.fov_deg[1]}°`]);
    if (inst.resolution) calib.push(['分辨率', `${inst.resolution[0]}×${inst.resolution[1]}`]);
    if (h.kind === 'thermal') {
      const intr = meta.intrinsics || inst.intrinsics;
      if (intr && intr.distortion) {
        calib.push(['畸变 k1', `${Number(intr.distortion.k1).toFixed(6)} (${intr.distortion.model || 'opencv_pinhole'})`]);
      }
      if (meta.effective) {
        if (meta.effective.netd_mk !== undefined) calib.push(['NETD', `${meta.effective.netd_mk} mK`]);
        if (meta.effective.render_mode) calib.push(['Render mode', meta.effective.render_mode]);
      }
    }
    if (inst.bracket_offset_xyz) calib.push(['外伸支架偏移 m', `[${inst.bracket_offset_xyz.join(', ')}]`]);
  }
  return { raw, timing, calib, h, inst, meta };
}

function renderInspector() {
  const drawer = $('inspector-drawer');
  drawer.classList.toggle('closed', !S.inspectorOpen);
  if (!S.inspectorOpen || !S.health) return;
  const rows = sortedHealthDevices();
  if (!S.inspectedDevice || !S.health.devices[S.inspectedDevice]) {
    S.inspectedDevice = (rows[0] && rows[0].stream) || null;
  }
  if (!S.inspectedDevice) return;

  $('insp-tabs').innerHTML = rows.map(d =>
    `<button class="insp-tab ${d.stream === S.inspectedDevice ? 'active' : ''}" data-itab="${d.stream}" title="${d.stream}">${shortTabName(d.stream)}</button>`
  ).join('');
  $('insp-tabs').querySelectorAll('[data-itab]').forEach(b => b.addEventListener('click', () => {
    S.inspectedDevice = b.dataset.itab; scheduleRender({ health: true, inspector: true, stage: true });
  }));

  const id = S.inspectedDevice;
  const { raw, timing, calib, h, inst } = buildDeviceDetailRows(id);
  const badgeCls = h.state === 'ok' ? 'ok' : (h.state === 'stale' || h.state === 'paused') ? 'warn' : (h.state === 'not captured' ? 'notcap' : 'err');
  let banner = '';
  if (h.state === 'not captured') banner = `<div class="insp-banner notcap"><strong>未采集 · Not Captured</strong><br>${h.reason || '该模态尚未接入采集代码。'}</div>`;
  else if (h.state === 'stale') banner = `<div class="insp-banner stale"><strong>数据过期 · STALE</strong><br>${fmt(h.age_s, 1, ' s')} 未更新（显示最后一次真实样本，不做插值）。</div>`;
  else if (!h.instrument) banner = `<div class="insp-banner demo"><strong>演示相机 · 非仪器数据</strong><br>独立演示视角，不计入配置的仪器。</div>`;

  const mkTbl = list => `<table class="kv-table mono">${list.map(([k, v, cls]) => `<tr><td>${k}</td><td class="${cls || ''}">${v}</td></tr>`).join('')}</table>`;
  $('insp-body').innerHTML = `
    <div class="insp-hero">
      <div class="insp-hero-row">
        <div class="insp-dev-id mono"><span class="swatch circle" style="background:${colorForDevice(id) || 'transparent'};width:10px;height:10px;"></span>${id}</div>
        <div style="display:flex;gap:5px;">
          <span class="status-chip ${h.instrument ? 'empty' : 'warn'}">${h.instrument ? '仪器' : '非仪器'}</span>
          <span class="status-chip ${badgeCls}">${h.state}</span>
        </div>
      </div>
      <div class="insp-hw">${(inst && inst.model) || h.kind}</div>
      ${banner}
    </div>
    <div class="insp-section"><div class="insp-sec-title"><span>原始观测 Raw Sample</span><span class="mono">${h.kind}</span></div>${mkTbl(raw)}</div>
    <div class="insp-section"><div class="insp-sec-title"><span>时序与健康 Timing & Health</span></div>${mkTbl(timing)}</div>
    <div class="insp-section"><div class="insp-sec-title"><span>外参标定 Calibration</span></div>${mkTbl(calib)}</div>
  `;
}

// ---------------------------------------------------------------- Sensors page (kept working!)
function updateDeviceSelect() {
  if (!S.health) return;
  const sel = $('dev-select'), ids = Object.keys(S.health.devices).sort();
  if ([...sel.options].map(o => o.value).join() !== ids.join()) {
    sel.innerHTML = ids.map(i => `<option value="${i}">${i}</option>`).join('');
    if (!S.selected || !ids.includes(S.selected)) S.selected = ids.find(i => S.health.devices[i].kind === 'lidar') || ids[0];
    sel.value = S.selected;
  }
}

function renderSensors() {
  if (S.page !== 'sensors' || !S.health) return;
  const id = S.selected, h = S.health.devices[id];
  if (!h) return;
  $('dev-title').textContent = `${id} · ${h.kind}${h.instrument ? '' : '（演示相机，不计入配置的仪器）'}`;
  $('dev-badge').textContent = h.state;
  $('dev-badge').className = 'status-chip ' + (h.state === 'ok' ? 'ok' : (h.state === 'not captured' ? 'notcap' : (h.state === 'stale' ? 'warn' : 'err')));
  const isLidar = h.kind === 'lidar';
  const isThermal = h.kind === 'thermal';
  $('dev-pc').hidden = !isLidar;
  syncImages();
  const wrap = $('dev-frame-wrap');
  if (wrap) wrap.classList.toggle('thermal-cursor', isThermal);
  const devThBar = $('dev-thermal-bar');
  const disp = displayCfg();
  if (devThBar) {
    const showThBar = isThermal && h.state !== 'not captured' && Boolean(disp);
    devThBar.hidden = !showThBar;
    if (showThBar) {
      const tf = (S.instrumentFrames || {})[id];
      const hasTf = Boolean(tf && Acq.isCurrent(S, tf));
      const pRng = FusionLogic.resolveThermalRange(null, hasTf ? tf : null, disp);
      $('dev-thermal-placeholder').hidden = !FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
      $('dev-thermal-min').textContent = pRng ? `${pRng[0].toFixed(1)} °C` : '—';
      $('dev-thermal-max').textContent = pRng ? `${pRng[1].toFixed(1)} °C` : '—';
      $('dev-thermal-mid').textContent = `${(hasTf && tf.palette) || disp.thermal.palette || 'iron'} · fixed range (°C)`;
      updateThermalCursorDisplay('dev');
    } else {
      if ($('dev-thermal-crosshair')) $('dev-thermal-crosshair').hidden = true;
      if ($('dev-thermal-readout')) $('dev-thermal-readout').hidden = true;
    }
  }
  const missing = $('dev-missing');
  missing.hidden = h.state === 'ok';
  missing.textContent = h.state === 'not captured' ? `未采集：${h.reason}` : h.state === 'no data' ? '本 epoch 尚无数据 · no data'
    : h.state === 'stale' ? `数据过期：${fmt(h.age_s, 1)} s 未更新（显示的是最后一次真实样本，不做插值）`
    : `仿真 ${h.state}：${fmt(h.age_s, 1)} s 无新数据（显示最后一次真实样本）`;

  if (isLidar) {
    const s = S.scans[id];
    devpc.layers.clear();
    const rgb = rgbForLidar(id);
    if (s && s.xyz_b64 && rgb) devpc.setLayer(id, getDecodedScan(id, s).xyz, rgb);
    devpc.draw();
  }
  const { raw, timing, calib } = buildDeviceDetailRows(id);
  $('dev-table').querySelector('tbody').innerHTML = [...timing, ...raw, ...calib]
    .map(([k, v, cls]) => `<tr><td>${k}</td><td class="${cls || ''}">${v}</td></tr>`).join('');
}

// ---------------------------------------------------------------- UI bindings
$('btn-toggle-layers').addEventListener('click', () => { S.layerPanelCollapsed = !S.layerPanelCollapsed; scheduleRender({ chrome: true, stage: true }); });
$('btn-close-inspector').addEventListener('click', () => { S.inspectorOpen = false; scheduleRender({ health: true, inspector: true, stage: true }); });
$('btn-pip-reset').addEventListener('click', () => pipPc.resetCamera());
$('planned-group').addEventListener('toggle', e => { S.plannedUserExpanded = e.target.open; });

async function postDisplayOptions(patch) {
  try {
    const r = await fetch('/api/display', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(patch),
    });
    const d = await r.json();
    if (d && d.ok && typeof d.max_points_per_scan === 'number') {
      S.scanPointBudget = d.max_points_per_scan;
    } else if (d && !d.ok) {
      $('ack').className = 'ack-pill mono err';
      $('ack').textContent = `✗ display: ${d.error}`;
    }
  } catch (_) {
    // Best-effort display hint; fusion itself is unaffected.
  }
}

for (const k of ['lidar_scan', 'lidar_accum', 'fusion_bbox', 'alerts', 'sensor_markers', 'lidar_fov', 'rgb_frustum_outlines', 'coverage', 'removed_bg']) {
  const chk = $('chk-' + k);
  if (chk) chk.addEventListener('change', e => {
    FusionLogic.setLayerEnabled(S.layers, k, e.target.checked);
    if (k === 'removed_bg') {
      if (!S.layers.removed_bg.on) { S.removedBg = {}; S.decodedBg = {}; }
      postDisplayOptions({ removed_bg: Boolean(S.layers.removed_bg.on) });
    } else if (k === 'lidar_scan') {
      syncStreamSubscriptions();
    }
    scheduleRender({ chrome: true, stage: true });
  });
  const sl = document.querySelector(`[data-opacity="${k}"]`);
  if (sl) sl.addEventListener('input', e => {
    FusionLogic.setLayerOpacity(S.layers, k, (+e.target.value) / 100);
    document.querySelector(`[data-opacity-val="${k}"]`).textContent = e.target.value + '%';
    scheduleRender({ stage: true });
  });
}
const scanBudgetEl = $('scan-budget');
if (scanBudgetEl) {
  scanBudgetEl.addEventListener('input', e => {
    const v = Number(e.target.value);
    if (!Number.isFinite(v)) return;
    S.scanPointBudget = v;
    $('scan-budget-val').textContent = v >= 1000 ? `${(v / 1000).toFixed(v % 1000 === 0 ? 0 : 1)}k` : String(v);
  });
  scanBudgetEl.addEventListener('change', e => {
    const v = Math.round(Number(e.target.value));
    if (!Number.isFinite(v)) return;
    S.scanPointBudget = v;
    postDisplayOptions({ max_points_per_scan: v });
  });
}
// Thermal layer controls (live thermal cloud toggle, opacity, hotspots, Sim preview, frustum outlines)
const chkThermal = $('chk-thermal');
if (chkThermal) {
  chkThermal.addEventListener('change', e => {
    FusionLogic.setThermalCloudEnabled(S.layers, e.target.checked, S.prevNonThermalMode);
    scheduleRender({ chrome: true, stage: true, pip: true });
  });
}
const slThermal = document.querySelector('[data-opacity="thermal"]');
if (slThermal) {
  slThermal.addEventListener('input', e => {
    FusionLogic.setLayerOpacity(S.layers, 'thermal', (+e.target.value) / 100);
    const vEl = document.querySelector('[data-opacity-val="thermal"]');
    if (vEl) vEl.textContent = e.target.value + '%';
    scheduleRender({ stage: true });
  });
}
const chkThHotspots = $('chk-thermal_hotspots');
if (chkThHotspots) {
  chkThHotspots.addEventListener('change', e => {
    FusionLogic.setLayerEnabled(S.layers, 'thermal_hotspots', e.target.checked);
    scheduleRender({ chrome: true, stage: true });
  });
}
const chkThPreview = $('chk-thermal_preview');
if (chkThPreview) {
  chkThPreview.addEventListener('change', e => {
    FusionLogic.setLayerEnabled(S.layers, 'thermal_preview', e.target.checked);
    syncStreamSubscriptions();
    syncSimThermalPreviewImage();
    scheduleRender({ chrome: true });
  });
}
const chkThFrustums = $('chk-thermal_frustum_outlines');
if (chkThFrustums) {
  chkThFrustums.addEventListener('change', e => {
    FusionLogic.setLayerEnabled(S.layers, 'thermal_frustum_outlines', e.target.checked);
    scheduleRender({ chrome: true, stage: true });
  });
}

// Radiometric cursor readout handlers for Sim view thermal preview and Sensors page thermal preview
function bindThermalCursorEvents(wrapId, imgId, target) {
  const wrap = $(wrapId), img = $(imgId);
  if (!wrap || !img) return;
  wrap.addEventListener('mousemove', e => {
    const stream = target === 'sim' ? S.activeThermalPreviewStream : S.selected;
    const f = stream && (S.instrumentFrames || {})[stream];
    if (!f || !Acq.isCurrent(S, f) || f.kind !== 'thermal') return;
    const r = wrap.getBoundingClientRect();
    const ox = e.clientX - r.left, oy = e.clientY - r.top;
    const natW = img.naturalWidth || f.width || 640;
    const natH = img.naturalHeight || f.height || 480;
    const hit = FusionLogic.imageCursorToNorm(ox, oy, r.width, r.height, natW, natH);
    const cur = hit ? { stream, normX: hit.normX, normY: hit.normY, pxX: hit.pxX, pxY: hit.pxY, elemX: ox, elemY: oy } : null;
    if (target === 'sim') S.simThermalCursor = cur;
    else S.devThermalCursor = cur;
    updateThermalCursorDisplay(target);
  });
  wrap.addEventListener('mouseleave', () => {
    if (target === 'sim') S.simThermalCursor = null;
    else S.devThermalCursor = null;
    updateThermalCursorDisplay(target);
  });
}
bindThermalCursorEvents('sim-thermal-img-wrap', 'sim-thermal-img', 'sim');
bindThermalCursorEvents('dev-frame-wrap', 'dev-frame', 'dev');

document.querySelectorAll('#accum-color-mode button').forEach(b => {
  b.addEventListener('click', () => {
    const mode = b.dataset.amode;
    if (mode !== 'thermal') S.prevNonThermalMode = mode;
    FusionLogic.setFusedColorMode(S.layers, mode);
    scheduleRender({ chrome: true, stage: true, pip: true });
  });
});
document.querySelectorAll('#lidar-color-mode button').forEach(b => {
  b.addEventListener('click', () => { FusionLogic.setLidarColorMode(S.layers, b.dataset.cmode); scheduleRender({ chrome: true, stage: true }); });
});
document.querySelectorAll('[data-inspect-kind]').forEach(b => {
  b.addEventListener('click', () => {
    const inst = (S.cfg && S.cfg.instruments || []).find(i => i.type === b.dataset.inspectKind);
    if (inst) openInspector(inst.id);
  });
});

// Stage interactive orbit (Fusion view) + click-to-inspect overlays
const stageCanvas = $('stage-canvas'), tooltip = $('stage-tooltip');
let stageDrag = null;
stageCanvas.addEventListener('mousedown', e => {
  if (S.viewMode === 'fusion') stageDrag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey };
});
stageCanvas.addEventListener('contextmenu', e => e.preventDefault());
window.addEventListener('mouseup', () => { stageDrag = null; });
stageCanvas.addEventListener('mousemove', e => {
  const r = stageCanvas.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  if (stageDrag && S.viewMode === 'fusion' && S.fusionCam) {
    S.userOrbitedFusion = true;
    const dx = e.clientX - stageDrag.x, dy = e.clientY - stageDrag.y;
    stageDrag.x = e.clientX; stageDrag.y = e.clientY;
    if (stageDrag.pan) {
      const s = S.fusionCam.dist * 0.0015, cy = Math.cos(S.fusionCam.yaw), sy = Math.sin(S.fusionCam.yaw);
      S.fusionCam.target[0] -= -sy * dx * s; S.fusionCam.target[1] -= cy * dx * s; S.fusionCam.target[2] += dy * s;
    } else {
      S.fusionCam.yaw -= dx * 0.008;
      S.fusionCam.pitch = Math.max(-1.45, Math.min(1.45, S.fusionCam.pitch + dy * 0.008));
    }
    scheduleRender({ stage: true });
    return;
  }
  const hit = S.hitTargets.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  if (hit) {
    tooltip.hidden = false; tooltip.textContent = hit.label;
    tooltip.style.left = Math.min(r.width - 220, mx + 14) + 'px';
    tooltip.style.top = Math.max(10, my - 28) + 'px';
    stageCanvas.style.cursor = 'pointer';
  } else {
    tooltip.hidden = true;
    stageCanvas.style.cursor = S.viewMode === 'fusion' ? 'grab' : 'crosshair';
  }
});
stageCanvas.addEventListener('click', e => {
  const r = stageCanvas.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  const hit = S.hitTargets.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  if (hit) openInspector(hit.device);
});
stageCanvas.addEventListener('wheel', e => {
  if (S.viewMode !== 'fusion' || !S.fusionCam) return;
  e.preventDefault();
  S.userOrbitedFusion = true;
  S.fusionCam.dist = Math.max(0.8, Math.min(12.0, S.fusionCam.dist * Math.exp(e.deltaY * 0.001)));
  scheduleRender({ stage: true });
}, { passive: false });
window.addEventListener('resize', () => { scheduleRender({ stage: true, pip: true }); });

// ---------------------------------------------------------------- SSE Event Stream
function applySnapshot(s) {
  Acq.begin(S, s);
  clearRgbImages();
  S.decodedScans = {}; S.decodedBg = {}; S.decodedCloud = null; S.decodedThermalGrids = {};
  S.simThermalCursor = null; S.devThermalCursor = null; glCloudLayer.uploadKey = null;
  if (s.client_id) { S.clientId = s.client_id; S.lastSubSig = null; }
  S.status = s.status; S.meta = s.meta; S.health = s.health; S.conn = s.sim_connected;
  S.fusion = s.fusion; S.cloud = s.fusion_cloud; S.scans = s.scans || {}; S.removedBg = s.removed_bg || {};
  syncThermalAvailability();
  syncViewModeResolution();
  if (s.display_options && typeof s.display_options.max_points_per_scan === 'number' && S.scanPointBudget === null) {
    S.scanPointBudget = s.display_options.max_points_per_scan;
  }
  if (s.frame && Acq.isCurrent(S, s.frame)) onFrame(s.frame); else syncImages();
  for (const f of Object.values(s.frames || {})) if (f.instrument && Acq.isCurrent(S, f)) onFrame(f);
  const dispPatch = {};
  if (S.layers.removed_bg.on) dispPatch.removed_bg = true;
  if (S.scanPointBudget !== null && (!s.display_options || s.display_options.max_points_per_scan !== S.scanPointBudget)) {
    dispPatch.max_points_per_scan = S.scanPointBudget;
  }
  if (S.clientId) {
    const subs = currentSubscriptions();
    S.lastSubSig = JSON.stringify(subs);
    dispPatch.client_id = S.clientId;
    dispPatch.subscriptions = subs;
  }
  if (Object.keys(dispPatch).length > 0) postDisplayOptions(dispPatch);
  renderAll();
}

function renderAll() {
  syncFusionOrbitFromPreset();
  applyPaletteTokens();
  renderHeader();
  renderControls();
  renderFusionChrome();
  renderHealthStrip();
  renderInspector();
  renderStage();
  renderPiP();
  renderSensors();
}

function connect() {
  const es = new EventSource('/api/events');
  es.addEventListener('snapshot', e => applySnapshot(JSON.parse(e.data)));
  es.addEventListener('meta', e => {
    const m = JSON.parse(e.data);
    Acq.begin(S, m); clearRgbImages(); S.decodedScans = {}; S.decodedBg = {}; S.decodedCloud = null;
    S.decodedThermalGrids = {}; S.simThermalCursor = null; S.devThermalCursor = null; glCloudLayer.uploadKey = null;
    S.meta = m;
    syncThermalAvailability();
    syncViewModeResolution();
    syncImages(); renderAll();
  });
  es.addEventListener('status', e => {
    S.status = JSON.parse(e.data); S.conn = S.status.sim_connected !== false;
    syncFusionOrbitFromPreset();
    scheduleRender({ header: true, controls: true, chrome: true });
  });
  es.addEventListener('health', e => {
    S.health = JSON.parse(e.data);
    scheduleRender({ health: true, chrome: true, inspector: S.inspectorOpen, sensors: S.page === 'sensors' });
  });
  es.addEventListener('scan', e => {
    const s = JSON.parse(e.data); if (!Acq.isCurrent(S, s)) return;
    S.scans[s.stream] = s;
    const needStage = S.page === 'overview' && S.layers.lidar_scan.on;
    scheduleRender({ chrome: true, stage: needStage, sensors: S.page === 'sensors' && S.selected === s.stream });
  });
  es.addEventListener('frame', e => {
    const f = JSON.parse(e.data); if (!Acq.isCurrent(S, f)) return;
    onFrame(f);
    scheduleRender({ chrome: true });
  });
  es.addEventListener('fusion', e => {
    const f = JSON.parse(e.data); if (!Acq.isCurrent(S, f)) return;
    S.fusion = f;
    if (f.removed_bg && f.removed_bg.stream) S.removedBg[f.removed_bg.stream] = f.removed_bg;
    scheduleRender({ header: true, chrome: true, stage: S.page === 'overview' });
  });
  es.addEventListener('fusion_cloud', e => {
    const c = JSON.parse(e.data); if (!Acq.isCurrent(S, c)) return;
    S.cloud = c;
    scheduleRender({ chrome: true, stage: S.page === 'overview', pip: S.page === 'overview' && FusionLogic.shouldShowPiP(S.viewMode) });
  });
  es.addEventListener('connection', e => {
    const c = JSON.parse(e.data); S.conn = c.sim_connected; scheduleRender({ header: true, controls: true });
  });
  es.addEventListener('ack', e => {
    const a = JSON.parse(e.data); if (a.state && S.status) S.status.state = a.state; scheduleRender({ controls: true });
  });
  es.onerror = () => { S.conn = false; scheduleRender({ header: true, controls: true }); };
}

async function init() {
  S.cfg = await (await fetch('/api/config')).json();
  const disp = displayCfg();
  if (disp && disp.overlays) {
    FusionLogic.applyDisplayOverlayDefaults(S.layers, disp.overlays);
  }
  if (disp && disp.thermal) {
    Projection.setPalette(disp.thermal.palette, disp.thermal.palette_stops);   // config is the single palette source
    FusionLogic.applyDisplayThermalDefaults(S.layers, disp.thermal);
  }
  if (disp && disp.scan_point_budget && S.scanPointBudget === null) {
    S.scanPointBudget = disp.scan_point_budget.default;
  }
  syncFusionOrbitFromPreset();
  applyPaletteTokens();
  const sp = $('speed');
  sp.innerHTML = S.cfg.speed.choices.map(c => `<option value="${c}">≤ ${c}×</option>`).join('')
    + (S.cfg.speed.allow_unthrottled ? '<option value="max">尽快 max</option>' : '');
  $('views').innerHTML = Object.entries(S.cfg.presets)
    .map(([k, p]) => `<button class="seg-btn" data-preset="${k}">${p.label}</button>`).join('');
  document.querySelectorAll('#views button').forEach(b => b.addEventListener('click', () => send('view', { preset: b.dataset.preset })));
  showPage(); renderAll(); connect();
  setInterval(() => { scheduleRender({ chrome: true }); }, 500);
}
init();
