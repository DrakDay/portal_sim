// Pure state/logic helpers for the two-mode Portal Viewer (browser + Node unit tests).
// Exactly two modes: 'sim' (Isaac Sim presentation demo render with calibrated overlays) and
// 'fusion' (3D fused view as the main stage, with per-camera RGB frustum layers).
// Covers: two-mode resolution (REPLAY auto-switch to Fusion view), PiP auto-hide, time alignment & stale/missing
// status, overlay layer state, per-camera RGB layer state & missing-frame handling, and planned (M3/M4) collapse.
// Never fabricates or interpolates missing data.
'use strict';

const FusionLogic = (() => {
  const VIEW_MODES = ['sim', 'fusion'];
  const LIDAR_COLOR_MODES = ['device', 'range', 'intensity'];
  // Fused cart cloud colour modes (display-only): 'rgb' = colour computed by fusion/ from the RGB cameras (uncoloured
  // voxels drawn in the neutral configured colour), 'device' = first-observing LiDAR, 'range' = fusion-reported range.
  const FUSED_COLOR_MODES = ['rgb', 'device', 'range'];
  const PLANNED_KINDS = new Set(['thermal', 'acoustic']);

  // Two-mode state machine: only 'sim' and 'fusion' are valid modes (RGB cameras are Fusion-view layers, never modes).
  // In REPLAY mode, decide only after meta/snapshot is known: without a user mode choice, select 'sim' if the
  // recording has a presentation stream, otherwise auto-switch to 'fusion' and surface an explicit notice.
  function resolveViewMode(opts) {
    const source = opts.source || 'live';
    const metaKnown = Boolean(opts.metaKnown);
    const hasPresentation = Boolean(opts.hasPresentationStream);
    const userChoseMode = Boolean(opts.userChoseMode);
    let mode = VIEW_MODES.includes(opts.currentMode) ? opts.currentMode : 'sim';
    let autoSwitched = false;
    let notice = null;

    if (source === 'replay') {
      if (!metaKnown) {
        return { mode, autoSwitched: false, notice: null };
      }
      if (!hasPresentation) {
        notice = '回放模式：本录制不含演示画面，已自动切换至融合视图（缺失演示帧不填充静态图）';
        if (!userChoseMode) {
          autoSwitched = mode !== 'fusion';
          mode = 'fusion';
        }
      } else if (!userChoseMode) {
        mode = 'sim';
      }
    }
    return { mode, autoSwitched, notice };
  }

  // Validate viewer.display from /api/config (single source of truth; no silent hardcoded fallbacks).
  function validateDisplayConfig(cfg) {
    const disp = cfg && cfg.display;
    if (!disp || typeof disp !== 'object') {
      return { ok: false, missing: ['display'], error: '配置缺失：/api/config 缺少 viewer.display，已禁用叠加层' };
    }
    const missing = [];
    for (const k of ['alignment_warn_s', 'max_background_points', 'fusion_bbox_fill_alpha']) {
      if (typeof disp[k] !== 'number' || !Number.isFinite(disp[k])) missing.push(`display.${k}`);
    }
    for (const k of ['range_color_m', 'intensity_color_range']) {
      const p = disp[k];
      if (!Array.isArray(p) || p.length !== 2 || typeof p[0] !== 'number' || typeof p[1] !== 'number' ||
          !Number.isFinite(p[0]) || !Number.isFinite(p[1]) || p[1] <= p[0]) {
        missing.push(`display.${k}`);
      }
    }
    const sf = disp.sensor_fov;
    if (!sf || typeof sf !== 'object') {
      missing.push('display.sensor_fov');
    } else {
      for (const k of ['rgb_depth_m', 'side_depth_m', 'max_hfov_deg', 'max_vfov_deg', 'default_hfov_deg', 'default_vfov_deg']) {
        if (typeof sf[k] !== 'number' || !Number.isFinite(sf[k]) || sf[k] <= 0) missing.push(`display.sensor_fov.${k}`);
      }
    }
    const bud = disp.scan_point_budget;
    if (!bud || typeof bud !== 'object') {
      missing.push('display.scan_point_budget');
    } else {
      for (const k of ['default', 'min', 'max', 'step']) {
        if (typeof bud[k] !== 'number' || !Number.isFinite(bud[k]) || bud[k] <= 0) missing.push(`display.scan_point_budget.${k}`);
      }
      if (bud.min > bud.default || bud.default > bud.max) missing.push('display.scan_point_budget.bounds');
    }
    const cov = disp.coverage;
    if (!cov || typeof cov !== 'object') {
      missing.push('display.coverage');
    } else {
      if (typeof cov.upper_cone_height_m !== 'number' || cov.upper_cone_height_m <= 0) missing.push('display.coverage.upper_cone_height_m');
      if (typeof cov.circle_segments !== 'number' || cov.circle_segments < 3) missing.push('display.coverage.circle_segments');
      if (typeof cov.fill_alpha !== 'number' || cov.fill_alpha < 0 || cov.fill_alpha > 1) missing.push('display.coverage.fill_alpha');
    }
    const rf = disp.rgb_frustum;
    if (!rf || typeof rf !== 'object') {
      missing.push('display.rgb_frustum');
    } else {
      if (typeof rf.top_plane_depth_m !== 'number' || !Number.isFinite(rf.top_plane_depth_m) || rf.top_plane_depth_m <= 0) {
        missing.push('display.rgb_frustum.top_plane_depth_m');
      }
      if (typeof rf.side_plane_depth_m !== 'number' || !Number.isFinite(rf.side_plane_depth_m) || rf.side_plane_depth_m <= 0) {
        missing.push('display.rgb_frustum.side_plane_depth_m');
      }
      if (typeof rf.default_opacity !== 'number' || !Number.isFinite(rf.default_opacity) || rf.default_opacity < 0 || rf.default_opacity > 1) {
        missing.push('display.rgb_frustum.default_opacity');
      }
      if (typeof rf.grid_subdivisions !== 'number' || !Number.isInteger(rf.grid_subdivisions) || rf.grid_subdivisions < 1) {
        missing.push('display.rgb_frustum.grid_subdivisions');
      }
    }
    const ov = disp.overlays;
    if (!ov || typeof ov !== 'object') {
      missing.push('display.overlays');
    } else {
      for (const k of ['lidar_fov', 'rgb_frustum_outlines', 'coverage', 'sensor_markers']) {
        if (typeof ov[k] !== 'boolean') missing.push(`display.overlays.${k}`);
      }
    }
    const unc = disp.uncoloured;
    if (!unc || typeof unc !== 'object') {
      missing.push('display.uncoloured');
    } else {
      if (typeof unc.color !== 'string' || !unc.color) missing.push('display.uncoloured.color');
      if (typeof unc.opacity !== 'number' || !Number.isFinite(unc.opacity) || unc.opacity < 0 || unc.opacity > 1) {
        missing.push('display.uncoloured.opacity');
      }
      if (typeof unc.point_size_px !== 'number' || !Number.isFinite(unc.point_size_px) || unc.point_size_px <= 0) {
        missing.push('display.uncoloured.point_size_px');
      }
    }
    const col = disp.colors;
    if (!col || typeof col !== 'object') {
      missing.push('display.colors');
    } else {
      if (!Array.isArray(col.lidar_palette) || col.lidar_palette.length === 0) missing.push('display.colors.lidar_palette');
      for (const k of ['fusion_accum', 'fusion_bbox', 'rgb', 'thermal', 'acoustic', 'removed_bg', 'alerts', 'presentation', 'coverage', 'ref_grid']) {
        if (typeof col[k] !== 'string' || !col[k]) missing.push(`display.colors.${k}`);
      }
    }
    if (missing.length > 0) {
      return {
        ok: false,
        missing,
        error: `配置缺失：viewer.display 缺少 ${missing.slice(0, 3).join(', ')}${missing.length > 3 ? ' 等' : ''}，已禁用叠加层`,
      };
    }
    return { ok: true, display: disp };
  }

  // PiP 3D cart-frame cloud shows in Sim view and auto-hides in Fusion view (where 3D is the main stage).
  function shouldShowPiP(viewMode) {
    return viewMode === 'sim';
  }

  // Planned M3/M4 (thermal & acoustic) group starts collapsed until at least one stream is captured.
  function hasPlannedData(healthDevices) {
    if (!healthDevices) return false;
    return Object.values(healthDevices).some(d =>
      PLANNED_KINDS.has(d.kind) && d.state && d.state !== 'not captured' && d.received > 0
    );
  }

  function isPlannedGroupCollapsed(healthDevices, userExpandedOverride) {
    if (hasPlannedData(healthDevices)) return false;
    if (typeof userExpandedOverride === 'boolean') return !userExpandedOverride;
    return true;
  }

  // Compute signed offset between a frame simulation time and a scan window [t_start, t_end].
  // Returns { offsetS, nearestSimT, stream } against the closest scan in scansMap, or null if no scans exist.
  function nearestScanAlignment(frameSimT, scansMap) {
    if (frameSimT === null || frameSimT === undefined || !scansMap) return null;
    let best = null;
    for (const [stream, sc] of Object.entries(scansMap)) {
      if (!sc || sc.t_start === undefined || sc.t_end === undefined) continue;
      const mid = 0.5 * (sc.t_start + sc.t_end);
      const dtMid = frameSimT - mid;
      const dtWindow = frameSimT < sc.t_start ? (frameSimT - sc.t_start)
        : (frameSimT > sc.t_end ? (frameSimT - sc.t_end) : 0.0);
      if (!best || Math.abs(dtWindow) < Math.abs(best.dtWindow) ||
          (Math.abs(dtWindow) === Math.abs(best.dtWindow) && Math.abs(dtMid) < Math.abs(best.offsetS))) {
        best = { stream, offsetS: dtMid, dtWindow, tStart: sc.t_start, tEnd: sc.t_end, receivedWall: sc.received_wall };
      }
    }
    return best;
  }

  // Evaluate overall time-alignment HUD status from real timestamps and wall-clock ages (never interpolates).
  function computeTimeAlignment(opts) {
    const simState = opts.simState || null;
    const viewMode = VIEW_MODES.includes(opts.viewMode) ? opts.viewMode : 'sim';
    const frame = opts.frame || null;
    const scans = opts.scans || {};
    const nowWall = opts.nowWall;
    const staleAfterS = opts.staleAfterS ?? 2.0;
    const alignWarnS = opts.alignWarnS ?? 0.15;

    const scanList = Object.entries(scans).filter(([, s]) => s && s.t_start !== undefined);
    const scanAges = scanList
      .map(([, s]) => (s.received_wall !== null && s.received_wall !== undefined && nowWall !== undefined)
        ? Math.max(0, nowWall - s.received_wall) : null)
      .filter(v => v !== null);
    const maxScanAgeS = scanAges.length ? Math.max(...scanAges) : null;
    const frameAgeS = (frame && frame.received_wall !== null && frame.received_wall !== undefined && nowWall !== undefined)
      ? Math.max(0, nowWall - frame.received_wall) : null;

    if (simState === 'idle') {
      return {
        status: 'idle', offsetMs: null, maxAgeS: frameAgeS, frameAgeS, maxScanAgeS,
        nearest: null, frameMissing: !frame && viewMode === 'sim',
        scansMissing: scanList.length === 0,
      };
    }

    if (viewMode === 'sim' && !frame) {
      return {
        status: 'missing', offsetMs: null, maxAgeS: maxScanAgeS, frameAgeS: null, maxScanAgeS,
        nearest: null, frameMissing: true, scansMissing: scanList.length === 0,
        reason: 'frame_missing',
      };
    }

    const activeAges = viewMode === 'fusion'
      ? [maxScanAgeS].filter(v => v !== null)
      : [frameAgeS, maxScanAgeS].filter(v => v !== null);
    const maxAgeS = activeAges.length ? Math.max(...activeAges) : null;

    const nearest = (viewMode === 'sim' && frame && frame.sim_t !== null && frame.sim_t !== undefined)
      ? nearestScanAlignment(frame.sim_t, scans) : null;
    const offsetMs = nearest ? Math.round(nearest.offsetS * 1000) : null;

    // Missing scans while running
    if (scanList.length === 0) {
      return {
        status: 'missing', offsetMs: null, maxAgeS, frameAgeS, maxScanAgeS: null,
        nearest: null, frameMissing: false, scansMissing: true, reason: 'scans_missing',
      };
    }

    // Stale check (beyond configured stale_after_s)
    if (maxAgeS !== null && maxAgeS > staleAfterS) {
      return {
        status: simState === 'running' || simState === null ? 'stale' : 'paused_stale',
        offsetMs, maxAgeS, frameAgeS, maxScanAgeS, nearest,
        frameMissing: false, scansMissing: false,
      };
    }

    // Alignment offset warning (beyond configured display.alignment_warn_s)
    if (nearest && Math.abs(nearest.dtWindow) > alignWarnS) {
      return {
        status: 'warn', offsetMs, maxAgeS, frameAgeS, maxScanAgeS, nearest,
        frameMissing: false, scansMissing: false,
      };
    }

    return {
      status: 'ok', offsetMs, maxAgeS, frameAgeS, maxScanAgeS, nearest,
      frameMissing: false, scansMissing: false,
    };
  }

  const OVERLAY_KEYS = ['lidar_fov', 'rgb_frustum_outlines', 'coverage', 'sensor_markers'];
  const OVERLAY_DEFAULTS = {
    lidar_fov: false,
    rgb_frustum_outlines: false,
    coverage: false,
    sensor_markers: true,
  };

  // Layer state management (display-only; never changes fusion inputs).
  function createLayerState(displayOverlays) {
    const ov = displayOverlays && typeof displayOverlays === 'object' ? displayOverlays : OVERLAY_DEFAULTS;
    const boolOr = (k, fallback) => (typeof ov[k] === 'boolean' ? ov[k] : fallback);
    return {
      // User decision 2026-12-14: Fusion view opens on the coloured fused cart cloud; all 3D projection wireframes
      // default OFF while sensor mount markers & labels default ON (configurable via viewer.display.overlays).
      lidar_scan:           { on: false, opacity: 0.88, colorMode: 'device', hiddenStreams: {} },
      lidar_accum:          { on: true,  opacity: 0.90, colorMode: 'rgb' },
      fusion_bbox:          { on: true,  opacity: 1.00 },
      alerts:               { on: true,  opacity: 1.00 },
      sensor_markers:       { on: boolOr('sensor_markers', true),        opacity: 1.00, hiddenDevices: {} },
      lidar_fov:            { on: boolOr('lidar_fov', false),            opacity: 0.55, hiddenDevices: {} },
      rgb_frustum_outlines: { on: boolOr('rgb_frustum_outlines', false), opacity: 0.60, hiddenDevices: {} },
      coverage:             { on: boolOr('coverage', false),             opacity: 0.70, hiddenDevices: {} },
      removed_bg:           { on: false, opacity: 0.45 },
      rgb_cameras:          {},                            // camId -> { on, opacity } discovered dynamically
      thermal:              { on: false, opacity: 0.00, planned: true },
      acoustic:             { on: false, opacity: 0.00, planned: true },
    };
  }

  function applyDisplayOverlayDefaults(layers, displayOverlays) {
    if (!layers || !displayOverlays || typeof displayOverlays !== 'object') return layers;
    for (const k of OVERLAY_KEYS) {
      if (layers[k] && typeof displayOverlays[k] === 'boolean') {
        layers[k].on = displayOverlays[k];
      }
    }
    return layers;
  }

  function setLayerDeviceEnabled(layers, layerId, deviceId, enabled) {
    const layer = layers && layers[layerId];
    if (!layer || layer.planned || !layer.hiddenDevices || !deviceId) return layers;
    if (enabled) delete layer.hiddenDevices[deviceId];
    else layer.hiddenDevices[deviceId] = true;
    return layers;
  }

  function isLayerDeviceVisible(layers, layerId, deviceId) {
    const layer = layers && layers[layerId];
    if (!layer || !layer.on) return false;
    return !(layer.hiddenDevices && layer.hiddenDevices[deviceId]);
  }

  // Separate RGB frustum wireframe outline from RGB texture planes: when a camera's texture layer is ON in Fusion view,
  // that layer draws its own calibrated outline; otherwise the wireframe outline follows rgb_frustum_outlines in both
  // Sim view and Fusion view.
  function shouldDrawRgbFrustumOutline(layers, camId, viewMode) {
    if (!layers || !camId) return false;
    if (viewMode === 'fusion' && layers.rgb_cameras && layers.rgb_cameras[camId] && layers.rgb_cameras[camId].on) {
      return false;
    }
    return isLayerDeviceVisible(layers, 'rgb_frustum_outlines', camId);
  }

  function setLayerEnabled(layers, id, on) {
    if (!layers[id] || layers[id].planned) return layers;
    layers[id].on = Boolean(on);
    return layers;
  }

  function setLayerOpacity(layers, id, opacity) {
    if (!layers[id] || layers[id].planned) return layers;
    const v = Number(opacity);
    if (!Number.isFinite(v)) return layers;
    layers[id].opacity = Math.max(0, Math.min(1, v));
    return layers;
  }

  function setLidarColorMode(layers, mode) {
    if (!LIDAR_COLOR_MODES.includes(mode)) return layers;
    layers.lidar_scan.colorMode = mode;
    return layers;
  }

  function setFusedColorMode(layers, mode) {
    if (!FUSED_COLOR_MODES.includes(mode)) return layers;
    layers.lidar_accum.colorMode = mode;
    return layers;
  }

  const COLOURED_POINT_SIZE_PX = 2.6;

  // Resolve canvas draw style (alpha, point size, fill colour) for coloured vs uncoloured fused voxels (display-only).
  // Uncoloured points use viewer.display.uncoloured (dark + semi-transparent + smaller) so they stay distinct from
  // the white/silver cart frame while coloured voxels draw on top at full layer opacity.
  function resolveFusedPointStyle(disp, layerOpacity, isColoured) {
    const baseAlpha = Number.isFinite(Number(layerOpacity)) ? Math.max(0, Math.min(1, Number(layerOpacity))) : 1.0;
    if (isColoured) {
      return { alpha: baseAlpha, sizePx: COLOURED_POINT_SIZE_PX, color: null };
    }
    const unc = disp && disp.uncoloured;
    return {
      alpha: baseAlpha * unc.opacity,
      sizePx: unc.point_size_px,
      color: unc.color,
    };
  }

  // Display summary of a fused-cloud payload: colour availability and the fusion-reported coverage (no computation).
  function fusedCloudColourInfo(cloud) {
    const c = cloud && cloud.colour;
    if (!cloud || !cloud.points) return { state: 'empty', coverage: null, coloured: 0, uncoloured: 0, voxels: 0, cameras: [] };
    if (!c || !cloud.rgb_b64) return { state: 'no_colour', coverage: null, coloured: 0, uncoloured: cloud.points, voxels: cloud.points, cameras: [] };
    if (!c.cameras || c.cameras.length === 0) return { state: 'no_rgb', coverage: 0, coloured: 0, uncoloured: c.voxels, voxels: c.voxels, cameras: [] };
    return { state: 'ok', coverage: c.coverage, coloured: c.coloured, uncoloured: c.voxels - c.coloured, voxels: c.voxels,
             cameras: c.cameras, selection: c.selection };
  }

  // Per-camera RGB frustum layers (Fusion view only; discovered from instrument config).
  function syncRgbLayers(layers, rgbIds, defaultOpacity = 0.85) {
    if (!layers.rgb_cameras) layers.rgb_cameras = {};
    const defOp = Number.isFinite(Number(defaultOpacity)) ? Math.max(0, Math.min(1, Number(defaultOpacity))) : 0.85;
    const idSet = new Set(rgbIds || []);
    for (const id of Object.keys(layers.rgb_cameras)) {
      if (!idSet.has(id)) delete layers.rgb_cameras[id];
    }
    for (const id of rgbIds || []) {
      if (!layers.rgb_cameras[id]) {
        layers.rgb_cameras[id] = { on: false, opacity: defOp };     // texture layers available, default OFF
      }
    }
    return layers.rgb_cameras;
  }

  function setRgbLayerEnabled(layers, camId, on) {
    if (!layers.rgb_cameras || !layers.rgb_cameras[camId]) return layers;
    layers.rgb_cameras[camId].on = Boolean(on);
    return layers;
  }

  function setRgbLayerOpacity(layers, camId, opacity) {
    if (!layers.rgb_cameras || !layers.rgb_cameras[camId]) return layers;
    const v = Number(opacity);
    if (!Number.isFinite(v)) return layers;
    layers.rgb_cameras[camId].opacity = Math.max(0, Math.min(1, v));
    return layers;
  }

  // Honest status for one RGB camera layer: missing or obsolete frames are never filled or carried over.
  function evaluateRgbLayerStatus(opts) {
    const camId = opts.camId;
    const frame = opts.frame || null;
    const isCurrentAcq = Boolean(opts.isCurrentAcq);
    const health = opts.health || null;
    const simState = opts.simState || null;
    const nowWall = opts.nowWall;
    const staleAfterS = opts.staleAfterS ?? 2.0;
    const calibration = opts.calibration || null;
    const hasCalibration = Boolean(calibration && calibration.intrinsics && calibration.pose);

    if (health && health.state === 'not captured') {
      return {
        camId, state: 'not_captured', hasFrame: false, stale: false, hasCalibration,
        seq: null, simT: null, ageS: null, reason: health.reason || 'not captured',
      };
    }
    if (!frame || !isCurrentAcq) {
      return {
        camId, state: 'missing', hasFrame: false, stale: false, hasCalibration,
        seq: null, simT: null, ageS: null, reason: 'no_frame',
      };
    }
    const ageS = (frame.received_wall !== null && frame.received_wall !== undefined && nowWall !== undefined)
      ? Math.max(0, nowWall - frame.received_wall) : null;
    const isStale = ageS !== null && ageS > staleAfterS;
    if (isStale && (simState === 'running' || simState === null)) {
      return {
        camId, state: 'stale', hasFrame: true, stale: true, hasCalibration,
        seq: frame.seq ?? null, simT: frame.sim_t ?? null, ageS, reason: 'stale',
      };
    }
    return {
      camId, state: isStale ? 'paused_stale' : 'ok', hasFrame: true, stale: isStale, hasCalibration,
      seq: frame.seq ?? null, simT: frame.sim_t ?? null, ageS, reason: null,
    };
  }

  // Minimal display stream subscriptions needed by this browser tab (display-only; never affects fusion/recording).
  function computeStreamSubscriptions(opts) {
    const page = (opts && opts.page) || 'overview';
    const viewMode = (opts && opts.viewMode) || 'sim';
    const sel = (opts && opts.selectedDevice) || null;
    const selKind = (opts && opts.selectedKind) || null;
    const L = (opts && opts.layers) || {};
    const presentation = (page === 'overview' && viewMode === 'sim')
      || (page === 'sensors' && sel === 'presentation');
    const scans = (page === 'overview' && Boolean(L.lidar_scan && L.lidar_scan.on))
      || (page === 'sensors' && selKind === 'lidar');
    const rgbSet = new Set();
    if (page === 'overview' && viewMode === 'fusion' && L.rgb_cameras) {
      for (const [id, layer] of Object.entries(L.rgb_cameras)) {
        if (layer && layer.on) rgbSet.add(id);
      }
    }
    if (page === 'sensors' && sel && selKind === 'rgb') {
      rgbSet.add(sel);
    }
    return { presentation, scans, rgb_streams: Array.from(rgbSet).sort() };
  }

  return {
    VIEW_MODES, LIDAR_COLOR_MODES, FUSED_COLOR_MODES, OVERLAY_KEYS, OVERLAY_DEFAULTS,
    resolveViewMode, validateDisplayConfig, shouldShowPiP,
    hasPlannedData, isPlannedGroupCollapsed, nearestScanAlignment, computeTimeAlignment,
    createLayerState, applyDisplayOverlayDefaults, setLayerEnabled, setLayerOpacity,
    setLayerDeviceEnabled, isLayerDeviceVisible, shouldDrawRgbFrustumOutline,
    setLidarColorMode, setFusedColorMode, resolveFusedPointStyle, fusedCloudColourInfo,
    computeStreamSubscriptions,
    syncRgbLayers, setRgbLayerEnabled, setRgbLayerOpacity, evaluateRgbLayerStatus,
  };
})();

if (typeof module !== 'undefined') module.exports = FusionLogic;
