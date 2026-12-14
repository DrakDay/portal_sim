// Pure state/logic helpers for the unified Fusion View (browser + Node unit tests).
// Covers: base-image resolution (REPLAY auto-switch to Pure 3D), PiP auto-hide, time alignment & stale/missing status,
// overlay layer state, and planned (M3/M4) modality collapse state. Never fabricates or interpolates missing data.
'use strict';

const FusionLogic = (() => {
  const BASE_MODES = ['presentation', 'pure3d'];
  const LIDAR_COLOR_MODES = ['device', 'range', 'intensity'];
  const PLANNED_KINDS = new Set(['thermal', 'acoustic']);

  // Decision #1: In REPLAY mode, decide only after meta/snapshot is known.
  // Without a user base choice, set base = 'presentation' if the recording has a presentation stream,
  // otherwise auto-switch to 'pure3d' and show a notice.
  function resolveBaseMode(opts) {
    const source = opts.source || 'live';
    const metaKnown = Boolean(opts.metaKnown);
    const hasPresentation = Boolean(opts.hasPresentationStream);
    const userChoseBase = Boolean(opts.userChoseBase);
    let base = [...BASE_MODES, ...(opts.rgbIds || [])].includes(opts.currentBase) ? opts.currentBase : 'presentation';
    let autoSwitched = false;
    let notice = null;

    if (source === 'replay') {
      if (!metaKnown) {
        return { base, autoSwitched: false, notice: null };
      }
      if (!hasPresentation) {
        notice = '回放模式：本录制不含演示画面，不填充静态预览（已支持纯 3D 点云与融合追踪）';
        if (!userChoseBase) {
          autoSwitched = base !== 'pure3d';
          base = 'pure3d';
        }
      } else if (!userChoseBase) {
        base = 'presentation';
      }
    }
    return { base, autoSwitched, notice };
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

  // Decision #2: PiP 3D cart-frame cloud auto-hides when the main stage is in Pure 3D mode.
  function shouldShowPiP(baseMode) {
    return baseMode !== 'pure3d';
  }

  // Decision #3: Planned M3/M4 (thermal & acoustic) group starts collapsed until at least one stream is captured.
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
    const baseMode = opts.baseMode || 'presentation';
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
        nearest: null, frameMissing: !frame && baseMode === 'presentation',
        scansMissing: scanList.length === 0,
      };
    }

    if (baseMode !== 'presentation' && baseMode !== 'pure3d' && !frame) {
      return {
        status: 'missing', offsetMs: null, maxAgeS: maxScanAgeS, frameAgeS: null, maxScanAgeS,
        nearest: null, frameMissing: true, scansMissing: scanList.length === 0,
        reason: 'rgb_not_captured',
      };
    }

    if (baseMode === 'presentation' && !frame) {
      return {
        status: 'missing', offsetMs: null, maxAgeS: maxScanAgeS, frameAgeS: null, maxScanAgeS,
        nearest: null, frameMissing: true, scansMissing: scanList.length === 0,
        reason: 'frame_missing',
      };
    }

    const activeAges = baseMode === 'pure3d'
      ? [maxScanAgeS].filter(v => v !== null)
      : [frameAgeS, maxScanAgeS].filter(v => v !== null);
    const maxAgeS = activeAges.length ? Math.max(...activeAges) : null;

    const nearest = (baseMode !== 'pure3d' && frame && frame.sim_t !== null && frame.sim_t !== undefined)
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

  // Layer state management (display-only; never changes fusion inputs).
  function createLayerState() {
    return {
      lidar_scan:  { on: true,  opacity: 0.88, colorMode: 'device', hiddenStreams: {} },
      lidar_accum: { on: true,  opacity: 0.65 },
      fusion_bbox: { on: true,  opacity: 1.00 },
      alerts:      { on: true,  opacity: 1.00 },
      sensor_fov:  { on: true,  opacity: 0.50 },
      removed_bg:  { on: false, opacity: 0.45 },
      coverage:    { on: false, opacity: 0.70 },
      thermal:     { on: false, opacity: 0.00, planned: true },
      acoustic:    { on: false, opacity: 0.00, planned: true },
    };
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

  return {
    BASE_MODES, LIDAR_COLOR_MODES, resolveBaseMode, validateDisplayConfig, shouldShowPiP,
    hasPlannedData, isPlannedGroupCollapsed, nearestScanAlignment, computeTimeAlignment,
    createLayerState, setLayerEnabled, setLayerOpacity, setLidarColorMode,
  };
})();

if (typeof module !== 'undefined') module.exports = FusionLogic;
