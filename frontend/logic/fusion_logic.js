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
  // voxels drawn in the neutral configured colour), 'thermal' = temperature from fusion thermal layer (iron palette;
  // unobserved voxels shown as not measured), 'device' = first-observing LiDAR, 'range' = fusion-reported range.
  const FUSED_COLOR_MODES = ['rgb', 'thermal', 'device', 'range'];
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
    const th = disp.thermal;
    if (!th || typeof th !== 'object') {
      missing.push('display.thermal');
    } else {
      if (typeof th.palette !== 'string' || !th.palette) missing.push('display.thermal.palette');
      if (!Array.isArray(th.palette_stops) || th.palette_stops.length < 2 ||
          !th.palette_stops.every(st => Array.isArray(st) && st.length === 4 && st.every(Number.isFinite))) {
        missing.push('display.thermal.palette_stops');
      }
      if (!Array.isArray(th.range_c) || th.range_c.length !== 2 ||
          typeof th.range_c[0] !== 'number' || typeof th.range_c[1] !== 'number' ||
          !Number.isFinite(th.range_c[0]) || !Number.isFinite(th.range_c[1]) || th.range_c[1] <= th.range_c[0]) {
        missing.push('display.thermal.range_c');
      }
      if (typeof th.preview_rate_hz !== 'number' || !Number.isFinite(th.preview_rate_hz) || th.preview_rate_hz <= 0) {
        missing.push('display.thermal.preview_rate_hz');
      }
      if (!Array.isArray(th.preview_grid) || th.preview_grid.length !== 2 ||
          !Number.isInteger(th.preview_grid[0]) || th.preview_grid[0] <= 0 ||
          !Number.isInteger(th.preview_grid[1]) || th.preview_grid[1] <= 0) {
        missing.push('display.thermal.preview_grid');
      }
      for (const k of ['cloud_layer_default', 'hotspots_default', 'preview_in_sim_default',
                       'frustum_outlines_default', 'placeholder_temperatures']) {
        if (typeof th[k] !== 'boolean') missing.push(`display.thermal.${k}`);
      }
      for (const k of ['default_opacity', 'unobserved_opacity']) {
        if (typeof th[k] !== 'number' || !Number.isFinite(th[k]) || th[k] < 0 || th[k] > 1) {
          missing.push(`display.thermal.${k}`);
        }
      }
      if (typeof th.unobserved_point_size_px !== 'number' || !Number.isFinite(th.unobserved_point_size_px) ||
          th.unobserved_point_size_px <= 0) {
        missing.push('display.thermal.unobserved_point_size_px');
      }
      for (const k of ['unobserved_color', 'hotspot_color']) {
        if (typeof th[k] !== 'string' || !th[k]) missing.push(`display.thermal.${k}`);
      }
    }
    const col = disp.colors;
    if (!col || typeof col !== 'object') {
      missing.push('display.colors');
    } else {
      if (!Array.isArray(col.lidar_palette) || col.lidar_palette.length === 0) missing.push('display.colors.lidar_palette');
      for (const k of ['fusion_accum', 'fusion_bbox', 'fusion_track', 'rgb', 'thermal', 'acoustic', 'removed_bg', 'alerts', 'presentation', 'coverage', 'ref_grid']) {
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
  function createLayerState(displayOverlays, displayThermal) {
    const ov = displayOverlays && typeof displayOverlays === 'object' ? displayOverlays : OVERLAY_DEFAULTS;
    const th = displayThermal && typeof displayThermal === 'object' ? displayThermal : {};
    const boolOr = (obj, k, fallback) => (typeof obj[k] === 'boolean' ? obj[k] : fallback);
    return {
      // User decision 2026-12-14: Fusion view opens on the coloured fused cart cloud; all 3D projection wireframes
      // default OFF while sensor mount markers & labels default ON (configurable via viewer.display.overlays).
      lidar_scan:               { on: false, opacity: 0.88, colorMode: 'device', hiddenStreams: {} },
      lidar_accum:              { on: true,  opacity: 0.90, colorMode: 'rgb' },
      fusion_bbox:              { on: true,  opacity: 1.00 },
      // Objects the segmentation found that are not the cart: a robot in the corridor, anything
      // else that walks in. On by default -- the point is to see that they were told apart.
      fusion_track:             { on: true,  opacity: 1.00 },
      alerts:                   { on: true,  opacity: 1.00 },
      sensor_markers:           { on: boolOr(ov, 'sensor_markers', true),        opacity: 1.00, hiddenDevices: {} },
      lidar_fov:                { on: boolOr(ov, 'lidar_fov', false),            opacity: 0.55, hiddenDevices: {} },
      rgb_frustum_outlines:     { on: boolOr(ov, 'rgb_frustum_outlines', false), opacity: 0.60, hiddenDevices: {} },
      coverage:                 { on: boolOr(ov, 'coverage', false),             opacity: 0.70, hiddenDevices: {} },
      removed_bg:               { on: false, opacity: 0.45 },
      rgb_cameras:              {},                            // camId -> { on, opacity } discovered dynamically
      thermal:                  { on: false, opacity: 0.00, planned: true, activated: false },
      thermal_hotspots:         { on: boolOr(th, 'hotspots_default', true),         opacity: 1.00 },
      thermal_preview:          { on: boolOr(th, 'preview_in_sim_default', true),   opacity: 1.00 },
      thermal_frustum_outlines: { on: boolOr(th, 'frustum_outlines_default', false), opacity: 0.60, hiddenDevices: {} },
      acoustic:                 { on: false, opacity: 0.00, planned: true },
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

  // Detect whether any live/recorded thermal stream or thermal fusion output exists in this session.
  function hasThermalData(opts) {
    if (!opts) return false;
    const hDevs = opts.healthDevices;
    if (hDevs && typeof hDevs === 'object') {
      for (const d of Object.values(hDevs)) {
        if (d && d.kind === 'thermal' && d.state && d.state !== 'not captured') return true;
      }
    }
    const mDevs = opts.meta && opts.meta.devices;
    if (mDevs && typeof mDevs === 'object') {
      for (const d of Object.values(mDevs)) {
        if (d && d.kind === 'thermal') return true;
      }
    }
    const frames = opts.instrumentFrames;
    if (frames && typeof frames === 'object') {
      for (const f of Object.values(frames)) {
        if (f && f.kind === 'thermal') return true;
      }
    }
    if (opts.cloud && opts.cloud.thermal && opts.cloud.thermal.temperature_b64) return true;
    if (opts.fusion && Array.isArray(opts.fusion.thermal_hotspots) && opts.fusion.thermal_hotspots.length > 0) return true;
    return false;
  }

  // Promote the planned thermal card into a live interactive layer once thermal streams/data exist;
  // keep it planned/disabled when no thermal stream exists.
  function syncThermalLayerAvailability(layers, thermalLive, displayThermal) {
    if (!layers || !layers.thermal) return null;
    if (!thermalLive) {
      layers.thermal.planned = true;
      layers.thermal.on = false;
      layers.thermal.activated = false;
      if (layers.lidar_accum && layers.lidar_accum.colorMode === 'thermal') {
        layers.lidar_accum.colorMode = 'rgb';
      }
      return layers.thermal;
    }
    layers.thermal.planned = false;
    if (!layers.thermal.activated) {
      layers.thermal.activated = true;
      const defOp = displayThermal && Number.isFinite(Number(displayThermal.default_opacity))
        ? Math.max(0, Math.min(1, Number(displayThermal.default_opacity))) : 0.90;
      layers.thermal.opacity = defOp;
      const defOn = Boolean(displayThermal && displayThermal.cloud_layer_default);
      layers.thermal.on = defOn;
      if (defOn && layers.lidar_accum) layers.lidar_accum.colorMode = 'thermal';
    }
    return layers.thermal;
  }

  function setThermalCloudEnabled(layers, on, fallbackMode = 'rgb') {
    if (!layers || !layers.thermal || layers.thermal.planned) return layers;
    const enabled = Boolean(on);
    layers.thermal.on = enabled;
    if (layers.lidar_accum) {
      if (enabled) {
        layers.lidar_accum.colorMode = 'thermal';
      } else if (layers.lidar_accum.colorMode === 'thermal') {
        layers.lidar_accum.colorMode = (FUSED_COLOR_MODES.includes(fallbackMode) && fallbackMode !== 'thermal')
          ? fallbackMode : 'rgb';
      }
    }
    return layers;
  }

  // True while config/sensors/temperatures.yaml values are still placeholders (config flag or device synthesis metadata).
  function isThermalPlaceholder(cfg, meta) {
    if (cfg && cfg.display && cfg.display.thermal && cfg.display.thermal.placeholder_temperatures === true) {
      return true;
    }
    const devs = meta && meta.devices;
    if (devs && typeof devs === 'object') {
      for (const d of Object.values(devs)) {
        if (!d || d.kind !== 'thermal' || !d.synthesis) continue;
        if (d.synthesis.placeholder === true) return true;
        if (typeof d.synthesis.note === 'string' && /placeholder/i.test(d.synthesis.note)) return true;
      }
    }
    return false;
  }

  function resolveThermalPointStyle(disp, layerOpacity, isMeasured) {
    const baseAlpha = Number.isFinite(Number(layerOpacity)) ? Math.max(0, Math.min(1, Number(layerOpacity))) : 1.0;
    if (isMeasured) {
      return { alpha: baseAlpha, sizePx: COLOURED_POINT_SIZE_PX, color: null };
    }
    const th = disp && disp.thermal;
    return {
      alpha: baseAlpha * th.unobserved_opacity,
      sizePx: th.unobserved_point_size_px,
      color: th.unobserved_color,
    };
  }

  function resolveThermalRange(cloud, frame, disp) {
    const validPair = p => Array.isArray(p) && p.length === 2 &&
      Number.isFinite(Number(p[0])) && Number.isFinite(Number(p[1])) && Number(p[1]) > Number(p[0]);
    if (cloud && cloud.thermal && validPair(cloud.thermal.range_c)) {
      return [Number(cloud.thermal.range_c[0]), Number(cloud.thermal.range_c[1])];
    }
    if (frame && validPair(frame.range_c)) {
      return [Number(frame.range_c[0]), Number(frame.range_c[1])];
    }
    if (disp && disp.thermal && validPair(disp.thermal.range_c)) {
      return [Number(disp.thermal.range_c[0]), Number(disp.thermal.range_c[1])];
    }
    return null;
  }

  // Hotspots from per-scan fusion event or fused cloud thermal layer (display relay only; never computed here).
  function activeThermalHotspots(fusion, cloud) {
    if (fusion && Array.isArray(fusion.thermal_hotspots)) return fusion.thermal_hotspots;
    if (cloud && cloud.thermal && Array.isArray(cloud.thermal.hotspots)) return cloud.thermal.hotspots;
    return [];
  }

  function formatHotspotLabel(h) {
    if (!h || typeof h !== 'object') return null;
    const isPartAssigned = Boolean(h.part);
    const partLabel = isPartAssigned ? String(h.part) : `unassigned (${h.side || '?'})`;
    const hasMean = typeof h.t_mean_c === 'number' && Number.isFinite(h.t_mean_c);
    const peakStr = Number.isFinite(Number(h.t_peak_c)) ? `${Number(h.t_peak_c).toFixed(1)}°C` : '—';
    const statLabel = hasMean ? 'mean' : 'stat';
    const statVal = hasMean ? h.t_mean_c : h.t_stat_c;
    const statStr = Number.isFinite(Number(statVal)) ? `${Number(statVal).toFixed(1)}°C` : '—';
    const deltaStr = Number.isFinite(Number(h.delta_c)) ? `Δ+${Number(h.delta_c).toFixed(1)}°C` : '';
    const refStr = Number.isFinite(Number(h.t_reference_c)) ? `ref ${Number(h.t_reference_c).toFixed(1)}°C` : '';
    const stateLabel = String(h.state || 'candidate').toUpperCase();
    // Additive contract field (2026-12-14): other nominal parts whose volume also contains the centroid (fusion decides
    // the primary part; the viewer only lists the alternatives).
    const candidates = Array.isArray(h.part_candidates)
      ? h.part_candidates.map(c => (c && typeof c.name === 'string') ? c.name : null).filter(Boolean) : [];
    const candidatesLabel = candidates.length ? `alt: ${candidates.join(', ')}` : '';
    return {
      partLabel,
      isPartAssigned,
      stateLabel,
      candidates,
      candidatesLabel,
      title: `${partLabel} · ${stateLabel}`,
      statsLine: `max ${peakStr} · ${statLabel} ${statStr}${deltaStr ? ' · ' + deltaStr : ''}`,
      detailLine: `${h.n_voxels ?? '—'} vox${refStr ? ' · ' + refStr : ''}${candidatesLabel ? ' · ' + candidatesLabel : ''}`,
    };
  }

  function fusedCloudThermalInfo(cloud, decodedThermal) {
    if (!cloud || !cloud.points) {
      return { state: 'empty', observed: 0, unobserved: 0, total: 0, coverage: null, rangeC: null, stat: null, streams: [], hotspotsCount: 0 };
    }
    const th = cloud.thermal;
    if (!th || !th.temperature_b64 || !th.observed_b64) {
      return { state: 'no_thermal', observed: 0, unobserved: cloud.points, total: cloud.points, coverage: 0, rangeC: null, stat: null, streams: [], hotspotsCount: 0 };
    }
    let obs = 0;
    let total = cloud.shown || cloud.points;
    if (decodedThermal && decodedThermal.observed && decodedThermal.temperature) {
      total = Math.min(decodedThermal.observed.length, decodedThermal.temperature.length);
      for (let i = 0; i < total; i++) {
        if (decodedThermal.observed[i] === 1 && Number.isFinite(decodedThermal.temperature[i])) obs++;
      }
    }
    const unobs = Math.max(0, total - obs);
    return {
      state: 'ok',
      observed: obs,
      unobserved: unobs,
      total,
      coverage: total > 0 ? obs / total : 0,
      rangeC: Array.isArray(th.range_c) ? th.range_c : null,
      stat: th.stat || 'median',
      streams: Array.isArray(th.streams) ? th.streams : [],
      hotspotsCount: Array.isArray(th.hotspots) ? th.hotspots.length : 0,
    };
  }

  // Radiometric float16 preview grid decoder & cursor temperature readout (never samples palette RGB).
  function decodeBase64Bytes(b64) {
    if (typeof b64 !== 'string') return null;
    if (typeof atob === 'function') {
      const bin = atob(b64);
      const u8 = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      return u8;
    }
    if (typeof Buffer !== 'undefined') {
      const buf = Buffer.from(b64, 'base64');
      return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
    }
    return null;
  }

  function f16BitsToNumber(bits) {
    const sign = (bits & 0x8000) ? -1 : 1;
    const exp = (bits >> 10) & 0x1f;
    const frac = bits & 0x03ff;
    if (exp === 0) return frac === 0 ? sign * 0 : sign * Math.pow(2, -14) * (frac / 1024);
    if (exp === 31) return frac === 0 ? sign * Infinity : NaN;
    return sign * Math.pow(2, exp - 15) * (1 + frac / 1024);
  }

  function decodeRadiometricGrid(grid) {
    if (!grid || typeof grid !== 'object') return null;
    const w = grid.width, h = grid.height;
    if (!Number.isInteger(w) || w <= 0 || !Number.isInteger(h) || h <= 0) return null;
    if (grid.dtype !== '<f2' || grid.unit !== 'C' || typeof grid.b64 !== 'string') return null;
    const bytes = decodeBase64Bytes(grid.b64);
    if (!bytes || bytes.length !== w * h * 2) return null;
    const data = new Float32Array(w * h);
    for (let i = 0; i < w * h; i++) {
      data[i] = f16BitsToNumber(bytes[2 * i] | (bytes[2 * i + 1] << 8));
    }
    return { width: w, height: h, unit: grid.unit, data };
  }

  function sampleRadiometricGrid(decoded, normX, normY) {
    if (!decoded || !decoded.data || !decoded.width || !decoded.height) return null;
    if (!Number.isFinite(normX) || !Number.isFinite(normY)) return null;
    if (normX < 0 || normX > 1 || normY < 0 || normY > 1) return null;
    const gx = Math.min(decoded.width - 1, Math.max(0, Math.floor(normX * decoded.width)));
    const gy = Math.min(decoded.height - 1, Math.max(0, Math.floor(normY * decoded.height)));
    const val = decoded.data[gy * decoded.width + gx];
    const valid = Number.isFinite(val);
    return { gx, gy, tempC: valid ? val : null, valid, unit: decoded.unit || 'C' };
  }

  // Map cursor coordinates inside an object-fit:contain image box to normalized [0,1]x[0,1] + image pixels.
  // Where in an image a cursor at (offsetX, offsetY) of a letterboxed box is, or null outside the image.
  //
  // The letterbox rect is Projection.fitAspectRect: an <img> with object-fit: contain and a canvas
  // drawing a picture centre-fit are the same geometry, and this had its own copy of that arithmetic
  // until 2026-12-20. Projection loads before this module in the browser (index.html) and under Node it
  // is required from beside it, so there is one implementation of the fit in either environment.
  const geometry = (() => {
    if (typeof Projection !== 'undefined' && Projection.fitAspectRect) return Projection;
    try { return require('./projection.js'); } catch (_) { return null; }
  })();

  function imageCursorToNorm(offsetX, offsetY, boxW, boxH, naturalW, naturalH) {
    if (!boxW || !boxH || !naturalW || !naturalH) return null;
    const rect = geometry.fitAspectRect(boxW, boxH, naturalW, naturalH);
    if (offsetX < rect.x || offsetX > rect.x + rect.w || offsetY < rect.y || offsetY > rect.y + rect.h) return null;
    const normX = Math.max(0, Math.min(1, (offsetX - rect.x) / rect.w));
    const normY = Math.max(0, Math.min(1, (offsetY - rect.y) / rect.h));
    const pxX = Math.min(naturalW - 1, Math.max(0, Math.floor(normX * naturalW)));
    const pxY = Math.min(naturalH - 1, Math.max(0, Math.floor(normY * naturalH)));
    return { normX, normY, pxX, pxY, rect };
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
    if (mode === 'thermal' && layers.thermal && layers.thermal.planned) return layers;
    layers.lidar_accum.colorMode = mode;
    if (layers.thermal && !layers.thermal.planned) {
      layers.thermal.on = (mode === 'thermal');
    }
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

  // What one browser tab asks the gateway to send it, per page. Display only: fusion, recording and
  // device health are computed from every sample whatever a browser subscribes to
  // (backend/subscriptions.py). `shell/state.js` reads the live state and calls this.
  //
  // Until 2026-12-20 this was `computeStreamSubscriptions`, which nothing in the application called: it
  // still spoke of a page named 'overview' that the 2026-12-15 redesign replaced with 'fusion', had no
  // robot key at all, and had drifted into a second, unreachable answer beside shell/state.js's own.
  // The pages are the four the tab bar shows, and an unknown page is treated as the fusion page.
  const PAGE_SUBSCRIPTION_KEYS = ['presentation', 'scans', 'rgb_streams', 'thermal_streams', 'robot'];

  function pageSubscriptions(opts) {
    const o = opts || {};
    const page = o.page === 'sensors' || o.page === 'robot' || o.page === 'perf' ? o.page : 'fusion';
    const L = o.layers || {};
    const rgbIds = Array.isArray(o.rgbIds) ? o.rgbIds : [];
    const thermalIds = Array.isArray(o.thermalIds) ? o.thermalIds : [];
    // The robot page draws the two payload tiles and nothing else: no gantry pictures, no scans. It
    // took the sensors page's branch until 2026-12-20, subscribing to all nine instruments' frames.
    if (page === 'robot') return subs({ robot: true });
    // The sensors grid shows every instrument at once.
    if (page === 'sensors') {
      return subs({ presentation: o.selectedDevice === 'presentation', scans: true,
                    rgb_streams: rgbIds, thermal_streams: thermalIds });
    }
    // The 3D stage, and 性能 which measures it: the layers that are switched on, plus the presentation
    // picture when it is the main view or the picture-in-picture is up.
    const enabled = Object.entries(L.rgb_cameras || {}).filter(([, l]) => l && l.on).map(([id]) => id);
    return subs({
      presentation: o.viewMode === 'sim' || (Boolean(o.pipOn) && !o.isReplay),
      scans: Boolean(L.lidar_scan && L.lidar_scan.on),
      rgb_streams: o.viewMode === 'fusion' ? enabled : [],
    });
  }

  function subs(part) {
    return {
      presentation: Boolean(part.presentation),
      scans: Boolean(part.scans),
      rgb_streams: [...(part.rgb_streams || [])].sort(),
      thermal_streams: [...(part.thermal_streams || [])].sort(),
      robot: Boolean(part.robot),
    };
  }

  return {
    // Exported: what another script or a unit test actually reaches for. LIDAR_COLOR_MODES,
    // OVERLAY_KEYS, OVERLAY_DEFAULTS, hasPlannedData, nearestScanAlignment and f16BitsToNumber were
    // exported and referenced by nothing anywhere -- not the pages, not the tests; they stay as the
    // internals they are (2026-12-20). applyDisplayThermalDefaults went with them: createLayerState
    // applies the same three thermal defaults itself, so it could never have had an effect to add.
    VIEW_MODES, FUSED_COLOR_MODES,
    resolveViewMode, validateDisplayConfig, shouldShowPiP,
    isPlannedGroupCollapsed, computeTimeAlignment,
    createLayerState, applyDisplayOverlayDefaults,
    hasThermalData, syncThermalLayerAvailability, setThermalCloudEnabled,
    isThermalPlaceholder, resolveThermalPointStyle, resolveThermalRange,
    activeThermalHotspots, formatHotspotLabel, fusedCloudThermalInfo,
    decodeRadiometricGrid, sampleRadiometricGrid, imageCursorToNorm,
    setLayerEnabled, setLayerOpacity,
    setLayerDeviceEnabled, isLayerDeviceVisible, shouldDrawRgbFrustumOutline,
    setLidarColorMode, setFusedColorMode, resolveFusedPointStyle, fusedCloudColourInfo,
    pageSubscriptions, PAGE_SUBSCRIPTION_KEYS,
    syncRgbLayers, setRgbLayerEnabled, setRgbLayerOpacity, evaluateRgbLayerStatus,
  };
})();

if (typeof module !== 'undefined') module.exports = FusionLogic;
