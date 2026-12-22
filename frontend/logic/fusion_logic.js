// Layer state and view-mode logic for the two-mode Portal Viewer (browser + Node unit tests).
//
// Commit 5.2 (2026-12-20) moved two self-contained parts out -- display-config validation to
// logic/display_config.js and the thermal helpers to logic/thermal.js -- and re-exports both from here,
// so every call site is unchanged and FusionLogic stays the one name the pages reach for.
//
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

  // Axle ends the current alert calls abnormal in sound, each with fusion's level entry. Quiet ends are not listed.
  function soundAlerts(fusion) {
    const loud = new Set(((fusion && fusion.alert && fusion.alert.defects) || [])
      .filter(d => d.type === 'abnormal_sound').map(d => d.location));
    return ((fusion && fusion.acoustic_levels) || []).filter(v => loud.has(v.name));
  }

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
      sound_markers:            { on: true,  opacity: 1.00 },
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
  // Where in an image a cursor at (offsetX, offsetY) of a letterboxed box is, or null outside the image.
  //
  // The letterbox rect is Projection.fitAspectRect: an <img> with object-fit: contain and a canvas
  // drawing a picture centre-fit are the same geometry, and this had its own copy of that arithmetic
  // until 2026-12-20. Projection loads before this module in the browser (index.html) and under Node it
  // is required from beside it, so there is one implementation of the fit in either environment.
  // Sibling modules, in the browser (index.html loads logic/ first, in this order) and under Node.
  // The sibling modules index.html loads before this one, or their Node equivalents. A top-level
  // `const` of a classic script is NOT a property of globalThis, so each browser branch has to name the
  // binding itself -- reading globalThis['Layers'] found nothing and fell through to require(), which
  // then failed in the browser where there is no require (caught during Commit 5.2).
  const geometry = typeof Projection !== 'undefined' ? Projection : require('./projection.js');
  const shared = typeof Layers !== 'undefined' ? Layers : require('./layers.js');
  const display = typeof DisplayConfig !== 'undefined' ? DisplayConfig : require('./display_config.js');
  const thermal = typeof ThermalLogic !== 'undefined' ? ThermalLogic : require('./thermal.js');
  const { FUSED_COLOR_MODES, COLOURED_POINT_SIZE_PX } = shared;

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
    resolveViewMode, shouldShowPiP,
    // Re-exported from the modules split out in Commit 5.2, so the pages still call FusionLogic.<name>.
    validateDisplayConfig: display.validateDisplayConfig,
    hasThermalData: thermal.hasThermalData,
    syncThermalLayerAvailability: thermal.syncThermalLayerAvailability,
    setThermalCloudEnabled: thermal.setThermalCloudEnabled,
    isThermalPlaceholder: thermal.isThermalPlaceholder,
    resolveThermalPointStyle: thermal.resolveThermalPointStyle,
    resolveThermalRange: thermal.resolveThermalRange,
    activeThermalHotspots: thermal.activeThermalHotspots,
    formatHotspotLabel: thermal.formatHotspotLabel,
    fusedCloudThermalInfo: thermal.fusedCloudThermalInfo,
    decodeRadiometricGrid: thermal.decodeRadiometricGrid,
    sampleRadiometricGrid: thermal.sampleRadiometricGrid,
    isPlannedGroupCollapsed, soundAlerts, computeTimeAlignment,
    createLayerState, applyDisplayOverlayDefaults, imageCursorToNorm,
    setLayerEnabled, setLayerOpacity,
    setLayerDeviceEnabled, isLayerDeviceVisible, shouldDrawRgbFrustumOutline,
    setLidarColorMode, setFusedColorMode, resolveFusedPointStyle, fusedCloudColourInfo,
    pageSubscriptions, PAGE_SUBSCRIPTION_KEYS,
    syncRgbLayers, setRgbLayerEnabled, setRgbLayerOpacity, evaluateRgbLayerStatus,
  };
})();

if (typeof module !== 'undefined') module.exports = FusionLogic;
