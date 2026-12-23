// The layers of the cloud view and of the overlays on the simulator picture: which are on, their opacity and colour mode,
// and how fused points are drawn (browser and Node unit tests). Display only.
//
// Display-config validation is in logic/display_config.js and the thermal helpers are in logic/thermal.js. Both are
// re-exported here, so the pages use the one name FusionLogic.
'use strict';

const FusionLogic = (() => {
  const LIDAR_COLOR_MODES = ['device', 'range', 'intensity'];
  // Fused cart cloud colour modes (display-only): 'rgb' = colour computed by fusion/ from the RGB cameras (uncoloured
  // voxels drawn in the neutral configured colour), 'thermal' = temperature from fusion thermal layer (iron palette;
  // unobserved voxels shown as not measured), 'device' = first-observing LiDAR, 'range' = fusion-reported range.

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
      lidar_scan:               { on: false, opacity: 0.88, colorMode: 'device' },
      lidar_accum:              { on: true,  opacity: 0.90, colorMode: 'rgb' },
      fusion_bbox:              { on: true,  opacity: 1.00 },
      // Objects the segmentation found that are not the cart, such as a robot in the corridor. On by default.
      fusion_track:             { on: true,  opacity: 1.00 },
      alerts:                   { on: true,  opacity: 1.00 },
      sound_markers:            { on: true,  opacity: 1.00 },
      sensor_markers:           { on: boolOr(ov, 'sensor_markers', true),        opacity: 1.00 },
      lidar_fov:                { on: boolOr(ov, 'lidar_fov', false),            opacity: 0.55 },
      rgb_frustum_outlines:     { on: boolOr(ov, 'rgb_frustum_outlines', false), opacity: 0.60 },
      coverage:                 { on: boolOr(ov, 'coverage', false),             opacity: 0.70 },
      removed_bg:               { on: false, opacity: 0.45 },
      rgb_cameras:              {},                            // camId -> { on, opacity } discovered dynamically
      thermal:                  { on: false, opacity: 0.00, planned: true, activated: false },
      thermal_hotspots:         { on: boolOr(th, 'hotspots_default', true),         opacity: 1.00 },
      thermal_frustum_outlines: { on: boolOr(th, 'frustum_outlines_default', false), opacity: 0.60 },
    };
  }

  // Where in an image a cursor at (offsetX, offsetY) of a letterboxed box is, or null outside the image.
  //
  // The letterbox rect is Projection.fitAspectRect: an <img> with object-fit: contain and a canvas
  // drawing a picture centre-fit are the same geometry.
  // The sibling modules index.html loads before this one, or their Node equivalents. A top-level
  // `const` of a classic script is not a property of globalThis, so each browser branch has to name the
  // binding itself.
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

  function setLayerEnabled(layers, id, on) {
    if (!layers[id] || layers[id].planned) return layers;
    layers[id].on = Boolean(on);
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

  return {
    // Exported: what another script or a unit test uses.
    FUSED_COLOR_MODES,
    // Re-exported from the modules split out in Commit 5.2, so the pages still call FusionLogic.<name>.
    validateDisplayConfig: display.validateDisplayConfig,
    hasThermalData: thermal.hasThermalData,
    syncThermalLayerAvailability: thermal.syncThermalLayerAvailability,
    isThermalPlaceholder: thermal.isThermalPlaceholder,
    resolveThermalPointStyle: thermal.resolveThermalPointStyle,
    resolveThermalRange: thermal.resolveThermalRange,
    activeThermalHotspots: thermal.activeThermalHotspots,
    fusedCloudThermalInfo: thermal.fusedCloudThermalInfo,
    decodeRadiometricGrid: thermal.decodeRadiometricGrid,
    sampleRadiometricGrid: thermal.sampleRadiometricGrid,
    soundAlerts, createLayerState, imageCursorToNorm, setLayerEnabled,
    setLidarColorMode, setFusedColorMode, resolveFusedPointStyle, fusedCloudColourInfo,
    syncRgbLayers, setRgbLayerEnabled,
  };
})();

if (typeof module !== 'undefined') module.exports = FusionLogic;
