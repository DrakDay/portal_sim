// Thermal display: whether this session has thermal data at all, how a temperature becomes a style,
// and reading a radiometric grid back.
//
// Relay and display only. The temperatures are fusion's (fusion/thermal/, relayed by
// backend/fusion_worker.py); the palette and the ranges are configuration. Nothing here derives a
// temperature from a colour, and `isThermalPlaceholder` exists so the viewer can say out loud when the
// numbers come from config/sensors/temperatures.yaml's placeholder table rather than from a measurement.
//
// Split out of logic/fusion_logic.js in Commit 5.2 (2026-12-20).
'use strict';

const ThermalLogic = (() => {
  // logic/layers.js holds what this module and fusion_logic.js both read. A top-level `const` of a
  // classic script is NOT a property of globalThis, so the browser branch tests the bare name with
  // typeof; under Node the module is required from beside this one.
  const shared = (typeof Layers !== 'undefined') ? Layers : require('./layers.js');
  const { COLOURED_POINT_SIZE_PX } = shared;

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

  return {
    hasThermalData, syncThermalLayerAvailability, isThermalPlaceholder,
    resolveThermalPointStyle, resolveThermalRange, activeThermalHotspots,
    fusedCloudThermalInfo, decodeRadiometricGrid, sampleRadiometricGrid,
  };
})();

if (typeof module !== 'undefined') module.exports = ThermalLogic;
