// Per-point colours of a raw LiDAR scan, for a colour mode.
//
// Display only, and relay only: the ranges and intensities are the gateway's values
// (backend/state.py scan_preview) and the ramps are Projection's. Nothing is computed from the scan here.
//
// Split out in Commit 5.2 (2026-12-20) to cut a cross-page call. It lived in pages/sensors_page.js and
// render/stage_overlays.js -- the fusion page's 3D stage -- reached across for it, so the stage drew
// nothing but the device colour on any page load where the sensors page had not been parsed first.
'use strict';

const Layers = (() => {
  // What a raw scan can be coloured by, and what the fused cart cloud can be coloured by. Here rather
  // than in fusion_logic.js because logic/thermal.js needs the fused list too and loads before it
  // (Commit 5.2, 2026-12-20): a constant two sibling modules share belongs under both, not inside one.
  const SCAN_COLOR_MODES = ['device', 'range', 'intensity'];
  const FUSED_COLOR_MODES = ['rgb', 'thermal', 'device', 'range'];

  // Point size of a MEASURED point of the fused cloud, in CSS pixels: a voxel a camera coloured or a
  // thermal head measured. Drawn larger than an unmeasured one on purpose, so what was observed reads
  // as foreground. Both resolvers (fusion_logic resolveFusedPointStyle, thermal resolveThermalPointStyle)
  // use it, so it is here with the mode lists rather than in whichever file happens to load first.
  const COLOURED_POINT_SIZE_PX = 2.6;

  // The field a colour mode reads, or null for 'device' (one colour per stream, no per-point field).
  const SCAN_MODE_FIELD = { range: 'range', intensity: 'intensity' };

  // `dec` is a decoded scan (shell/state.js decodedScan): xyz, and range / intensity when the gateway sent
  // them. `limits` is [lo, hi] for the mode, `dimRgb` the colour a point with no usable value keeps.
  // Returns a Uint8Array of n*3, or null when the mode needs a field this scan has not got -- the caller
  // then draws the whole layer in its stream colour, which is what 'device' means.
  function scanPointColours(dec, mode, limits, dimRgb, ramps) {
    const field = SCAN_MODE_FIELD[mode];
    if (!field) return null;                       // 'device', or a mode nothing here knows
    const values = dec[field];
    if (!values) return null;                      // this pass did not record it
    const ramp = mode === 'range' ? ramps.rangeToRgb : ramps.intensityToRgb;
    const [lo, hi] = limits;
    const n = dec.xyz.length / 3;
    const out = new Uint8Array(n * 3);
    for (let i = 0; i < n; i++) {
      // A point whose value is not finite has no colour of its own and keeps the stream's, rather than
      // the black that a NaN written into a Uint8Array turns into.
      const rgb = ramp(values[i], lo, hi) || dimRgb;
      out[3 * i] = rgb[0]; out[3 * i + 1] = rgb[1]; out[3 * i + 2] = rgb[2];
    }
    return out;
  }

  return { SCAN_COLOR_MODES, FUSED_COLOR_MODES, COLOURED_POINT_SIZE_PX, SCAN_MODE_FIELD, scanPointColours };
})();

if (typeof module !== 'undefined') module.exports = Layers;
