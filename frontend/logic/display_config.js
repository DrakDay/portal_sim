// Validating /api/config's `display` block before anything draws from it.
//
// The viewer never invents a display parameter. Every colour, range, budget and default comes from
// config/ui/viewer.yaml through /api/config, and a missing one is reported rather than filled in: the
// stage says "Invalid display configuration" and names the key, instead of drawing a plausible picture from a default
// nobody configured (frontend/app.js init).
//
// Split out of logic/fusion_logic.js in Commit 5.2 (2026-12-20): 137 lines of key checking beside the
// layer state and the thermal helpers, with nothing in common with either.
'use strict';

const DisplayConfig = (() => {
  function validateDisplayConfig(cfg) {
    const disp = cfg && cfg.display;
    if (!disp || typeof disp !== 'object') {
      return { ok: false, missing: ['display'], error: 'Configuration missing: /api/config has no viewer.display; overlays disabled' };
    }
    const missing = [];
    for (const k of ['max_background_points', 'fusion_bbox_fill_alpha']) {
      if (typeof disp[k] !== 'number' || !Number.isFinite(disp[k])) missing.push(`display.${k}`);
    }
    for (const k of ['range_color_m', 'intensity_color_range', 'acoustic_range_db']) {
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
      for (const k of ['cloud_layer_default', 'hotspots_default',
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
        error: `Configuration missing: viewer.display lacks ${missing.slice(0, 3).join(', ')}${missing.length > 3 ? ' and more' : ''}; overlays disabled`,
      };
    }
    return { ok: true, display: disp };
  }

  // PiP 3D cart-frame cloud shows in Sim view and auto-hides in Fusion view (where 3D is the main stage).

  return { validateDisplayConfig };
})();

if (typeof module !== 'undefined') module.exports = DisplayConfig;
