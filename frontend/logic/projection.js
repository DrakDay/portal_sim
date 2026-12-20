// Pure pinhole camera projection, orbit camera math, calibrated FOV frusta and colour-blind-safe ramps.
// Matches portal_core/calibration/pinhole.py and sim/scene_builder/presentation_camera.py (USD camera: right=+X, up=+Y, forward=-Z; world=portal).
// Loaded by both browser (<script>) and Node unit tests (require).
'use strict';

const Projection = (() => {
  function vSub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vCross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
  function vNorm(a) {
    const l = Math.hypot(a[0], a[1], a[2]);
    return l > 1e-12 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 0, 0];
  }

  function lookAtPose(eye, target, up = [0, 0, 1]) {
    const f = vNorm(vSub(target, eye));
    let r = vCross(f, up);
    if (Math.hypot(r[0], r[1], r[2]) < 1e-9) r = vCross(f, [1, 0, 0]);
    r = vNorm(r);
    const camUp = vCross(r, f);
    return { eye: [...eye], target: [...target], right: r, up: camUp, forward: f };
  }

  // Project a 3D portal-frame point into camera image pixels {u, v, depth}, or null if behind camera.
  function projectPoint(point, camera, minDepth = 0.05) {
    if (!camera || !camera.intrinsics || !camera.pose) return null;
    const intr = camera.intrinsics;
    const pose = camera.pose;
    const px = point[0] - pose.eye[0];
    const py = point[1] - pose.eye[1];
    const pz = point[2] - pose.eye[2];
    const f = pose.forward;
    const depth = px * f[0] + py * f[1] + pz * f[2];
    if (depth < minDepth) return null;
    const r = pose.right;
    const uAxis = pose.up;
    const xCam = px * r[0] + py * r[1] + pz * r[2];
    const yCam = px * uAxis[0] + py * uAxis[1] + pz * uAxis[2];
    const dist = intr.distortion;
    if (distortionIsZero(dist)) {
      const u = intr.cx + intr.fx * (xCam / depth);
      const v = intr.cy - intr.fy * (yCam / depth);
      return { u, v, depth };
    }
    const [xd, yd] = distortNormalized(xCam / depth, -yCam / depth, dist);   // OpenCV: y down
    return { u: intr.cx + intr.fx * xd, v: intr.cy + intr.fy * yd, depth };
  }

  // OpenCV pinhole (Brown-Conrady) lens model, identical to portal_core/calibration/pinhole.py distort_normalized.
  function distortionIsZero(d) {
    return !d || ['k1', 'k2', 'p1', 'p2', 'k3'].every((k) => Number(d[k]) === 0);
  }

  function distortNormalized(x, y, d) {
    if (distortionIsZero(d)) return [x, y];
    const k1 = Number(d.k1), k2 = Number(d.k2), p1 = Number(d.p1), p2 = Number(d.p2), k3 = Number(d.k3);
    const r2 = x * x + y * y;
    const radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
    const xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
    const yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
    return [xd, yd];
  }

  // Inverse of distortNormalized by fixed-point iteration, identical to portal_core/calibration/pinhole.py undistort_normalized.
  function undistortNormalized(xd, yd, d, iterations = 50, tolerance = 1e-14) {
    if (distortionIsZero(d)) return [xd, yd];
    const k1 = Number(d.k1), k2 = Number(d.k2), p1 = Number(d.p1), p2 = Number(d.p2), k3 = Number(d.k3);
    let x = xd, y = yd;
    for (let it = 0; it < iterations; it++) {
      const r2 = x * x + y * y;
      const radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
      const dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
      const dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
      const nx = (xd - dx) / radial;
      const ny = (yd - dy) / radial;
      const done = Math.abs(nx - x) < tolerance && Math.abs(ny - y) < tolerance;
      x = nx; y = ny;
      if (done) break;
    }
    return [x, y];
  }

  // Unit portal-frame ray through pixel (u, v), inverting projectPoint including OpenCV distortion.
  function pixelRay(u, v, camera) {
    if (!camera || !camera.intrinsics || !camera.pose) return null;
    const intr = camera.intrinsics;
    const pose = camera.pose;
    const [x, y] = undistortNormalized((u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, intr.distortion);
    const f = pose.forward, r = pose.right, up = pose.up;
    return vNorm([
      f[0] + x * r[0] - y * up[0],
      f[1] + x * r[1] - y * up[1],
      f[2] + x * r[2] - y * up[2],
    ]);
  }

  // Build { intrinsics, pose } from calibrated origin + RPY (body +X forward, -Y image right, +Z image up).
  function cameraFromOriginRpy(origin, rpyDeg, intrinsics) {
    if (!origin || !rpyDeg || !intrinsics) return null;
    const R = rpyToRotationMatrix(rpyDeg);
    const forward = [R[0][0], R[1][0], R[2][0]];
    const right = [-R[0][1], -R[1][1], -R[2][1]];
    const up = [R[0][2], R[1][2], R[2][2]];
    const eye = [origin[0], origin[1], origin[2]];
    const target = [eye[0] + forward[0], eye[1] + forward[1], eye[2] + forward[2]];
    return { intrinsics, pose: { eye, target, forward, right, up } };
  }

  // Subdivided 3D image-plane mesh at distance depthM along camera forward, using recorded intrinsics/pose/distortion.
  // Every vertex P(u, v) lies on the exact optical ray pixelRay(u, v) intersected with the plane z_cam = depthM.
  function cameraImagePlaneGrid(camera, depthM, subdivisions = 4) {
    if (!camera || !camera.intrinsics || !camera.pose || !Number.isFinite(depthM) || depthM <= 0) return null;
    const intr = camera.intrinsics;
    const pose = camera.pose;
    const w = intr.width, h = intr.height;
    if (!w || !h || !intr.fx || !intr.fy) return null;
    const n = Math.max(1, Math.round(subdivisions || 4));
    const eye = pose.eye, f = pose.forward, r = pose.right, up = pose.up;
    const dist = intr.distortion;
    const vertices = [];
    for (let j = 0; j <= n; j++) {
      const v = (j / n) * h;
      const yn = (v - intr.cy) / intr.fy;
      for (let i = 0; i <= n; i++) {
        const u = (i / n) * w;
        const xn = (u - intr.cx) / intr.fx;
        const [x, y] = undistortNormalized(xn, yn, dist);
        const world = [
          eye[0] + depthM * (f[0] + x * r[0] - y * up[0]),
          eye[1] + depthM * (f[1] + x * r[1] - y * up[1]),
          eye[2] + depthM * (f[2] + x * r[2] - y * up[2]),
        ];
        vertices.push({ u, v, world });
      }
    }
    const cols = n + 1;
    const corners = [
      vertices[0].world,
      vertices[n].world,
      vertices[n * cols + n].world,
      vertices[n * cols].world,
    ];
    const center = [
      eye[0] + depthM * f[0],
      eye[1] + depthM * f[1],
      eye[2] + depthM * f[2],
    ];
    return { eye: [...eye], cols, rows: cols, vertices, corners, center };
  }

  // Exact 2D affine matrix [a, b, c, d, e, f] mapping source triangle (s0,s1,s2) -> canvas triangle (d0,d1,d2).
  // Matches CanvasRenderingContext2D.transform(a, b, c, d, e, f), or null if source triangle is degenerate.
  function solveAffineTriangle(s0, s1, s2, d0, d1, d2) {
    const u0 = s0[0], v0 = s0[1], u1 = s1[0], v1 = s1[1], u2 = s2[0], v2 = s2[1];
    const x0 = d0[0], y0 = d0[1], x1 = d1[0], y1 = d1[1], x2 = d2[0], y2 = d2[1];
    const det = (u0 - u2) * (v1 - v2) - (u1 - u2) * (v0 - v2);
    if (Math.abs(det) < 1e-9) return null;
    const a = ((x0 - x2) * (v1 - v2) - (x1 - x2) * (v0 - v2)) / det;
    const c = ((u0 - u2) * (x1 - x2) - (u1 - u2) * (x0 - x2)) / det;
    const e = x2 - a * u2 - c * v2;
    const b = ((y0 - y2) * (v1 - v2) - (y1 - y2) * (v0 - v2)) / det;
    const d = ((u0 - u2) * (y1 - y2) - (u1 - u2) * (y0 - y2)) / det;
    const f = y2 - b * u2 - d * v2;
    return [a, b, c, d, e, f];
  }

  // Compute letterboxed image rectangle inside canvas W x H preserving aspect ratio imgW / imgH.
  function fitAspectRect(canvasW, canvasH, imgW, imgH) {
    if (!canvasW || !canvasH || !imgW || !imgH) return { x: 0, y: 0, w: canvasW || 0, h: canvasH || 0 };
    const aspect = imgW / imgH;
    let rw = canvasW;
    let rh = canvasW / aspect;
    if (rh > canvasH) {
      rh = canvasH;
      rw = canvasH * aspect;
    }
    return { x: (canvasW - rw) / 2, y: (canvasH - rh) / 2, w: rw, h: rh };
  }

  // Project 3D portal-frame point directly to canvas pixels inside fitted image rect.
  function projectToCanvas(point, camera, rect, minDepth = 0.05) {
    const hit = projectPoint(point, camera, minDepth);
    if (!hit) return null;
    const intr = camera.intrinsics;
    const sx = rect.x + (hit.u / intr.width) * rect.w;
    const sy = rect.y + (hit.v / intr.height) * rect.h;
    return [sx, sy, hit.depth];
  }

  // Derive orbit camera parameters { yaw, pitch, dist, target } matching a given (eye, target) pose.
  function orbitFromPose(eye, target) {
    if (!eye || !target || eye.length < 3 || target.length < 3) return null;
    const dx = eye[0] - target[0];
    const dy = eye[1] - target[1];
    const dz = eye[2] - target[2];
    const dist = Math.hypot(dx, dy, dz);
    if (dist < 1e-9) return null;
    const yaw = Math.atan2(dy, dx);
    const pitch = Math.max(-1.45, Math.min(1.45, Math.asin(Math.max(-1, Math.min(1, dz / dist)))));
    return { yaw, pitch, dist, target: [target[0], target[1], target[2]] };
  }

  // Orbit camera compatible with projectPoint / projectToCanvas (rect = full canvas).
  function makeOrbitCamera(orbit, canvasW, canvasH) {
    const cy = Math.cos(orbit.yaw), sy = Math.sin(orbit.yaw);
    const cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch);
    const eye = [
      orbit.target[0] + orbit.dist * cp * cy,
      orbit.target[1] + orbit.dist * cp * sy,
      orbit.target[2] + orbit.dist * sp,
    ];
    const fPx = 0.9 * canvasH;
    return {
      intrinsics: { width: canvasW, height: canvasH, fx: fPx, fy: fPx, cx: canvasW / 2, cy: canvasH / 2 },
      pose: lookAtPose(eye, orbit.target),
    };
  }

  // Z-Y-X Euler (ROS body frame: +X forward, +Y left, +Z up) -> 3x3 rotation matrix rows.
  function rpyToRotationMatrix(rpyDeg) {
    const d2r = Math.PI / 180;
    const r = (rpyDeg[0] || 0) * d2r;
    const p = (rpyDeg[1] || 0) * d2r;
    const y = (rpyDeg[2] || 0) * d2r;
    const cr = Math.cos(r), sr = Math.sin(r);
    const cp = Math.cos(p), sp = Math.sin(p);
    const cy = Math.cos(y), sy = Math.sin(y);
    return [
      [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
      [-sp,     cp * sr,                cp * cr],
    ];
  }

  // Four world-frame 3D corners of a sensor's viewing pyramid at distance depthM along body +X.
  function sensorFrustumCorners(origin, rpyDeg, hfovDeg, vfovDeg, depthM) {
    if (!origin || !rpyDeg) return null;
    const R = rpyToRotationMatrix(rpyDeg);
    const h = Math.min(hfovDeg || 70, 110) * Math.PI / 360;
    const v = Math.min(vfovDeg || 55, 85) * Math.PI / 360;
    const hy = Math.tan(h) * depthM;
    const hz = Math.tan(v) * depthM;
    const local = [
      [depthM, -hy,  hz],
      [depthM,  hy,  hz],
      [depthM,  hy, -hz],
      [depthM, -hy, -hz],
    ];
    return local.map(p => [
      origin[0] + R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
      origin[1] + R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
      origin[2] + R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    ]);
  }

  // Compute 3D vertical-FOV blind zone cones (lower floor footprint + upper cone) for a calibrated LiDAR.
  // All angles and floor plane height come strictly from config/manifest calibration; never fabricates points.
  function lidarBlindZoneGeometry(opts) {
    const { origin, rpyDeg, elMinDeg, elMaxDeg, floorZ, upperHeightM, segments } = opts || {};
    if (!origin || !rpyDeg || !Number.isFinite(elMinDeg) || !Number.isFinite(elMaxDeg) ||
        !Number.isFinite(floorZ) || !Number.isFinite(upperHeightM)) return null;
    const nSeg = Math.max(8, Math.round(segments || 36));
    const R = rpyToRotationMatrix(rpyDeg);
    const uAxis = [R[0][0], R[1][0], R[2][0]];
    const vAxis = [R[0][1], R[1][1], R[2][1]];
    const zAxis = [R[0][2], R[1][2], R[2][2]];
    const d2r = Math.PI / 180;
    const mountHeightAboveFloorM = origin[2] - floorZ;

    function intersectHorizontalPlane(elDeg, targetZ) {
      const ce = Math.cos(elDeg * d2r), se = Math.sin(elDeg * d2r);
      const dzPlane = targetZ - origin[2];
      const ring = [];
      let rSum = 0;
      for (let i = 0; i < nSeg; i++) {
        const th = (2 * Math.PI * i) / nSeg;
        const ct = Math.cos(th), st = Math.sin(th);
        const dx = ce * (ct * uAxis[0] + st * vAxis[0]) + se * zAxis[0];
        const dy = ce * (ct * uAxis[1] + st * vAxis[1]) + se * zAxis[1];
        const dz = ce * (ct * uAxis[2] + st * vAxis[2]) + se * zAxis[2];
        if (Math.abs(dz) < 1e-6) continue;
        const t = dzPlane / dz;
        if (t <= 0) continue;
        const px = origin[0] + t * dx;
        const py = origin[1] + t * dy;
        ring.push([px, py, targetZ]);
        rSum += Math.hypot(px - origin[0], py - origin[1]);
      }
      return { ring, radiusM: ring.length ? (rSum / ring.length) : null };
    }

    const lower = (elMinDeg < 0 && mountHeightAboveFloorM > 0)
      ? intersectHorizontalPlane(elMinDeg, floorZ) : { ring: [], radiusM: null };
    const upper = (elMaxDeg > 0 && upperHeightM > 0)
      ? intersectHorizontalPlane(elMaxDeg, origin[2] + upperHeightM) : { ring: [], radiusM: null };

    return {
      lowerRing: lower.ring,
      upperRing: upper.ring,
      lowerRadiusM: lower.radiusM,
      upperRadiusM: upper.radiusM,
      mountHeightAboveFloorM,
      elMinDeg,
      elMaxDeg,
      floorZ,
    };
  }

  function hexToRgb(hex) {
    if (typeof hex !== 'string' || !/^#[0-9a-fA-F]{6}$/.test(hex)) return [180, 195, 210];
    return [parseInt(hex.slice(1, 3), 16), parseInt(hex.slice(3, 5), 16), parseInt(hex.slice(5, 7), 16)];
  }

  // The ramps below come in pairs, as the thermal palette already did: `*ToRgb` returns the [r, g, b]
  // triple and `colorBy*` wraps it in the CSS string. A per-point renderer wants the triple -- the 3D
  // stage used to call colorByRange and then parse the string it had just built back into numbers with
  // `.match(/\d+/g).map(Number)`, once per point of every scan (fixed 2026-12-20).

  // Perceptually uniform colour-blind-safe sequential ramp (gold -> teal -> sky -> royal blue).
  // A non-finite value is not a colour: null, as temperatureToRgb already answered for one. Both ramps
  // used to carry the NaN through Math.round into `rgb(NaN,NaN,NaN)`, which a canvas silently ignores --
  // the point kept whatever fill was set last, so a missing range looked like its neighbour's colour.
  function rangeToRgb(r, minM = 0.2, maxM = 3.5) {
    if (!Number.isFinite(r)) return null;
    const span = Math.max(1e-6, maxM - minM);
    const t = Math.max(0, Math.min(1, (r - minM) / span));
    if (t < 0.35) {
      const u = t / 0.35;
      return [Math.round(250 - 205 * u), Math.round(204 + 8 * u), Math.round(21 + 170 * u)];
    }
    if (t < 0.7) {
      const u = (t - 0.35) / 0.35;
      return [Math.round(45 + 11 * u), Math.round(212 - 23 * u), Math.round(191 + 57 * u)];
    }
    const u = (t - 0.7) / 0.3;
    return [Math.round(56 + 43 * u), Math.round(189 - 87 * u), Math.round(248 - 7 * u)];
  }

  // Monotonic ice-luminance ramp for intensity values.
  function intensityToRgb(val, minV = 0.0, maxV = 0.5) {
    if (!Number.isFinite(val)) return null;
    const span = Math.max(1e-6, maxV - minV);
    const t = Math.max(0, Math.min(1, (val - minV) / span));
    const v = Math.round(68 + t * 187);
    return [v, Math.min(255, v + 8), Math.min(255, v + 18)];
  }

  function rgbCss(rgb) { return rgb ? `rgb(${rgb[0]},${rgb[1]},${rgb[2]})` : null; }

  function colorByRange(r, minM = 0.2, maxM = 3.5) { return rgbCss(rangeToRgb(r, minM, maxM)); }

  function colorByIntensity(val, minV = 0.0, maxV = 0.5) { return rgbCss(intensityToRgb(val, minV, maxV)); }

  // Display colour scales come from config (sensors.thermal.palettes via /api/config display.thermal.palette_stops):
  // one source of truth shared with the preview JPEG in Python (portal_core.sensors.thermal.colourise). No palette set -> null.
  // Display only; never derive temperatures from palette colours.
  const PALETTES = {};

  function setPalette(name, stops) {
    if (typeof name !== 'string' || !Array.isArray(stops) || stops.length < 2) throw new Error('palette: name and >= 2 stops');
    for (let i = 0; i < stops.length; i++) {
      const s = stops[i];
      if (!Array.isArray(s) || s.length !== 4 || !s.every(Number.isFinite)) throw new Error('palette stop: [t, r, g, b]');
      if (i > 0 && !(s[0] > stops[i - 1][0])) throw new Error('palette stops: t strictly increasing');
    }
    PALETTES[name] = stops.map(s => s.map(Number));
  }

  function paletteRgb(tNorm, palette = 'iron') {
    const stops = PALETTES[palette];
    if (!stops || !Number.isFinite(tNorm)) return null;
    const t = Math.max(0, Math.min(1, tNorm));
    for (let i = 1; i < stops.length; i++) {
      const a = stops[i - 1], b = stops[i];
      if (t <= b[0]) {
        const u = (t - a[0]) / Math.max(1e-9, b[0] - a[0]);
        return [
          Math.round(a[1] + (b[1] - a[1]) * u),
          Math.round(a[2] + (b[2] - a[2]) * u),
          Math.round(a[3] + (b[3] - a[3]) * u),
        ];
      }
    }
    const last = stops[stops.length - 1];
    return [last[1], last[2], last[3]];
  }

  function ironPaletteRgb(tNorm) { return paletteRgb(tNorm, 'iron'); }

  function temperatureToRgb(tempC, minC, maxC, palette = 'iron') {
    if (!Number.isFinite(tempC) || !Number.isFinite(minC) || !Number.isFinite(maxC) || maxC <= minC) return null;
    return paletteRgb((tempC - minC) / (maxC - minC), palette);
  }

  function colorByTemperature(tempC, minC, maxC, palette = 'iron') {
    const rgb = temperatureToRgb(tempC, minC, maxC, palette);
    return rgb ? `rgb(${rgb[0]},${rgb[1]},${rgb[2]})` : null;
  }

  function ironPaletteGradientCss(palette = 'iron') {
    const table = PALETTES[palette];
    if (!table) return null;
    const stops = table.map(([t, r, g, b]) => `rgb(${r},${g},${b}) ${Math.round(t * 100)}%`);
    return `linear-gradient(90deg, ${stops.join(', ')})`;
  }

  return {
    lookAtPose, projectPoint, distortionIsZero, distortNormalized, undistortNormalized, pixelRay,
    cameraFromOriginRpy, cameraImagePlaneGrid, solveAffineTriangle,
    fitAspectRect, projectToCanvas, orbitFromPose, makeOrbitCamera,
    rpyToRotationMatrix, sensorFrustumCorners, lidarBlindZoneGeometry, hexToRgb,
    rangeToRgb, intensityToRgb, rgbCss, colorByRange, colorByIntensity,
    setPalette, paletteRgb, ironPaletteRgb, temperatureToRgb, colorByTemperature, ironPaletteGradientCss,
  };
})();

if (typeof module !== 'undefined') module.exports = Projection;
