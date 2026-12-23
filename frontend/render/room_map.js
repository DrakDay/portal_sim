// The room from above, drawn from configuration and live values: the rails, the gantry, the cart where fusion tracks it,
// the dock and the inspection points, the robot and the way it walked. +X (against the cart's travel) to the right, +Y
// (left) up. The walls are not in the configuration, so they are not drawn.
'use strict';

const MAP_SCALE = 100, MAP_MARGIN = 0.7;                   // SVG units per metre; room around the outermost thing, m

// The measured rig geometry /api/config carries, or null. A map drawn from a guess looks the same as one from the survey.
function portalGeometry() {
  const p = S.cfg && S.cfg.portal;
  if (!p || !Array.isArray(p.usable_rail_x) || p.usable_rail_x.length !== 2) return null;
  return Number.isFinite(p.cart_width_y) ? p : null;
}
function roomMapSvg(large) {
  const g = portalGeometry(), r = S.cfg.robot;
  if (!g) return '<span class="no">No track dimensions received</span>';
  const stops = r ? [r.dock.position_xyz_m, ...r.waypoints.map(w => w.position_xyz_m)] : [];
  const xs = [...g.usable_rail_x, ...stops.map(p => p[0])], ys = [g.post_inner_y.left, g.post_inner_y.right, ...stops.map(p => p[1])];
  const x0 = Math.min(...xs) - MAP_MARGIN, x1 = Math.max(...xs) + MAP_MARGIN, y0 = Math.min(...ys) - MAP_MARGIN, y1 = Math.max(...ys) + MAP_MARGIN;
  const X = x => ((x - x0) * MAP_SCALE).toFixed(1), Y = y => ((y1 - y) * MAP_SCALE).toFixed(1), L = v => (v * MAP_SCALE).toFixed(1);
  const rect = (a, b, c, d, attrs) => `<rect x="${X(a)}" y="${Y(d)}" width="${L(c - a)}" height="${L(d - b)}" ${attrs}/>`;
  const line = (pts, attrs) => `<path d="M${pts.map(p => `${X(p[0])} ${Y(p[1])}`).join('L')}" fill="none" ${attrs}/>`;
  const text = (x, y, s, dy = 5, extra = '') => (large ? `<text x="${X(x)}" y="${(+Y(y) + dy).toFixed(1)}" text-anchor="middle" ${extra}>${esc(s)}</text>` : '');
  const wide = large ? 1 : 2;
  let s = '';
  for (const y of [g.rail_gauge / 2, -g.rail_gauge / 2]) s += line([[g.usable_rail_x[0], y], [g.usable_rail_x[1], y]], `stroke="var(--dim)" stroke-width="${5 * wide}"`);
  s += roomCart(rect);
  s += line([[0, g.post_inner_y.right], [0, g.post_inner_y.left]], `stroke="var(--ink)" stroke-width="${7 * wide}"`);
  s += text(0, g.post_inner_y.left, 'Gantry', -12);
  if (r) {
    if (large) s += line(r.mission.return_to_dock ? [...stops, stops[0]] : stops, 'stroke="var(--dim)" stroke-width="2" stroke-dasharray="2 8" stroke-linecap="round"');
    const d = r.dock.position_xyz_m;
    s += `<rect x="${(+X(d[0]) - 30)}" y="${(+Y(d[1]) - 30)}" width="60" height="60" rx="8" fill="none" stroke="var(--dim)" stroke-width="${2 * wide}"/>` + text(d[0], d[1], 'Dock', -40, 'class="d"');
    s += roomTrack(line, wide) + r.waypoints.map((w, i) => roomPoint(w, i, r, X, Y, L, large)).join('');
    s += roomRobot(r, d, X, Y, L, wide);
  }
  for (const f of Findings.fromFusion(S.fusion)) s += roomFinding(f, X, Y, large);
  if (large) {
    const bx = x0 + 0.25, by = y0 + 0.25;
    s += line([[bx, by], [bx + 1, by]], 'stroke="var(--dim)" stroke-width="3"') + text(bx + 1.2, by, '1 m', 5, 'class="d"') +
      (r ? `<text x="${X(x1 - 0.1)}" y="${+Y(by) + 5}" text-anchor="end" class="d">Dashed: visiting order; the real path goes around the track</text>` : '');
  }
  return `<svg class="map" viewBox="0 0 ${L(x1 - x0)} ${L(y1 - y0)}" preserveAspectRatio="xMidYMid meet" role="img" aria-label="Top view">${s}</svg>`;
}
// The cart as fusion tracks it. Its box is where the scans saw it last, so it is not drawn before the first scan.
function roomCart(rect) {
  const b = S.fusion && S.fusion.bbox_portal;
  return b ? rect(b.min[0], b.min[1], b.max[0], b.max[1], 'rx="6" fill="var(--pap)" stroke="var(--ink)" stroke-width="3"') : '';
}
function roomPoint(w, i, r, X, Y, L, large) {
  const [x, y] = w.position_xyz_m, order = waypointOrder();
  const done = Timeline.photos(S.phases, passEnd()).some(p => p.waypoint === w.id && (simT() ?? -1) >= p.t);
  const cx = +X(x), cy = +Y(y), radius = large ? 15 : 24;
  return (large ? `<circle cx="${cx}" cy="${cy}" r="${L(r.mission.arrive_tolerance_m)}" fill="none" stroke="var(--dim)" stroke-dasharray="4 4"/>` : '') +
    `<g><title>${esc(Labels.capital(Timeline.pointLabel(w.id, order)))}, ${done ? 'photographed' : 'not photographed yet'}</title><circle cx="${cx}" cy="${cy}" r="${radius}" fill="${done ? 'var(--acc)' : 'var(--pap)'}" stroke="var(--ink)" stroke-width="${large ? 2 : 4}"/>` +
    `<text x="${cx}" y="${cy + (large ? 5 : 10)}" text-anchor="middle" style="font-size:${large ? 15 : 28}px;stroke:none;fill:${done ? 'var(--act)' : 'var(--ink)'}">${i + 1}</text></g>`;
}
// Where the robot walked, broken where no position was received.
function roomTrack(line, wide) {
  const t = simT() ?? -1, pieces = [];
  S.track.filter(p => p[0] <= t).forEach((p, i, all) => {
    if (i && p[0] - all[i - 1][0] < 1.0) pieces[pieces.length - 1].push(p); else pieces.push([p]);
  });
  return pieces.filter(p => p.length > 1).map(p => line(p.map(q => [q[1], q[2]]), `stroke="var(--ink)" stroke-width="${3 * wide}" stroke-linejoin="round"`)).join('');
}
function roomRobot(r, dock, X, Y, L, wide) {
  const m = S.status && S.status.mission;
  const live = m && m.active && Array.isArray(m.position_xyz_m), at = live ? m.position_xyz_m : dock, yaw = live ? m.yaw_deg : r.dock.yaw_deg;
  const [bx, by] = r.body_size_xyz_m, w = +L(bx), h = +L(by);
  return `<g transform="translate(${X(at[0])} ${Y(at[1])}) rotate(${-yaw})"><title>Robot</title>` +
    `<rect x="${-w / 2}" y="${-h / 2}" width="${w}" height="${h}" rx="8" fill="#efcf4a" stroke="#24272a" stroke-width="${2 * wide}"/>` +
    `<path d="M${w / 2 + 4} ${-h / 4}l${h / 3} ${h / 4}l${-h / 3} ${h / 4}z" fill="var(--ink)"/></g>`;
}
function roomFinding(f, X, Y, large) {
  const at = findingPoint(f);
  if (!at) return '';
  const up = at[1] >= 0;
  return `<circle cx="${X(at[0])}" cy="${Y(at[1])}" r="${large ? 9 : 16}" fill="var(--bad)" stroke="var(--pap)" stroke-width="3"/>` +
    (large ? `<text x="${+X(at[0]) + 12}" y="${+Y(at[1]) + (up ? -12 : 24)}" style="font-weight:600">${fmt(f.value, 1)} ${esc(Labels.unitLabel(f.unit))}</text>` : '');
}
// Where a finding is in the portal frame now: the hotspot fusion measured, or the axle end of the part table for a sound.
function findingPoint(f) {
  const cart = Findings.isSound(f) ? (soundAlertsNow().find(v => v.name === f.location) || {}).nominal_cart_m
    : (hotspotsNow().filter(h => h.part === f.part).sort((a, b) => b.t_peak_c - a.t_peak_c)[0] || {}).centroid_cart_m;
  return Array.isArray(cart) ? [cart[0] + displacement(), cart[1], cart[2]] : null;
}

if (typeof module !== 'undefined') module.exports = { roomMapSvg, portalGeometry, findingPoint };
