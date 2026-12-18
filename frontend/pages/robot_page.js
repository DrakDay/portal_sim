// Inspection robot page: the mission plan on a floor map, the PTZ views, and what the mission did.
//
// Separate from the sensors page on purpose. The nine portal instruments are fixed to the gantry and
// record continuously through every pass; the robot is an ACTUATOR -- it reacts to an alert, walks to
// the inspection points, photographs them and returns. Listing it among the nine would invite reading it
// as a tenth sensor that observes every pass, which it is not.
//
// What is drawn here comes from two places, and the page says which is which rather than blurring them:
//   * the plan (dock, inspection points, headings, payload, tolerances) is configuration, available now;
//   * the live pose, the mission state and the captured frames travel on the live channel, and the
//     mission is not yet an acquisition epoch (R5's remaining item), so those panels say so plainly
//     instead of showing an empty frame that looks like a failure.
'use strict';

const ROBOT_VIEWS = [
  ['ptz_rgb', 'RGB', 'rgb'],
  ['ptz_thermal', '热像', 'thermal'],
];

function robotCfg() {
  return (S.cfg && S.cfg.robot) || null;
}

// ---------------------------------------------------------------- floor map
// Portal frame: +X along the track (the cart's direction of travel), +Y left, metres. Drawn with +X to
// the right and +Y UP, which is the overhead convention the waypoint picker and the layout export use.
function robotMapTransform(canvas, r) {
  const pts = [r.dock.position_xyz_m, ...r.waypoints.map(w => w.position_xyz_m)];
  const cart = (S.cfg && S.cfg.portal) || {};
  const railX = cart.usable_rail_x || [-1.3, 1.3];
  let x0 = Math.min(railX[0], ...pts.map(p => p[0])) - 1.0;
  let x1 = Math.max(railX[1], ...pts.map(p => p[0])) + 1.0;
  let y0 = Math.min(-1.0, ...pts.map(p => p[1])) - 1.0;
  let y1 = Math.max(1.0, ...pts.map(p => p[1])) + 1.0;
  const w = canvas.width, h = canvas.height;
  const s = Math.min(w / (x1 - x0), h / (y1 - y0)) * 0.92;
  const ox = w / 2 - ((x0 + x1) / 2) * s;
  const oy = h / 2 + ((y0 + y1) / 2) * s;
  return { s, toPx: (x, y) => [x * s + ox, -y * s + oy] };
}

function drawRobotMap() {
  const canvas = $('robot-map');
  const r = robotCfg();
  if (!canvas) return;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  const dpr = window.devicePixelRatio || 1;
  if (w && h && (canvas.width !== w * dpr || canvas.height !== h * dpr)) {
    canvas.width = w * dpr; canvas.height = h * dpr;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!r) {
    label(ctx, 16, 28, '机器狗未启用（config/robot.yaml robot.enabled: false）', { fg: '#94a3b8' });
    return;
  }
  const { s, toPx } = robotMapTransform(canvas, r);
  const col = S.disp.colors;
  const portal = (S.cfg && S.cfg.portal) || {};

  // --- the track: the thing being inspected -------------------------------------------------------
  const railX = portal.usable_rail_x || [-1.3, 1.3];
  const halfW = (portal.cart_width_y || 0.914) / 2;
  ctx.save();
  ctx.fillStyle = 'rgba(148,163,184,0.14)';
  const a = toPx(railX[0], halfW), b = toPx(railX[1], -halfW);
  ctx.fillRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
  ctx.strokeStyle = 'rgba(148,163,184,0.5)'; ctx.lineWidth = 1;
  ctx.strokeRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
  ctx.fillStyle = '#64748b'; ctx.font = '11px ui-monospace, monospace';
  ctx.fillText('轨道', a[0] + 4, a[1] - 5);
  ctx.restore();

  // --- the planned route, dock -> each waypoint -> dock ---------------------------------------------
  const stops = [r.dock.position_xyz_m, ...r.waypoints.map(w2 => w2.position_xyz_m)];
  if (r.mission.return_to_dock) stops.push(r.dock.position_xyz_m);
  ctx.save();
  ctx.strokeStyle = 'rgba(96,165,250,0.45)'; ctx.lineWidth = 1.5; ctx.setLineDash([6, 4]);
  ctx.beginPath();
  stops.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? ctx.lineTo(...q) : ctx.moveTo(...q); });
  ctx.stroke();
  ctx.restore();
  // The route is a straight-line sketch when planning is on: the real path is computed from the
  // occupancy map at run time and goes around the track bed, so say so rather than imply this is it.

  // --- dock and inspection points ------------------------------------------------------------------
  drawRobotStance(ctx, toPx, s, r.dock.position_xyz_m, r.dock.yaw_deg, r, '#c678dd', 'dock');
  for (const wp of r.waypoints) {
    drawRobotStance(ctx, toPx, s, wp.position_xyz_m, wp.yaw_deg, r, col.fusion_track || '#4aa3f0', wp.id);
  }

  // --- the robot's live pose, when there is one ----------------------------------------------------
  const live = S.robot && S.robot.pose;
  if (live) {
    drawRobotStance(ctx, toPx, s, live.position_xyz_m, live.yaw_deg, r, '#4ade80', '现在');
  }

  // --- scale bar, so distances on the map are readable ---------------------------------------------
  ctx.save();
  const x0 = 14, y0 = canvas.height - 18;
  ctx.strokeStyle = '#64748b'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x0 + s, y0); ctx.stroke();
  ctx.fillStyle = '#94a3b8'; ctx.font = '11px ui-monospace, monospace';
  ctx.fillText('1 m', x0 + s + 6, y0 + 4);
  ctx.restore();
}

// One stance: the body footprint swept to its heading, the arrive tolerance, and where it looks.
function drawRobotStance(ctx, toPx, s, pos, yawDeg, r, colour, name) {
  const [x, y] = toPx(pos[0], pos[1]);
  const yaw = yawDeg * Math.PI / 180;
  ctx.save();
  // Arrive tolerance: the radius within which the gait is considered to have got there.
  ctx.strokeStyle = colour; ctx.globalAlpha = 0.35; ctx.setLineDash([3, 3]); ctx.lineWidth = 1;
  ctx.beginPath(); ctx.arc(x, y, r.mission.arrive_tolerance_m * s, 0, 7); ctx.stroke();
  ctx.setLineDash([]); ctx.globalAlpha = 1;
  // Body footprint, rotated to the heading.
  const [bx, by] = r.body_size_xyz_m;
  ctx.translate(x, y); ctx.rotate(-yaw);
  ctx.strokeStyle = colour; ctx.globalAlpha = 0.6; ctx.lineWidth = 1.2;
  ctx.strokeRect(-bx / 2 * s, -by / 2 * s, bx * s, by * s);
  ctx.globalAlpha = 1;
  // Where it looks: the heading the waypoint asked for.
  ctx.strokeStyle = colour; ctx.fillStyle = colour; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(30, 0); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(38, 0); ctx.lineTo(28, -5); ctx.lineTo(28, 5); ctx.closePath(); ctx.fill();
  ctx.restore();
  ctx.save();
  ctx.fillStyle = colour; ctx.beginPath(); ctx.arc(x, y, 4, 0, 7); ctx.fill();
  label(ctx, x + 9, y - 9, name, { fg: colour, border: colour });
  ctx.restore();
}

// ---------------------------------------------------------------- side panels
function renderRobotViews() {
  const host = $('robot-views');
  const r = robotCfg();
  if (!host) return;
  if (!r || !r.ptz.enabled) {
    host.innerHTML = '<div class="hint pad">云台未启用</div>';
    return;
  }
  const shots = (S.robot && S.robot.captures) || {};
  host.innerHTML = ROBOT_VIEWS.map(([key, title]) => {
    const got = shots[key];
    const res = key === 'ptz_rgb' ? r.ptz.rgb.resolution : r.ptz.thermal.resolution;
    const body = got && got.jpeg_b64
      ? `<img src="data:image/jpeg;base64,${got.jpeg_b64}" alt="${esc(title)}">`
      : `<div class="robot-view-empty">
           <div>尚未接入</div>
           <div class="hint">任务还不是 live epoch 的采集阶段；现在图像由
             <code>wip/explore/run_mission.py</code> 直接写盘</div>
         </div>`;
    const where = got && got.waypoint_id ? ` · ${esc(got.waypoint_id)}` : '';
    return `<figure class="robot-view">
      <figcaption>${esc(title)} <span class="hint">${res[0]}×${res[1]}${where}</span></figcaption>
      ${body}
    </figure>`;
  }).join('');
}

function renderRobotMission() {
  const t = $('robot-mission');
  const r = robotCfg();
  if (!t) return;
  if (!r) { t.innerHTML = '<tr><td class="hint">机器狗未启用</td></tr>'; return; }
  const m = S.robot && S.robot.mission;
  const rows = [
    ['派出条件', { on_alert: '告警后自动派出', manual: '仅从界面派出', off: '不派出' }[r.mission.trigger] || r.mission.trigger],
    ['到达容差', `${r.mission.arrive_tolerance_m.toFixed(2)} m · ${r.mission.arrive_yaw_tolerance_deg.toFixed(0)}°`],
    ['拍照前静止', `${r.mission.settle_s.toFixed(1)} s`],
    ['寻路', r.mission.route_planning ? '开（按占据栅格 A*，绕开轨道）' : '关（直线奔向目标）'],
    ['巡检点', r.waypoints.map(w => w.id).join('、') || '无'],
  ];
  if (m) {
    rows.push(['当前阶段', m.phase || '—']);
    for (const c of m.captures || []) {
      rows.push([`${c.waypoint_id} 位置误差`, `${c.error.position_m.toFixed(3)} m · 偏航 ${c.error.yaw_deg.toFixed(1)}°`]);
    }
  } else {
    rows.push(['实时状态', '<span class="hint">未接入：任务尚不是 live epoch 的采集阶段</span>']);
  }
  t.innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${v}</td></tr>`).join('');
}

function renderRobotPayload() {
  const t = $('robot-payload');
  const r = robotCfg();
  if (!t) return;
  if (!r || !r.ptz.enabled) { t.innerHTML = '<tr><td class="hint">云台未启用</td></tr>'; return; }
  const p = r.ptz;
  const th = p.thermal.fov_deg;
  const rows = [
    ['RGB', `${p.rgb.resolution[0]}×${p.rgb.resolution[1]} · 水平视场 ${p.rgb.hfov_deg}° @1×`],
    ['热像', `${p.thermal.resolution[0]}×${p.thermal.resolution[1]}${th ? ` · ${th[0]}°×${th[1]}°` : ''}`],
    ['变焦范围', `${p.zoom_range[0]}× – ${p.zoom_range[1]}×`],
    ['安装点', `机体系 (${p.mount_xyz_m.map(v => v.toFixed(2)).join(', ')}) m`],
  ];
  for (const w of r.waypoints) {
    rows.push([`${w.id} 云台`, `俯 ${w.ptz.tilt_deg}° · ${w.ptz.zoom}× → 视场 ${(p.rgb.hfov_deg / w.ptz.zoom).toFixed(1)}°`]);
  }
  t.innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${v}</td></tr>`).join('');
}

function renderRobot() {
  const r = robotCfg();
  const hint = $('robot-plan-hint');
  if (hint) {
    hint.textContent = !r ? ''
      : r.mission.route_planning
        ? '虚线为计划顺序；实际路径在运行时按占据栅格规划，会绕开轨道'
        : '虚线为直线路径（未启用寻路）';
  }
  drawRobotMap();
  renderRobotViews();
  renderRobotMission();
  renderRobotPayload();
}
