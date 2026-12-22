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

// Display name per payload channel. The heads themselves come from configuration
// (`S.cfg.robot.ptz.streams`, built by backend/client_config.py `_ptz_streams`), so adding a third one
// needs no change here; a channel with no label shows its own name. The pair used to be a literal
// [['ptz_rgb', 'RGB'], ['ptz_thermal', '热像']] with the resolution picked by `key === 'ptz_rgb' ? ...`,
// so a disabled head still drew a tile and a third would have drawn none (2026-12-20).
const PTZ_CHANNEL_LABEL = { rgb: 'RGB', thermal: '热像' };

// The payload heads to draw a tile for, in configuration order.
function ptzStreams() {
  const r = robotCfg();
  if (!r || !r.ptz || !r.ptz.enabled) return [];
  const streams = r.ptz.streams;
  if (!Array.isArray(streams)) return [];
  return streams.filter(s => s && s.stream);
}

function robotCfg() {
  return (S.cfg && S.cfg.robot) || null;
}

// The live mission, published inside the session status while the robot is out. Absent or inactive
// between dispatches, which is not an error: the robot sits at its dock until someone sends it.
function robotLive() {
  const m = S.status && S.status.mission;
  return m && m.active ? m : null;
}

// Payload frames arrive as ordinary frame events, kept by the gateway like any other camera's latest frame:
// photographs on ptz_rgb / ptz_thermal, pictures of the walk on ptz_rgb_live / ptz_thermal_live.
function robotShot(stream) {
  return (S.robotFrames && S.robotFrames[stream]) || null;
}

// Whether this dispatch will be written to disk.
//
// Dispatched DURING a pass the mission records into that pass, so the pass's own choice governs and
// this page must not claim otherwise: the box is disabled and shows what the pass decided. Dispatched
// from idle or after a completed pass the mission opens a recording of its own, and the box decides.
function missionWillSave() {
  const st = S.status && S.status.state;
  if (st === 'running' || st === 'mission') return !!(S.status && S.status.saving);
  return !!($('mission-save') && $('mission-save').checked);
}

// Dispatch the robot from the interface. The simulator still never dispatches on its own alert: the
// decision is made outside it, by whoever acts on the alert (the user's architecture, 2026-12-18).
// Since 2026-12-21 the gateway's inspection orchestrator asks the decision seat once the window is sealed
// (backend/inspection_host.py); this button is the operator answering that seat, checked like any answer.
function dispatchRobot(save) {
  send('mission', { save: !!save });
}

// ---------------------------------------------------------------- floor map
// Portal frame: +X along the track (the cart's direction of travel), +Y left, metres. Drawn with +X to
// the right and +Y UP, which is the overhead convention the waypoint picker and the layout export use.
// The measured rig geometry /api/config carries (backend/client_config.py `_portal_geometry`). Returns
// null when it is absent, and the map then says so: the fallbacks these replace ([-1.3, 1.3] for the
// usable rail, 0.914 for the cart width) were measured numbers written into the viewer, so a map drawn
// from them looked exactly like one drawn from the real survey while being a guess (2026-12-20).
function portalGeometry() {
  const p = S.cfg && S.cfg.portal;
  if (!p || !Array.isArray(p.usable_rail_x) || p.usable_rail_x.length !== 2) return null;
  if (!Number.isFinite(p.cart_width_y)) return null;
  return p;
}

function robotMapTransform(canvas, r, railX) {
  const pts = [r.dock.position_xyz_m, ...r.waypoints.map(w => w.position_xyz_m)];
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
    label(ctx, 16, 28, '机器狗未启用（config/platforms/robot.yaml robot.enabled: false）', { fg: '#94a3b8' });
    return;
  }
  const portal = portalGeometry();
  if (!portal) {
    label(ctx, 16, 28, '没有收到轨道几何（/api/config portal）；不画猜测的平面图', { fg: '#94a3b8' });
    return;
  }
  const railX = portal.usable_rail_x;
  const { s, toPx } = robotMapTransform(canvas, r, railX);
  const col = S.disp.colors;

  // --- the track: the thing being inspected -------------------------------------------------------
  const halfW = portal.cart_width_y / 2;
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
  const live = robotLive();
  if (live && live.position_xyz_m) {
    drawRobotStance(ctx, toPx, s, live.position_xyz_m, live.yaw_deg, r, '#4ade80',
                    live.phase || '现在');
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
// The tiles, built once and then updated in place. Rewriting host.innerHTML every render replaced each
// <img> with a new element, and a new element decodes its data: URL from scratch: the picture blinked out
// and back on every status event while the robot was out (2026-12-20). The caption is cheap to rewrite;
// the image element is not, so only its src changes, and only when the frame changes.
const robotTiles = new Map();                     // stream -> { figure, caption, img, empty, key }

// What to draw a tile for: every head's photographs, and above them, while the robot is out, what each head sees now.
// Two streams, so the walk never replaces the photograph of the point it has just left.
function robotTileSpecs() {
  const heads = ptzStreams().map(s => ({ ...s, title: PTZ_CHANNEL_LABEL[s.channel] || s.channel || s.stream }));
  const live = robotLive()
    ? heads.filter(s => s.live_stream).map(s => ({ ...s, stream: s.live_stream, title: `${s.title} 实时`, live: true })) : [];
  return [...live, ...heads.map(s => ({ ...s, title: live.length ? `${s.title} 照片` : s.title }))];
}

function buildRobotTile(title, live) {
  const figure = document.createElement('figure');
  figure.className = live ? 'robot-view live' : 'robot-view';
  const caption = document.createElement('figcaption');
  const img = document.createElement('img');
  img.alt = title;
  img.hidden = true;
  const empty = document.createElement('div');
  empty.className = 'robot-view-empty';
  empty.innerHTML = '<div>尚无图像</div>'
    + `<div class="hint">${live ? '正在等第一帧' : '机器狗派出并走到巡检点后，这里显示它拍的那一帧'}</div>`;
  figure.append(caption, img, empty);
  return { figure, caption, img, empty, key: null };
}

function renderRobotViews() {
  const host = $('robot-views');
  if (!host) return;
  const streams = robotTileSpecs();
  host.classList.toggle('live', streams.some(s => s.live));
  if (!streams.length) {
    robotTiles.clear();
    host.innerHTML = '<div class="hint pad">云台未启用</div>';
    return;
  }
  const wanted = streams.map(s => s.stream);
  // Drop tiles for heads this configuration no longer declares (a source switch can change them).
  for (const stream of [...robotTiles.keys()]) {
    if (!wanted.includes(stream)) { robotTiles.get(stream).figure.remove(); robotTiles.delete(stream); }
  }
  if (host.firstElementChild && !host.firstElementChild.classList.contains('robot-view')) host.innerHTML = '';
  for (const [i, s] of streams.entries()) {
    let tile = robotTiles.get(s.stream);
    if (!tile) { tile = buildRobotTile(s.title, s.live); robotTiles.set(s.stream, tile); }
    // In the order of `streams`: the live tiles come and go above the photographs. Moved only when out of place.
    if (host.children[i] !== tile.figure) host.insertBefore(tile.figure, host.children[i] || null);
    const got = robotShot(s.stream);
    // `waypoint_id` and `saved` are top-level fields of the frame payload: the gateway spreads the live
    // channel's entry into it (backend/state.py _build_frame_payload). This read got.entry.waypoint_id
    // until 2026-12-20 -- an object the payload never has -- so the caption never named the inspection
    // point and never warned that a dispatch was not being written to disk.
    const where = got && got.waypoint_id ? ` · ${esc(got.waypoint_id)}${got.saved ? '' : ' · 未保存'}` : '';
    // The frame's own resolution when it carries one, else what the head is configured for. A live picture is a
    // reduced copy of no record, so it claims no size.
    const res = s.live ? [] : (got && got.resolution) || s.resolution || [];
    const size = res.length === 2 ? `${res[0]}×${res[1]}` : '';
    tile.caption.innerHTML = `${esc(s.title)} <span class="hint">${size}${where}</span>`;
    const key = got && got.jpeg_b64 ? `${got.waypoint_id || got.seq}:${got.jpeg_b64.length}:${got.jpeg_b64.slice(0, 24)}` : null;
    if (key !== tile.key) {
      tile.key = key;
      if (key) tile.img.src = 'data:image/jpeg;base64,' + got.jpeg_b64;
      else tile.img.removeAttribute('src');
    }
    tile.img.hidden = !key;
    tile.empty.hidden = Boolean(key);
  }
}

function renderRobotMission() {
  const t = $('robot-mission');
  const r = robotCfg();
  if (!t) return;
  if (!r) { t.innerHTML = '<tr><td class="hint">机器狗未启用</td></tr>'; return; }
  const m = robotLive();
  const rows = [
    ['派出条件', { on_alert: '告警后自动派出', agent: '由 Agent 决定（失败时由规则）', manual: '仅从界面派出', off: '不派出' }[r.mission.trigger] || r.mission.trigger],
    ['到达容差', `${r.mission.arrive_tolerance_m.toFixed(2)} m · ${r.mission.arrive_yaw_tolerance_deg.toFixed(0)}°`],
    ['拍照前静止', `${r.mission.settle_s.toFixed(1)} s`],
    ['寻路', r.mission.route_planning ? '开（按占据栅格 A*，绕开轨道）' : '关（直线奔向目标）'],
    ['巡检点', r.waypoints.map(w => w.id).join('、') || '无'],
  ];
  if (m) {
    rows.push(['当前阶段', esc(m.phase || '—') + (m.waypoint ? ` · ${esc(m.waypoint)}` : '')]);
    rows.push(['本次派出', m.saved ? '保存到 runs/' : '整趟不保存，只留照片']);
    for (const [wp, outcome] of Object.entries(m.outcomes || {})) {
      rows.push([`${esc(wp)} 结果`, esc(outcome)]);
    }
    if (m.failure) rows.push(['失败', `<span class="err">${esc(m.failure)}</span>`]);
  } else {
    rows.push(['实时状态', '<span class="hint">机器狗在 dock；用上面的按钮派出</span>']);
  }
  t.innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${v}</td></tr>`).join('');
}

function renderRobotPayload() {
  const t = $('robot-payload');
  const r = robotCfg();
  if (!t) return;
  if (!r || !r.ptz.enabled) { t.innerHTML = '<tr><td class="hint">云台未启用</td></tr>'; return; }
  const p = r.ptz;
  // One row per configured head, from the same list the tiles are drawn from. The head blocks
  // (p.rgb / p.thermal) still supply each one's optics: /api/config is a published interface and keeps
  // those keys, but which heads exist is no longer this page's assumption.
  const rows = ptzStreams().map(s => {
    const head = p[s.channel] || {};
    const res = head.resolution || s.resolution || [];
    const size = res.length === 2 ? `${res[0]}×${res[1]}` : '—';
    let optics = '';
    if (Number.isFinite(head.hfov_deg)) optics = ` · 水平视场 ${head.hfov_deg}° @1×`;
    else if (Array.isArray(head.fov_deg) && head.fov_deg.length === 2) optics = ` · ${head.fov_deg[0]}°×${head.fov_deg[1]}°`;
    return [PTZ_CHANNEL_LABEL[s.channel] || s.channel, `${size}${optics}`];
  });
  rows.push(['变焦范围', `${p.zoom_range[0]}× – ${p.zoom_range[1]}×`]);
  rows.push(['安装点', `机体系 (${p.mount_xyz_m.map(v => v.toFixed(2)).join(', ')}) m`]);
  // Zoom divides the field of view, so the resulting one is quoted for the head that states an hfov.
  const zoomed = p.rgb && Number.isFinite(p.rgb.hfov_deg) ? p.rgb.hfov_deg : null;
  for (const w of r.waypoints) {
    const fov = zoomed === null ? '' : ` → 视场 ${(zoomed / w.ptz.zoom).toFixed(1)}°`;
    rows.push([`${w.id} 云台`, `俯 ${w.ptz.tilt_deg}° · ${w.ptz.zoom}×${fov}`]);
  }
  t.innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${v}</td></tr>`).join('');
}

let missionBound = false;

function renderRobot() {
  const r = robotCfg();
  const btn = $('btn-mission');
  if (btn && !missionBound) {
    missionBound = true;
    btn.onclick = () => dispatchRobot(missionWillSave());
  }
  if (btn) {
    const live = robotLive();
    const st = S.status && S.status.state;
    // A mission runs on the session's timeline during or after a pass. Dispatching DURING one is what
    // the demonstration does (the alert arrives while the cart is still passing, and every instrument
    // keeps recording through the mission), so 'running' is offered too. Live only: a recorded pass has
    // no robot to send.
    // The robot's articulation gets its physics tensor views from timeline.play(); dispatched before
    // the timeline has ever run it fails with "physics tensor entity is not valid" (measured
    // 2026-12-18). The session reports when that is behind it, so idle offers no button to fail on.
    const played = !!(S.status && S.status.mission_ready);
    const ready = !!r && !live && !isReplay() && S.conn && played
      && ['idle', 'completed', 'running'].includes(st);
    btn.disabled = !ready || S.pending;
    btn.textContent = live ? '机器狗执行中…' : '派出机器狗';
    // The switch is `enabled` in config/platforms/robot.yaml. This named config/env/robot.yaml until
    // 2026-12-20 -- an overlay that has re-stated the shipped `enabled: true` since 2026-12-18 and so
    // turns nothing on; a reader who followed it would find the value already set and be none the wiser.
    btn.title = !r ? '机器狗未启用（config/platforms/robot.yaml 的 enabled）'
      : isReplay() ? '回放没有机器狗；切换到实时'
      : live ? '一次只能派出一个任务'
      : !played ? '先跑一趟过车：机器狗的物理视图由时间轴播放时建立'
      : ready ? '走到巡检点、拍照、返回 dock（九路仪器全程继续录制）' : '需要实时连接';
  }
  const box = $('mission-save');
  if (box) {
    const st = S.status && S.status.state;
    const inPass = st === 'running' || st === 'mission';
    box.disabled = inPass || S.pending || !S.conn || isReplay();
    if (inPass && document.activeElement !== box) box.checked = !!(S.status && S.status.saving);
    const lbl = box.closest('label');
    if (lbl) lbl.title = inPass
      ? '任务记录进当前过车，是否写盘由该次过车决定（顶部「保存本次」）'
      : '勾选后本次派出写入 runs/<pass>/robot/；不勾只看不写盘';
  }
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
