// Fusion page: view and colour modes, camera presets, layer menu, side panel (alerts, sensors, pass information).
'use strict';
// ---------------------------------------------------------------- toolbar, presets and layer menu
$('pip-expand').addEventListener('click', () => { S.viewMode = 'sim'; syncSubscriptions(); schedule('top', 'stage', 'side'); });
$('pip-close').addEventListener('click', () => { S.pipOn = false; syncSubscriptions(); schedule('stage'); });
document.querySelector('.pip-body').addEventListener('click', () => $('pip-expand').click());
$('view-mode').addEventListener('click', e => {
  const b = e.target.closest('[data-mode]'); if (!b) return;
  S.viewMode = b.dataset.mode;
  syncSubscriptions();
  schedule('top', 'stage', 'side');
});
$('colour-mode').addEventListener('click', e => {
  const b = e.target.closest('[data-cmode]'); if (!b || b.disabled) return;
  FusionLogic.setFusedColorMode(S.layers, b.dataset.cmode);
  schedule('stage', 'side');
});
function applyOrbitPreset(name) {
  const p = (S.disp && S.disp.orbit_presets || []).find(o => o.name === name);
  if (!p) return;
  const d2r = Math.PI / 180;
  S.orbit = { yaw: p.yaw_deg * d2r, pitch: p.pitch_deg * d2r, dist: p.dist_m, target: cartCentre() };
  S.preset = name; S.followCart = true; S.focus = null;
  schedule('stage', 'side');
}
function cartCentre() {
  const b = S.fusion && S.fusion.bbox_portal;
  const railZ = (S.cfg && S.cfg.portal && S.cfg.portal.rail_top_z) || 0;
  const h = (S.cfg && S.cfg.portal && S.cfg.portal.cart_height) || 0;
  return b && b.center ? [...b.center] : [0, 0, railZ + h / 2];
}
$('cam-presets').addEventListener('click', e => { const b = e.target.closest('[data-orbit]'); if (b) applyOrbitPreset(b.dataset.orbit); });

const LAYER_ITEMS = [
  ['lidar_accum', '融合点云', 'fusion_accum'],
  ['lidar_scan', '当前扫描（原始）', null],
  ['fusion_bbox', '跟踪框与速度', 'fusion_bbox'],
  ['fusion_track', '其它目标（非小车）', 'fusion_track'],
  ['thermal_hotspots', '热点标记', 'alerts'],
  ['sensor_markers', '传感器位置', null],
  ['removed_bg', '被去除的静态背景', 'removed_bg'],
];
const GEOM_ITEMS = [
  ['lidar_fov', 'LiDAR 视场'], ['rgb_frustum_outlines', 'RGB 视场'], ['thermal_frustum_outlines', '热像视场'], ['coverage', 'LiDAR 垂直盲区'],
];
$('btn-layers').addEventListener('click', e => {
  e.stopPropagation();
  const m = $('layer-menu');
  m.hidden = !m.hidden;
  if (!m.hidden) renderLayerMenu();
});
document.addEventListener('click', e => { if (!e.target.closest('.menu-wrap')) $('layer-menu').hidden = true; });
function layerAvailable(k) {
  if (k === 'thermal_hotspots' || k === 'thermal_frustum_outlines') return S.thermalLive ? null : '本过车无热像';
  if (k === 'removed_bg') return S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass ? null : '未配置空轨基准';
  return null;
}
function renderLayerMenu() {
  const L = S.layers;
  const row = (k, label, colour, on, why) =>
    `<label class="${why ? 'disabled' : ''}" title="${esc(why || '')}"><input type="checkbox" data-layer="${k}" ${on ? 'checked' : ''} ${why ? 'disabled' : ''}>` +
    `${colour ? `<span class="swatch" style="background:${colour}"></span>` : ''}${esc(label)}${why ? `<span class="hint">${esc(why)}</span>` : ''}</label>`;
  let html = '<h3>显示内容</h3>';
  for (const [k, label, ck] of LAYER_ITEMS) {
    const why = layerAvailable(k);
    html += row(k, label, ck && S.disp ? S.disp.colors[ck] : null, !why && L[k] && L[k].on, why);
    if (k === 'lidar_scan' && L.lidar_scan.on) {
      const m = L.lidar_scan.colorMode;
      html += `<div class="sub-seg"><div class="seg">${[['device', '按设备'], ['range', '按距离'], ['intensity', '按强度']]
        .map(([v, l]) => `<button data-scanmode="${v}" class="${m === v ? 'active' : ''}">${l}</button>`).join('')}</div></div>`;
      const b = budgetCfg();
      if (b) {
        const cur = S.scanPointBudget ?? b.default;
        html += `<div class="budget">每圈 <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}"><span class="mono" data-budget-val>${fmtInt(cur)}</span> 点</div>`;
      }
    }
  }
  const rgb = instruments('rgb');
  if (rgb.length) {
    html += '<h3>相机画面贴到视锥（仅 3D 融合）</h3>';
    for (const i of rgb) html += `<label><input type="checkbox" data-rgbcam="${esc(i.id)}" ${L.rgb_cameras[i.id] && L.rgb_cameras[i.id].on ? 'checked' : ''}>` +
      `<span class="mono">${esc(i.id)}</span></label>`;
  }
  if (!isReplay()) html += '<h3>实时仿真</h3>' + `<label><input type="checkbox" data-pip ${S.pipOn ? 'checked' : ''}>Isaac 演示画面小窗</label>`;
  html += '<h3>视场与盲区</h3>';
  for (const [k, label] of GEOM_ITEMS) html += row(k, label, null, L[k] && L[k].on, layerAvailable(k));
  html += '<p class="hint" style="padding:6px">图层只改变显示，不改变融合计算。</p>';
  $('layer-menu').innerHTML = html;
  bindBudgetControl($('layer-menu'));
  $('layer-menu').querySelectorAll('[data-scanmode]').forEach(b => b.addEventListener('click', e => {
    e.stopPropagation();
    FusionLogic.setLidarColorMode(S.layers, b.dataset.scanmode);
    renderLayerMenu(); schedule('stage');
  }));
}
$('layer-menu').addEventListener('change', e => {
  const t = e.target;
  if (t.dataset.layer) {
    FusionLogic.setLayerEnabled(S.layers, t.dataset.layer, t.checked);
    if (t.dataset.layer === 'lidar_scan') renderLayerMenu();
    if (t.dataset.layer === 'removed_bg') {
      if (!t.checked) { S.removedBg = {}; S.dec.bg = {}; }
      postDisplay({ removed_bg: t.checked });
    }
    syncSubscriptions();
  } else if (t.dataset.pip !== undefined) {
    S.pipOn = t.checked;
    syncSubscriptions();
  } else if (t.dataset.rgbcam) {
    FusionLogic.setRgbLayerEnabled(S.layers, t.dataset.rgbcam, t.checked);
    syncSubscriptions();
  }
  schedule('stage', 'side');
});

// ---------------------------------------------------------------- side panel (alerts, sensors, pass info)
function thermalInfo() {
  const dec = S.cloud && S.cloud.xyz_b64 ? decodedCloud(S.cloud) : null;
  return FusionLogic.fusedCloudThermalInfo(S.cloud, dec && dec.thermal);
}
function hotspotsNow() { return FusionLogic.activeThermalHotspots(S.fusion, S.cloud); }
function hotspotForDefect(d) {
  const m = /^axle_(\d+)_(left|right)$/.exec(d.location || '');
  const part = m ? `${d.component}_${m[1]}_${m[2]}` : null;
  return hotspotsNow().filter(h => h.part === part).sort((a, b) => b.t_peak_c - a.t_peak_c)[0] || null;
}
function focusHotspot(h, key) {
  if (!h || !Array.isArray(h.centroid_cart_m)) return;
  const dx = displacement();
  const c = [h.centroid_cart_m[0] + dx, h.centroid_cart_m[1], h.centroid_cart_m[2]];
  const side = c[1] >= 0 ? 1 : -1;
  S.orbit = { yaw: side * 1.25, pitch: 0.32, dist: 1.25, target: c };
  S.followCart = false; S.preset = null; S.focus = { key, part: h.part };
  schedule('stage', 'side');
}
function renderSide() {
  const f = S.fusion;
  const alert = f && f.alert;
  const defects = (alert && alert.defects) || [];
  const cnt = $('alert-count');
  cnt.textContent = String(defects.length);
  cnt.className = 'count' + (defects.length ? ' hot' : '');
  $('placeholder-tag').hidden = !FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
  const list = $('alert-list');
  if (!S.cfg || (S.cfg.fusion && !S.cfg.fusion.enabled)) {
    list.innerHTML = '<div class="alert-empty">网关未运行融合，无法给出告警。</div>';
  } else if (!f) {
    list.innerHTML = `<div class="alert-empty">${simState() === 'idle' ? '尚未开始过车。' : '等待融合结果…'}</div>`;
  } else if (!alert) {
    list.innerHTML = '<div class="alert-empty">融合决策层未启用（config/fusion/fusion.yaml decision.enabled）。</div>';
  } else if (!defects.length) {
    const ti = thermalInfo();
    list.innerHTML = S.thermalLive
      ? `<div class="alert-empty ok">✓ 未发现异常${ti.state === 'ok' ? `（已测温 ${(100 * ti.coverage).toFixed(0)}% 体素）` : ''}</div>`
      : '<div class="alert-empty">无告警。本过车没有热像数据，无法判断过热；声学尚未接入。</div>';
  } else {
    list.innerHTML = defects.map((d, i) => {
      const h = hotspotForDefect(d);
      const key = `${d.type}@${d.location}`;
      const pct = Math.round(100 * Math.max(0, Math.min(1, d.confidence)));
      const temp = h ? `峰值 ${fmt(h.t_peak_c, 1)} °C · 比车体参考高 ${fmt(h.delta_c, 1)} °C · ${h.n_voxels} 体素` : '对应热点不在当前显示中';
      return `<button class="alert-card ${S.focus && S.focus.key === key ? 'focus' : ''}" data-alert="${i}">` +
        `<div class="alert-title"><span>${esc(DEFECT_LABEL[d.type] || d.type)}</span><span class="alert-loc">${esc(locationLabel(d.location))}</span></div>` +
        `<div class="alert-meta">${esc(temp)}</div>` +
        `<div class="score" title="分数 = 簇温度超出阈值的幅度 / 满分温差，截断到 0–1。不是概率。"><span>分数</span><span class="track"><span class="fill" style="width:${pct}%"></span></span><span class="mono">${d.confidence.toFixed(2)}</span></div>` +
        `<div class="chips">${d.evidence.map(s => `<span class="chip">${esc(s)}</span>`).join('')}</div></button>`;
    }).join('');
    list.querySelectorAll('[data-alert]').forEach(b => b.addEventListener('click', () => {
      const d = defects[+b.dataset.alert];
      focusHotspot(hotspotForDefect(d), `${d.type}@${d.location}`);
    }));
  }
  const hs = hotspotsNow();
  $('hotspot-box').hidden = !hs.length;
  $('hotspot-count').textContent = String(hs.length);
  $('hotspot-list').innerHTML = hs.map(h =>
    `<div class="hotspot-row">#${h.id} ${esc(partLabel(h.part))} · ${fmt(h.t_peak_c, 1)} °C · Δ${fmt(h.delta_c, 1)} · ${h.n_voxels} 体素` +
    `${(h.part_candidates || []).length ? `<br>&nbsp;&nbsp;也可能：${esc(h.part_candidates.map(c => c.name).join(', '))}` : ''}</div>`).join('');

  // sensor mini grid
  const insts = instruments();
  const okCount = insts.filter(i => ['ok', 'idle'].includes(devState(i.id)[0])).length;
  $('sensor-summary').textContent = `${okCount} / ${insts.length} 路有数据`;
  $('sensor-mini').innerHTML = insts.map(i => {
    const [cls, label] = devState(i.id);
    const h = health(i.id);
    const extra = h && h.state === 'ok' && h.rate_hz ? ` · ${h.rate_hz.toFixed(1)} Hz` : '';
    return `<button class="mini" data-dev="${esc(i.id)}" title="${esc(h && h.reason || i.model || '')}">` +
      `<span class="mini-top"><span class="dot ${cls}"></span><span class="mini-id">${esc(i.id)}</span></span>` +
      `<span class="mini-state">${esc(label + extra)}</span></button>`;
  }).join('');
  $('sensor-mini').querySelectorAll('[data-dev]').forEach(b => b.addEventListener('click', () => openSensor(b.dataset.dev)));

  // pass info
  const ci = FusionLogic.fusedCloudColourInfo(S.cloud);
  const ti = thermalInfo();
  // replay: measured value in the manifest time_base; live: meta goes out before the warm-up probe, status carries it
  const rlMeta = S.meta && S.meta.time_base && S.meta.time_base.render_latency;
  const rl = rlMeta && rlMeta.writer_s !== undefined ? rlMeta : (S.status && S.status.render_latency);
  const rows = [
    ['过车', S.pass_id || '—'],
    ['数据来源', isReplay() ? `回放录制 ${S.cfg.replay_pass || ''}` : '实时仿真'],
    ['小车编号', alert ? alert.cart_id : '—'],
    ['空轨背景基准', (S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass) || '未配置（不去背景）'],
    ['RGB 着色覆盖', ci.state === 'ok' ? `${(100 * ci.coverage).toFixed(1)}%（${fmtInt(ci.coloured)} / ${fmtInt(ci.voxels)}）` : (ci.state === 'no_rgb' ? '无 RGB 数据' : '—')],
    ['热像测温覆盖', ti.state === 'ok' ? `${(100 * ti.coverage).toFixed(1)}%` : (S.thermalLive ? '等待' : '无热像数据')],
    ['渲染延迟（实测）', rl && rl.writer_s !== undefined ? `${fmt(rl.writer_s * 1000, 1)} ms` : '—'],
    ['融合延迟', f ? `${fmt(f.latency_ms, 0)} ms` : '—'],
  ];
  $('pass-info').innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(v)}</td></tr>`).join('');

  // colour mode buttons
  document.querySelectorAll('#colour-mode button').forEach(b => {
    b.classList.toggle('active', b.dataset.cmode === S.layers.lidar_accum.colorMode);
    b.disabled = b.dataset.cmode === 'thermal' && !S.thermalLive;
    b.title = b.disabled ? '本过车无热像数据' : '';
  });
  document.querySelectorAll('#cam-presets button').forEach(b => b.classList.toggle('active', b.dataset.orbit === S.preset));
  renderKpis();
}

function renderKpis() {
  const f = S.fusion;
  const d = (f && f.bbox_portal) || (S.cloud && S.cloud.dimensions);
  const set = (id, txt, na) => { const el = $(id); el.textContent = txt; el.className = 'mono' + (na ? ' na' : ''); };
  set('kpi-v', f && f.v_est !== null && f.v_est !== undefined ? `${f.v_est.toFixed(3)} m/s` : '—', !(f && f.v_est !== null));
  set('kpi-dims', d && d.length_m ? `${fmt(d.length_m, 2)}×${fmt(d.width_m, 2)}×${fmt(d.height_m, 2)} m` : '—', !(d && d.length_m));
  set('kpi-vox', f ? fmtInt(f.accumulated) : '—', !f);
  const thermalMode = S.layers.lidar_accum.colorMode === 'thermal';
  $('kpi-cov-label').textContent = thermalMode ? '测温覆盖' : '着色覆盖';
  const info = thermalMode ? thermalInfo() : FusionLogic.fusedCloudColourInfo(S.cloud);
  set('kpi-cov', info.state === 'ok' ? `${(100 * info.coverage).toFixed(1)}%` : '—', info.state !== 'ok');
  set('kpi-proc', f ? `${fmt(f.proc_ms, 0)} / ${fmt(f.budget_ms, 0)} ms` : '—', !f);
}
