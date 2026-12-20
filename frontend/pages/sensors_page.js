// Sensors page: grid of all instruments, and one instrument full screen with its properties and readout.
'use strict';
// ---------------------------------------------------------------- sensors page (grid + overview, or one sensor in focus)
const REASON_LABEL = [
  [/not on the live channel/i, '实时通道里没有这一路（这一模态还没有采集代码）'],
  [/not recorded/i, '本录制不包含这一路'],
  [/no capture code/i, '这一模态还没有采集代码'],
];
function reasonLabel(r) {
  if (!r) return '';
  for (const [re, zh] of REASON_LABEL) if (re.test(r)) return zh;
  return r;
}
function sensorStateText(id) {
  const h = health(id);
  if (!isReplay() && !S.conn) return ['off', '仿真未连接'];
  if (h && h.state === 'not captured') return ['off', '未采集'];
  return devState(id);
}
const pcViews = {};
function pcView(key, canvasEl, opts) {
  let v = pcViews[key];
  if (!v || v.c !== canvasEl) v = pcViews[key] = new PointCloudView(canvasEl, opts || { yaw: -2.3, pitch: 0.55, dist: 3.4, target: [0, 0, 0.15], gridExtent: 1.5, gridStep: 0.5 });
  const w = canvasEl.clientWidth, h = canvasEl.clientHeight;
  if (w && h && (canvasEl.width !== w || canvasEl.height !== h)) { canvasEl.width = w; canvasEl.height = h; }
  return v;
}
// Per-point colours of a raw scan for a colour mode (display only; ranges / intensities are the gateway's values).
function scanColours(dec, mode, id) {
  const n = dec.xyz.length / 3;
  if (mode === 'device' || (!dec.range && mode === 'range') || (!dec.intensity && mode === 'intensity')) return null;
  const out = new Uint8Array(n * 3);
  const [lo, hi] = mode === 'range' ? S.disp.range_color_m : S.disp.intensity_color_range;
  // The ramps answer with the [r, g, b] triple directly. This built the CSS string and parsed it back
  // with a regular expression, once per point of every scan, until 2026-12-20.
  const ramp = mode === 'range' ? Projection.rangeToRgb : Projection.intensityToRgb;
  const values = mode === 'range' ? dec.range : dec.intensity;
  // A point whose range or intensity is not finite has no colour of its own; it keeps the device
  // colour the layer is drawn in rather than the black a NaN written into a Uint8Array turns into.
  const dim = Projection.hexToRgb(lidarHex(id));
  for (let i = 0; i < n; i++) {
    const rgb = ramp(values[i], lo, hi) || dim;
    out[3 * i] = rgb[0]; out[3 * i + 1] = rgb[1]; out[3 * i + 2] = rgb[2];
  }
  return out;
}
function drawLidarInto(view, id, mode = 'device') {
  view.layers.clear();
  const s = S.scans[id];
  if (s && s.xyz_b64) {
    const dec = decodedScan(id, s);
    view.setLayer(id, dec.xyz, Projection.hexToRgb(lidarHex(id)), S.disp ? scanColours(dec, mode, id) : null);
  }
  view.draw();
}
function currentFrame(id) {
  const f = S.instrumentFrames[id];
  return f && Acq.isCurrent(S, f) ? f : null;
}
function sampleLine(id) {
  const inst = instrument(id) || {};
  if (inst.type === 'lidar') {
    const s = S.scans[id];
    return s ? `${s.t_start.toFixed(2)}–${s.t_end.toFixed(2)} s · ${fmtInt(s.points)} 点（显示 ${fmtInt(s.shown)}）` : '无扫描';
  }
  const f = currentFrame(id);
  return f ? `#${f.seq} · ${fmt(f.sim_t, 3)} s · ${f.width}×${f.height}` : '无画面';
}
function setImage(img, id) {
  const f = currentFrame(id);
  const ok = Boolean(f && f.jpeg_b64);
  if (ok) { const src = 'data:image/jpeg;base64,' + f.jpeg_b64; if (img.src !== src) img.src = src; }
  img.hidden = !ok;
  return ok;
}

// grid mode ------------------------------------------------------------------------------------------------
function tileBodyHtml(id) {
  const inst = instrument(id) || {};
  const [cls] = sensorStateText(id);
  if (cls === 'off') return `<div class="tile-msg" data-msg="${esc(id)}"></div>`;
  if (inst.type === 'lidar') return `<canvas data-pc="${esc(id)}"></canvas>`;
  return `<img data-img="${esc(id)}" alt=""><div class="tile-msg" data-msg="${esc(id)}">等待画面…</div>`;
}
function renderSensors() {
  if (S.page !== 'sensors') return;
  const insts = instruments();
  const focus = S.selected && instrument(S.selected) && S.sensorFocus;
  $('sensor-grid').hidden = Boolean(focus);
  $('focus-view').hidden = !focus;
  $('focus-bar').hidden = !focus;
  if (focus) { renderFocus(); return; }
  const grid = $('sensor-grid');
  const sig = insts.map(i => `${i.id}:${sensorStateText(i.id)[0] === 'off'}`).join(',');
  if (grid.dataset.sig !== sig) {
    grid.dataset.sig = sig;
    grid.innerHTML = insts.map(i => `<div class="tile" data-tile="${esc(i.id)}" title="点击放大">` +
      `<div class="tile-head"><span class="dot" data-dot="${esc(i.id)}"></span><span class="tile-id">${esc(i.id)}</span>` +
      `<span class="tile-model">${esc(i.model || KIND_LABEL[i.type] || i.type)}</span><span class="tile-rate" data-rate="${esc(i.id)}"></span>` +
      `<span class="tile-expand">⤢</span></div>` +
      `<div class="tile-body">${tileBodyHtml(i.id)}</div><div class="tile-foot" data-foot="${esc(i.id)}"></div></div>`).join('');
    grid.querySelectorAll('[data-tile]').forEach(t => t.addEventListener('click', () => focusSensor(t.dataset.tile)));
  }
  for (const i of insts) {
    const [cls, stLabel] = sensorStateText(i.id);
    const h = health(i.id);
    grid.querySelector(`[data-dot="${i.id}"]`).className = `dot ${cls}`;
    grid.querySelector(`[data-rate="${i.id}"]`).textContent = h && h.state === 'ok' && h.rate_hz ? `${h.rate_hz.toFixed(1)} Hz` : stLabel;
    grid.querySelector(`[data-foot="${i.id}"]`).textContent = cls === 'off' ? (reasonLabel(h && h.reason) || stLabel) : sampleLine(i.id);
    const pc = grid.querySelector(`[data-pc="${i.id}"]`);
    if (pc) drawLidarInto(pcView(`tile:${i.id}`, pc), i.id);
    const img = grid.querySelector(`[data-img="${i.id}"]`);
    const msg = grid.querySelector(`[data-msg="${i.id}"]`);
    const ok = img ? setImage(img, i.id) : false;
    if (msg) { msg.hidden = ok; msg.textContent = cls === 'off' ? stLabel : '等待画面…'; }
  }
  renderOverviewPanel();
}
function renderOverviewPanel() {
  const insts = instruments();
  const rows = insts.map(i => {
    const [cls, stLabel] = sensorStateText(i.id);
    const h = health(i.id) || {};
    return `<tr class="row" data-row="${esc(i.id)}"><td><span class="dot ${cls}" style="display:inline-block;margin-right:6px"></span>${esc(i.id)}</td>` +
      `<td>${esc(stLabel)}</td><td>${h.state === 'ok' && h.rate_hz ? h.rate_hz.toFixed(1) : '—'}</td>` +
      `<td>${h.received ?? '—'} / ${h.missing ?? '—'}</td></tr>`;
  }).join('');
  const n = insts.filter(i => ['ok', 'idle'].includes(sensorStateText(i.id)[0])).length;
  $('prop-panel').innerHTML = `<div class="prop-title"><h2>传感器总览</h2></div>` +
    `<div class="prop-sub">${n} / ${insts.length} 路有数据 · 点击任一传感器放大查看</div>` +
    `<details class="prop" open><summary>状态</summary><div class="prop-body"><table class="overview">` +
    `<tr><th>传感器</th><th>状态</th><th>Hz</th><th>收到 / 缺失</th></tr>${rows}</table></div></details>` +
    `<details class="prop" open><summary>说明</summary><div class="prop-body hint" style="line-height:1.7">` +
    `Hz 为墙钟实测速率（仿真慢于实时时低于标称值）。缺失为序号间断，缺失数据不插值、不填充。` +
    `${FusionLogic.isThermalPlaceholder(S.cfg, S.meta) ? '<br>热像为合成数据，部件温度为占位值。' : ''}</div></details>`;
  $('prop-panel').querySelectorAll('[data-row]').forEach(r => r.addEventListener('click', () => focusSensor(r.dataset.row)));
}

// focus mode -----------------------------------------------------------------------------------------------
function focusSensor(id) {
  S.selected = id; S.sensorFocus = true; S.cursor = null;
  if (location.hash !== '#sensors') location.hash = '#sensors';
  syncSubscriptions(); schedule('sensors');
}
function unfocusSensor() { S.sensorFocus = false; S.cursor = null; schedule('sensors'); }
$('focus-back').addEventListener('click', unfocusSensor);
function renderFocus() {
  const id = S.selected, inst = instrument(id);
  const chips = $('focus-chips');
  const sig = instruments().map(i => i.id).join(',');
  if (chips.dataset.sig !== sig) {
    chips.dataset.sig = sig;
    chips.innerHTML = instruments().map(i => `<button class="focus-chip" data-chip="${esc(i.id)}"><span class="dot" data-cdot="${esc(i.id)}"></span>${esc(i.id)}</button>`).join('');
    chips.querySelectorAll('[data-chip]').forEach(c => c.addEventListener('click', () => focusSensor(c.dataset.chip)));
  }
  chips.querySelectorAll('[data-chip]').forEach(c => {
    c.classList.toggle('active', c.dataset.chip === id);
    c.querySelector('.dot').className = `dot ${sensorStateText(c.dataset.chip)[0]}`;
  });
  const view = $('focus-view'), pc = $('focus-pc'), img = $('focus-img'), msg = $('focus-msg');
  const [cls, stLabel] = sensorStateText(id);
  const h = health(id);
  view.classList.toggle('thermal', inst.type === 'thermal');
  const isLidar = inst.type === 'lidar';
  pc.hidden = !isLidar || cls === 'off';
  img.hidden = true;
  msg.hidden = true;
  if (cls === 'off') {
    msg.hidden = false; msg.textContent = `${stLabel}${h && h.reason ? `：${reasonLabel(h.reason)}` : ''}`;
  } else if (isLidar) {
    const v = pcView('focus', pc, { yaw: -2.3, pitch: 0.45, dist: 3.0, target: [0, 0, 0.15], gridExtent: 2.0, gridStep: 0.25 });
    drawLidarInto(v, id, S.focusScanMode || 'device');
    if (!S.scans[id]) { msg.hidden = false; msg.textContent = '本次采集还没有扫描'; }
  } else if (!setImage(img, id)) {
    msg.hidden = false; msg.textContent = '还没有画面';
  }
  // tools
  const tools = $('focus-tools');
  if (isLidar && cls !== 'off') {
    const m = S.focusScanMode || 'device';
    const seg = [['device', '按设备'], ['range', '按距离'], ['intensity', '按强度']]
      .map(([k, l]) => `<button data-fmode="${k}" class="${m === k ? 'active' : ''}">${l}</button>`).join('');
    tools.innerHTML = `<div class="seg">${seg}</div><span class="hint">拖动旋转 · 右键平移 · 滚轮缩放（传感器坐标系转到门架坐标）</span>`;
    tools.querySelectorAll('[data-fmode]').forEach(b => b.addEventListener('click', () => { S.focusScanMode = b.dataset.fmode; schedule('sensors'); }));
  } else if (inst.type === 'thermal' && cls !== 'off') {
    tools.innerHTML = '<span class="hint">移动鼠标读取表观温度（°C，辐射测温网格）</span>';
  } else {
    tools.innerHTML = '';
  }
  renderFocusLegend(inst);
  renderReadout();
  renderPropertyPanel(id);
}
function renderFocusLegend(inst) {
  const el = $('focus-legend');
  const f = currentFrame(inst.id);
  if (inst.type === 'thermal' && f && S.disp) {
    const rng = Array.isArray(f.range_c) ? f.range_c : S.disp.thermal.range_c;
    el.hidden = false;
    el.innerHTML = `预览色标（${esc(f.palette || S.disp.thermal.palette)}，固定范围）<div class="bar" style="background:${Projection.ironPaletteGradientCss(f.palette || S.disp.thermal.palette)}"></div>` +
      `<div class="ticks"><span>${(+rng[0]).toFixed(0)} °C</span><span>${(+rng[1]).toFixed(0)} °C</span></div>`;
  } else if (inst.type === 'lidar' && S.disp && (S.focusScanMode === 'range' || S.focusScanMode === 'intensity')) {
    const r = S.focusScanMode === 'range' ? S.disp.range_color_m : S.disp.intensity_color_range;
    el.hidden = false;
    el.innerHTML = `${S.focusScanMode === 'range' ? '距离' : '强度'}：${r[0]} – ${r[1]}${S.focusScanMode === 'range' ? ' m' : ''}`;
  } else el.hidden = true;
}
$('focus-view').addEventListener('mousemove', e => {
  const id = S.selected, img = $('focus-img'), f = currentFrame(id);
  if (!S.sensorFocus || !f || f.kind !== 'thermal' || !img.naturalWidth) return;
  const r = $('focus-view').getBoundingClientRect();
  const hit = FusionLogic.imageCursorToNorm(e.clientX - r.left, e.clientY - r.top, r.width, r.height, img.naturalWidth, img.naturalHeight);
  S.cursor = hit ? { id, ...hit, x: e.clientX - r.left, y: e.clientY - r.top } : null;
  renderReadout();
});
$('focus-view').addEventListener('mouseleave', () => { S.cursor = null; renderReadout(); });
function thermalStats(id) {
  const g = decodedGrid(id, currentFrame(id));
  if (!g) return null;
  let lo = Infinity, hi = -Infinity, n = 0, sum = 0;
  for (const v of g.data) if (Number.isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); sum += v; n++; }
  return n ? { lo, hi, mean: sum / n, valid: n / g.data.length, w: g.width, h: g.height } : null;
}
function renderReadout() {
  const el = $('focus-readout'), cross = $('focus-cross');
  const id = S.selected, f = currentFrame(id);
  if (!S.sensorFocus || !f || f.kind !== 'thermal') { el.hidden = true; cross.hidden = true; return; }
  el.hidden = false;
  if (!S.cursor || S.cursor.id !== id) { el.textContent = '移动鼠标读取温度'; cross.hidden = true; return; }
  const g = decodedGrid(id, f);
  const smp = g ? FusionLogic.sampleRadiometricGrid(g, S.cursor.normX, S.cursor.normY) : null;
  cross.hidden = false; cross.style.left = `${S.cursor.x}px`; cross.style.top = `${S.cursor.y}px`;
  el.textContent = !smp ? '无辐射测温网格' : !smp.valid ? `此处未测温 · 像素 (${S.cursor.pxX}, ${S.cursor.pxY})`
    : `${smp.tempC.toFixed(1)} °C（表观）· 像素 (${S.cursor.pxX}, ${S.cursor.pxY})`;
}

// property panel -------------------------------------------------------------------------------------------
function propSection(title, rows, open = true, extra = '') {
  const body = rows.length ? `<table class="kv mono">${rows.map(([k, v, c]) => `<tr><td>${esc(k)}</td><td class="${c || ''}">${esc(v)}</td></tr>`).join('')}</table>` : '';
  return `<details class="prop" ${open ? 'open' : ''} data-sec="${esc(title)}"><summary>${esc(title)}</summary><div class="prop-body">${body}${extra}</div></details>`;
}
function renderPropertyPanel(id) {
  const panel = $('prop-panel');
  const keepOpen = {};
  panel.querySelectorAll('details.prop').forEach(d => { keepOpen[d.dataset.sec] = d.open; });
  const inst = instrument(id) || {};
  const h = health(id) || {};
  const meta = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const [cls, stLabel] = sensorStateText(id);
  const status = [
    ['状态', stLabel, cls === 'ok' ? 'ok' : cls === 'warn' ? 'warn' : cls === 'err' ? 'err' : ''],
    ...(h.reason ? [['原因', reasonLabel(h.reason)]] : []),
    ['实测速率（墙钟）', h.rate_hz !== undefined && h.rate_hz !== null ? `${fmt(h.rate_hz, 2)} Hz` : '—'],
    ['标称速率（仿真时间）', fmt(h.nominal_hz ?? inst.nominal_hz, 1, ' Hz')],
    ['已收到 / 缺失', `${h.received ?? '—'} / ${h.missing ?? '—'}`],
    ['最后样本时间', fmt(h.last_sim_t, 3, ' s')],
    ['数据龄', fmt(h.age_s, 1, ' s'), h.age_s > ((S.cfg && S.cfg.stale_after_s) || 2) && h.state === 'ok' ? 'warn' : ''],
    ['传输延迟', h.latency_s === null || h.latency_s === undefined ? '—' : `${fmt(h.latency_s * 1000, 1)} ms`],
  ];
  const sample = [];
  let extra = '';
  if (inst.type === 'lidar') {
    const s = S.scans[id];
    if (s) sample.push(['扫描时间窗', `${s.t_start.toFixed(3)} – ${s.t_end.toFixed(3)} s`],
      ['点数（原始 / 显示）', `${fmtInt(s.points)} / ${fmtInt(s.shown)}（1:${s.stride}）`],
      ['距离范围', s.range_m ? `${s.range_m[0].toFixed(2)} – ${s.range_m[1].toFixed(2)} m` : '—'],
      ['强度范围', s.intensity ? `${s.intensity[0].toFixed(3)} – ${s.intensity[1].toFixed(3)}` : '—'],
      ['有回波的线数', String(s.rings ?? '—')], ['坐标系', s.frame || '—']);
    extra = budgetControlHtml();
  } else {
    const f = currentFrame(id);
    if (f) {
      sample.push(['帧号', `#${f.seq}`], ['采集时间（渲染状态）', fmt(f.sim_t, 4, ' s')], ['分辨率', `${f.width} × ${f.height}`]);
      if (f.render_latency_s !== undefined) sample.push(['渲染延迟（实测）', `${fmt(f.render_latency_s * 1000, 1)} ms`]);
      if (inst.type === 'rgb') sample.push(['曝光', f.exposure_s ? `${fmt(f.exposure_s * 1000, 2)} ms` : '0（理想）'], ['预览 JPEG', `${fmt((f.jpeg_bytes || 0) / 1024, 0)} KB`]);
      if (inst.type === 'thermal') {
        const st = thermalStats(id);
        sample.push(['编码', `${f.encoding || '—'} · ${fmt(f.kelvin_per_lsb, 3)} K/LSB`]);
        if (st) sample.push(['当前帧最低 / 平均 / 最高', `${st.lo.toFixed(1)} / ${st.mean.toFixed(1)} / ${st.hi.toFixed(1)} °C`],
          ['测温网格', `${st.w} × ${st.h} · 有效 ${(100 * st.valid).toFixed(0)}%`]);
      }
    }
  }
  const { origin, rpy } = mountPose(id);
  const calibSrc = { manifest: '录制 manifest', not_recorded: '未记录', config_baseline: '场景标定基线' }[inst.calibration_source] || inst.calibration_source || '—';
  const calib = [
    ['坐标系 frame_id', meta.frame_id || inst.frame || '—'], ['标定来源', calibSrc],
    ['安装位置 [x, y, z]', origin ? `[${origin.map(v => (+v).toFixed(3)).join(', ')}] m` : '—'],
    ['姿态 RPY', rpy ? `[${rpy.map(v => (+v).toFixed(1)).join(', ')}] °` : '—'],
  ];
  if (inst.bracket_offset_xyz) calib.push(['支架偏移', `[${inst.bracket_offset_xyz.join(', ')}] m`]);
  const spec = [['型号', inst.model || '—'], ['类型', KIND_LABEL[inst.type] || inst.type], ['安装位', `${inst.mount || '—'}${inst.side ? ' · ' + sideLabel(inst.side) : ''}`]];
  if (inst.fov_deg) spec.push(['视场', `${(+inst.fov_deg[0]).toFixed(1)}° × ${(+inst.fov_deg[1]).toFixed(1)}°`]);
  if (inst.resolution) spec.push(['分辨率', `${inst.resolution[0]} × ${inst.resolution[1]}`]);
  if (inst.type === 'lidar') spec.push(['线数 / 最近距离', `${meta.channels || inst.channels || '—'} 线 · ${fmt(meta.min_range_m ?? inst.min_range_m, 2, ' m')}`]);
  if (inst.purpose) spec.push(['用途', inst.purpose]);
  const intr = meta.intrinsics || inst.intrinsics;
  if (intr && intr.fx) spec.push(['内参 fx / fy', `${(+intr.fx).toFixed(1)} / ${(+intr.fy).toFixed(1)} px`]);
  const isPh = inst.type === 'thermal' && FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
  panel.innerHTML = `<div class="prop-title"><span class="dot ${cls}"></span><h2>${esc(id)}</h2><span class="state-pill ${cls === 'ok' ? 'ok' : cls === 'warn' ? 'warn' : cls === 'err' ? 'err' : ''}">${esc(stLabel)}</span></div>` +
    `<div class="prop-sub">${esc(inst.model || KIND_LABEL[inst.type] || '')}</div>` +
    (isPh ? '<div class="banner">合成热像：部件温度来自 config/sensors/temperatures.yaml 的占位值，待确认。</div>' : '') +
    propSection('状态与时序', status) + propSection('当前样本', sample.length ? sample : [['样本', sampleLine(id)]], true, extra) +
    propSection('标定与安装', calib) + propSection('型号规格', spec, false);
  panel.querySelectorAll('details.prop').forEach(d => { if (d.dataset.sec in keepOpen) d.open = keepOpen[d.dataset.sec]; });
  bindBudgetControl(panel);
}

// raw-scan display point budget (shared by the layer menu and the LiDAR property panel; display only) --------
function budgetCfg() { return S.disp && S.disp.scan_point_budget; }
function budgetControlHtml() {
  const b = budgetCfg();
  if (!b) return '';
  const cur = S.scanPointBudget ?? b.default;
  return `<div class="ctl">每圈显示点数 <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}">` +
    `<span class="mono" data-budget-val>${fmtInt(cur)}</span></div>` +
    `<div class="hint">只影响发给浏览器的抽稀显示；融合与录制始终用全部点。</div>`;
}
function bindBudgetControl(root) {
  root.querySelectorAll('[data-budget]').forEach(el => {
    el.addEventListener('input', e => {
      root.querySelectorAll('[data-budget-val]').forEach(v => { v.textContent = fmtInt(+e.target.value); });
    });
    el.addEventListener('change', e => {
      S.scanPointBudget = Math.round(+e.target.value);
      postDisplay({ max_points_per_scan: S.scanPointBudget });
    });
  });
}
