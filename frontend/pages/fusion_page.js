// 融合: the fused cloud with its colour modes and layers, the evidence behind each alert, the level of every axle end and
// how long fusion takes. Everything is relayed from fusion/ through the gateway.
'use strict';

const LAYER_ITEMS = [
  ['lidar_accum', '融合点云'], ['lidar_scan', '当前扫描'], ['fusion_bbox', '小车跟踪框'], ['fusion_track', '其他目标'],
  ['thermal_hotspots', '过热标记'], ['sound_markers', '异响标记'], ['sensor_markers', '仪器位置'], ['removed_bg', '去掉的静态背景'],
  ['lidar_fov', 'LiDAR 视场'], ['rgb_frustum_outlines', '相机视场'], ['thermal_frustum_outlines', '热像视场'], ['coverage', 'LiDAR 盲区'],
];
// Why a layer has nothing to draw in this pass, or null.
function layerMissing(k) {
  if (k === 'thermal_hotspots' || k === 'thermal_frustum_outlines') return S.thermalLive ? null : '没有热像';
  if (k === 'sound_markers') return S.fusion && S.fusion.acoustic_coverage ? null : '没有声音';
  if (k === 'removed_bg') return S.cfg.fusion && S.cfg.fusion.background_pass ? null : '没有配置空轨基准';
  return null;
}
function layerMenuHtml() {
  const L = S.layers;
  const item = (act, name, on, why) => `<button data-act="${act}" class="${on ? 'on' : ''}" ${why ? 'disabled' : ''}>` +
    `${esc(name)}${why ? `<span class="dim">，${why}</span>` : ''}</button>`;
  return LAYER_ITEMS.map(([k, name]) => { const why = layerMissing(k); return item(`layer:${k}`, name, !why && L[k].on, why); }).join('') +
    (L.lidar_scan.on ? `<hr><div class="in">${segHtml('scancolour', SCAN_MODES, L.lidar_scan.colorMode)}${budgetControlHtml()}</div>` : '') +
    '<hr><p>相机画面贴到视锥上</p>' +
    instruments('rgb').map(i => item(`plane:${i.id}`, Labels.instrumentLabel(i), L.rgb_cameras[i.id].on, null)).join('');
}
ACTIONS.layer = k => {
  const on = !S.layers[k].on;
  FusionLogic.setLayerEnabled(S.layers, k, on);
  if (k === 'removed_bg') {
    if (!on) { S.removedBg = {}; S.dec.bg = {}; }
    postDisplay({ removed_bg: on });
  }
  syncSubscriptions(); schedule('stage', 'page');
};
ACTIONS.plane = id => {
  FusionLogic.setRgbLayerEnabled(S.layers, id, !S.layers.rgb_cameras[id].on);
  syncSubscriptions(); schedule('stage', 'page');
};
ACTIONS.scancolour = m => { FusionLogic.setLidarColorMode(S.layers, m); schedule('stage', 'page'); };

function evidenceCard(f) {
  const n = f.note, what = Findings.isSound(f) ? `换算到 1 m 处${known(n.blocks) ? `，用了 ${n.blocks} 段声音` : ''}`
    : `比车体高 ${fmt(n.rise, 1)} °C，${fmtInt(n.voxels)} 个体素`;
  return `<div class="evc ${S.focus && S.focus.key === f.key ? 'on' : ''}">` +
    `<button data-act="see:${esc(f.key)}" title="在点云里看"><span class="dim">${esc(findingName(f))}</span>${measureHtml(f)}</button>` +
    `${gaugeHtml(f)}<p>${what}</p><p class="dim">可能的部件：${esc(candidatesText(f))}</p>` +
    `<p class="dim">分数 ${fmt(f.score, 2)}，是超过阈值的程度，不是概率</p>${streamChips(f.streams)}</div>`;
}
function evidenceHtml() {
  const list = Findings.fromFusion(S.fusion);
  return `<div class="dh"><b>异常</b><span class="r dim">${list.length} 处</span></div>` +
    (list.map(evidenceCard).join('') || `<p class="dim nf">${noFindingText()}</p>`);
}
function axleEndsHtml() {
  // Fusion reports a quieter end as the lowest level it measures, which is the lower end of the display range.
  const lo = S.disp.acoustic_range_db[0], level = v => (!known(v) ? '没听到' : v <= lo ? `低于 ${lo}` : `${fmt(v, 1)} dB`);
  const ends = Findings.axleEnds(S.fusion), limit = limitOf('abnormal_sound'), at = v => Findings.percent(v, S.disp.acoustic_range_db).toFixed(1);
  if (!ends.length) return '<div class="dh"><b>轴端声级</b></div><p class="dim">还没有听到</p>';
  const row = e => `<div class="en"><span>${esc(Labels.locationLabel(e.name))}</span><span class="br">` +
    `<i class="${known(limit) && e.level > limit ? 'bad' : ''}" style="width:${known(e.level) ? at(e.level) : 0}%"></i>` +
    `${known(limit) ? `<em style="left:${at(limit)}%"></em>` : ''}</span><b>${level(e.level)}</b></div>`;
  return `<div class="dh"><b>轴端声级</b><span class="r dim">听到 ${ends.filter(e => known(e.level)).length} / ${ends.length} 个</span></div>` +
    ends.map(row).join('') + (known(limit) ? `<p class="dim">竖线是阈值 ${fmt(limit, 1)} dB</p>` : '');
}
function cartHtml() {
  const f = S.fusion, d = (S.cloud && S.cloud.dimensions) || (f && f.bbox_portal);
  return '<div class="dh"><b>小车</b></div>' + kvHtml([
    ['长 × 宽 × 高', d && known(d.length_m) ? `${fmt(d.length_m, 2)} × ${fmt(d.width_m, 2)} × ${fmt(d.height_m, 2)} m` : '—'],
    ['其他目标', f && f.tracks ? `${f.tracks.filter(t => !t.is_cart).length} 个` : '—'],
    ['空轨基准', esc((S.cfg.fusion && S.cfg.fusion.background_pass) || '没有配置')]]);
}
function renderFusion() {
  if (renderNoPass()) return;
  put($('fusion-modes'), segHtml('mode', CLOUD_MODES, S.layers.lidar_accum.colorMode) + segHtml('orbit', orbitChoices(), S.preset));
  const menu = $('fusion-layers');
  putMenus(menu, menuHtml('layers', '图层', layerMenuHtml()));
  if (menu.bound !== menu.shownHtml) { menu.bound = menu.shownHtml; bindBudgetControl(menu); }
  put($('fusion-evidence'), evidenceHtml());
  put($('fusion-ends'), axleEndsHtml());
  put($('fusion-cart'), cartHtml());
  put($('fusion-charts'), ['proc', 'latency', 'voxels', 'speed'].map(chartHtml).join(''));
  renderCharts($('fusion-charts'));
}
