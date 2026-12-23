// Fusion: the fused cloud with its colour modes and layers, the evidence behind each alert, the level of every axle end and
// how long fusion takes. Everything is relayed from fusion/ through the gateway.
'use strict';

const LAYER_ITEMS = [
  ['lidar_accum', 'Fused cloud'], ['lidar_scan', 'Current scan'], ['fusion_bbox', 'Cart tracking box'], ['fusion_track', 'Other objects'],
  ['thermal_hotspots', 'Overheat markers'], ['sound_markers', 'Sound markers'], ['sensor_markers', 'Instrument positions'], ['removed_bg', 'Removed static background'],
  ['lidar_fov', 'LiDAR field of view'], ['rgb_frustum_outlines', 'Camera field of view'], ['thermal_frustum_outlines', 'Thermal field of view'], ['coverage', 'LiDAR blind spots'],
];
// Why a layer has nothing to draw in this pass, or null.
function layerMissing(k) {
  if (k === 'thermal_hotspots' || k === 'thermal_frustum_outlines') return S.thermalLive ? null : 'no thermal';
  if (k === 'sound_markers') return S.fusion && S.fusion.acoustic_coverage ? null : 'no sound';
  if (k === 'removed_bg') return S.cfg.fusion && S.cfg.fusion.background_pass ? null : 'no empty-track baseline configured';
  return null;
}
function layerMenuHtml() {
  const L = S.layers;
  const item = (act, name, on, why) => `<button data-act="${act}" class="${on ? 'on' : ''}" ${why ? 'disabled' : ''}>` +
    `${esc(name)}${why ? `<span class="dim">, ${why}</span>` : ''}</button>`;
  return LAYER_ITEMS.map(([k, name]) => { const why = layerMissing(k); return item(`layer:${k}`, name, !why && L[k].on, why); }).join('') +
    (L.lidar_scan.on ? `<hr><div class="in">${segHtml('scancolour', SCAN_MODES, L.lidar_scan.colorMode)}${budgetControlHtml()}</div>` : '') +
    '<hr><p>Camera images on the frustums</p>' +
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
  const n = f.note, what = Findings.isSound(f) ? `Converted to 1 m${known(n.blocks) ? `, from ${n.blocks} sound blocks` : ''}`
    : `${fmt(n.rise, 1)} °C above the body, ${fmtInt(n.voxels)} voxels`;
  return `<div class="evc ${S.focus && S.focus.key === f.key ? 'on' : ''}">` +
    `<button data-act="see:${esc(f.key)}" title="Show in the point cloud"><span class="dim">${esc(findingName(f))}</span>${measureHtml(f)}</button>` +
    `${gaugeHtml(f)}<p>${what}</p><p class="dim">Possible parts: ${esc(candidatesText(f))}</p>` +
    `<p class="dim">Score ${fmt(f.score, 2)}: how far it exceeds the threshold, not a probability</p>${streamChips(f.streams)}</div>`;
}
function evidenceHtml() {
  const list = Findings.fromFusion(S.fusion);
  return `<div class="dh"><b>Findings</b><span class="r dim">${list.length}</span></div>` +
    (list.map(evidenceCard).join('') || `<p class="dim nf">${noFindingText()}</p>`);
}
function axleEndsHtml() {
  // Fusion reports a quieter end as the lowest level it measures, which is the lower end of the display range.
  const lo = S.disp.acoustic_range_db[0], level = v => (!known(v) ? 'not heard' : v <= lo ? `below ${lo}` : `${fmt(v, 1)} dB`);
  const ends = Findings.axleEnds(S.fusion), limit = limitOf('abnormal_sound'), at = v => Findings.percent(v, S.disp.acoustic_range_db).toFixed(1);
  if (!ends.length) return '<div class="dh"><b>Axle-end sound levels</b></div><p class="dim">Nothing heard yet</p>';
  const row = e => `<div class="en"><span>${esc(Labels.locationLabel(e.name))}</span><span class="br">` +
    `<i class="${known(limit) && e.level > limit ? 'bad' : ''}" style="width:${known(e.level) ? at(e.level) : 0}%"></i>` +
    `${known(limit) ? `<em style="left:${at(limit)}%"></em>` : ''}</span><b>${level(e.level)}</b></div>`;
  return `<div class="dh"><b>Axle-end sound levels</b><span class="r dim">heard ${ends.filter(e => known(e.level)).length} / ${ends.length}</span></div>` +
    ends.map(row).join('') + (known(limit) ? `<p class="dim">The vertical line is the threshold, ${fmt(limit, 1)} dB</p>` : '');
}
function cartHtml() {
  const f = S.fusion, d = (S.cloud && S.cloud.dimensions) || (f && f.bbox_portal);
  return '<div class="dh"><b>Cart</b></div>' + kvHtml([
    ['Length × width × height', d && known(d.length_m) ? `${fmt(d.length_m, 2)} × ${fmt(d.width_m, 2)} × ${fmt(d.height_m, 2)} m` : '—'],
    ['Other objects', f && f.tracks ? `${f.tracks.filter(t => !t.is_cart).length}` : '—'],
    ['Empty-track baseline', esc((S.cfg.fusion && S.cfg.fusion.background_pass) || 'not configured')]]);
}
function renderFusion() {
  if (renderNoPass()) return;
  put($('fusion-modes'), segHtml('mode', CLOUD_MODES, S.layers.lidar_accum.colorMode) + segHtml('orbit', orbitChoices(), S.preset));
  const menu = $('fusion-layers');
  putMenus(menu, menuHtml('layers', 'Layers', layerMenuHtml()));
  if (menu.bound !== menu.shownHtml) { menu.bound = menu.shownHtml; bindBudgetControl(menu); }
  put($('fusion-evidence'), evidenceHtml());
  put($('fusion-ends'), axleEndsHtml());
  put($('fusion-cart'), cartHtml());
  put($('fusion-charts'), ['proc', 'latency', 'voxels', 'speed'].map(chartHtml).join(''));
  renderCharts($('fusion-charts'));
}
