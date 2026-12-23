// 传感器: one instrument large, all of them as a strip, and what is known about the large one.
'use strict';

const CALIBRATION_LABEL = { manifest: '录制时写下的', not_recorded: '没有记录', config_baseline: '场景标定' };
const SENSOR_CHART = { thermal: 'heat', acoustic: 'sound' };

// The reading in the page title.
function sensorReading(inst) {
  const id = inst.id;
  if (inst.type === 'thermal') { const st = thermalStats(id); return st ? `最热 ${st.hi.toFixed(1)} °C` : ''; }
  if (inst.type === 'acoustic') {
    const a = currentSound(id), lo = S.disp.acoustic_range_db[0];
    if (!a) return '';
    const p = Layers.soundPeak(a);
    return p.db <= lo ? `低于 ${lo} dB` : `最响 ${p.db.toFixed(1)} dB`;
  }
  if (inst.type === 'lidar') return S.scans[id] ? `${fmtInt(S.scans[id].points)} 个点` : '';
  const f = currentFrame(id);
  return f ? `第 ${fmtInt(f.seq)} 帧` : '';
}
function lidarRows(id) {
  const s = S.scans[id];
  if (!s) return [];
  return [['这一圈', `${s.t_start.toFixed(2)} 到 ${s.t_end.toFixed(2)} 秒`], ['点数', `${fmtInt(s.points)}，显示 ${fmtInt(s.shown)}`],
    s.range_m ? ['距离', `${s.range_m[0].toFixed(2)} 到 ${s.range_m[1].toFixed(2)} m`] : null,
    s.intensity ? ['强度', `${s.intensity[0].toFixed(3)} 到 ${s.intensity[1].toFixed(3)}`] : null,
    known(s.rings) ? ['有回波的线', s.rings] : null];
}
function soundRows(id) {
  const a = currentSound(id), c = ((S.fusion && S.fusion.acoustic_coverage) || {})[id], p = a && Layers.soundPeak(a);
  return [a ? ['时间', `${a.t_start.toFixed(1)} 到 ${a.t_end.toFixed(1)} 秒`] : null,
    p && p.db > S.disp.acoustic_range_db[0] ? ['最响的位置', `x ${fmt(p.x, 2)}，高 ${fmt(p.z, 2)} m`] : null,
    ...((S.fusion && S.fusion.acoustic_levels) || []).filter(v => v.stream === id).map(v => [Labels.locationLabel(v.name), `${fmt(v.level_db, 1)} dB`]),
    c && c.unmeasured.length ? ['没听到', esc(c.unmeasured.map(Labels.locationLabel).join('，'))] : null];
}
function cameraRows(inst) {
  const f = currentFrame(inst.id);
  if (!f) return [];
  const st = inst.type === 'thermal' && thermalStats(inst.id);
  return [['画面时间', seconds(f.sim_t, 3)], ['像素', `${f.width} × ${f.height}`],
    st ? ['最低，平均', `${st.lo.toFixed(1)}，${st.mean.toFixed(1)} °C`] : null,
    st ? ['测温网格', `${st.w} × ${st.h}，有效 ${(100 * st.valid).toFixed(0)}%`] : null,
    inst.type === 'rgb' ? ['曝光', f.exposure_s ? `${fmt(f.exposure_s * 1000, 2)} ms` : '0，理想相机'] : null];
}
const SAMPLE_ROWS = { lidar: i => lidarRows(i.id), acoustic: i => soundRows(i.id), rgb: cameraRows, thermal: cameraRows };

const deviceMeta = id => (S.meta && S.meta.devices && S.meta.devices[id]) || {};
function placeholderNote(inst) {
  if (inst.type === 'thermal' && FusionLogic.isThermalPlaceholder(S.cfg, S.meta)) return '热像是合成的。部件温度是占位值，还没有确认。';
  if (inst.type === 'acoustic' && deviceMeta(inst.id).synthesis) return '声音是合成的。声级是占位值，还没有确认。';
  return '';
}
function statusRows(inst) {
  const h = health(inst.id) || {}, [cls, state] = sensorStateText(inst.id);
  return [['状态', `<i class="dot ${cls}"></i> ${esc(state)}`], h.reason ? ['原因', esc(reasonLabel(h.reason))] : null,
    ['型号', esc(inst.model || '待定')], ['标称速率', fmt(h.nominal_hz ?? inst.nominal_hz, 0, ' Hz')],
    ['实测速率', known(h.rate_hz) ? `${fmt(h.rate_hz, 1)} Hz` : '—'], ['已收到', fmtInt(h.received)], ['缺失', fmtInt(h.missing)],
    known(h.latency_s) ? ['传输延迟', `${fmt(h.latency_s * 1000, 1)} ms`] : null];
}
function mountRows(inst) {
  const { origin, rpy } = mountPose(inst.id), list = (v, d) => v.map(x => (+x).toFixed(d)).join(', ');
  return [['坐标系', esc(deviceMeta(inst.id).frame_id || inst.frame || '—')], origin ? ['位置 m', list(origin, 3)] : null,
    rpy ? ['姿态 °', list(rpy, 1)] : null, ['标定来源', esc(CALIBRATION_LABEL[inst.calibration_source] || inst.calibration_source || '—')],
    inst.fov_deg ? ['视场', inst.fov_deg.map(v => `${(+v).toFixed(0)}°`).join(' × ')] : null,
    inst.resolution ? ['像素', inst.resolution.join(' × ')] : null,
    known(inst.channels) ? [inst.type === 'lidar' ? '线数' : '通道', inst.channels] : null,
    known(inst.sample_rate_hz) ? ['采样率', `${inst.sample_rate_hz / 1000} kHz`] : null];
}
function sensorInfoHtml(inst) {
  const k = deviceMeta(inst.id).intrinsics || inst.intrinsics, note = placeholderNote(inst);
  return kvHtml([...statusRows(inst), ...SAMPLE_ROWS[inst.type](inst)]) + (note ? `<p class="note">${note}</p>` : '') +
    `<h3>安装</h3>${kvHtml(mountRows(inst))}` +
    (k && k.fx ? `<h3>内参</h3>${kvHtml([['fx, fy', `${fmt(k.fx, 1)}, ${fmt(k.fy, 1)}`], ['cx, cy', `${fmt(k.cx, 0)}, ${fmt(k.cy, 0)}`],
      known(k.focal_mm) ? ['焦距', `${fmt(k.focal_mm, 1)} mm`] : null])}` : '');
}

function renderSensors() {
  const list = instruments(), inst = instrument(S.sensor);
  $('sensor-title').textContent = Labels.instrumentLabel(inst);
  $('sensor-reading').textContent = sensorReading(inst);
  const strip = $('sensor-thumbs');
  strip.style.setProperty('--n', list.length);
  put(strip, list.map(i => thumbHtml(i.id, i.id === S.sensor, `sensor:${i.id}`)).join(''));
  const chart = SENSOR_CHART[inst.type];
  put($('sensor-chart'), chart ? chartHtml(chart) : '');
  renderCharts($('sensor-chart'));
  put($('sensor-info'), sensorInfoHtml(inst));
  const a = inst.type === 'acoustic' && currentSound(inst.id);
  put($('sensor-extra'), a ? `<h3>频谱</h3>${spectrumSvg(a)}` : '');
  // Rebuilt only when another kind of instrument is chosen, so a slider being dragged stays.
  const budget = $('sensor-budget'), isLidar = String(inst.type === 'lidar');
  if (budget.dataset.lidar !== isLidar) {
    budget.dataset.lidar = isLidar;
    put(budget, inst.type === 'lidar' ? `<h3>显示</h3>${budgetControlHtml()}` : '');
    bindBudgetControl(budget);
  }
}
