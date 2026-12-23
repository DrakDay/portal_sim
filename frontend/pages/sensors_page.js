// Sensors: one instrument large, all of them as a strip, and what is known about the large one.
'use strict';

const CALIBRATION_LABEL = { manifest: 'written at recording', not_recorded: 'not recorded', config_baseline: 'scene calibration' };
const SENSOR_CHART = { thermal: 'heat', acoustic: 'sound' };

// The reading in the page title.
function sensorReading(inst) {
  const id = inst.id;
  if (inst.type === 'thermal') { const st = thermalStats(id); return st ? `hottest ${st.hi.toFixed(1)} °C` : ''; }
  if (inst.type === 'acoustic') {
    const a = currentSound(id), lo = S.disp.acoustic_range_db[0];
    if (!a) return '';
    const p = Layers.soundPeak(a);
    return p.db <= lo ? `below ${lo} dB` : `loudest ${p.db.toFixed(1)} dB`;
  }
  if (inst.type === 'lidar') return S.scans[id] ? `${fmtInt(S.scans[id].points)} points` : '';
  const f = currentFrame(id);
  return f ? `frame ${fmtInt(f.seq)}` : '';
}
function lidarRows(id) {
  const s = S.scans[id];
  if (!s) return [];
  return [['This scan', `${s.t_start.toFixed(2)} to ${s.t_end.toFixed(2)} s`], ['Points', `${fmtInt(s.points)}, ${fmtInt(s.shown)} shown`],
    s.range_m ? ['Range', `${s.range_m[0].toFixed(2)} to ${s.range_m[1].toFixed(2)} m`] : null,
    s.intensity ? ['Intensity', `${s.intensity[0].toFixed(3)} to ${s.intensity[1].toFixed(3)}`] : null,
    known(s.rings) ? ['Rings with returns', s.rings] : null];
}
function soundRows(id) {
  const a = currentSound(id), c = ((S.fusion && S.fusion.acoustic_coverage) || {})[id], p = a && Layers.soundPeak(a);
  return [a ? ['Time', `${a.t_start.toFixed(1)} to ${a.t_end.toFixed(1)} s`] : null,
    p && p.db > S.disp.acoustic_range_db[0] ? ['Loudest at', `x ${fmt(p.x, 2)}, height ${fmt(p.z, 2)} m`] : null,
    ...((S.fusion && S.fusion.acoustic_levels) || []).filter(v => v.stream === id).map(v => [Labels.locationLabel(v.name), `${fmt(v.level_db, 1)} dB`]),
    c && c.unmeasured.length ? ['Not heard', esc(c.unmeasured.map(Labels.locationLabel).join(', '))] : null];
}
function cameraRows(inst) {
  const f = currentFrame(inst.id);
  if (!f) return [];
  const st = inst.type === 'thermal' && thermalStats(inst.id);
  return [['Frame time', seconds(f.sim_t, 3)], ['Pixels', `${f.width} × ${f.height}`],
    st ? ['Lowest, mean', `${st.lo.toFixed(1)}, ${st.mean.toFixed(1)} °C`] : null,
    st ? ['Temperature grid', `${st.w} × ${st.h}, ${(100 * st.valid).toFixed(0)}% valid`] : null,
    inst.type === 'rgb' ? ['Exposure', f.exposure_s ? `${fmt(f.exposure_s * 1000, 2)} ms` : '0, ideal camera'] : null];
}
const SAMPLE_ROWS = { lidar: i => lidarRows(i.id), acoustic: i => soundRows(i.id), rgb: cameraRows, thermal: cameraRows };

const deviceMeta = id => (S.meta && S.meta.devices && S.meta.devices[id]) || {};
function placeholderNote(inst) {
  if (inst.type === 'thermal' && FusionLogic.isThermalPlaceholder(S.cfg, S.meta)) return 'Thermal images are synthetic. Part temperatures are placeholders, not yet confirmed.';
  if (inst.type === 'acoustic' && deviceMeta(inst.id).synthesis) return 'Sound is synthetic. Levels are placeholders, not yet confirmed.';
  return '';
}
function statusRows(inst) {
  const h = health(inst.id) || {}, [cls, state] = sensorStateText(inst.id);
  return [['State', `<i class="dot ${cls}"></i> ${esc(state)}`], h.reason ? ['Reason', esc(reasonLabel(h.reason))] : null,
    ['Model', esc(inst.model || 'to be decided')], ['Nominal rate', fmt(h.nominal_hz ?? inst.nominal_hz, 0, ' Hz')],
    ['Measured rate', known(h.rate_hz) ? `${fmt(h.rate_hz, 1)} Hz` : '—'], ['Received', fmtInt(h.received)], ['Missing', fmtInt(h.missing)],
    known(h.latency_s) ? ['Transport delay', `${fmt(h.latency_s * 1000, 1)} ms`] : null];
}
function mountRows(inst) {
  const { origin, rpy } = mountPose(inst.id), list = (v, d) => v.map(x => (+x).toFixed(d)).join(', ');
  return [['Frame', esc(deviceMeta(inst.id).frame_id || inst.frame || '—')], origin ? ['Position m', list(origin, 3)] : null,
    rpy ? ['Orientation °', list(rpy, 1)] : null, ['Calibration source', esc(CALIBRATION_LABEL[inst.calibration_source] || inst.calibration_source || '—')],
    inst.fov_deg ? ['Field of view', inst.fov_deg.map(v => `${(+v).toFixed(0)}°`).join(' × ')] : null,
    inst.resolution ? ['Pixels', inst.resolution.join(' × ')] : null,
    known(inst.channels) ? [inst.type === 'lidar' ? 'Rings' : 'Channels', inst.channels] : null,
    known(inst.sample_rate_hz) ? ['Sample rate', `${inst.sample_rate_hz / 1000} kHz`] : null];
}
function sensorInfoHtml(inst) {
  const k = deviceMeta(inst.id).intrinsics || inst.intrinsics, note = placeholderNote(inst);
  return kvHtml([...statusRows(inst), ...SAMPLE_ROWS[inst.type](inst)]) + (note ? `<p class="note">${note}</p>` : '') +
    `<h3>Mounting</h3>${kvHtml(mountRows(inst))}` +
    (k && k.fx ? `<h3>Intrinsics</h3>${kvHtml([['fx, fy', `${fmt(k.fx, 1)}, ${fmt(k.fy, 1)}`], ['cx, cy', `${fmt(k.cx, 0)}, ${fmt(k.cy, 0)}`],
      known(k.focal_mm) ? ['Focal length', `${fmt(k.focal_mm, 1)} mm`] : null])}` : '');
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
  put($('sensor-extra'), a ? `<h3>Spectrum</h3>${spectrumSvg(a)}` : '');
  // Rebuilt only when another kind of instrument is chosen, so a slider being dragged stays.
  const budget = $('sensor-budget'), isLidar = String(inst.type === 'lidar');
  if (budget.dataset.lidar !== isLidar) {
    budget.dataset.lidar = isLidar;
    put(budget, inst.type === 'lidar' ? `<h3>Display</h3>${budgetControlHtml()}` : '');
    bindBudgetControl(budget);
  }
}
