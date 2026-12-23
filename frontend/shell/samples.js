// What is remembered about the pass that is open: the values behind the small charts, when each alert first appeared,
// where the robot walked. The gateway sends the latest value only. A replay that is played again or moved to another time
// is the same pass, so it keeps what was seen.
'use strict';

function openPass(ev) {
  const key = `${S.cfg.source}:${ev.pass_id ?? ''}`;
  if (key === S.passKey) return;
  S.passKey = key; S.series = Series.create(); S.alertOnsets = {}; S.track = [];
  S.details = {}; S.resultId = null; S.finding = 0; S.evidence = 0;
}
function sampleFrame(f) {
  if (f.kind !== 'thermal') return;
  const st = thermalStats(f.stream);
  if (st) Series.push(S.series, `heat.${f.stream}`, f.sim_t, st.hi);
}
function sampleSound(a) { Series.push(S.series, `sound.${a.stream}`, a.t_end, Layers.soundPeak(a).db); }
function sampleFusion(f) {
  const put1 = (name, v) => { if (known(v)) Series.push(S.series, name, f.t_end, v); };
  put1('speed', known(f.v_est) ? Math.abs(f.v_est) : null);
  put1('voxels', f.accumulated); put1('proc', f.proc_ms); put1('latency', f.latency_ms);
  for (const e of f.acoustic_levels || []) put1(`level.${e.name}`, e.level_db);
  for (const d of Findings.fromFusion(f)) {
    const was = S.alertOnsets[d.key];
    if (!was || f.t_end < was.t) S.alertOnsets[d.key] = { t: f.t_end, type: d.type, location: d.location };
  }
}
function sampleProfile(p) {
  const s = p.sim && p.sim.steps && p.sim.steps.series;
  if (s && !isReplay()) s.sim_t.forEach((t, i) => Series.push(S.series, 'step', t, s.ms[i]));
}
function sampleStatus(st) {
  S.phases = st.phases || S.phases;
  const m = st.mission;
  if (!m || !m.active || !Array.isArray(m.position_xyz_m) || !known(st.sim_t)) return;
  const row = [st.sim_t, m.position_xyz_m[0], m.position_xyz_m[1]];
  const i = S.track.findIndex(r => r[0] >= st.sim_t);
  if (i < 0) S.track.push(row);
  else if (S.track[i][0] > st.sim_t) S.track.splice(i, 0, row);
}
// The lowest, mean and highest apparent temperature of the frame on screen, or null without a temperature grid.
function thermalStats(id) {
  const g = decodedGrid(id, currentFrame(id));
  if (!g) return null;
  let lo = Infinity, hi = -Infinity, n = 0, sum = 0;
  for (const v of g.data) if (Number.isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); sum += v; n++; }
  return n ? { lo, hi, mean: sum / n, valid: n / g.data.length, w: g.width, h: g.height } : null;
}
