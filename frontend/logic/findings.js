// One shape for a finding, whether it comes from the running fusion's alert or from an archived report:
//   { key, type, component, location, value, unit, threshold, score, t0, t1, streams, part, candidates, note }
// value and threshold are fusion's (fusion/decision.py). A field the source does not carry is null.
'use strict';

const Findings = (() => {
  const keyOf = d => `${d.type}@${d.location}`;
  const isSound = f => f.type === 'abnormal_sound';

  function fromReport(f) {
    const e = f.evidence || {};
    return {
      key: keyOf(f), type: f.type, component: f.component, location: f.location, value: f.value ?? null, unit: f.unit,
      threshold: f.threshold ?? null, score: f.defect_confidence ?? null, t0: e.t_first ?? null, t1: e.t_last ?? null,
      streams: e.streams || [], part: e.part || null, candidates: e.part_candidates || [], note: null,
    };
  }
  // The gantry's alert at this moment. The decision's diagnostics carry the value and by how much it exceeds the threshold.
  function fromFusion(fusion) {
    const defects = (fusion && fusion.alert && fusion.alert.defects) || [];
    const diagnostics = (fusion && fusion.alert_diagnostics && fusion.alert_diagnostics.defects) || [];
    return defects.map(d => {
      const g = diagnostics.find(x => keyOf(x) === keyOf(d)) || {};
      const sound = isSound(d);
      const value = (sound ? g.level_db : g.t_stat_c) ?? null;
      const excess = sound ? g.excess_db : g.excess_c;
      return {
        key: keyOf(d), type: d.type, component: d.component, location: d.location, value, unit: sound ? 'dB' : 'C',
        threshold: value === null || excess === undefined ? null : value - excess, score: d.confidence ?? null,
        t0: g.t_first ?? null, t1: g.t_last ?? null, streams: g.streams || d.evidence || [], part: g.part || null,
        candidates: g.part_candidates || [],
        note: sound ? { blocks: g.n_blocks ?? null } : { rise: g.delta_c ?? null, voxels: g.n_voxels ?? null },
      };
    });
  }
  // Every axle end the arrays cover, with the level fusion measured there or null when it was not heard yet.
  function axleEnds(fusion) {
    const out = new Map(((fusion && fusion.acoustic_levels) || []).map(e => [e.name, e.level_db]));
    for (const c of Object.values((fusion && fusion.acoustic_coverage) || {}))
      for (const name of c.unmeasured || []) if (!out.has(name)) out.set(name, null);
    return [...out].sort(([a], [b]) => a.localeCompare(b)).map(([name, level]) => ({ name, level }));
  }
  // Where a value lies on a gauge from lo to hi, in percent.
  const percent = (v, [lo, hi]) => Math.max(0, Math.min(100, 100 * (v - lo) / (hi - lo)));

  return { keyOf, isSound, fromReport, fromFusion, axleEnds, percent };
})();

if (typeof module !== 'undefined') module.exports = Findings;
