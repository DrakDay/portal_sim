// The display name of every identifier the gateway sends: instrument kinds, defects, parts, places, robot steps. An
// identifier with no name here is shown as it is.
'use strict';

const Labels = (() => {
  const KIND_LABEL = { lidar: 'LiDAR', rgb: 'camera', thermal: 'thermal', acoustic: 'acoustic' };
  const DEFECT_LABEL = { bearing_overheat: 'Bearing overheat', wheel_overheat: 'Wheel overheat', abnormal_sound: 'Abnormal sound' };
  const COMPONENT_LABEL = { bearing: 'bearing', wheel: 'wheel', axle: 'axle', body: 'body' };
  const PTZ_LABEL = { rgb: 'PTZ camera', thermal: 'PTZ thermal' };
  const UNIT_LABEL = { C: '°C' };
  // Health of one instrument (portal_core/live/metrics.py): [state class, name].
  const DEVICE_STATE = {
    ok: ['ok', 'OK'], completed: ['ok', 'Done'], paused: ['idle', 'Paused'], idle: ['idle', 'Idle'],
    stale: ['warn', 'Stale'], 'no data': ['bad', 'No data'], 'not captured': ['off', 'Not captured'],
  };
  const END_REASON = [
    [/^the decision seat concluded$/, 'The decision seat concluded'],
    [/^the decision seat did not answer in time$/, 'The decision seat did not answer in time'],
    [/^decision rounds exhausted/, 'Decision rounds used up'],
    [/^the simulator disconnected/, 'The simulator disconnected'],
    [/^the gateway switched its source/, 'Another recording was opened'],
    [/^the pass ended before the inspection did/, 'The pass ended first'],
  ];
  // The limits every report states (orchestration/inspection.py), by how they begin, shortened for the page.
  const LIMITS = [
    [/^defect_confidence is the alert score/, 'The score is how far the value exceeds its threshold, not a probability.'],
    [/^measurement and association confidence/, 'Measurement and association confidence are not computed; severity is unknown.'],
    [/^re-inspection images are not processed/, 'The robot\'s images are not analysed and change no finding.'],
  ];

  const sideLabel = s => (s === 'left' ? 'left' : s === 'right' ? 'right' : s || '');
  function locationLabel(location) {
    const m = /^axle_(\d+)_(left|right)$/.exec(location || '');
    return m ? `Axle ${m[1]} ${sideLabel(m[2])}` : (location || '—');
  }
  function partLabel(part) {
    const m = /^([a-z]+)_(\d+)_(left|right)$/.exec(part || '');
    return m ? `Axle ${m[2]} ${sideLabel(m[3])} ${COMPONENT_LABEL[m[1]] || m[1]}` : (part || 'No matching part');
  }
  // An instrument by where it is mounted and what it is: Left thermal, Top camera.
  function instrumentLabel(inst) {
    if (!inst) return '';
    const place = inst.side ? sideLabel(inst.side) : inst.mount === 'beam_underside' ? 'top' : '';
    const kind = KIND_LABEL[inst.type] || inst.type;
    return capital(place ? `${place} ${kind}` : kind);
  }
  const unitLabel = u => UNIT_LABEL[u] || u || '';
  // First letter upper case, for a label that starts a line ("Point 1") but reads lower case inside a sentence.
  const capital = s => (s ? s.charAt(0).toUpperCase() + s.slice(1) : '');
  const firstMatch = (table, text) => { for (const [re, short] of table) if (re.test(text || '')) return short; return text || ''; };

  return {
    KIND_LABEL, DEFECT_LABEL, COMPONENT_LABEL, PTZ_LABEL, DEVICE_STATE,
    sideLabel, locationLabel, partLabel, instrumentLabel, unitLabel, capital,
    endReasonLabel: r => firstMatch(END_REASON, r), limitLabel: t => firstMatch(LIMITS, t),
  };
})();

if (typeof module !== 'undefined') module.exports = Labels;
