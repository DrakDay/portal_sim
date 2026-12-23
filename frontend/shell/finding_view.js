// A finding as HTML: its name, value, gauge, parts and sources. Shared by the pages that show findings, and the action
// that opens the cloud at one.
'use strict';

const findingName = f => `${Labels.DEFECT_LABEL[f.type] || f.type}, ${Labels.locationLabel(f.location)}`;
const measureHtml = f => `<b>${fmt(f.value, 1)}<small>${esc(Labels.unitLabel(f.unit))}</small></b>`;
function noFindingText() {
  if (simState() === 'idle') return 'Not started yet';
  if (!S.fusion) return 'Waiting for fusion';
  return S.fusion.alert ? 'Nothing found yet' : 'The gateway is not running detection';
}
// The range a gauge covers: the display range of the temperatures or of the sound map (config/ui/viewer.yaml).
const gaugeRange = f => (Findings.isSound(f) ? S.disp.acoustic_range_db : S.disp.thermal.range_c);
function gaugeHtml(f) {
  const range = gaugeRange(f), at = v => Findings.percent(v, range).toFixed(1);
  // The label stays inside the panel when the threshold is near the right end.
  const flip = known(f.threshold) && Findings.percent(f.threshold, range) > 70 ? 'flip' : '';
  return `<div class="gauge"><i style="width:${known(f.value) ? at(f.value) : 0}%"></i>` +
    `${known(f.threshold) ? `<em class="${flip}" style="left:${at(f.threshold)}%">threshold ${fmt(f.threshold, 1)}</em>` : ''}</div>`;
}
function candidatesText(f) {
  if (Findings.isSound(f)) return `${f.candidates.map(Labels.partLabel).join(' or ') || Labels.locationLabel(f.location)}; the array cannot tell them apart`;
  return Labels.partLabel(f.part) + (f.candidates.length ? `, possibly also ${f.candidates.map(Labels.partLabel).join(', ')}` : '');
}
function streamChips(streams) {
  return `<div class="chs">${streams.filter(instrument).map(s =>
    `<button data-act="sensor:${esc(s)}">${esc(Labels.instrumentLabel(instrument(s)))}</button>`).join('')}</div>`;
}
// Open the cloud at a finding of the current alert.
ACTIONS.see = key => {
  const f = Findings.fromFusion(S.fusion).find(x => x.key === key);
  if (f && !Findings.isSound(f) && S.thermalLive) FusionLogic.setFusedColorMode(S.layers, 'thermal');
  if (S.page !== 'fusion') goTo('fusion');
  if (f) focusFinding(f.part || f.location);
};

// What is going on, as one sentence.
function stepSentence() {
  const lc = (S.status && S.status.lifecycle) || {};
  if (seeking()) return `Seeking to ${seconds(S.status.seeking)}`;
  return Timeline.sentence({ phases: S.phases, order: waypointOrder(), t: simT(), end: passEnd(), state: simState(), cartStoppedT: lc.cart_stopped_t });
}
