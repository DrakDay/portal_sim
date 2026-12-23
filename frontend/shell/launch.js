// What the next simulator start will use: the cart, the faults, the options, and whether the pass is saved. Edited on the
// New inspection page, kept for this browser tab. What may be chosen comes from the gateway (/api/sim schema).
'use strict';

const FAULT_LABEL = { hot_bearing: 'Hot bearing', hot_wheel: 'Hot wheel', noisy_bearing: 'Noisy bearing', noisy_wheel: 'Noisy wheel' };
// Launch option -> its amount field, the unit, and the simulator's flag.
const FAULT_FORMS = {
  defects: { amount: 'delta_c', unit: '°C', sign: '+', flag: '--defect' },
  sound_defects: { amount: 'level_db', unit: 'dB', sign: '', flag: '--sound-defect' },
};
const DRAFT_KEY = 'portal.draft';

// A recording is large, so a pass is saved only when that is chosen.
function launchDraft() {
  if (S.draft) return S.draft;
  const kept = sessionStorage.getItem(DRAFT_KEY), sc = S.sim && S.sim.schema;
  if (kept) S.draft = JSON.parse(kept);
  else if (sc) {
    S.draft = { empty: sc.empty.default, speed_mps: sc.speed_mps.default, rgb: sc.rgb.default, profile: sc.profile.default, save: false };
    for (const k of Object.keys(FAULT_FORMS)) S.draft[k] = sc[k].default.map(d => ({ ...d }));
  }
  return S.draft || { save: false };
}
function draftChanged() { sessionStorage.setItem(DRAFT_KEY, JSON.stringify(S.draft)); schedule('page'); }
// The options of /api/sim start. An empty track has no faults.
function launchOptions() {
  const o = { ...launchDraft() };
  delete o.save;
  if (o.empty) for (const k of Object.keys(FAULT_FORMS)) o[k] = [];
  return o;
}
function commandText(o) {
  const f = [...(o.empty ? ['--empty'] : []), '--speed', String(o.speed_mps), '--rgb', o.rgb ? 'on' : 'off', ...(o.profile ? ['--profile'] : [])];
  for (const [k, form] of Object.entries(FAULT_FORMS)) for (const d of o[k]) f.push(form.flag, `${d.type}:${d.axle}:${d.side}:${d[form.amount]}`);
  return `& "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py ${f.join(' ')}`;
}
ACTIONS.launch = () => {
  const next = { launch: launchOptions(), start: { save: launchDraft().save } };
  if (isReplay()) openSource({ kind: 'live' }, next); else { setNext(next); runNextStep(); }
};
// Another pass in the simulator that is running, with the options it was started with.
ACTIONS.again = async () => { if (await send('start', { save: launchDraft().save })) goTo('live'); };
