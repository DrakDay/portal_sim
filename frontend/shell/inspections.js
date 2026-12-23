// Archived inspections (backend/inspection_history.py): the list, one report with its photos, and which one belongs to the
// pass that is open.
'use strict';

async function getJson(path) {
  const r = await fetch(path), j = await r.json();
  if (!r.ok) throw new Error(j.error || r.statusText);
  return j;
}
async function loadInspections() {
  try { S.inspections = (await getJson('/api/inspections')).inspections; } catch (e) { showAck(`Cannot read the history: ${e.message}`, true); }
  const cur = openInspection();
  if (cur) loadDetail(cur.inspection_id);
  schedule('rail', 'page', 'time');
}
async function loadRuns() {
  try { S.runs = await getJson('/api/runs'); } catch (e) { showAck(`Cannot read the recordings: ${e.message}`, true); }
  schedule('page');
}
async function loadDetail(id) {
  if (S.details[id]) return;
  try { S.details[id] = await getJson(`/api/inspections/detail?id=${encodeURIComponent(id)}`); } catch (e) { S.details[id] = { error: e.message }; }
  schedule('page', 'time');
}
// The archived inspection of the pass that is open, or null.
const openInspection = () => (S.inspections && S.pass_id && S.inspections.find(i => i.pass_id === S.pass_id)) || null;
function openReport() {
  const i = openInspection(), d = i && S.details[i.inspection_id];
  return d && !d.error ? d : null;
}
const photoUrl = (id, p, kind) => `/api/inspections/photo?id=${encodeURIComponent(id)}&mission=${p.mission}&waypoint=${encodeURIComponent(p.waypoint)}&kind=${kind}`;
const gantryUrl = (id, stream, t) => `/api/inspections/gantry?id=${encodeURIComponent(id)}&stream=${encodeURIComponent(stream)}&t=${t}`;
// "12-22 15:38" of a pass named pass_20261222_153807; any other name is shown as it is.
function passTime(passId) {
  const m = /_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)\d\d$/.exec(passId || '');
  return m ? `${m[2]}-${m[3]} ${m[4]}:${m[5]}` : (passId || '');
}
