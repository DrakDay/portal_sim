// History: every archived inspection and every recording without one, newest first.
'use strict';

const HISTORY_FILTERS = [['all', 'All'], ['found', 'With findings'], ['saved', 'Recorded']];
const historyView = { filter: 'all' };
ACTIONS.filter = f => { historyView.filter = f; schedule('page'); };
ACTIONS.report = id => { S.resultId = id; S.finding = 0; S.evidence = 0; goTo('result'); };
ACTIONS.replay = pass => openRecording(pass, { play: true });

// The date and time in a pass name, "20261222_153807", or ''.
const passStamp = id => (/\d{8}_\d{6}/.exec(id || '') || [''])[0];
function dayName(id) {
  const m = /^\d{4}(\d\d)(\d\d)/.exec(passStamp(id));
  return m ? new Date(2000, +m[1] - 1, +m[2]).toLocaleDateString('en-GB', { day: 'numeric', month: 'long' }) : 'Other recordings';
}
// [{pass_id, inspection or null, recorded}]: the inspections, and the recordings that belong to none.
function historyItems() {
  const items = (S.inspections || []).map(i => ({ pass_id: i.pass_id, inspection: i, recorded: i.recorded }));
  const listed = new Set(items.map(x => x.pass_id));
  for (const r of (S.runs && S.runs.runs) || []) if (!listed.has(r.pass_id)) items.push({ pass_id: r.pass_id, inspection: null, recorded: true });
  const keep = { all: () => true, found: x => x.inspection && x.inspection.findings.length > 0, saved: x => x.recorded }[historyView.filter];
  return items.filter(keep).sort((a, b) => passStamp(b.pass_id).localeCompare(passStamp(a.pass_id)));
}
function coverHtml(i) {
  if (i && i.cover) return `<img src="${esc(photoUrl(i.inspection_id, i.cover, 'rgb'))}" alt="Photo by the robot" loading="lazy">`;
  return `<div class="no">${!i ? 'No report' : i.state === 'aborted' ? 'Inspection aborted' : 'No photos from the robot'}</div>`;
}
function historyCard(x) {
  const i = x.inspection, stamp = passStamp(x.pass_id), open = isReplay() && S.cfg.replay_pass === x.pass_id;
  const found = !i ? '' : i.findings.map(f => `${Labels.DEFECT_LABEL[f.type] || f.type} ${fmt(f.value, 1)} ${Labels.unitLabel(f.unit)}`).join(', ')
    || (i.state === 'archived' ? 'Nothing found' : 'Not finished');
  const took = i && known(i.archived_wall) && known(i.started_wall) ? `took ${fmt((i.archived_wall - i.started_wall) / 60, 1)} min` : '';
  const replay = `<button data-act="${open ? 'go:live' : `replay:${esc(x.pass_id)}`}" ${x.recorded && !S.pending ? '' : 'disabled'}>${!x.recorded ? 'Not recorded' : open ? 'Replaying' : 'Replay'}</button>`;
  return `<article>${coverHtml(i)}<div><b title="${esc(x.pass_id)}">${stamp ? `${stamp.slice(9, 11)}:${stamp.slice(11, 13)}` : esc(x.pass_id)}</b><span class="dim r">${took}</span></div>` +
    `<p title="${esc(found)}">${esc(found)}</p><div class="ac">${replay}${i ? `<button class="r" data-act="report:${esc(i.inspection_id)}">Result</button>` : ''}</div></article>`;
}
function renderHistory() {
  put($('history-filter'), segHtml('filter', HISTORY_FILTERS, historyView.filter));
  const items = historyItems(), days = [...new Set(items.map(x => dayName(x.pass_id)))];
  const none = !S.inspections || !S.runs ? 'Reading' : historyView.filter === 'all' ? 'No inspections yet' : 'No matching inspections';
  put($('history-list'), days.map(d => `<h3>${d}</h3><div class="gr">${items.filter(x => dayName(x.pass_id) === d).map(historyCard).join('')}</div>`).join('')
    || `<p class="dim">${none}</p>`);
}
