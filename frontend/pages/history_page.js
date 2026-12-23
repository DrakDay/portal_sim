// 历史巡检: every archived inspection and every recording without one, newest first.
'use strict';

const HISTORY_FILTERS = [['all', '全部'], ['found', '有异常'], ['saved', '有录制']];
const historyView = { filter: 'all' };
ACTIONS.filter = f => { historyView.filter = f; schedule('page'); };
ACTIONS.report = id => { S.resultId = id; S.finding = 0; S.evidence = 0; goTo('result'); };
ACTIONS.replay = pass => openRecording(pass, { play: true });

// The date and time in a pass name, "20261222_153807", or ''.
const passStamp = id => (/\d{8}_\d{6}/.exec(id || '') || [''])[0];
function dayName(id) {
  const m = /^\d{4}(\d\d)(\d\d)/.exec(passStamp(id));
  return m ? `${+m[1]} 月 ${+m[2]} 日` : '其他录制';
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
  if (i && i.cover) return `<img src="${esc(photoUrl(i.inspection_id, i.cover, 'rgb'))}" alt="机器狗的照片" loading="lazy">`;
  return `<div class="no">${!i ? '没有报告' : i.state === 'aborted' ? '巡检中断' : '没有机器狗的照片'}</div>`;
}
function historyCard(x) {
  const i = x.inspection, stamp = passStamp(x.pass_id), open = isReplay() && S.cfg.replay_pass === x.pass_id;
  const found = !i ? '' : i.findings.map(f => `${Labels.DEFECT_LABEL[f.type] || f.type} ${fmt(f.value, 1)} ${Labels.unitLabel(f.unit)}`).join('，')
    || (i.state === 'archived' ? '没有异常' : '没有检查完');
  const took = i && known(i.archived_wall) && known(i.started_wall) ? `用时 ${fmt((i.archived_wall - i.started_wall) / 60, 1)} 分钟` : '';
  const replay = `<button data-act="${open ? 'go:live' : `replay:${esc(x.pass_id)}`}" ${x.recorded && !S.pending ? '' : 'disabled'}>${!x.recorded ? '没有录制' : open ? '正在回放' : '回放'}</button>`;
  return `<article>${coverHtml(i)}<div><b title="${esc(x.pass_id)}">${stamp ? `${stamp.slice(9, 11)}:${stamp.slice(11, 13)}` : esc(x.pass_id)}</b><span class="dim r">${took}</span></div>` +
    `<p title="${esc(found)}">${esc(found)}</p><div class="ac">${replay}${i ? `<button class="r" data-act="report:${esc(i.inspection_id)}">看结果</button>` : ''}</div></article>`;
}
function renderHistory() {
  put($('history-filter'), segHtml('filter', HISTORY_FILTERS, historyView.filter));
  const items = historyItems(), days = [...new Set(items.map(x => dayName(x.pass_id)))];
  const none = !S.inspections || !S.runs ? '正在读取' : historyView.filter === 'all' ? '还没有巡检' : '没有符合的巡检';
  put($('history-list'), days.map(d => `<h3>${d}</h3><div class="gr">${items.filter(x => dayName(x.pass_id) === d).map(historyCard).join('')}</div>`).join('')
    || `<p class="dim">${none}</p>`);
}
