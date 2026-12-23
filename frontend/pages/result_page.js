// 结果: one archived inspection. What was found, the pictures behind it, and why the inspection was decided the way it was.
// Everything is the report served by backend/inspection_history.py.
'use strict';

const DECIDER_LABEL = { rule: '规则', agent: 'Agent', operator: '操作员' };
const ACTION_LABEL = { dispatch: '派出机器狗', conclude: '结束巡检' };

// The inspection on this page: the one chosen in the history, or the one of the pass that is open.
const resultInspection = () => (S.inspections || []).find(i => i.inspection_id === S.resultId) || openInspection();
const unresolvedOf = conclusion => (conclusion && conclusion.unresolved) || [];
function resultTitle(report) {
  // An inspection that was cut off has not looked at everything, so finding nothing means nothing.
  if (report.state === 'aborted') return report.findings.final.length ? `巡检中断，已发现 ${report.findings.final.length} 处异常` : '巡检中断，没有检查完';
  const list = report.findings.final, open = list.filter(f => unresolvedOf(report.conclusion).some(line => line.startsWith(`${f.id} `))).length;
  if (!list.length) return '没有发现异常';
  const rest = !open ? '' : open < list.length ? `，${open} 处还没有确认` : open > 1 ? '，都还没有确认' : '，还没有确认';
  return `发现 ${list.length} 处异常${rest}`;
}

// When a finding was seen best: the time the gateway chose for a hot part, the middle of the evidence for a sound.
const bestTime = (d, raw, f) => d.best_views[raw.id] ?? Math.round((f.t0 + f.t1) * 500) / 1000;
// The pictures behind a finding: what the cameras on its side saw then, the one that measured heat first, and the robot's
// photographs, those taken from its side first.
function evidencePictures(i, d, raw) {
  const f = raw && Findings.fromReport(raw), m = /_(left|right)$/.exec((f && f.location) || ''), side = m && m[1], out = [];
  if (i.recorded && f && known(f.t0) && known(f.t1)) {
    const t = bestTime(d, raw, f), kinds = Findings.isSound(f) ? ['rgb', 'thermal'] : ['thermal', 'rgb'];
    for (const inst of kinds.flatMap(k => instruments(k)).filter(x => x.side === side))
      out.push({ url: gantryUrl(i.inspection_id, inst.id, t), name: Labels.instrumentLabel(inst), when: seconds(t) });
  }
  const far = p => (side && p.pose && p.pose.position_xyz_m && (p.pose.position_xyz_m[1] > 0) !== (side === 'left') ? 1 : 0);
  for (const p of [...d.photos].sort((a, b) => far(a) - far(b))) {
    const point = Timeline.pointLabel(p.waypoint, waypointOrder());
    for (const kind of Object.keys(p.kinds)) {
      const c = p.kinds[kind].apparent_c;
      out.push({ url: photoUrl(i.inspection_id, p, kind), name: `${point}${kind === 'thermal' ? '热像' : '照片'}`, when: c ? `最高 ${fmt(c.max, 1)} °C` : '机器狗拍的' });
    }
  }
  return out;
}
ACTIONS.finding = n => { S.finding = +n; S.evidence = 0; schedule('page'); };
ACTIONS.evidence = n => { S.evidence = +n; schedule('page'); };
// Show the moment of a finding: in the pass that is open, or by opening its recording.
ACTIONS.moment = page => {
  const i = resultInspection(), d = S.details[i.inspection_id], f = Findings.fromReport(d.report.findings.final[S.finding]), t = known(f.t1) ? f.t1 : 0;
  if (isReplay() && S.cfg.replay_pass === i.pass_id) { goTo(page); seekTo(t); } else openRecording(i.pass_id, { seek: t }, page);
};

function decisionHtml(round, report) {
  const { decision, verdict, by } = round, q = decision.request || {}, order = waypointOrder();
  const name = id => { const f = report.findings.final.find(x => x.id === id); return f ? findingName(Findings.fromReport(f)) : id; };
  let what = '';
  if (decision.action === 'dispatch') {
    what = `去 ${(q.waypoints || []).map(w => Timeline.pointLabel(w, order)).join('、')}拍照。要看的是${(q.targets || []).map(name).join('；')}。`;
  } else if (decision.action === 'conclude') {
    const left = unresolvedOf(decision.conclusion).length;
    what = left ? `${left} 处异常仍然没有确认。` : '没有要继续查的。';
  }
  const refused = verdict && verdict.accepted === false ? `<p class="bad">没有执行：${esc(verdict.reason || verdict.outcome || '被拒绝')}</p>` : '';
  return `<div class="rd"><b>${esc(ACTION_LABEL[decision.action] || decision.action)}</b><span class="dim">由${esc(DECIDER_LABEL[by] || by)}决定</span>` +
    `<p>${esc(what)}</p>${refused}<details><summary class="dim">原文</summary><p class="dim">${esc(decision.rationale)}</p></details></div>`;
}
function findingFactsHtml(i, raw) {
  const f = Findings.fromReport(raw), can = i.recorded ? '' : 'disabled title="这次没有录制"';
  return `<div class="hero">${fmt(f.value, 1)}<small>${esc(Labels.unitLabel(f.unit))}</small></div>${gaugeHtml(f)}` + kvHtml([
    known(f.t0) ? ['证据时间', `${fmt(f.t0, 1)} 到 ${fmt(f.t1, 1)} 秒`] : null,
    ['证据来源', esc(f.streams.map(s => Labels.instrumentLabel(instrument(s)) || s).join('，'))],
    ['可能的部件', esc(candidatesText(f))], ['分数', fmt(f.score, 2)]]) +
    `<div class="bts"><button class="gb" data-act="moment:live" ${can}>回到这一刻</button><button class="gb" data-act="moment:fusion" ${can}>在点云里看</button></div>`;
}
function resultPanelHtml(i, report) {
  const raw = report.findings.final[S.finding];
  return (raw ? findingFactsHtml(i, raw) : '') +
    (report.rounds.length ? `<h3>为什么这样决定</h3>${report.rounds.map(r => decisionHtml(r, report)).join('')}` : '') +
    `<h3>要知道</h3><ul>${report.limitations.map(t => `<li>${esc(Labels.limitLabel(t))}</li>`).join('')}</ul>` +
    kvHtml([['巡检编号', esc(i.inspection_id)], ['结束原因', esc(Labels.endReasonLabel(report.end_reason))], ['录制', i.recorded ? '有' : '没有']]);
}
// Why there is no report to show: [title, text].
function noResultText(i, d) {
  if (d) return ['读不到这份报告', d.error];
  if (i || !S.inspections) return ['正在读取', ''];
  if (hasPass() && simState() !== 'idle') return ['还没有结果', isReplay() ? '这次录制没有巡检报告。' : '巡检结束以后，报告会出现在这里。'];
  return ['没有打开的巡检', '在历史巡检里选一次，看它的结果。'];
}
function renderResult() {
  const page = $('page-result'), i = resultInspection(), d = i && S.details[i.inspection_id], ready = Boolean(d && d.report);
  if (i && !d) loadDetail(i.inspection_id);
  page.classList.toggle('none', !ready);
  if (!ready) {
    const [title, text] = noResultText(i, d);
    put(page.querySelector('.empty'), `<h2>${title}</h2><p>${esc(text)}</p><div><button class="cta" data-act="go:history">打开历史巡检</button></div>`);
    return;
  }
  const list = d.report.findings.final;
  S.finding = Math.max(0, Math.min(S.finding, list.length - 1));
  $('result-title').textContent = resultTitle(d.report);
  $('result-time').textContent = passTime(i.pass_id);
  put($('result-tabs'), list.map(Findings.fromReport).map((f, n) =>
    `<button data-act="finding:${n}" class="${n === S.finding ? 'on' : ''}"><span>${esc(findingName(f))}</span><b>${fmt(f.value, 1)} ${esc(Labels.unitLabel(f.unit))}</b></button>`).join(''));
  const pics = evidencePictures(i, d, list[S.finding]), at = Math.min(S.evidence, pics.length - 1), cur = pics[at];
  put($('result-picture'), cur ? `<div class="pic"><img src="${esc(cur.url)}" alt="${esc(cur.name)}"></div><div class="ttl"><b>${esc(cur.name)}</b><span>${esc(cur.when)}</span></div>`
    : '<div class="pic"><span class="no">没有保存照片，也没有录制</span></div>');
  const strip = $('result-evidence');
  strip.style.setProperty('--n', Math.max(4, pics.length));
  put(strip, pics.map((p, n) => `<button class="tn ${n === at ? 'on' : ''}" data-act="evidence:${n}"><span class="pic"><img src="${esc(p.url)}" alt="" loading="lazy"></span><span>${esc(p.name)}</span></button>`).join(''));
  put($('result-panel'), resultPanelHtml(i, d.report));
}
