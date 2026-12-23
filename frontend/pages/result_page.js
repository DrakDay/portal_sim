// Result: one archived inspection. What was found, the pictures behind it, and why the inspection was decided the way it was.
// Everything is the report served by backend/inspection_history.py.
'use strict';

const DECIDER_LABEL = { rule: 'the rule', agent: 'the agent', operator: 'the operator' };
const ACTION_LABEL = { dispatch: 'Send the robot', conclude: 'Conclude the inspection' };

// The inspection on this page: the one chosen in the history, or the one of the pass that is open.
const resultInspection = () => (S.inspections || []).find(i => i.inspection_id === S.resultId) || openInspection();
const unresolvedOf = conclusion => (conclusion && conclusion.unresolved) || [];
function resultTitle(report) {
  // An inspection that was cut off has not looked at everything, so finding nothing means nothing.
  if (report.state === 'aborted') return report.findings.final.length ? `Inspection aborted after ${report.findings.final.length} finding(s)` : 'Inspection aborted before it finished';
  const list = report.findings.final, open = list.filter(f => unresolvedOf(report.conclusion).some(line => line.startsWith(`${f.id} `))).length;
  if (!list.length) return 'Nothing found';
  const rest = !open ? '' : open < list.length ? `, ${open} not yet confirmed` : open > 1 ? ', none confirmed yet' : ', not yet confirmed';
  return `${list.length} finding${list.length === 1 ? '' : 's'}${rest}`;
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
    const point = Labels.capital(Timeline.pointLabel(p.waypoint, waypointOrder()));
    for (const kind of Object.keys(p.kinds)) {
      const c = p.kinds[kind].apparent_c;
      out.push({ url: photoUrl(i.inspection_id, p, kind), name: `${point} ${kind === 'thermal' ? 'thermal' : 'photo'}`, when: c ? `max ${fmt(c.max, 1)} °C` : 'taken by the robot' });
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
    what = `Photograph at ${(q.waypoints || []).map(w => Timeline.pointLabel(w, order)).join(', ')}. To look at: ${(q.targets || []).map(name).join('; ')}.`;
  } else if (decision.action === 'conclude') {
    const left = unresolvedOf(decision.conclusion).length;
    what = left ? `${left} finding(s) still not confirmed.` : 'Nothing left to look at.';
  }
  const refused = verdict && verdict.accepted === false ? `<p class="bad">Not carried out: ${esc(verdict.reason || verdict.outcome || 'refused')}</p>` : '';
  return `<div class="rd"><b>${esc(ACTION_LABEL[decision.action] || decision.action)}</b><span class="dim">decided by ${esc(DECIDER_LABEL[by] || by)}</span>` +
    `<p>${esc(what)}</p>${refused}<details><summary class="dim">Original text</summary><p class="dim">${esc(decision.rationale)}</p></details></div>`;
}
function findingFactsHtml(i, raw) {
  const f = Findings.fromReport(raw), can = i.recorded ? '' : 'disabled title="This inspection was not recorded"';
  return `<div class="hero">${fmt(f.value, 1)}<small>${esc(Labels.unitLabel(f.unit))}</small></div>${gaugeHtml(f)}` + kvHtml([
    known(f.t0) ? ['Evidence time', `${fmt(f.t0, 1)} to ${fmt(f.t1, 1)} s`] : null,
    ['Evidence from', esc(f.streams.map(s => Labels.instrumentLabel(instrument(s)) || s).join(', '))],
    ['Possible parts', esc(candidatesText(f))], ['Score', fmt(f.score, 2)]]) +
    `<div class="bts"><button class="gb" data-act="moment:live" ${can}>Go to this moment</button><button class="gb" data-act="moment:fusion" ${can}>Show in the point cloud</button></div>`;
}
function resultPanelHtml(i, report) {
  const raw = report.findings.final[S.finding];
  return (raw ? findingFactsHtml(i, raw) : '') +
    (report.rounds.length ? `<h3>Why it was decided this way</h3>${report.rounds.map(r => decisionHtml(r, report)).join('')}` : '') +
    `<h3>Keep in mind</h3><ul>${report.limitations.map(t => `<li>${esc(Labels.limitLabel(t))}</li>`).join('')}</ul>` +
    kvHtml([['Inspection', esc(i.inspection_id)], ['Ended because', esc(Labels.endReasonLabel(report.end_reason))], ['Recorded', i.recorded ? 'yes' : 'no']]);
}
// Why there is no report to show: [title, text].
function noResultText(i, d) {
  if (d) return ['Cannot read this report', d.error];
  if (i || !S.inspections) return ['Reading', ''];
  if (hasPass() && simState() !== 'idle') return ['No result yet', isReplay() ? 'This recording has no inspection report.' : 'The report appears here when the inspection ends.'];
  return ['No inspection open', 'Pick one in History to see its result.'];
}
function renderResult() {
  const page = $('page-result'), i = resultInspection(), d = i && S.details[i.inspection_id], ready = Boolean(d && d.report);
  if (i && !d) loadDetail(i.inspection_id);
  page.classList.toggle('none', !ready);
  if (!ready) {
    const [title, text] = noResultText(i, d);
    put(page.querySelector('.empty'), `<h2>${title}</h2><p>${esc(text)}</p><div><button class="cta" data-act="go:history">Open history</button></div>`);
    return;
  }
  const list = d.report.findings.final;
  S.finding = Math.max(0, Math.min(S.finding, list.length - 1));
  $('result-title').textContent = resultTitle(d.report);
  $('result-time').textContent = passTime(i.pass_id);
  put($('result-tabs'), list.map(Findings.fromReport).map((f, n) =>
    `<button data-act="finding:${n}" class="${n === S.finding ? 'on' : ''}" title="${esc(findingName(f))}"><span>${esc(findingName(f))}</span><b>${fmt(f.value, 1)} ${esc(Labels.unitLabel(f.unit))}</b></button>`).join(''));
  const pics = evidencePictures(i, d, list[S.finding]), at = Math.min(S.evidence, pics.length - 1), cur = pics[at];
  put($('result-picture'), cur ? `<div class="pic"><img src="${esc(cur.url)}" alt="${esc(cur.name)}"></div><div class="ttl"><b>${esc(cur.name)}</b><span>${esc(cur.when)}</span></div>`
    : '<div class="pic"><span class="no">No photos saved and no recording</span></div>');
  const strip = $('result-evidence');
  strip.style.setProperty('--n', Math.max(4, pics.length));
  put(strip, pics.map((p, n) => `<button class="tn ${n === at ? 'on' : ''}" data-act="evidence:${n}"><span class="pic"><img src="${esc(p.url)}" alt="" loading="lazy"></span><span>${esc(p.name)}</span></button>`).join(''));
  put($('result-panel'), resultPanelHtml(i, d.report));
}
