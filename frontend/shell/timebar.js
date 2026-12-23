// The time bar: play and pause, the steps of the inspection, when alerts and photographs happened, the speed. In a replay
// it is dragged to choose a time; fusion then runs again from the start to that time.
'use strict';

let scrub = null;                                            // time under the pointer while it is dragged

function playAction() {
  const st = simState();
  if (seeking()) return null;
  return { running: ['pause', 'Pause'], paused: ['resume', 'Resume'], idle: ['start', 'Start'], completed: ['start', 'Start again'] }[st] || null;
}
ACTIONS.play = () => {
  const a = playAction();
  if (a) send(a[0], a[0] === 'start' ? { save: !isReplay() && launchDraft().save } : {});
};
ACTIONS.rate = v => { closeMenus(); send('speed', { rate: v === 'max' ? null : +v }); };
ACTIONS.reset = () => { closeMenus(); send('reset'); };
ACTIONS.seek = t => seekTo(+t);
function seekTo(t) {
  if (!isReplay()) { showAck('A live simulation cannot jump; record it to replay it'); return; }
  send('seek', { t: Math.round(Math.max(0, Math.min(passEnd(), t)) * 1000) / 1000 });
}
$('tl-range').addEventListener('input', e => { scrub = +e.target.value; renderTimebar(); });
$('tl-range').addEventListener('change', e => { const t = +e.target.value; scrub = null; seekTo(t); });

// [{t, text, title, photo}]: alerts and photographs on the pass clock. A replayed pass that has a report shows when the
// evidence of each finding starts; a running one shows when each alert that still holds first appeared.
function timeMarks(end) {
  const report = isReplay() ? openReport() : null, holding = new Set(Findings.fromFusion(S.fusion).map(f => f.key));
  const alerts = report
    ? report.report.findings.final.map(Findings.fromReport).filter(f => known(f.t0)).map(f => ({ t: f.t0, type: f.type, location: f.location, why: 'evidence starts' }))
    : Object.entries(S.alertOnsets).filter(([key]) => holding.has(key)).map(([, a]) => ({ ...a, why: 'first alert' }));
  const order = waypointOrder();
  return [
    ...alerts.map(a => ({ t: a.t, text: Labels.DEFECT_LABEL[a.type] || a.type, title: `${Labels.locationLabel(a.location)}: ${a.why}, ${seconds(a.t)}` })),
    ...Timeline.photos(S.phases, end).map(p => ({ t: p.t, text: `Photo ${order.indexOf(p.waypoint) + 1 || ''}`, title: `${Labels.capital(Timeline.pointLabel(p.waypoint, order))}, ${seconds(p.t)}`, photo: true })),
  ];
}
const MARK_CHAR_PX = 13;                                     // widest character of a mark's text (.ev in style.css)
const PLAY_ICON = { play: 'M2 0l11 7-11 7z', pause: 'M1 0h4v14h-4zM9 0h4v14h-4z' };
function renderTimebar() {
  const end = passEnd(), t = scrub ?? simT(), a = playAction(), play = $('btn-play');
  put(play, `<svg width="12" height="12" viewBox="0 0 14 14" fill="currentColor"><path d="${PLAY_ICON[a && a[0] === 'pause' ? 'pause' : 'play']}"/></svg>`);
  play.disabled = !a || S.pending || !S.conn;
  play.title = play.ariaLabel = a ? `${a[1]} (space)` : seeking() ? 'Seeking' : 'You can start again once the robot is back';
  const steps = Timeline.steps(S.phases, end), order = waypointOrder();
  put($('tl-steps'), steps.map(s => `<span style="flex:${(s.t1 - s.t0).toFixed(3)}"><i></i><em>${s.t1 - s.t0 > end * 0.06 ? esc(Timeline.stepLabel(s, order)) : ''}</em></span>`).join(''));
  [...$('tl-steps').children].forEach((el, i) => {
    const s = steps[i], done = t === null ? 0 : Math.max(0, Math.min(1, (t - s.t0) / (s.t1 - s.t0)));
    el.firstChild.style.setProperty('--f', `${done * 100}%`);
    el.classList.toggle('on', t !== null && t >= s.t0 && (t < s.t1 || i === steps.length - 1));
  });
  const pct = v => (end ? Math.min(100, (v / end) * 100) : 0);
  $('tl-knob').style.left = `${pct(t || 0)}%`;
  // A mark keeps its text only where the one before it leaves room.
  const width = $('tl-marks').clientWidth;
  let free = -Infinity;
  put($('tl-marks'), timeMarks(end).sort((p, q) => p.t - q.t).map(m => {
    const x = (pct(m.t) / 100) * width, room = x >= free;
    if (room) free = x + MARK_CHAR_PX * (m.text.length + 1);
    return `<button class="ev ${m.photo ? 'shot' : ''}" style="left:${pct(m.t).toFixed(2)}%" title="${esc(m.title)}" data-act="seek:${m.t}">${room ? esc(m.text) : ''}</button>`;
  }).join(''));
  const range = $('tl-range');
  range.max = end || 1; range.disabled = !isReplay() || !S.conn || !end;
  range.title = isReplay() ? '' : 'A live simulation cannot jump';
  if (scrub === null) range.value = t || 0;
  $('tl-now').textContent = seeking() ? 'Seeking' : seconds(t);
  const rate = S.status ? S.status.requested_rate : undefined, label = v => (v === null ? 'Max' : `${v}×`);
  const measured = S.status && known(S.status.rtf_measured) ? `, measured ${S.status.rtf_measured.toFixed(2)}×` : '';
  $('tl-rate').querySelector('summary').textContent = rate === undefined ? 'Speed' : label(rate);
  $('tl-rate').title = `Requested speed${measured}`;
  put($('tl-rate-menu'), [...S.cfg.speed.choices, ...(S.cfg.speed.allow_unthrottled ? [null] : [])]
    .map(v => `<button data-act="rate:${v === null ? 'max' : v}" class="${rate === v ? 'on' : ''}">${label(v)}</button>`).join('') +
    '<hr><button data-act="reset">Back to start</button>');
}
