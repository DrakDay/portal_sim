// The rail on the left and page switching. The large picture and the time bar exist once and move into the page on screen.
'use strict';

const FULL_PAGES = ['live', 'robot', 'fusion'];              // pages that only make sense with a pass open

function showPage() {
  const hash = location.hash.slice(1);
  S.page = hash in PAGES ? hash : 'live';
  for (const name of Object.keys(PAGES)) $(`page-${name}`).hidden = S.page !== name;
  document.querySelectorAll('.rail [data-page]').forEach(a => a.classList.toggle('on', a.dataset.page === S.page));
  const page = $(`page-${S.page}`);
  for (const [slot, id] of [['stage', 'stage'], ['time', 'timebar']]) {
    const host = page.querySelector(`[data-slot="${slot}"]`);
    if (host) host.append($(id));
  }
  S.cursor = null;
  syncSubscriptions();
  scheduleAll();
}
window.addEventListener('hashchange', showPage);
const goTo = page => { if (location.hash === `#${page}`) showPage(); else location.hash = `#${page}`; };
function openSensor(id) { S.sensor = id; goTo('sensors'); }
ACTIONS.go = goTo;
ACTIONS.sensor = openSensor;
ACTIONS.theme = () => { toggleTheme(); scheduleAll(); };
// Show another picture large. On a page without the choice, the pass page opens with it.
ACTIONS.main = key => {
  if (!(S.page in S.mains)) { S.mains.live = key; goTo('live'); return; }
  S.mains[S.page] = key; S.cursor = null;
  syncSubscriptions(); schedule('stage', 'feeds', 'page');
};

// The three steps of an inspection: [class, text under the name].
function railSteps() {
  const t = simT(), st = simState(), n = Findings.fromFusion(S.fusion).length;
  const done = openInspection(), found = done ? done.findings.length : n;
  const verdict = done && (done.state === 'aborted' ? ['wait', 'Aborted'] : ['ok', found ? `${found} finding${found === 1 ? '' : 's'}` : 'Nothing found']);
  if (!hasPass() || t === null || st === 'idle') return { live: ['wait', 'Waiting'], robot: ['wait', 'Waiting'], result: verdict || ['wait', 'Waiting'] };
  const phases = S.phases, start = phases.length ? phases[0].t : null, end = passEnd();
  const inPass = start === null ? t < (S.status.pass_sim_s || end) - 1e-3 && st !== 'completed' : t < start;
  const live = inPass ? ['cur', `${seconds(t)}, ${n} finding${n === 1 ? '' : 's'}`] : ['ok', `${found} finding${found === 1 ? '' : 's'}`];
  let robot = ['wait', 'Waiting'];
  if (start !== null && t >= start) {
    const back = phases[phases.length - 1].phase === null && t >= phases[phases.length - 1].t - 1e-3;
    robot = back ? ['ok', `Photographed ${Timeline.photos(phases, end).length} point(s)`]
      : ['cur', Timeline.sentence({ phases, order: waypointOrder(), t, end, state: st })];
  } else if (start === null && (done || st === 'completed')) robot = ['wait', isReplay() && done && done.missions ? 'Not recorded' : 'Not sent'];
  const result = verdict || (S.inspection && !inPass && robot[0] !== 'cur' ? ['cur', 'Compiling'] : ['wait', 'Waiting']);
  return { live, robot, result };
}
function renderRail() {
  const steps = railSteps();
  for (const [k, [cls, text]] of Object.entries(steps)) {
    const a = $(`rail-${k}`).closest('a');
    a.classList.remove('wait', 'cur', 'ok'); a.classList.add(cls);
    $(`rail-${k}`).textContent = text;
  }
  const busy = !isReplay() && S.conn && ['running', 'paused', 'mission'].includes(simState());
  $('rail-pass').textContent = isReplay() ? passTime(S.cfg.replay_pass) : busy ? 'Inspecting' : S.conn ? 'Simulator ready'
    : procActive() ? `Simulator ${PROC_LABEL[procState()]}` : 'No inspection open';
  $('btn-new').hidden = busy;
  $('btn-stop').hidden = !procActive();
  $('btn-stop').disabled = procState() === 'stopping';
  $('btn-stop').textContent = procState() === 'stopping' ? 'Stopping' : 'Stop simulator';
  $('rail-sensors').textContent = `${instruments().length} instruments`;
  $('rail-history').textContent = S.inspections ? `${S.inspections.length} inspections` : '';
  $('conn-dot').className = `dot ${S.conn ? 'ok' : 'off'}`;
  $('conn-text').textContent = !S.linked ? 'Gateway disconnected' : isReplay() ? 'Replay' : S.conn ? 'Simulator connected' : 'Simulator not connected';
  $('btn-theme').textContent = currentTheme() === 'dark' ? 'Light' : 'Dark';
}
// Pages that show a pass say what to do when there is none.
function renderNoPass() {
  const none = FULL_PAGES.includes(S.page) && !hasPass();
  const page = $(`page-${S.page}`);
  page.classList.toggle('none', none);
  const box = page.querySelector('.empty');
  if (none) put(box, procActive() ? '<h2>The simulator is starting</h2><p>Loading the scene takes 1 to 2 minutes.</p><div><button class="cta" data-act="go:new">Show progress</button></div>'
    : '<h2>No inspection running</h2><p>Start a new one in Isaac Sim on this machine, or open an earlier one and drag through it second by second.</p>' +
      '<div><button class="cta" data-act="go:new">New inspection</button><button class="gb" data-act="go:history">Open history</button></div>');
  return none;
}
