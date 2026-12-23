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
  const verdict = done && (done.state === 'aborted' ? ['wait', '中断'] : ['ok', found ? `${found} 处异常` : '没有异常']);
  if (!hasPass() || t === null || st === 'idle') return { live: ['wait', '等待'], robot: ['wait', '等待'], result: verdict || ['wait', '等待'] };
  const phases = S.phases, start = phases.length ? phases[0].t : null, end = passEnd();
  const inPass = start === null ? t < (S.status.pass_sim_s || end) - 1e-3 && st !== 'completed' : t < start;
  const live = inPass ? ['cur', `${seconds(t)}，${n} 处异常`] : ['ok', `${found} 处异常`];
  let robot = ['wait', '等待'];
  if (start !== null && t >= start) {
    const back = phases[phases.length - 1].phase === null && t >= phases[phases.length - 1].t - 1e-3;
    robot = back ? ['ok', `拍了 ${Timeline.photos(phases, end).length} 个点`]
      : ['cur', Timeline.sentence({ phases, order: waypointOrder(), t, end, state: st })];
  } else if (start === null && (done || st === 'completed')) robot = ['wait', isReplay() && done && done.missions ? '没有录制' : '没有派出'];
  const result = verdict || (S.inspection && !inPass && robot[0] !== 'cur' ? ['cur', '正在整理'] : ['wait', '等待']);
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
  $('rail-pass').textContent = isReplay() ? passTime(S.cfg.replay_pass) : busy ? '正在巡检' : S.conn ? '仿真已就绪'
    : procActive() ? `仿真${PROC_LABEL[procState()]}` : '没有打开的巡检';
  $('btn-new').hidden = busy;
  $('btn-stop').hidden = !procActive();
  $('btn-stop').disabled = procState() === 'stopping';
  $('btn-stop').textContent = procState() === 'stopping' ? '正在停止' : '停止仿真';
  $('rail-sensors').textContent = `${instruments().length} 个仪器`;
  $('rail-history').textContent = S.inspections ? `${S.inspections.length} 次` : '';
  $('conn-dot').className = `dot ${S.conn ? 'ok' : 'off'}`;
  $('conn-text').textContent = !S.linked ? '网关断开' : isReplay() ? '回放' : S.conn ? '仿真已连接' : '仿真未连接';
  $('btn-theme').textContent = currentTheme() === 'dark' ? '浅色' : '深色';
}
// Pages that show a pass say what to do when there is none.
function renderNoPass() {
  const none = FULL_PAGES.includes(S.page) && !hasPass();
  const page = $(`page-${S.page}`);
  page.classList.toggle('none', none);
  const box = page.querySelector('.empty');
  if (none) put(box, procActive() ? '<h2>仿真正在启动</h2><p>场景加载约 1 到 2 分钟。</p><div><button class="cta" data-act="go:new">看进度</button></div>'
    : '<h2>没有在运行的巡检</h2><p>新建一次，在本机 Isaac Sim 里跑。或者打开以前的一次，拖动时间看每一秒。</p>' +
      '<div><button class="cta" data-act="go:new">新建巡检</button><button class="gb" data-act="go:history">打开历史巡检</button></div>');
  return none;
}
