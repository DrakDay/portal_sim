// The simulator process and the data source: start and stop through the gateway (/api/sim), live or a recorded pass
// (/api/source). Changing the source reloads the page, so what to do next is kept in this tab's session storage.
'use strict';

const PROC_LABEL = { stopped: 'not running', starting: 'starting', running: 'running', stopping: 'stopping', exited: 'exited' };
const procState = () => (S.sim && S.sim.process && S.sim.process.state) || 'stopped';
const procActive = () => ['starting', 'running', 'stopping'].includes(procState());

// ---- the next step: { launch: options } start the simulator, { start: {save} } start a pass, { seek }, { play }
const NEXT_KEY = 'portal.next';
const nextStep = () => JSON.parse(sessionStorage.getItem(NEXT_KEY) || '{}');
const setNext = n => sessionStorage.setItem(NEXT_KEY, JSON.stringify(n));
let stepping = false;
async function runNextStep() {
  const n = nextStep();
  if (stepping || !S.cfg || !Object.keys(n).length) return;
  stepping = true;
  try {
    if (isReplay()) {
      if (!S.status || simState() !== 'idle' || (n.seek === undefined && !n.play)) return;
      setNext({});
      if (n.seek !== undefined) await send('seek', { t: n.seek }); else await send('start');
    } else if (n.launch) {
      if (!S.sim) return;
      setNext({ start: n.start });
      if (!S.conn && !procActive() && !await simPost({ action: 'start', options: n.launch })) setNext({});
    } else if (n.start) {
      if (procState() === 'exited') { setNext({}); return; }
      if (!S.conn || !S.status || !['idle', 'completed'].includes(simState())) return;
      setNext({});
      if (await send('start', { save: n.start.save })) location.hash = '#live';
    } else setNext({});
  } finally { stepping = false; }
}

async function loadSim() {
  try { S.sim = await (await fetch('/api/sim')).json(); } catch (_) { return; }        // polled: the next one may work
  schedule('rail', 'page');
  runNextStep();
}
async function simPost(body) {
  try {
    const r = await post('/api/sim', body);
    if (r.ok) S.sim.process = r.process; else showAck(r.error, true);
    schedule('rail', 'page');
    return r.ok;
  } catch (e) { showAck(String(e), true); return false; }
}
// Change what the viewer shows; the gateway then tells every tab to reload.
async function openSource(body, next = {}) {
  setNext(next);
  S.pending = true; schedule('rail', 'page');
  try {
    const r = await post('/api/source', body);
    if (r.ok) { location.reload(); return; }
    showAck(`Cannot open: ${r.error}`, true);
  } catch (e) { showAck(String(e), true); }
  setNext({}); S.pending = false; schedule('rail', 'page');
}
const openRecording = (pass, next, page = 'live') => { location.hash = `#${page}`; return openSource({ kind: 'replay', pass }, next); };

ACTIONS.stopSim = () => {
  const busy = ['running', 'paused', 'mission'].includes(simState()) && S.conn;
  if (busy && !confirm('Stop the simulator? The inspection in progress will be aborted.')) return;
  setNext({});
  simPost({ action: 'stop' });
};
