// Simulator launch panel: options, start and stop of sim/live.py through the backend (/api/sim).
'use strict';
// ---------------------------------------------------------------- live simulator process: options, start, stop
const FAULT_LABEL = { hot_bearing: '轴承过热', hot_wheel: '车轮过热' };
const PROC_LABEL = { stopped: '未运行', starting: '启动中（加载场景）…', running: '运行中', stopping: '正在停止…', exited: '已退出' };
async function loadSim() {
  try { S.sim = await (await fetch('/api/sim')).json(); } catch (_) { return; }
  if (S.sim.enabled && !S.simDraft) {
    const sc = S.sim.schema;
    S.simDraft = { empty: sc.empty.default, speed_mps: sc.speed_mps.default, rgb: sc.rgb.default,
                   profile: Boolean(sc.profile && sc.profile.default), defects: sc.defects.default.map(d => ({ ...d })) };
    renderSimForm();
  }
  if (procState() !== S.simFormState) { S.simFormState = procState(); renderSimForm(); }   // rebuild only on change
  renderSimPanel();
}
function procState() { return (S.sim && S.sim.process && S.sim.process.state) || 'stopped'; }
const procActive = () => ['starting', 'running', 'stopping'].includes(procState());
function simOptions() {
  const d = S.simDraft;
  return { empty: d.empty, speed_mps: d.speed_mps, rgb: d.rgb, profile: d.profile, defects: d.empty ? [] : d.defects };
}
function simCommandPreview() {
  const o = simOptions(), f = [];
  if (o.empty) f.push('--empty');
  f.push('--speed', String(o.speed_mps), '--rgb', o.rgb ? 'on' : 'off');
  if (o.profile) f.push('--profile');
  for (const d of o.defects) f.push('--defect', `${d.type}:${d.axle}:${d.side}:${d.delta_c}`);
  return `& "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py ${f.join(' ')}`;
}
function renderSimForm() {
  if (!S.simDraft || !S.sim || !S.sim.schema) return;
  const d = S.simDraft, sc = S.sim.schema.defects, dis = procActive();
  document.querySelectorAll('#opt-cart button').forEach(b => { b.classList.toggle('active', (b.dataset.v === 'empty') === d.empty); b.disabled = dis; });
  document.querySelectorAll('#opt-rgb button').forEach(b => { b.classList.toggle('active', (b.dataset.v === 'on') === d.rgb); b.disabled = dis; });
  document.querySelectorAll('#opt-profile button').forEach(b => { b.classList.toggle('active', (b.dataset.v === 'on') === d.profile); b.disabled = dis; });
  const pr = S.sim.profiling;
  $('opt-profile-hint').textContent = pr && pr.recording ? `网关正在记录：${pr.session}` : '记录写入 wip/data/profiles/';
  const sp = $('opt-speed');
  if (document.activeElement !== sp) sp.value = d.speed_mps;
  sp.disabled = dis;
  $('opt-speed-hint').textContent = `配置默认 ${S.sim.schema.speed_mps.default} m/s`;
  const types = Object.keys(sc.types);
  $('opt-defects').innerHTML = d.empty ? '<div class="hint">空轨时不注入故障。</div>' : (d.defects.length ? d.defects.map((x, i) => {
    const rng = (sc.types[x.type] || {}).delta_c || [0, 0];
    return `<div class="defect-row" data-i="${i}">` +
      `<select data-f="type" ${dis ? 'disabled' : ''}>${types.map(t => `<option value="${t}" ${t === x.type ? 'selected' : ''}>${FAULT_LABEL[t] || t}</option>`).join('')}</select>` +
      `第<select data-f="axle" ${dis ? 'disabled' : ''}>${sc.axles.map(a => `<option value="${a}" ${a === x.axle ? 'selected' : ''}>${a}</option>`).join('')}</select>轴` +
      `<select data-f="side" ${dis ? 'disabled' : ''}>${sc.sides.map(v => `<option value="${v}" ${v === x.side ? 'selected' : ''}>${sideLabel(v)}</option>`).join('')}</select>` +
      `温升 <input type="number" data-f="delta_c" value="${x.delta_c}" min="${rng[0]}" max="${rng[1]}" step="1" ${dis ? 'disabled' : ''}> °C` +
      `<span class="hint">${rng[0]}–${rng[1]}</span>` +
      `<button class="del" data-del="${i}" title="删除" ${dis ? 'disabled' : ''}>×</button></div>`;
  }).join('') : '<div class="hint">无故障（健康过车）。</div>');
  $('opt-add-defect').disabled = dis || d.empty;
  $('opt-cmd').textContent = simCommandPreview();
}
function renderSimPanel() {
  const live = Boolean(S.cfg) && !isReplay();
  const sim = S.sim;
  const btn = $('btn-sim');
  btn.hidden = !live;
  const st = procState();
  $('sim-dot').className = `dot ${S.conn ? 'ok' : st === 'starting' ? 'warn' : st === 'exited' && sim.process.exit_code ? 'err' : 'off'}`;
  $('sim-btn-text').textContent = S.conn ? '仿真 · 已连接' : `仿真 · ${PROC_LABEL[st] || st}`;
  const stopBtn = $('btn-sim-stop');                     // always reachable in the top bar, not only in the panel
  stopBtn.hidden = !live || !sim || !sim.enabled || !['starting', 'running'].includes(st);
  const auto = live && !S.conn;
  const panel = $('sim-panel');
  panel.hidden = S.page !== 'fusion' || !(S.simPanelOpen || (auto && !S.simPanelDismissed));
  if (panel.hidden || !sim) return;
  if (!sim.enabled) {
    $('sim-state').textContent = '查看器启动已关闭（viewer.sim_launch.enabled）';
    $('opt-cmd').textContent = '& "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py';
    $('sim-start').hidden = true; $('sim-stop').hidden = true;
    return;
  }
  const proc = sim.process || {};
  $('sim-state').textContent = S.conn && !procActive() ? '已连接到在别处启动的仿真' : (PROC_LABEL[st] || st) +
    (st === 'exited' ? `（退出码 ${proc.exit_code}）` : '') + (S.conn ? ' · 已连接' : '');
  $('sim-start').hidden = procActive() || S.conn;
  $('sim-start').textContent = st === 'exited' ? '重新启动实时仿真' : '启动实时仿真';
  $('sim-stop').hidden = !procActive();
  const log = $('sim-log');
  log.hidden = !(proc.log_tail && proc.log_tail.length);
  if (!log.hidden) {
    const atEnd = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
    log.textContent = proc.log_tail.join('\n');
    if (atEnd) log.scrollTop = log.scrollHeight;
  }
  $('sim-foot-hint').textContent = S.conn ? '仿真已就绪：关闭此面板，按「▶ 开始」跑一遍过车。'
    : st === 'starting' ? `日志：${proc.log || '—'}` : '场景加载约 1–2 分钟；每次「▶ 开始」跑一遍过车并写入 runs/。';
}
function simError(msg) { const e = $('sim-error'); e.hidden = !msg; e.textContent = msg || ''; }
$('btn-sim').addEventListener('click', () => {
  const open = $('sim-panel').hidden;
  S.simPanelOpen = open; S.simPanelDismissed = !open;
  if (open && S.page !== 'fusion') location.hash = '#fusion';
  loadSim(); renderSimPanel();
});
$('sim-panel-close').addEventListener('click', () => { S.simPanelOpen = false; S.simPanelDismissed = true; renderSimPanel(); });
$('opt-cart').addEventListener('click', e => { const b = e.target.closest('[data-v]'); if (!b || b.disabled) return; S.simDraft.empty = b.dataset.v === 'empty'; renderSimForm(); });
$('opt-rgb').addEventListener('click', e => { const b = e.target.closest('[data-v]'); if (!b || b.disabled) return; S.simDraft.rgb = b.dataset.v === 'on'; renderSimForm(); });
$('opt-profile').addEventListener('click', e => { const b = e.target.closest('[data-v]'); if (!b || b.disabled) return; S.simDraft.profile = b.dataset.v === 'on'; renderSimForm(); });
$('opt-speed').addEventListener('change', e => { const v = +e.target.value; if (v > 0) S.simDraft.speed_mps = v; renderSimForm(); });
$('opt-add-defect').addEventListener('click', () => {
  const sc = S.sim.schema.defects, used = new Set(S.simDraft.defects.map(d => `${d.type}:${d.axle}:${d.side}`));
  let pick = null;                                        // first (type, axle, side) not injected yet
  for (const t of Object.keys(sc.types)) for (const a of sc.axles) for (const v of sc.sides) if (!pick && !used.has(`${t}:${a}:${v}`)) pick = [t, a, v];
  if (!pick) return;
  const r = sc.types[pick[0]].delta_c;
  S.simDraft.defects.push({ type: pick[0], axle: pick[1], side: pick[2], delta_c: Math.round((r[0] + r[1]) / 2) });
  renderSimForm();
});
$('opt-defects').addEventListener('change', e => {
  const row = e.target.closest('[data-i]'); if (!row) return;
  const x = S.simDraft.defects[+row.dataset.i], f = e.target.dataset.f;
  x[f] = f === 'axle' ? +e.target.value : f === 'delta_c' ? +e.target.value : e.target.value;
  if (f === 'type') { const r = S.sim.schema.defects.types[x.type].delta_c; x.delta_c = Math.min(r[1], Math.max(r[0], x.delta_c)); }
  renderSimForm();
});
$('opt-defects').addEventListener('click', e => {
  const b = e.target.closest('[data-del]'); if (!b) return;
  S.simDraft.defects.splice(+b.dataset.del, 1); renderSimForm();
});
async function simPost(body) {
  simError(null);
  try {
    const r = await (await fetch('/api/sim', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) })).json();
    if (!r.ok) simError(r.error);
    else S.sim.process = r.process;
  } catch (err) { simError(String(err)); }
  renderSimForm(); renderSimPanel();
}
$('sim-start').addEventListener('click', () => simPost({ action: 'start', options: simOptions() }));
$('sim-stop').addEventListener('click', () => simPost({ action: 'stop' }));
$('btn-sim-stop').addEventListener('click', () => {
  if (!confirm('停止 Isaac 仿真进程？正在进行的一遍会结束并写入 runs/。')) return;
  S.simPanelDismissed = false;                           // panel reopens with the options and「启动」once disconnected
  simPost({ action: 'stop' });
});
