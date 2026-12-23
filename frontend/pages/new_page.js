// New inspection: choose the cart, the faults and the options, then start the simulator. The first pass starts by itself once the
// simulator is ready (shell/sim_process.js).
'use strict';

let pickedEnd = null;                                        // the wheel end the switches are for: "1_left"
const pickedPlace = () => { const [axle, side] = pickedEnd.split('_'); return { axle: +axle, side }; };
const isAt = (d, p) => d.axle === p.axle && d.side === p.side;
const findFault = (key, type) => launchDraft()[key].find(d => d.type === type && isAt(d, pickedPlace()));

ACTIONS.end = e => { pickedEnd = e; schedule('page'); };
ACTIONS.opt = a => { const [k, v] = a.split('='); launchDraft()[k] = v === '1'; draftChanged(); };
ACTIONS.fault = a => {
  const [key, type] = a.split('.'), list = launchDraft()[key], x = findFault(key, type), amount = FAULT_FORMS[key].amount;
  if (x) list.splice(list.indexOf(x), 1);
  else { const [lo, hi] = S.sim.schema[key].types[type][amount]; list.push({ type, ...pickedPlace(), [amount]: Math.round((lo + hi) / 2) }); }
  draftChanged();
};

// The cart from above, not to scale: axle 1 leads, the cart travels to the left, its left side is up.
const PLAN = { w: 560, h: 460, first: 150, span: 260, left: 72, right: 388, rails: [105, 355] };
function cartPlanSvg(d) {
  const { axles, sides } = S.sim.schema.defects;
  const rails = PLAN.rails.map(y => `<path d="M0 ${y}H${PLAN.w}" stroke="var(--line2)" stroke-width="16"/>`).join('');
  const wrap = body => `<svg class="cart" viewBox="0 0 ${PLAN.w} ${PLAN.h}" role="group" aria-label="Cart seen from above">${rails}${body}</svg>`;
  if (d.empty) return wrap('<text x="280" y="235" text-anchor="middle" class="d">Empty track: record the background without a cart</text>');
  const X = i => PLAN.first + (axles.length > 1 ? (i * PLAN.span) / (axles.length - 1) : PLAN.span / 2);
  const wheel = (axle, i, side) => {
    const id = `${axle}_${side}`, name = Labels.locationLabel(`axle_${id}`), x = X(i), y = PLAN[side], on = id === pickedEnd;
    const faults = Object.entries(FAULT_FORMS).flatMap(([key, form]) => d[key].filter(f => isAt(f, { axle, side }))
      .map(f => `${FAULT_LABEL[f.type] || f.type} ${form.sign}${f[form.amount]} ${form.unit}`));
    return `<g data-act="end:${id}" tabindex="0" role="button" aria-label="${esc(name)}">` +
      `<rect x="${x - 58}" y="${y - 24}" width="116" height="48" rx="10" fill="${faults.length ? 'var(--bad)' : 'var(--grid)'}" stroke="${on ? 'var(--ink)' : 'transparent'}" stroke-width="4"/>` +
      `<circle cx="${x}" cy="${y}" r="9" fill="var(--pap)"/>` +
      `<text x="${x}" y="${side === 'left' ? y - 34 : y + 48}" text-anchor="middle" style="font-weight:${on ? 600 : 400}">${esc(faults.join(', ') || name)}</text></g>`;
  };
  return wrap(axles.map((_, i) => `<path d="M${X(i)} ${PLAN.left}V${PLAN.right}" stroke="var(--dim)" stroke-width="12"/>`).join('') +
    '<rect x="215" y="66" width="130" height="328" rx="8" fill="var(--pap)" stroke="var(--ink)" stroke-width="2.5"/>' +
    '<text x="280" y="226" text-anchor="middle">Cart</text><text x="280" y="250" text-anchor="middle" class="d">← travel</text>' +
    axles.flatMap((a, i) => sides.map(side => wheel(a, i, side))).join(''));
}
function faultRow(key, form, type, [lo, hi]) {
  const x = findFault(key, type), name = esc(FAULT_LABEL[type] || type);
  return `<div class="fl"><button data-act="fault:${key}.${type}" class="sw ${x ? 'on' : ''}" role="switch" aria-checked="${Boolean(x)}"><i></i>${name}</button>` +
    `${x ? `<input type="range" data-amount="${key}.${type}" min="${lo}" max="${hi}" step="1" value="${x[form.amount]}" aria-label="${name}"><b>${form.sign}${x[form.amount]} ${form.unit}</b>` : ''}</div>`;
}
function faultsHtml(d) {
  if (d.empty) return '<h3>Empty track</h3><p class="dim">No cart and no faults. Recorded as the background baseline.</p>';
  return `<h3>${esc(Labels.locationLabel(`axle_${pickedEnd}`))}</h3><p class="dim">Click a wheel on the left to change the place. The faults you pick appear on this side.</p>` +
    Object.entries(FAULT_FORMS).flatMap(([key, form]) =>
      Object.entries(S.sim.schema[key].types).map(([type, spec]) => faultRow(key, form, type, spec[form.amount]))).join('');
}
function optionsHtml(d) {
  const pick = (name, key, yes, no) => `<span class="oo"><label>${name}</label>${segHtml('opt', [[`${key}=1`, yes], [`${key}=0`, no]], `${key}=${d[key] ? 1 : 0}`)}</span>`;
  return pick('Cart', 'empty', 'Empty track', 'With cart') +
    `<span class="oo"><label for="opt-speed">Speed m/s</label><input id="opt-speed" type="number" min="0.05" step="0.05" value="${d.speed_mps}"></span>` +
    pick('Cameras', 'rgb', 'On', 'Off') + pick('Record performance', 'profile', 'On', 'Off') + pick('Save recording', 'save', 'Save', 'Don\'t save');
}
// The last row: the command and the start button, the simulator's output while it starts, or what the running one allows.
function goHtml() {
  const p = S.sim.process || {}, st = procState();
  const stop = procActive() ? `<button class="cta halt" data-act="stopSim" ${st === 'stopping' ? 'disabled' : ''}>Stop simulator</button>` : '';
  if (S.conn && !isReplay()) {
    return ['idle', 'completed'].includes(simState())
      ? `<p>The simulator is running; you can run another pass. It uses the options it started with; stop the simulator to change the faults.</p><button class="cta" data-act="again">Run another pass</button>${stop}`
      : `<p>Inspecting.</p><button class="cta" data-act="go:live">Watch it</button>${stop}`;
  }
  if (!S.sim.enabled) return '<p>The gateway does not allow starting the simulator from here (sim_launch.enabled in config/ui/viewer.yaml). Run sim/live.py in a terminal instead.</p>';
  if (procActive()) return `<pre class="log">${esc((p.log_tail || []).slice(-4).join('\n')) || 'Waiting for simulator output'}</pre>${stop}`;
  const failed = st === 'exited' && p.exit_code;
  return `${failed ? `<p class="bad">The simulator last exited abnormally, exit code ${esc(p.exit_code)}. Log: ${esc(p.log || '')}</p>` : `<code>${esc(commandText(launchOptions()))}</code>`}` +
    '<button class="cta" data-act="launch">Start simulator</button>';
}
function renderNew() {
  const page = $('page-new');
  $('new-title').textContent = procState() === 'starting' ? 'The simulator is starting, about 1 to 2 minutes' : 'New inspection';
  if (!S.sim) return;
  const d = launchDraft(), sc = S.sim.schema;
  page.classList.toggle('locked', !isReplay() && (procActive() || S.conn));
  if (sc) {
    if (!pickedEnd) { const f = [...d.defects, ...d.sound_defects][0]; pickedEnd = f ? `${f.axle}_${f.side}` : `${sc.defects.axles[0]}_${sc.defects.sides[0]}`; }
    put($('new-cart'), cartPlanSvg(d));
    if (!page.querySelector('input:active')) {                       // a slider being dragged is left alone
      put($('new-faults'), faultsHtml(d));
      if (document.activeElement !== $('opt-speed')) put($('new-options'), optionsHtml(d));
    }
  }
  put($('new-go'), goHtml());
}
$('page-new').addEventListener('input', e => {
  if (!e.target.dataset.amount) return;
  const [key, type] = e.target.dataset.amount.split('.'), form = FAULT_FORMS[key], x = findFault(key, type);
  x[form.amount] = +e.target.value;
  e.target.nextElementSibling.textContent = `${form.sign}${x[form.amount]} ${form.unit}`;
  draftChanged();
});
$('page-new').addEventListener('change', e => {
  if (e.target.id === 'opt-speed') {
    if (+e.target.value > 0) launchDraft().speed_mps = +e.target.value;
    e.target.blur();
  }
  draftChanged();
});
