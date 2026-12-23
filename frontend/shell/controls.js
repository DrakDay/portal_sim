// Controls more than one page shows: menus, choices, tables of names and values, the scan point budget.
//
// The budget is display only. It bounds the points the gateway puts in a scan preview for this browser
// (backend/state.py set_max_points_per_scan, which re-decimates the cached scans). Fusion and recording
// always use every point, and the hint under the slider says so.
'use strict';

function budgetCfg() { return S.disp && S.disp.scan_point_budget; }

function budgetControlHtml() {
  const b = budgetCfg();
  if (!b) return '';
  const cur = S.scanPointBudget ?? b.default;
  return `<div class="budget">Points shown per scan <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}">` +
    `<span class="mono" data-budget-val>${fmtInt(cur)}</span></div>` +
    '<div class="hint">Display only. Fusion and recording always use every point.</div>';
}

// Wire every budget slider under `root`. `input` only moves the readout; `change` posts it, so dragging
// the slider does not send a request per pixel.
function bindBudgetControl(root) {
  root.querySelectorAll('[data-budget]').forEach(el => {
    el.addEventListener('input', e => {
      root.querySelectorAll('[data-budget-val]').forEach(v => { v.textContent = fmtInt(+e.target.value); });
    });
    el.addEventListener('change', e => {
      S.scanPointBudget = Math.round(+e.target.value);
      postDisplay({ max_points_per_scan: S.scanPointBudget });
    });
  });
}


// ---- pieces of HTML. Each choice is [value, name].
const segHtml = (act, choices, current) => `<span class="seg">${choices.map(([v, name]) =>
  `<button data-act="${act}:${esc(v)}" class="${String(v) === String(current) ? 'on' : ''}">${esc(name)}</button>`).join('')}</span>`;
const menuHtml = (id, label, body) => `<details class="menu" data-menu="${id}"><summary class="gb">${esc(label)}</summary><div class="pop">${body}</div></details>`;
const choicesHtml = (act, choices, current) => choices.map(([v, name]) =>
  `<button data-act="${act}:${esc(v)}" class="${String(v) === String(current) ? 'on' : ''}">${esc(name)}</button>`).join('');
// rows: [name, HTML of the value]; a row that is null is left out.
const kvHtml = rows => `<dl class="kv">${rows.filter(Boolean).map(([k, v]) => `<dt>${esc(k)}</dt><dd>${v}</dd>`).join('')}</dl>`;

// Write a menu's host without closing the menu that is open in it.
function putMenus(el, html) {
  if (el.shownHtml === html) return;
  const open = [...el.querySelectorAll('details[open]')].map(d => d.dataset.menu);
  put(el, html);
  el.querySelectorAll('details').forEach(d => { d.open = open.includes(d.dataset.menu); });
}
function closeMenus(except = null) {
  document.querySelectorAll('details.menu[open]').forEach(d => { if (d !== except) d.open = false; });
}
document.addEventListener('click', e => closeMenus(e.target.closest('details.menu')));

if (typeof module !== 'undefined') module.exports = { budgetCfg, budgetControlHtml, bindBudgetControl, segHtml, menuHtml, kvHtml };
