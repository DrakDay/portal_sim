// Controls more than one page shows, and the state they write.
//
// Split out in Commit 5.2 (2026-12-20) to cut a cross-page call: the scan point budget lived in
// pages/sensors_page.js and pages/fusion_page.js called budgetCfg() and bindBudgetControl() across into
// it. That worked only because index.html happens to load the sensors page first -- reorder the two
// scripts and the fusion page's layer menu throws on load. Neither page owns this control: the fusion
// page's layer menu and the sensors page's LiDAR panel both show it, and both write the same setting.
//
// The budget is display only. It bounds the points the gateway puts in a scan preview for THIS browser
// (backend/state.py set_max_points_per_scan, which re-decimates the cached scans); fusion and recording
// always use every point, and the hint under the slider says so.
'use strict';

function budgetCfg() { return S.disp && S.disp.scan_point_budget; }

function budgetControlHtml(cls = 'ctl') {
  const b = budgetCfg();
  if (!b) return '';
  const cur = S.scanPointBudget ?? b.default;
  return `<div class="${cls}">每圈显示点数 <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}">` +
    `<span class="mono" data-budget-val>${fmtInt(cur)}</span></div>` +
    '<div class="hint">只影响发给浏览器的抽稀显示；融合与录制始终用全部点。</div>';
}

// The compact spelling the fusion page's layer menu uses, which built its own markup from budgetCfg().
function budgetSliderHtml() {
  const b = budgetCfg();
  if (!b) return '';
  const cur = S.scanPointBudget ?? b.default;
  return `<div class="budget">每圈 <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}">` +
    `<span class="mono" data-budget-val>${fmtInt(cur)}</span> 点</div>`;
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

if (typeof module !== 'undefined') module.exports = { budgetCfg, budgetControlHtml, budgetSliderHtml, bindBudgetControl };
