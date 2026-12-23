// Pass: one large picture, the other pictures as a strip, and the numbers of the pass in a panel that can be closed.
'use strict';

const THUMB_KINDS = ['rgb', 'thermal', 'acoustic'];
// The strip: the cameras and the arrays in the order they are configured, then the cloud and the map. The picture that is
// large leaves its place to the simulator picture, so nothing is drawn twice.
function liveThumbs() {
  const keys = [...instruments().filter(i => THUMB_KINDS.includes(i.type)).map(i => i.id), 'cloud', 'map'];
  return keys.map(k => (k === S.mains.live ? 'sim' : k));
}
ACTIONS.data = () => { S.dataOpen = !S.dataOpen; scheduleAll(); };

function renderLive() {
  if (renderNoPass()) return;
  $('live-title').textContent = stepSentence();
  $('btn-data').hidden = S.dataOpen;
  $('page-live').classList.toggle('wd', S.dataOpen);
  const keys = liveThumbs(), strip = $('live-thumbs');
  strip.style.setProperty('--n', keys.length);
  put(strip, keys.map(k => thumbHtml(k)).join(''));
  const panel = $('live-data');
  panel.hidden = !S.dataOpen;
  if (!S.dataOpen) return;
  put($('live-findings'), Findings.fromFusion(S.fusion).map(f =>
    `<button class="fc" data-act="see:${esc(f.key)}" title="Show in the point cloud"><span class="dim">${esc(findingName(f))}</span>${measureHtml(f)}</button>`).join('')
    || `<p class="dim nf">${noFindingText()}</p>`);
  const charts = ['heat', 'sound', ...levelCharts(), 'speed', 'voxels', 'proc', 'latency', ...(S.series.step ? ['step'] : [])];
  put($('live-charts'), charts.map(chartHtml).join(''));
  renderCharts(panel);
}
