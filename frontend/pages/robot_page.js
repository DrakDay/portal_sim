// 复检: the robot's walk to the inspection points and its photographs. The plan (points, tolerances, cameras) is
// configuration; the position, the step and the pictures come from the simulator or a recording.
'use strict';

// Outcome of one point (portal_core/robot/mission.py WaypointOutcome).
const OUTCOME_LABEL = { captured: '已拍照', timeout: '超时，没有拍到', skipped: '跳过', mission_timeout: '任务超时' };

// The live mission, published in the session status while the robot is out.
function robotLive() {
  const m = S.status && S.status.mission;
  return m && m.active ? m : null;
}
// The pictures on the right: the map and each camera head, its live stream when it has one.
function robotFeeds() {
  const r = S.cfg.robot;
  return ['map', ...(r && r.ptz && r.ptz.enabled ? r.ptz.streams.map(s => s.live_stream || s.stream) : [])];
}
// A robot sent during a pass records into that pass, so the pass's own choice governs. Sent from idle or after a pass, it
// opens a recording of its own and the box decides.
const inPass = () => ['running', 'mission'].includes(simState());
function missionWillSave() {
  return inPass() ? Boolean(S.status && S.status.saving) : $('mission-save').checked;
}
function dispatchRobot(save) { send('mission', { save: !!save }); }
ACTIONS.dispatch = () => dispatchRobot(missionWillSave());

// Why the robot cannot be sent now, or null. Its physics is ready once the timeline has run (`mission_ready`); sent before
// that, the mission fails.
function dispatchBlocked() {
  const st = S.status || {};
  if (!S.cfg.robot) return '没有启用机器狗（config/platforms/robot.yaml 的 enabled）';
  if (isReplay()) return '回放里不能派出机器狗';
  if (robotLive()) return '一次只能派出一个任务';
  if (!st.mission_ready) return '先过一次车，才能派出机器狗';
  return S.conn && ['idle', 'completed', 'running'].includes(simState()) ? null : '仿真还没有准备好';
}
function pointState(w, photo, taken) {
  const live = robotLive(), outcome = live && live.outcomes && live.outcomes[w.id];
  const got = S.cfg.robot.ptz.streams.map(s => S.robotFrames[s.stream]).find(got => got && got.waypoint_id === w.id);
  if (outcome && outcome !== 'captured') return OUTCOME_LABEL[outcome] || outcome;
  if (taken) return `${seconds(photo.t)}${OUTCOME_LABEL.captured}${got && !got.saved ? '，没有保存' : ''}`;
  const step = Timeline.at(Timeline.steps(S.phases, passEnd()), simT() ?? -1);
  if (!step || step.waypoint !== w.id) return '还没到';
  return step.kind === 'shoot' ? '正在拍照' : '正在去';
}
// One inspection point: when it was photographed, how the robot stood, how the camera was set.
function pointCard(w) {
  const photo = Timeline.photos(S.phases, passEnd() + 1).find(p => p.waypoint === w.id), taken = photo && (simT() ?? -1) >= photo.t;
  const report = openReport(), kept = report && taken && report.photos.find(p => p.waypoint === w.id), aim = kept && kept.pose && kept.pose.aim;
  return `<button data-act="shot:${photo ? photo.t : ''}" ${photo && isReplay() ? '' : 'disabled'}><b>${Timeline.pointLabel(w.id, waypointOrder())}</b>` +
    `<span>${esc(pointState(w, photo, taken))}</span><span class="dim">${aim ? `停下时偏了 ${fmt(aim.yaw_error_deg, 1)}°，云台已转正` : `朝向 ${fmt(w.yaw_deg, 0)}°`}</span>` +
    `<span class="dim">变焦 ${w.ptz.zoom}×，俯仰 ${w.ptz.tilt_deg}°</span></button>`;
}
// Go to a photograph: the camera large, at the moment it was taken.
ACTIONS.shot = t => {
  const key = robotFeeds().find(k => k !== 'map');
  if (key) ACTIONS.main(key);
  seekTo(+t);
};

function renderDispatch() {
  const btn = $('btn-mission'), box = $('mission-save'), label = $('mission-save-label'), why = dispatchBlocked(), during = inPass();
  btn.disabled = Boolean(why) || S.pending; btn.title = why || '';
  btn.textContent = robotLive() && !isReplay() ? '机器狗在外面' : '派出机器狗';
  label.hidden = isReplay();
  label.title = during ? '录进这次过车，是否保存由过车决定' : '不勾选时只看，不保存';
  box.disabled = during || !S.conn;
  if (during) box.checked = missionWillSave();
}
function renderRobot() {
  if (renderNoPass()) return;
  const r = S.cfg.robot, m = robotLive();
  $('robot-title').textContent = m || S.phases.length ? stepSentence() : r ? '机器狗在坞站' : '没有启用机器狗';
  renderDispatch();
  put($('robot-views'), robotFeeds().map(k => thumbHtml(k === S.mains.robot ? 'sim' : k)).join(''));
  put($('robot-mission'), !r ? '' : r.waypoints.map(pointCard).join('') +
    `<p class="dim">${m && m.failure ? `<span class="bad">没有完成：${esc(m.failure)}</span><br>` : ''}` +
    `容差 ${fmt(r.mission.arrive_tolerance_m, 2)} m 和 ${fmt(r.mission.arrive_yaw_tolerance_deg, 0)}°。到点后静止 ${fmt(r.mission.settle_s, 1)} 秒再拍。</p>`);
}
