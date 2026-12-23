// Re-inspection: the robot's walk to the inspection points and its photographs. The plan (points, tolerances, cameras) is
// configuration; the position, the step and the pictures come from the simulator or a recording.
'use strict';

// Outcome of one point (portal_core/robot/mission.py WaypointOutcome).
const OUTCOME_LABEL = { captured: 'photographed', timeout: 'timed out, no photo', skipped: 'skipped', mission_timeout: 'mission timed out' };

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
  if (!S.cfg.robot) return 'The robot is not enabled (enabled in config/platforms/robot.yaml)';
  if (isReplay()) return 'The robot cannot be sent during a replay';
  if (robotLive()) return 'Only one mission at a time';
  if (!st.mission_ready) return 'Run a pass before sending the robot';
  return S.conn && ['idle', 'completed', 'running'].includes(simState()) ? null : 'The simulator is not ready yet';
}
function pointState(w, photo, taken) {
  const live = robotLive(), outcome = live && live.outcomes && live.outcomes[w.id];
  const got = S.cfg.robot.ptz.streams.map(s => S.robotFrames[s.stream]).find(got => got && got.waypoint_id === w.id);
  if (outcome && outcome !== 'captured') return OUTCOME_LABEL[outcome] || outcome;
  if (taken) return `${OUTCOME_LABEL.captured} at ${seconds(photo.t)}${got && !got.saved ? ', not saved' : ''}`;
  const step = Timeline.at(Timeline.steps(S.phases, passEnd()), simT() ?? -1);
  if (!step || step.waypoint !== w.id) return 'Not reached yet';
  return step.kind === 'shoot' ? 'Photographing' : 'On the way';
}
// One inspection point: when it was photographed, how the robot stood, how the camera was set.
function pointCard(w) {
  const photo = Timeline.photos(S.phases, passEnd()).find(p => p.waypoint === w.id), taken = photo && (simT() ?? -1) >= photo.t;
  const report = openReport(), kept = report && taken && report.photos.find(p => p.waypoint === w.id), aim = kept && kept.pose && kept.pose.aim;
  return `<button data-act="shot:${photo ? photo.t : ''}" ${photo && isReplay() ? '' : 'disabled'}><b>${Labels.capital(Timeline.pointLabel(w.id, waypointOrder()))}</b>` +
    `<span>${esc(pointState(w, photo, taken))}</span><span class="dim">${aim ? `Stopped ${fmt(aim.yaw_error_deg, 1)}° off, PTZ corrected` : `Heading ${fmt(w.yaw_deg, 0)}°`}</span>` +
    `<span class="dim">Zoom ${w.ptz.zoom}×, tilt ${w.ptz.tilt_deg}°</span></button>`;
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
  btn.textContent = robotLive() && !isReplay() ? 'Robot is out' : 'Send robot';
  label.hidden = isReplay();
  label.title = during ? 'Recorded with this pass; the pass decides whether it is saved' : 'Unticked: watch only, nothing saved';
  box.disabled = during || !S.conn;
  if (during) box.checked = missionWillSave();
}
function renderRobot() {
  if (renderNoPass()) return;
  const r = S.cfg.robot, m = robotLive();
  $('robot-title').textContent = m || S.phases.length ? stepSentence() : r ? 'Robot at the dock' : 'Robot not enabled';
  renderDispatch();
  put($('robot-views'), robotFeeds().map(k => thumbHtml(k === S.mains.robot ? 'sim' : k)).join(''));
  put($('robot-mission'), !r ? '' : r.waypoints.map(pointCard).join('') +
    `<p class="dim">${m && m.failure ? `<span class="bad">Not finished: ${esc(m.failure)}</span><br>` : ''}` +
    `Tolerance ${fmt(r.mission.arrive_tolerance_m, 2)} m and ${fmt(r.mission.arrive_yaw_tolerance_deg, 0)}°. Holds still ${fmt(r.mission.settle_s, 1)} s at a point before photographing.</p>`);
}
