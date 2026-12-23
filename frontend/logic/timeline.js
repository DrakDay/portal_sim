// One inspection as a row of steps on the pass clock: the cart passes, the robot walks to each point and photographs it,
// the robot returns. Built from the times the gateway reports (`phases`, lifecycle.cart_stopped_t). Nothing is guessed:
// a step that has not been reported is not drawn.
'use strict';

const Timeline = (() => {
  // Robot step (portal_core/robot/mission.py PhaseKind) -> the step the time bar shows.
  const WALKING = new Set(['undock', 'transit', 'approach', 'refine']);
  const SHOOTING = new Set(['settle', 'capture']);
  const RETURNING = new Set(['return', 'dock']);

  // What the robot is doing between phases[i] and phases[i + 1]. A walk belongs to the next point it reaches, and to the
  // way home when there is none.
  function robotStep(phases, i) {
    const p = phases[i];
    if (!p.phase) return null;
    if (SHOOTING.has(p.phase)) return { kind: 'shoot', waypoint: p.waypoint };
    if (RETURNING.has(p.phase)) return { kind: 'home', waypoint: null };
    if (!WALKING.has(p.phase)) return { kind: 'other', waypoint: p.waypoint || null };
    for (let k = i; k < phases.length && phases[k].phase; k++) {
      if (RETURNING.has(phases[k].phase)) break;
      if (phases[k].waypoint) return { kind: 'walk', waypoint: phases[k].waypoint };
    }
    return { kind: 'home', waypoint: null };
  }

  // phases: [{t, phase, waypoint}], phase null once the robot is home. end: the last time known on the pass clock.
  // Returns [{t0, t1, kind, waypoint, open}], kinds pass | walk | shoot | home | other, without gaps from 0. open: the robot
  // is still at it, so it goes on past t1.
  function steps(phases, end) {
    const list = phases || [];
    if (!(end > 0)) return [];
    const out = [{ t0: 0, t1: list.length ? list[0].t : end, kind: 'pass', waypoint: null }];
    list.forEach((p, i) => {
      const step = robotStep(list, i);
      if (!step) return;
      const open = i + 1 === list.length, t1 = open ? Math.max(end, p.t) : list[i + 1].t;
      const last = out[out.length - 1];
      if (last.kind === step.kind && last.waypoint === step.waypoint) Object.assign(last, { t1, open });
      else out.push({ t0: p.t, t1, ...step, open });
    });
    return out.filter(s => s.open || s.t1 > s.t0);
  }
  const at = (list, t) => list.find(s => t >= s.t0 && (s.open || t < s.t1)) || null;
  // A point has been photographed when the robot leaves it.
  const photos = (phases, end) => steps(phases, end).filter(s => s.kind === 'shoot' && !s.open)
    .map(s => ({ t: s.t1, waypoint: s.waypoint }));

  // "point 1": points are numbered in the order they are configured.
  function pointLabel(waypoint, order) {
    const i = (order || []).indexOf(waypoint);
    return i < 0 ? (waypoint || '') : `point ${i + 1}`;
  }
  function stepLabel(step, order) {
    if (step.kind === 'pass') return 'Pass';
    if (step.kind === 'walk') return `To ${pointLabel(step.waypoint, order)}`;
    if (step.kind === 'shoot') return 'Photo';
    return step.kind === 'home' ? 'Return' : 'Robot';
  }
  // What is going on at time t, as one sentence.
  function sentence(o) {
    const { phases, order, t, end, state, cartStoppedT } = o;
    if (t === null || t === undefined || state === 'idle') return 'Waiting for the cart';
    const step = at(steps(phases, end), t);
    if (!step) return (phases || []).length ? 'Robot back at the dock' : 'Pass finished';
    if (step.kind === 'walk') return `Robot walking to ${pointLabel(step.waypoint, order)}`;
    if (step.kind === 'shoot') return `Photographing at ${pointLabel(step.waypoint, order)}`;
    if (step.kind === 'home') return 'Robot returning';
    if (step.kind === 'other') return 'Robot on its mission';
    return cartStoppedT !== null && cartStoppedT !== undefined && t >= cartStoppedT ? 'Cart parked' : 'Cart passing';
  }

  return { steps, at, photos, pointLabel, stepLabel, sentence };
})();

if (typeof module !== 'undefined') module.exports = Timeline;
