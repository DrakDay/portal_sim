// Acquisition identity and presentation-image handling for the viewer (pure; also loaded by tests under Node).
// An acquisition is (generation, epoch): generation distinguishes simulator / replay sessions, epoch the pass within
// one. Data of any other acquisition is never shown as current, and images are cleared when the acquisition changes.
'use strict';
const Acq = {
  key(ev) {
    return ev ? `${ev.generation ?? ''}:${ev.epoch ?? ''}` : null;
  },
  isCurrent(S, ev) {
    return S.acqKey !== null && Acq.key(ev) === S.acqKey;
  },
  // New acquisition (meta event or snapshot): nothing from the previous one is carried over.
  begin(S, ev) {
    S.acqKey = Acq.key(ev); S.epoch = ev.epoch; S.generation = ev.generation; S.pass_id = ev.pass_id;
    S.scans = {}; S.removedBg = {}; S.fusion = null; S.cloud = null; S.frame = null; S.instrumentFrames = {};
    // The robot's payload photographs belong to the dispatch that took them. Carried across an
    // acquisition they sit beside a mission state saying the robot is at its dock, which reads as a
    // photograph taken by a robot that never went out (reported 2026-12-18).
    S.robotFrames = {};
    S.acoustic = {};
    S.browser = { frames: [], lastSeq: null, missingSeq: 0, e2e: [] };
  },
  // data: URL of the current acquisition's latest frame, or null.
  frameSrc(S) {
    return S.frame && Acq.isCurrent(S, S.frame) ? 'data:image/jpeg;base64,' + S.frame.jpeg_b64 : null;
  },
  // Apply to the Overview image (when present), the Sensors image and its wrapper. els: {frame, devFrame, devWrap};
  // sensorsPresentation: the Sensors page currently shows the presentation stream.
  syncImages(S, els, sensorsPresentation) {
    const src = Acq.frameSrc(S);
    for (const img of [els.frame, els.devFrame]) {
      if (!img) continue;
      if (src) { if (img.src !== src) img.src = src; } else img.removeAttribute('src');
    }
    if (els.devWrap) els.devWrap.hidden = !(sensorsPresentation && src);
    return src;
  },
};
if (typeof module !== 'undefined') module.exports = Acq;
