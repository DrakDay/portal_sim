"""frontend/logic/acquisition.js under Node: what is cleared when a new acquisition starts."""
from __future__ import annotations

import unittest

from tests.fixtures.node import run_node
from tests.fixtures.repository import ROOT


class ViewerAcquisitionTests(unittest.TestCase):
    """The presentation image of the Sensors page is cleared when the acquisition changes."""

    def test_sensors_image_cleared_on_new_acquisition(self):
        script = r"""
const Acq = require(process.argv[1]);
const el = () => ({ src: '', hidden: true, removeAttribute(k) { if (k === 'src') this.src = ''; } });
const els = { frame: el(), devFrame: el(), devWrap: el() };
const S = { acqKey: null };
const out = [];
Acq.begin(S, { generation: 'g1', epoch: 1, pass_id: 'pass_0001' });
S.frame = { generation: 'g1', epoch: 1, jpeg_b64: 'AAAA' };
Acq.syncImages(S, els, true);
out.push([els.devFrame.src, els.devWrap.hidden, els.frame.src]);
Acq.begin(S, { generation: 'g1', epoch: 2, pass_id: null });      // reset: new acquisition, no frame yet
Acq.syncImages(S, els, true);
out.push([els.devFrame.src, els.devWrap.hidden, els.frame.src]);
S.frame = { generation: 'g1', epoch: 1, jpeg_b64: 'BBBB' };        // a late frame of the old acquisition
out.push([Acq.frameSrc(S), Acq.isCurrent(S, S.frame), Acq.isCurrent(S, { generation: 'g0', epoch: 2 })]);
console.log(JSON.stringify(out));
"""
        first, after_reset, late = run_node(script, str(ROOT / 'frontend' / 'logic' / 'acquisition.js'))
        self.assertEqual(first, ['data:image/jpeg;base64,AAAA', False, 'data:image/jpeg;base64,AAAA'])
        self.assertEqual(after_reset, ['', True, ''])
        self.assertEqual(late, [None, False, False])
