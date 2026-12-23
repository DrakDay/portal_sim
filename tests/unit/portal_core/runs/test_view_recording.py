"""portal_core/runs/view_recording.py: what the viewer was shown, written during a pass and read back for a replay."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from portal_core.runs.view_recording import FRAMES_FILE, INDEX_FILE, VIEW_DIR, ViewRecorder, ViewRecording, add_phase

PASS = 'pass_1'


def picture(stream=None, t=1.0, **extra) -> dict:
    entry = dict(sim_t=t, pass_id=PASS, epoch=3, generation='g', instrument=False, width=4, height=2, **extra)
    return dict(entry, stream=stream) if stream else entry


def mission(t, phase, waypoint=None, active=True) -> dict:
    return dict(sim_t=t, pass_id=PASS, mission=dict(active=active, phase=phase, waypoint=waypoint))


class RoundTrip(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.rec = ViewRecorder(self.dir, PASS, dict(presentation=dict(frames_per_sim_s=15)))
        self.addCleanup(self.rec.close)

    def read(self) -> ViewRecording:
        self.rec.close()
        return ViewRecording.load(self.dir)

    def test_pictures_come_back_with_their_bytes_and_time(self):
        self.rec.frame(picture(t=1.0, preset='overview'), b'first')
        self.rec.frame(picture('ptz_rgb_live', t=9.5, robot=True), b'second one')
        view = self.read()
        self.assertEqual([(r['t'], view.jpeg(r)) for r in view.frames], [(1.0, b'first'), (9.5, b'second one')])
        self.assertEqual(view.frames[0]['entry']['preset'], 'overview')
        self.assertTrue(view.frames[1]['entry']['robot'])
        self.assertEqual(view.streams['presentation']['frames_per_sim_s'], 15)

    def test_the_live_session_identity_is_not_recorded(self):
        self.rec.frame(picture(), b'x')
        self.assertFalse({'epoch', 'generation', 'pass_id'} & set(self.read().frames[0]['entry']))

    def test_instruments_other_passes_and_stills_without_a_time_are_not_recorded(self):
        self.rec.frame(dict(picture('rgb_left'), instrument=True), b'x')
        self.rec.frame(dict(picture(), pass_id='pass_2'), b'x')
        self.rec.frame(dict(picture(), sim_t=None), b'x')
        self.assertEqual(self.read().frames, [])

    def test_mission_is_recorded_from_the_dispatch_and_only_when_it_changes(self):
        for s in (mission(5.0, None, active=False), mission(8.0, 'approach', 'wp_1'), mission(8.1, 'approach', 'wp_1'),
                  mission(9.0, 'capture', 'wp_1'), mission(12.0, None, active=False)):
            self.rec.status(s)
        self.assertEqual([r['t'] for r in self.read().missions], [8.0, 9.0, 12.0])

    def test_a_recording_cut_short_is_readable_up_to_its_last_whole_record(self):
        self.rec.frame(picture(t=1.0), b'first')
        self.rec.frame(picture(t=2.0), b'second')
        self.rec.close()
        frames, index = self.dir / VIEW_DIR / FRAMES_FILE, self.dir / VIEW_DIR / INDEX_FILE
        frames.write_bytes(frames.read_bytes()[:-2])
        with index.open('a', encoding='utf-8') as f:
            f.write('{"kind": "fra')
        self.assertEqual([r['t'] for r in ViewRecording.load(self.dir).frames], [1.0])

    def test_writing_after_close_is_ignored(self):
        self.rec.close()
        self.rec.frame(picture(), b'x')
        self.rec.status(mission(8.0, 'approach'))
        self.assertEqual(self.read().frames, [])


class Missing(unittest.TestCase):
    def test_a_pass_without_a_view_recording_has_none(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(ViewRecording.load(Path(tmp)))


class Phases(unittest.TestCase):
    def test_a_phase_is_added_when_the_robot_changes_step_and_when_it_is_home(self):
        phases: list = []
        for s in (mission(5.0, None, active=False), mission(8.0, 'approach', 'wp_1'), mission(8.5, 'approach', 'wp_1'),
                  mission(9.0, 'approach', 'wp_2'), mission(12.0, None, active=False), mission(13.0, None, active=False)):
            phases = add_phase(phases, s['sim_t'], s['mission'])
        self.assertEqual([(p['t'], p['phase'], p['waypoint']) for p in phases],
                         [(8.0, 'approach', 'wp_1'), (9.0, 'approach', 'wp_2'), (12.0, None, None)])


if __name__ == '__main__':
    unittest.main()
